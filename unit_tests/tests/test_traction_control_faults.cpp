/*
 * Traction control when its inputs fail: wheel speed faults (D4/D5), through the real chain.
 *
 *   MK60e5 0x0CE / 0x19E frames -> CAN VSS decoders -> wheel and vehicle speed sensors -> GearDetector (20 Hz)
 *   -> Engine::updateSwitchInputs (brake priority) -> TorqueModel, spark-only mode -> TractionController (250 Hz)
 *   -> TorqueReductionController
 *
 * The request checked here is the spark torque reduction request TC causes (TorqueModel::m_sparkReductionRequest,
 * percent). It's a command, not a measurement of engine torque.
 */

#include "pch.h"

#include "traction_control.h"
#include "torque_model.h"
#include "can_vss.h"
#include "tunerstudio.h"
#include "tunerstudio_io.h"
#include "config_steps.h"
#include "configuration_storage.h"

#include <rusefi/crc.h>

#include <functional>

using State = TractionController::State;
using Reason = TractionController::Reason;

namespace {

constexpr int kT = TractionController::kWheelMaxAgeMs;
constexpr int kR = TractionController::kFaultReleaseMs;
constexpr int kTickMs = FAST_CALLBACK_PERIOD_MS;

// Synthetic drivetrain, not any car's calibration
constexpr float kGears[] = {3.76f, 2.27f, 1.65f, 1.26f, 1.00f};
constexpr float kFinal = 3.73f;
constexpr float kRevPerKm = 550;

constexpr int16_t kWheelInvalid = static_cast<int16_t>(0x8000);

int16_t rawKph(float kph) {
	return static_cast<int16_t>(lrintf(kph / 0.0625f));
}

CANRxFrame stdFrame(int sid, int dlc = 8) {
	CANRxFrame frame = {};
	CAN_SID(frame) = sid;
	frame.IDE = CAN_IDE_STD;
	frame.RTR = CAN_RTR_DATA;
	frame.DLC = dlc;
	return frame;
}

// 0x0CE: four signed 16 bit little endian wheel speeds, 0.0625 km/h per bit. Bits 0..3 of invalidMask (LF, RF,
// LR, RR) send that wheel as the module's invalid value.
CANRxFrame wheelFrame(float lf, float rf, float lr, float rr, int invalidMask = 0, int dlc = 8) {
	CANRxFrame frame = stdFrame(0x0CE, dlc);
	float kph[] = {lf, rf, lr, rr};
	for (int i = 0; i < 4; i++) {
		uint16_t bits = static_cast<uint16_t>((invalidMask & (1 << i)) ? kWheelInvalid : rawKph(kph[i]));
		frame.data8[2 * i] = bits & 0xFF;
		frame.data8[2 * i + 1] = bits >> 8;
	}
	return frame;
}

// 0x19E BrakeApplied, bits 46-47: 0 off, 1 on, 2 invalid
CANRxFrame brakeFrame(int state) {
	CANRxFrame frame = stdFrame(0x19E);
	frame.data8[5] = (state & 0x03) << 6;
	return frame;
}

struct Tick {
	int t;
	float request;
	float retard;
	// Commanded spark skip fraction, % (not delivered skips)
	float cut;
	State state;
	Reason reason;
};

// Synthetic rear-drive MK60e5 model with a one-millisecond step. Wheel frames arrive every 20 ms (nominal
// 50 Hz), brake frames every 20 ms offset by 7 ms, slow callback every 50 ms, fast callback every 4 ms.
class Rig {
public:
	Rig(DrivenSlipMode mode = DrivenSlipMode::Average, bool active = true) {
		engineConfiguration->driveWheelRevPerKm = kRevPerKm;
		engineConfiguration->finalGearRatio = kFinal;
		engineConfiguration->totalGearsCount = 5;
		for (int i = 0; i < 5; i++) {
			engineConfiguration->gearRatio[i] = kGears[i];
		}
		setCylinderCount(6);

		engineConfiguration->enableCanVss = true;
		engineConfiguration->canVssNbcType = BMW_e90;
		engineConfiguration->wssToVssMode = WssToVssMode::AverageRear;
		engineConfiguration->canVssScaling = 1;

		// Spark-only TC (no ETB), rear-driven. PID, rates, hold and minimum speed stay at the firmware defaults.
		engineConfiguration->enableTorqueModel = false;
		config->tcOperatingMode = active ? TcOperatingMode::Active : TcOperatingMode::Shadow;
		config->luaScript[0] = 0;
		engineConfiguration->torqueModel.engineMaximum = 0;
		engineConfiguration->torqueModel.axleMaximum = 0;
		auto& tc = engineConfiguration->tractionControl;
		tc.drivenAxleIsFront = false;
		tc.drivenSlipMode = mode;
		for (size_t s = 0; s < efi::size(config->slipTargetSpeedBins); s++) {
			for (size_t t = 0; t < efi::size(config->slipTargetTrimBins); t++) {
				config->slipTargetTable[s][t] = 6;
			}
		}

		// Monotonic retard only, 0..15 deg over the whole request range: no spark cut
		setLinearCurve(config->torqueReductionRetardReqBins, 0, 1, 0.01);
		for (size_t i = 0; i < efi::size(config->torqueReductionRetard); i++) {
			config->torqueReductionRetard[i] = 15.0f * i / (efi::size(config->torqueReductionRetard) - 1);
		}

		engine->tcSession.persistenceComplete(engine->tcSession.pageRevision(), true);
		incrementGlobalConfigurationVersion();
	}

	// Inputs, changed by the test between steps
	float front = 50;
	float slipPct = 0;
	// Override individual wheels (NAN: follow front/slipPct)
	float lf = NAN, rf = NAN, lr = NAN, rr = NAN;
	int gear = 2;
	// Engine decoupled (clutch in): rpm falls to idle whatever the wheels do
	bool coupled = true;
	float airmass = 0.6f;

	bool sendWheels = true;
	// When in each 20 ms period the wheel frame comes
	int wheelOffset = 0;
	int invalidMask = 0;
	int wheelDlc = 8;
	bool sendBrake = true;
	int brakeState = 0;

	std::vector<Tick> ticks;

	float rear() const {
		return front * (1 + slipPct / 100);
	}

	void ms() {
		int phase = m_t % 20;
		if (sendWheels && (m_t + 20 - wheelOffset) % 20 == 0) {
			processCanRxVss(
					wheelFrame(
							pick(lf, front),
							pick(rf, front),
							pick(lr, rear()),
							pick(rr, rear()),
							invalidMask,
							wheelDlc),
					getTimeNowNt());
		}
		if (sendBrake && phase == 7) {
			processCanRxVss(brakeFrame(brakeState), getTimeNowNt());
		}

		float rpm = coupled ? rear() * kRevPerKm / 60 * kGears[gear - 1] * kFinal : 900;
		Sensor::setMockValue(SensorType::Rpm, rpm);
		engine->fuelComputer.sdAirMassInOneCylinder = airmass;

		if (m_t % 50 == 0) {
			engine->module<GearDetector>().unmock().onSlowCallback();
			engine->updateSwitchInputs();
		}

		if (m_t % kTickMs == 0) {
			// Firmware order: EngineState applies last tick's reduction, then the torque model computes the next
			float retard = engine->torqueReductionController.update();
			engine->module<TorqueModel>().unmock().onFastCallback();
			auto& tc = engine->tcSession.generation() ? engine->activeTraction : engine->tractionController;
			ticks.push_back(
					{m_t,
					 (float)engine->module<TorqueModel>()->m_sparkReductionRequest,
					 retard,
					 (float)engine->torqueReductionController.cutFraction,
					 tc.getState(),
					 tc.getReason()});
		}

		advanceTimeUs(1000);
		m_t++;
	}

	void run(int durationMs) {
		for (int i = 0; i < durationMs; i++) {
			ms();
		}
	}

	// Straight, no slip, until TC is armed and the gear is known
	void settle() {
		run(1000);
	}

	// Real slip until TC is cutting hard
	void bite(float slip = 40, int durationMs = 400) {
		slipPct = slip;
		run(durationMs);
	}

	int now() const {
		return m_t;
	}

	const Tick& last() const {
		return ticks.back();
	}

	float request() const {
		return ticks.back().request;
	}

	// Over the ticks at or after fromMs
	float maxDrop(int fromMs, int toMs = INT_MAX) const {
		float worst = 0;
		for (size_t i = 1; i < ticks.size(); i++) {
			if (ticks[i].t > fromMs && ticks[i].t <= toMs) {
				worst = std::max(worst, ticks[i - 1].request - ticks[i].request);
			}
		}
		return worst;
	}

	float maxRise(int fromMs, int toMs = INT_MAX) const {
		float worst = 0;
		for (size_t i = 1; i < ticks.size(); i++) {
			if (ticks[i].t > fromMs && ticks[i].t <= toMs) {
				worst = std::max(worst, ticks[i].request - ticks[i - 1].request);
			}
		}
		return worst;
	}

	float maxRetardRise(int fromMs) const {
		float worst = 0;
		for (size_t i = 1; i < ticks.size(); i++) {
			if (ticks[i].t > fromMs) {
				worst = std::max(worst, ticks[i].retard - ticks[i - 1].retard);
			}
		}
		return worst;
	}

	// First tick at or after fromMs with no request, -1 if none
	int firstZero(int fromMs) const {
		for (auto& k : ticks) {
			if (k.t >= fromMs && k.request == 0) {
				return k.t;
			}
		}
		return -1;
	}

	float maxRequest(int fromMs, int toMs = INT_MAX) const {
		float worst = 0;
		for (auto& k : ticks) {
			if (k.t >= fromMs && k.t < toMs) {
				worst = std::max(worst, k.request);
			}
		}
		return worst;
	}

	void print(const char* name, int fromMs) const {
		printf("TCF %s: peak %.1f %%, largest drop %.1f, largest rise %.1f points per tick after %d ms, zero at %d ms, "
			   "max retard %.2f deg\n",
			   name,
			   maxRequest(0),
			   maxDrop(fromMs),
			   maxRise(fromMs),
			   fromMs,
			   firstZero(fromMs),
			   maxRetard());
	}

	float maxRetard() const {
		float worst = 0;
		for (auto& k : ticks) {
			worst = std::max(worst, k.retard);
		}
		return worst;
	}

private:
	static float pick(float override, float normal) {
		return std::isnan(override) ? normal : override;
	}

	int m_t = 0;
};

// The bounded-release contract every input fault has to meet once TC is cutting. injectedMs is when the test
// broke the input, seenMs when the fault is there to see (the frame flagging it, or the last reading turning
// kWheelMaxAgeMs old): from injection no step above 5 points per tick (A4), from detection no increase, zero by
// the deadline, and zero for the rest of the run
void expectBoundedRelease(const Rig& rig, int injectedMs, int seenMs, const char* what, bool staysZero = true) {
	// Including the tick at injectedMs itself
	EXPECT_LE(rig.maxDrop(injectedMs - 1), 5) << what << ": step larger than 5 points";
	int zero = rig.firstZero(injectedMs);
	ASSERT_GE(zero, 0) << what << ": never released";
	EXPECT_EQ(rig.maxRise(seenMs, zero), 0) << what << ": the request rose after the fault";
	EXPECT_LE(zero, seenMs + kR + kTickMs) << what << ": released too late";
	if (staysZero) {
		EXPECT_EQ(rig.maxRequest(zero), 0) << what << ": the request came back";
	}
}

} // namespace

TEST(TcFaults, InvalidRearWheelReleasesGradually) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	// LR flagged invalid from the next frame on. Vehicle speed (rear average) goes with it, and so the gear.
	int fault = rig.now();
	rig.invalidMask = 0b0100;
	rig.run(1500);

	rig.print("invalid LR", fault);
	// Explicit invalid: no grace period, from the next frame
	expectBoundedRelease(rig, fault, fault + 20, "invalid LR");
}

TEST(TcFaults, OneInvalidFrontWheelReleasesGradually) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	// LF invalid: the reference axle has one wheel left. TC doesn't carry on with it.
	int fault = rig.now();
	rig.invalidMask = 0b0001;
	rig.run(1500);

	rig.print("invalid LF", fault);
	expectBoundedRelease(rig, fault, fault + 20, "invalid LF");
}

TEST(TcFaults, BothFrontWheelsInvalidReleaseGradually) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	int fault = rig.now();
	rig.invalidMask = 0b0011;
	rig.run(1500);

	rig.print("invalid fronts", fault);
	expectBoundedRelease(rig, fault, fault + 20, "invalid fronts");
}

TEST(TcFaults, CompleteCanLossReleasesByTheDeadline) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	// Bus silent: no wheel and no brake frames
	int lastFrame = rig.now() - 20;
	rig.sendWheels = false;
	rig.sendBrake = false;
	rig.run(1500);

	rig.print("CAN loss", lastFrame);
	expectBoundedRelease(rig, lastFrame, lastFrame + kT, "CAN loss");
}

TEST(TcFaults, MalformedFrameBurstIsAFault) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	// Short wheel frames for 100 ms, then good ones again, the slip still there
	int fault = rig.now();
	rig.wheelDlc = 6;
	rig.run(100);
	rig.wheelDlc = 8;
	rig.run(1400);

	rig.print("malformed burst", fault);
	// Faulted by the first short frame. The good frames and the slip that follow bring TC back only after it has
	// released and requalified.
	expectBoundedRelease(rig, fault, fault + 20, "malformed burst", false);
}

// Frames that come and go never extend the release: the deadline counts from the first fault
TEST(TcFaults, IntermittentLossNeverExtendsTheDeadline) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	int lastFrame = rig.now() - 20;
	// 140 ms silent, 60 ms of frames, repeatedly, slip throughout
	for (int i = 0; i < 6; i++) {
		rig.sendWheels = false;
		rig.run(140);
		rig.sendWheels = true;
		rig.run(60);
	}

	rig.print("intermittent", lastFrame);
	// 60 ms of frames never requalifies
	expectBoundedRelease(rig, lastFrame, lastFrame + kT, "intermittent");
}

// A wheel that flaps between invalid and valid every frame: one release, then nothing
TEST(TcFaults, RepeatedInvalidValidTransitions) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	int fault = rig.now();
	for (int i = 0; i < 50; i++) {
		rig.invalidMask = (i % 2) ? 0 : 0b1000;
		rig.run(20);
	}

	rig.print("flapping RR", fault);
	expectBoundedRelease(rig, fault, fault + 20, "flapping RR");
}

TEST(TcFaults, FaultReleaseFollowsFallingDemand) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	int fault = rig.now();
	rig.invalidMask = 0b0011;
	rig.run(40);
	float before = rig.request();
	// Driver lifts to a quarter: the reduction fraction may only fall
	rig.airmass = 0.15f;
	rig.run(40);
	EXPECT_LE(rig.request(), before);
	// And back on harder than before: still no more reduction than before
	rig.airmass = 1.2f;
	rig.run(1400);

	rig.print("demand change in release", fault);
	// The reduction fraction falls along the envelope (at most 5 points per tick) whatever the request does
	EXPECT_LE(rig.maxDrop(fault - 1, fault + 79), 5);
	EXPECT_EQ(rig.maxRise(fault), 0);
	int zero = rig.firstZero(fault);
	ASSERT_GE(zero, 0);
	EXPECT_LE(zero, fault + 20 + kR + kTickMs);
}

// Normal grip recovery is untouched: valid data, slip goes away, the cut is held then handed back at releaseRate
TEST(TcFaults, GripRecoveryUnchanged) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	int grip = rig.now();
	rig.slipPct = 0;
	rig.run(3000);

	rig.print("grip recovery", grip);
	EXPECT_EQ(rig.firstZero(grip) >= 0, true);
	for (auto& k : rig.ticks) {
		if (k.t > grip) {
			EXPECT_NE(k.state, State::FaultRecovery) << k.t;
			EXPECT_NE(k.state, State::Inhibited) << k.t;
		}
	}
}

TEST(TcFaults, BrakeDuringInterventionRemovesTheCutAtOnce) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	int brake = rig.now();
	rig.brakeState = 1;
	rig.run(200);

	// The next slow callback (at most 50 ms after the frame) picks the brake up, and the cut goes at once
	int zero = rig.firstZero(brake);
	ASSERT_GE(zero, 0);
	EXPECT_LE(zero, brake + 7 + 50 + 2 * kTickMs);
	EXPECT_EQ(rig.maxRequest(zero), 0);
	EXPECT_EQ(rig.last().state, State::Inhibited);
	EXPECT_EQ(rig.last().reason, Reason::Brake);

	// Brake off: armed again at once, no cut carried over (the slip loop starts released)
	rig.brakeState = 0;
	rig.slipPct = 0;
	rig.run(200);
	EXPECT_EQ(rig.last().state, State::Armed);
	EXPECT_EQ(rig.request(), 0);
}

// Clutch in without a clutch switch: rpm falls to idle and the gear detector loses the gear (at the next slow
// callback). Nothing says the clutch is open, so the cut is handed back like a fault, and TC waits for steady data
// before acting in whatever gear comes next. A shift isn't counted as a fault.
TEST(TcFaults, GearLossReleasesGradually) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	int clutch = rig.now();
	rig.coupled = false;
	rig.run(400);

	rig.print("clutch in, no switch", clutch);
	expectBoundedRelease(rig, clutch, clutch + 50, "gear lost");
	EXPECT_EQ(engine->tractionController.tcFaultCount, 0);
}

// The gear detector reads a different gear in the middle of an intervention (frozen wheel speeds against a real
// rpm, or a shift): no torque step, and no bite in the new gear before the data has requalified
TEST(TcFaults, GearChangeReleasesGraduallyThenRequalifies) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	int shift = rig.now();
	rig.gear = 3;
	rig.run(600);

	rig.print("gear change", shift);
	int zero = rig.firstZero(shift);
	ASSERT_GE(zero, 0);
	EXPECT_LE(rig.maxDrop(shift - 1, zero), 5);
	EXPECT_EQ(rig.maxRise(shift, zero), 0);
	EXPECT_LE(zero, shift + 50 + kR + kTickMs);
	EXPECT_EQ(rig.maxRequest(zero, zero + TractionController::kQualifyMs), 0);
	// Still slipping in 3rd: TC acts again once requalified
	EXPECT_GT(rig.request(), 0);
	EXPECT_EQ(engine->tractionController.tcFaultCount, 0);
}

// Full torque model mode (TC still runs while it's off): disabling TC removes its contribution on the next tick.
// In spark-only mode disabling TC stops the torque model entirely, which is D1.
TEST(TcFaults, DisableDuringFaultReleaseRemovesTheCut) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	rig.invalidMask = 0b0100;
	rig.run(60);
	ASSERT_EQ(rig.last().state, State::FaultRecovery);
	ASSERT_GT(rig.request(), 0);

	engineConfiguration->enableTorqueModel = true;
	config->tcOperatingMode = TcOperatingMode::Disabled;
	rig.run(2 * kTickMs);
	auto& tc = engine->tractionController;
	EXPECT_EQ(tc.getState(), State::Disabled);
	EXPECT_FALSE(engine->module<TorqueModel>()->limitedByTraction);
	EXPECT_EQ((float)tc.engineTorqueLimit, 0);
}

TEST(TcFaults, DeadlineHoldsUnderRepeatedReads) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();

	int fault = rig.now();
	rig.invalidMask = 0b1000;
	rig.run(kR + 40);
	ASSERT_EQ(rig.request(), 0);

	// A second of extra consumer calls at every tick: nothing comes back
	auto& tc = engine->tractionController;
	for (int i = 0; i < 250; i++) {
		EXPECT_FALSE(tc.getTorqueLimit(200).Valid);
		rig.run(kTickMs);
	}
	EXPECT_EQ(rig.maxRequest(fault + kR + 2 * kTickMs), 0);
	EXPECT_EQ(rig.last().state, State::Inhibited);
	EXPECT_EQ(rig.last().reason, Reason::WheelInvalid);
}

// After a fault TC waits for kQualifyFrames new frames over kQualifyMs, counted from the end of the release
TEST(TcFaults, RequalifiesBeforeActingAgain) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();

	int fault = rig.now();
	rig.invalidMask = 0b0100;
	rig.run(400);
	ASSERT_EQ(rig.request(), 0);

	// Wheel back, still slipping
	int back = rig.now();
	rig.invalidMask = 0;
	rig.run(600);

	int bite = -1;
	for (auto& k : rig.ticks) {
		if (k.t >= back && k.request > 0) {
			bite = k.t;
			break;
		}
	}
	printf("TCF requalify: fault at %d, wheel back at %d, biting again at %d\n", fault, back, bite);
	ASSERT_GE(bite, 0);
	EXPECT_GE(bite, back + TractionController::kQualifyMs);
	for (auto& k : rig.ticks) {
		if (k.t >= back && k.t < back + TractionController::kQualifyMs) {
			EXPECT_EQ(k.state, State::Qualifying) << k.t;
		}
	}
}

// Engine protection cuts spark or fuel: TC's contribution goes at once and stays out while protection cuts
TEST(TcFaults, EngineProtectionTakesPriority) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	int cut = rig.now();
	engine->module<LimpManager>().unmock().fatalError();
	rig.run(40);
	EXPECT_EQ(rig.maxRequest(cut + kTickMs), 0);
	EXPECT_EQ(rig.last().state, State::Inhibited);
	EXPECT_EQ(rig.last().reason, Reason::Protection);
}

// Each fault release counts. Three within ten seconds and TC stays off until it is disabled and enabled.
TEST(TcFaults, RepeatedFaultReleasesLatch) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();

	for (int i = 0; i < 3; i++) {
		rig.bite(40, 400);
		ASSERT_GT(rig.request(), 0) << "fault " << i;
		rig.invalidMask = 0b0001;
		rig.run(400);
		rig.invalidMask = 0;
		rig.run(300);
	}

	int latched = rig.now();
	rig.run(1000);
	EXPECT_EQ(rig.maxRequest(latched), 0);
	EXPECT_EQ(rig.last().state, State::Inhibited);
	EXPECT_EQ(rig.last().reason, Reason::RepeatedFaults);

	config->tcOperatingMode = TcOperatingMode::Disabled;
	rig.run(100);
	config->tcOperatingMode = TcOperatingMode::Active;
	rig.run(100);
	EXPECT_EQ(rig.request(), 0);
	rig.run(300);
	EXPECT_GT(rig.request(), 0);
	EXPECT_TRUE(engine->tcSession.generation());
	EXPECT_GT((float)engine->tractionController.shadowReduction, 0);
}

// Random faults of every kind for 30 s, slip throughout: TC only ever cuts on qualified data, and no fault
// release lasts longer than the deadline
TEST(TcFaults, RandomFaultsNeverExtendTheCut) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.slipPct = 30;

	uint32_t lcg = 12345;
	auto rnd = [&](int n) {
		lcg = lcg * 1103515245 + 12345;
		return (int)((lcg >> 16) % n);
	};

	for (int block = 0; block < 300; block++) {
		// 100 ms blocks: mostly good, otherwise one of the faults. Every 5 s TC is switched off for one block,
		// which also clears a repeated-fault latch.
		config->tcOperatingMode = block % 50 != 49 ? TcOperatingMode::Active : TcOperatingMode::Disabled;
		int what = rnd(10);
		rig.sendWheels = what != 0;
		rig.invalidMask = what == 1 ? (1 << rnd(4)) : 0;
		rig.wheelDlc = what == 2 ? 6 : 8;
		rig.airmass = what == 3 ? 0.1f + 0.1f * rnd(10) : 0.6f;
		rig.run(100);
	}

	int releaseTicks = 0;
	int longestRelease = 0;
	for (auto& k : rig.ticks) {
		releaseTicks = k.state == State::FaultRecovery ? releaseTicks + 1 : 0;
		longestRelease = std::max(longestRelease, releaseTicks);
		if (k.request > 0) {
			EXPECT_TRUE(
					k.state == State::Intervening || k.state == State::Recovering || k.state == State::FaultRecovery)
					<< k.t << " state " << (int)k.state;
		}
	}
	printf("TCF random: longest fault release %d ticks, fault count %d, max retard %.2f\n",
		   longestRelease,
		   (int)engine->tractionController.tcFaultCount,
		   rig.maxRetard());
	EXPECT_LE(longestRelease * kTickMs, kR + kTickMs);
}

// A5-TC: TC's own wheel age limit. A reading that is kWheelMaxAgeMs old can't be used by TC, one a millisecond
// younger can. The sensors' own 500 ms timeout is unchanged for every other consumer (A5 is about that one and
// stays red by design). Each last-frame phase against the 4 ms tick.
TEST(TcFaults, A5TC_WheelAgeLimit) {
	for (int phase = 0; phase < kTickMs; phase++) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		rig.wheelOffset = phase;
		rig.settle();
		// Slip just above target: the cut keeps growing on the slip loop's integrator
		rig.bite(10, 200);
		ASSERT_EQ(rig.last().state, State::Intervening) << phase;

		// Stop the wheel frames right after one has been sent
		while ((rig.now() + 20 - phase) % 20 != 1) {
			rig.ms();
		}
		int lastFrame = rig.now() - 1;
		rig.sendWheels = false;
		rig.run(kT + 20);

		for (auto& k : rig.ticks) {
			if (k.t <= lastFrame) {
				continue;
			}
			int age = k.t - lastFrame;
			if (age < kT) {
				EXPECT_EQ(k.state, State::Intervening) << "phase " << phase << " age " << age;
			} else {
				EXPECT_NE(k.state, State::Intervening) << "phase " << phase << " age " << age;
				EXPECT_NE(k.state, State::Recovering) << "phase " << phase << " age " << age;
			}
		}
		EXPECT_EQ(rig.maxRise(lastFrame + kT - 1), 0) << phase;

		// Every other consumer still sees the wheels until their own 500 ms timeout
		EXPECT_TRUE(Sensor::get(SensorType::WheelSpeedLR).Valid);
		EXPECT_TRUE(Sensor::get(SensorType::VehicleSpeed).Valid);
		rig.run(500 - kT - 20 - 4);
		EXPECT_TRUE(Sensor::get(SensorType::WheelSpeedLR).Valid);
		rig.run(8);
		EXPECT_FALSE(Sensor::get(SensorType::WheelSpeedLR).Valid);
	}
}

// A 120 ms gap (longer than the limit) is a fault even though the frames are back by the time anything looks
TEST(TcFaults, A5TC_GapLongerThanTheLimitRequalifies) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite(10, 300);
	ASSERT_EQ(rig.last().state, State::Intervening);

	rig.sendWheels = false;
	rig.run(120);
	rig.sendWheels = true;
	rig.run(20);
	EXPECT_NE(rig.last().state, State::Intervening);
	EXPECT_EQ(engine->tractionController.tcFaultCount, 1);
}

// A 60 ms gap (two frames lost) is within the limit: no fault
TEST(TcFaults, A5TC_TwoLostFramesAreNoFault) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite(10, 300);

	rig.sendWheels = false;
	rig.run(59);
	rig.sendWheels = true;
	rig.run(100);
	EXPECT_EQ(rig.last().state, State::Intervening);
	EXPECT_EQ(engine->tractionController.tcFaultCount, 0);
}

TEST(TcFaults, StateAndReasonAreLogged) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig(DrivenSlipMode::Average, false);
	auto& tc = engine->tractionController;

	// No wheel speeds received yet (the brake status has been released for long enough)
	rig.sendWheels = false;
	rig.run(120);
	EXPECT_EQ(tc.tcState, (uint8_t)State::Inhibited);
	EXPECT_EQ(tc.tcReason, (uint8_t)Reason::WheelMissing);
	EXPECT_EQ(tc.wheelSpeedAge, 255);

	rig.sendWheels = true;
	rig.run(40);
	EXPECT_EQ(tc.tcState, (uint8_t)State::Qualifying);
	rig.run(200);
	EXPECT_EQ(tc.tcState, (uint8_t)State::Armed);
	EXPECT_LT(tc.wheelSpeedAge, 20);

	rig.bite();
	EXPECT_EQ(tc.tcState, (uint8_t)State::Intervening);
	rig.invalidMask = 0b0010;
	rig.run(20);
	EXPECT_EQ(tc.tcState, (uint8_t)State::FaultRecovery);
	EXPECT_EQ(tc.tcReason, (uint8_t)Reason::WheelInvalid);

	config->tcOperatingMode = TcOperatingMode::Disabled;
	rig.run(8);
	EXPECT_EQ(tc.tcState, (uint8_t)State::Disabled);
}

/* ---------- Brake information (D7) and the clutch ---------- */

// A7: the MK60e5 says it doesn't know the brake state (BLS invalid). Lua's brake state (released by default)
// doesn't stand in for it: TC's contribution goes
TEST(TcFaults, A7_InvalidBrakeStatusRemovesTheCut) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	engine->engineState.lua.brakePedalState = false;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	int invalid = rig.now();
	rig.brakeState = 2;
	rig.run(300);

	int zero = rig.firstZero(invalid);
	ASSERT_GE(zero, 0);
	EXPECT_LE(zero, invalid + 7 + kTickMs);
	EXPECT_EQ(rig.maxRequest(zero), 0);
	EXPECT_EQ(rig.last().state, State::Inhibited);
	EXPECT_EQ(rig.last().reason, Reason::BrakeUnknown);
	// The rest of the firmware keeps the last valid verdict, then Lua's state, as before
	EXPECT_FALSE(engine->engineState.brakePedalState);
}

// The brake status frames stop (the wheels keep coming): after the status times out, the brake is unknown
TEST(TcFaults, BrakeStatusTimeoutRemovesTheCut) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.slipPct = 40;

	int lastBrake = rig.now() + 7;
	rig.run(8);
	rig.sendBrake = false;
	rig.run(1000);

	EXPECT_GT(rig.maxRequest(lastBrake, lastBrake + 400), 50);
	int zero = rig.firstZero(lastBrake);
	ASSERT_GE(zero, 0);
	EXPECT_GE(zero, lastBrake + 496);
	EXPECT_LE(zero, lastBrake + 500 + kTickMs);
	EXPECT_EQ(rig.maxRequest(zero), 0);
	EXPECT_EQ(rig.last().reason, Reason::BrakeUnknown);
}

// No brake status ever (0x19E missing from the start): TC never acts
TEST(TcFaults, BrakeStatusNeverReceivedNeverArms) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.sendBrake = false;
	rig.settle();
	rig.bite(40, 1000);

	EXPECT_EQ(rig.maxRequest(0), 0);
	EXPECT_EQ(rig.last().reason, Reason::BrakeUnknown);
}

// After the brake status was unknown, "released" has to hold for kQualifyMs before TC acts on it
TEST(TcFaults, BrakeReleasedMustHoldBeforeActing) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.brakeState = 2;
	rig.run(200);

	int valid = rig.now() + 7;
	rig.brakeState = 0;
	rig.slipPct = 40;
	rig.run(400);

	int bite = -1;
	for (auto& k : rig.ticks) {
		if (k.t >= valid && k.request > 0) {
			bite = k.t;
			break;
		}
	}
	ASSERT_GE(bite, 0);
	EXPECT_GE(bite, valid + TractionController::kQualifyMs);
	EXPECT_LE(bite, valid + TractionController::kQualifyMs + 2 * kTickMs);
}

// A brake switch is wired: it's the brake input, whatever the CAN brake status says (engine.cpp priority)
TEST(TcFaults, BrakeSwitchTakesPriorityOverCan) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->brakePedalPin = Gpio::G10;
	engineConfiguration->brakePedalPinInverted = false;
	setMockState(Gpio::G10, false);
	Rig rig;
	rig.sendBrake = false;
	rig.settle();
	rig.bite();
	EXPECT_EQ(rig.request(), 0);
	EXPECT_GT((float)engine->tractionController.shadowReduction, 50);

	setMockState(Gpio::G10, true);
	int brake = rig.now();
	rig.run(100);
	EXPECT_EQ(rig.maxRequest(brake + 50 + kTickMs), 0);
	EXPECT_EQ(rig.last().reason, Reason::Brake);
}

// No CAN brake source (wheel speeds from elsewhere, brake from Lua): Lua's brake state is the brake input, as before
TEST(TcFaults, LuaBrakeStillWorksWithoutCanBrake) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	config->tcOperatingMode = TcOperatingMode::Active;
	auto& cfg = engineConfiguration->tractionControl;
	cfg.drivenAxleIsFront = false;
	cfg.minimumSpeed = 5;
	engineConfiguration->driveWheelRevPerKm = 600;
	engineConfiguration->finalGearRatio = 4;
	engineConfiguration->totalGearsCount = 1;
	engineConfiguration->gearRatio[0] = 2;
	incrementGlobalConfigurationVersion();
	Sensor::setMockValue(SensorType::VehicleSpeed, 50);
	Sensor::setMockValue(SensorType::Rpm, 2 * 500 * 4);
	engine->module<GearDetector>().unmock().onSlowCallback();
	Sensor::setMockValue(SensorType::WheelSpeedLF, 50);
	Sensor::setMockValue(SensorType::WheelSpeedRF, 50);
	Sensor::setMockValue(SensorType::WheelSpeedLR, 70);
	Sensor::setMockValue(SensorType::WheelSpeedRR, 70);
	ASSERT_FALSE(canVssProvidesBrakeStatus());

	TractionController tc;
	engine->engineState.lua.brakePedalState = false;
	engine->updateSwitchInputs();
	float limit = 200;
	for (int i = 0; i < 10; i++) {
		limit = tc.getTorqueLimit(200).value_or(200);
	}
	EXPECT_LT(limit, 200);

	engine->engineState.lua.brakePedalState = true;
	engine->updateSwitchInputs();
	EXPECT_FALSE(tc.getTorqueLimit(200).Valid);
	EXPECT_EQ(tc.getReason(), Reason::Brake);
}

namespace {
// Analog clutch pedal position: engaged below 15 %, released above 60 %
void configureClutchSensor(float position) {
	engineConfiguration->clutchAppliedBelow = 15;
	engineConfiguration->clutchReleasedAbove = 60;
	Sensor::setMockValue(SensorType::ClutchPosition, position);
}
} // namespace

// Clutch pressed while cutting: TC's contribution goes at once (no torque to manage through an open clutch), and
// TC is armed again, released, once the clutch is engaged
TEST(TcFaults, ClutchPressedRemovesTheCut) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureClutchSensor(0);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	int clutch = rig.now();
	configureClutchSensor(100);
	rig.run(100);
	EXPECT_EQ(rig.maxRequest(clutch + 50 + kTickMs), 0);
	EXPECT_EQ(rig.last().reason, Reason::Clutch);

	// Half way: the clutch may be slipping
	configureClutchSensor(40);
	rig.run(100);
	EXPECT_EQ(rig.last().reason, Reason::Clutch);

	configureClutchSensor(0);
	rig.slipPct = 0;
	rig.run(100);
	EXPECT_EQ(rig.last().state, State::Armed);
}

// A clutch input that can't say what the clutch is doing (sensor fault) is treated as not engaged
TEST(TcFaults, ClutchInputFaultInhibits) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureClutchSensor(0);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	Sensor::setInvalidMockValue(SensorType::ClutchPosition);
	rig.run(100);
	EXPECT_EQ(rig.request(), 0);
	EXPECT_EQ(rig.last().reason, Reason::Clutch);
}

/* ---------- Wheel speed plausibility: one wheel reading zero at speed ---------- */

namespace {
// Steady left turn with radius measured at the rear axle centre. Synthetic geometry (track 1.41 m,
// wheelbase 2.57 m), approximate.
void corner(Rig& rig, float rearCentreKph, float radius, float insideRearSlipPct = 0) {
	constexpr float trackF = 1.407f, trackR = 1.415f, wheelbase = 2.570f;
	float w = rearCentreKph / radius;
	rig.lr = w * (radius - trackR / 2) * (1 + insideRearSlipPct / 100);
	rig.rr = w * (radius + trackR / 2);
	rig.lf = w * std::hypot(radius - trackF / 2, wheelbase);
	rig.rf = w * std::hypot(radius + trackF / 2, wheelbase);
}

struct Outcome {
	float peak;
	State state;
	Reason reason;
	int faults;
};

// Settle, then run with the given wheel speeds: peak request, and where TC ended up
Outcome runWith(DrivenSlipMode mode, std::function<void(Rig&)> setup, int durationMs) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig(mode);
	rig.settle();
	int from = rig.now();
	setup(rig);
	rig.run(durationMs);
	return {rig.maxRequest(from), rig.last().state, rig.last().reason, engine->tractionController.tcFaultCount};
}

constexpr DrivenSlipMode kModes[] = {DrivenSlipMode::Average, DrivenSlipMode::Fastest, DrivenSlipMode::SameSide};
} // namespace

// A single front wheel reading zero at 50 km/h previously halved the reference speed and appeared as
// 100 % slip in Average and Fastest mode
TEST(TcFaults, ZeroFrontWheelAtSpeedIsNoSlip) {
	for (auto mode : kModes) {
		auto o = runWith(mode, [](Rig& rig) { rig.lf = 0; }, 1000);
		printf("TCF zero LF, mode %d: peak %.1f %%\n", (int)mode, o.peak);
		EXPECT_EQ(o.peak, 0) << "mode " << (int)mode;
		EXPECT_EQ(o.state, State::Inhibited) << "mode " << (int)mode;
		EXPECT_EQ(o.reason, Reason::Implausible) << "mode " << (int)mode;
	}
}

TEST(TcFaults, ZeroRearWheelAtSpeedInhibits) {
	for (auto mode : kModes) {
		auto o = runWith(mode, [](Rig& rig) { rig.rr = 0; }, 1000);
		EXPECT_EQ(o.peak, 0) << "mode " << (int)mode;
		EXPECT_EQ(o.state, State::Inhibited) << "mode " << (int)mode;
		EXPECT_EQ(o.reason, Reason::Implausible) << "mode " << (int)mode;
	}
}

TEST(TcFaults, ZeroFrontWheelDuringInterventionReleasesGradually) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	int fault = rig.now();
	rig.rf = 0;
	rig.run(1000);
	expectBoundedRelease(rig, fault, fault + 20, "zero RF");
	EXPECT_EQ(rig.last().reason, Reason::Implausible);
}

TEST(TcFaults, StationaryVehicleIsNoFault) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.front = 0;
	rig.run(1000);
	EXPECT_EQ(rig.last().state, State::Armed);
	EXPECT_EQ(engine->tractionController.tcFaultCount, 0);

	// One wheel still at zero below the minimum speed (creeping, turning on the spot): still no fault
	rig.front = 3;
	rig.lf = 0;
	rig.run(500);
	EXPECT_EQ(rig.last().state, State::Armed);
	EXPECT_EQ(engine->tractionController.tcFaultCount, 0);
}

TEST(TcFaults, ReverseIsNoFault) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.front = -10;
	rig.run(1000);
	EXPECT_EQ(rig.last().state, State::Armed);
	EXPECT_EQ(rig.maxRequest(0), 0);
	EXPECT_EQ(engine->tractionController.tcFaultCount, 0);
}

// A front locked under braking: the brake takes TC out first. Once the brake is off and the wheel turns again, TC
// is back after requalifying
TEST(TcFaults, LockedWheelUnderBraking) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.brakeState = 1;
	rig.lf = 0;
	rig.run(300);
	EXPECT_EQ(rig.last().reason, Reason::Brake);

	rig.brakeState = 0;
	rig.lf = NAN;
	rig.run(300);
	EXPECT_EQ(rig.last().state, State::Armed);
	EXPECT_EQ(rig.maxRequest(0), 0);
}

// Steady corners down to full lock, 1 % drive slip: no fault in any mode
TEST(TcFaults, TightCornersAreNoFault) {
	for (auto mode : kModes) {
		for (float radius : {15.0f, 10.0f, 6.0f, 4.5f}) {
			auto o = runWith(
					mode,
					[radius](Rig& rig) {
						corner(rig, 20, radius);
						rig.lr *= 1.01f;
						rig.rr *= 1.01f;
					},
					1000);
			// The request (if any) is the slip loop's own response to the corner, as before this check
			printf("TCF corner %.1f m, mode %d: peak %.1f %%\n", radius, (int)mode, o.peak);
			EXPECT_NE(o.state, State::Inhibited) << "mode " << (int)mode << " radius " << radius;
			EXPECT_EQ(o.faults, 0) << "mode " << (int)mode << " radius " << radius;
		}
	}
}

// The inside rear spinning out of a corner is real slip: Same-side and Fastest still catch it
TEST(TcFaults, InsideWheelSpinStillCaught) {
	for (auto mode : {DrivenSlipMode::Fastest, DrivenSlipMode::SameSide}) {
		auto o = runWith(mode, [](Rig& rig) { corner(rig, 40, 15, 40); }, 600);
		EXPECT_GT(o.peak, 10) << "mode " << (int)mode;
	}
}

// The sensor comes back: TC requalifies, then acts on real slip
TEST(TcFaults, ZeroWheelRecovers) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.lf = 0;
	rig.run(500);
	ASSERT_EQ(rig.last().reason, Reason::Implausible);

	int back = rig.now();
	rig.lf = NAN;
	rig.slipPct = 40;
	rig.run(500);
	EXPECT_EQ(rig.maxRequest(back, back + TractionController::kQualifyMs), 0);
	EXPECT_GT(rig.request(), 50);
}

/* ---------- Integration with D1, D2/D3, D11, D12 ---------- */

namespace {
// Retard over request 0..0.5, then spark cut above it (the default curve's shape), with cut authorized
void allowCutAbove(float cutStart) {
	setLinearCurve(config->torqueReductionRetardReqBins, 0, cutStart, 0.01);
	for (size_t i = 0; i < efi::size(config->torqueReductionRetard); i++) {
		config->torqueReductionRetard[i] = 15.0f * i / (efi::size(config->torqueReductionRetard) - 1);
	}
	config->torqueReductionAllowSparkCut = true;
}

float maxCutFrom(const Rig& rig, int fromMs) {
	float worst = 0;
	for (auto& k : rig.ticks) {
		if (k.t >= fromMs) {
			worst = std::max(worst, k.cut);
		}
	}
	return worst;
}
} // namespace

// D11 rejects the air estimate for a moment during a fault release: TC's contribution goes at once, and the
// release doesn't pick up again when the estimate is back
TEST(TcFaults, RejectedAirDuringFaultReleaseDoesNotResume) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	rig.invalidMask = 0b0100;
	rig.run(40);
	ASSERT_EQ(rig.last().state, State::FaultRecovery);
	ASSERT_GT(rig.request(), 0);

	int reject = rig.now();
	rig.airmass = NAN;
	rig.run(kTickMs);
	EXPECT_EQ(engine->tractionController.getReason(), Reason::InvalidDemand);
	rig.airmass = 0.6f;
	rig.run(400);
	EXPECT_EQ(rig.maxRequest(reject), 0);
	EXPECT_NE(rig.last().state, State::FaultRecovery);
}

// D12 rejects the retard curve (a live edit) during a fault release: the actuator drops the request, TC stands
// down, and repairing the curve doesn't bring the old residual back
TEST(TcFaults, InvalidCurveDuringFaultReleaseNothingReturns) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	rig.invalidMask = 0b0100;
	rig.run(40);
	ASSERT_EQ(rig.last().state, State::FaultRecovery);

	int edit = rig.now();
	float saved = config->torqueReductionRetard[7];
	config->torqueReductionRetard[7] = 0; // decreasing: invalid
	rig.run(2 * kTickMs);
	EXPECT_EQ(rig.last().reason, Reason::InvalidCalibration);
	EXPECT_EQ(rig.last().retard, 0);
	config->torqueReductionRetard[7] = saved;
	rig.run(400);
	EXPECT_EQ(rig.maxRequest(edit + kTickMs), 0);
	for (auto& k : rig.ticks) {
		if (k.t > edit + kTickMs) {
			EXPECT_EQ(k.retard, 0) << k.t;
		}
	}
}

// This profile forbids a TC cut even if the cut bit is set during intervention.
TEST(TcFaults, AuthorizedCutEndsAtFaultEntry) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite(80, 400);
	ASSERT_GT(rig.last().retard, 0);
	allowCutAbove(0.5f);
	EXPECT_EQ(engine->torqueReductionController.update(), 0);
	EXPECT_FALSE(engine->tcSession.generation());

	int fault = rig.now();
	rig.invalidMask = 0b1000;
	rig.run(400);
	rig.print("authorized cut, fault", fault);
	// The first frame after `fault` carries the invalid wheel; from the tick after it, no cut
	EXPECT_EQ(maxCutFrom(rig, fault + 20 + kTickMs), 0);
	EXPECT_EQ(rig.maxRetardRise(fault + 20), 0);
	int zero = rig.firstZero(fault);
	ASSERT_GE(zero, 0);
	EXPECT_LE(zero, fault + 20 + kR + kTickMs);
}

// Clearing the incompatible flag requires fresh qualification.
TEST(TcFaults, CutAuthorizationWithdrawnDuringIntervention) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	allowCutAbove(0.5f);
	rig.settle();
	rig.bite(80, 400);
	EXPECT_EQ(rig.last().retard, 0);
	EXPECT_EQ(rig.last().cut, 0);
	EXPECT_FALSE(engine->tcSession.generation());

	int revoke = rig.now();
	config->torqueReductionAllowSparkCut = false;
	rig.run(100);
	EXPECT_EQ(maxCutFrom(rig, revoke + kTickMs), 0);
	EXPECT_EQ(rig.last().retard, 0);
	rig.run(400);
	EXPECT_GT(rig.last().retard, 0);
}

// Disabling spark-only TC stops the torque model and clears the actuator, including during a fault release.
// Re-enabling starts with no residual request or latch.
TEST(TcFaults, SparkOnlyDisableDuringFaultRelease) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	rig.invalidMask = 0b0100;
	rig.run(40);
	ASSERT_EQ(rig.last().state, State::FaultRecovery);

	int off = rig.now();
	config->tcOperatingMode = TcOperatingMode::Disabled;
	rig.run(3 * kTickMs);
	EXPECT_EQ(engine->tractionController.getState(), State::Disabled);
	EXPECT_EQ(rig.last().request, 0);
	EXPECT_EQ(rig.last().retard, 0);
	EXPECT_EQ(rig.maxRequest(off + kTickMs), 0);

	rig.invalidMask = 0;
	rig.slipPct = 0;
	config->tcOperatingMode = TcOperatingMode::Active;
	rig.run(200);
	EXPECT_EQ(rig.last().state, State::Armed);
	EXPECT_EQ(rig.maxRequest(off + kTickMs), 0);
}

// The brake, or engine protection, during a fault release: the residual goes at once, protection keeps priority
TEST(TcFaults, BrakeAndProtectionDuringFaultRelease) {
	for (int which = 0; which < 2; which++) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		rig.settle();
		rig.bite();
		rig.invalidMask = 0b0100;
		rig.run(40);
		ASSERT_EQ(rig.last().state, State::FaultRecovery) << which;

		int at = rig.now();
		if (which == 0) {
			engine->engineState.brakePedalState = true;
			rig.brakeState = 1;
		} else {
			engine->module<LimpManager>().unmock().fatalError();
		}
		rig.run(kTickMs);
		EXPECT_EQ(rig.maxRequest(at + kTickMs), 0) << which;
		EXPECT_EQ(rig.last().reason, which == 0 ? Reason::Brake : Reason::Protection);
		rig.run(100);
		EXPECT_EQ(rig.maxRequest(at + kTickMs), 0) << which;
	}
}

/* ---------- Synthetic brake-switch and pressure status vectors ---------- */

namespace {
// 0x19E with BrakeApplied (bits 46-47) and the raw BrakeSwitch (bits 40-41) set separately
CANRxFrame brakeFrame(int applied, int rawSwitch) {
	CANRxFrame frame = brakeFrame(applied);
	frame.data8[5] |= rawSwitch & 0x03;
	return frame;
}
} // namespace

// BrakeSwitch can remain at 3 while BrakeApplied changes. Only the latter qualifies a release.
TEST(TcFaults, RawBrakeSwitchCode3IsIgnored) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.sendBrake = false;
	for (int t = 0; t < 1000; t++) {
		if (t % 20 == 7) {
			processCanRxVss(brakeFrame(0, 3), getTimeNowNt());
		}
		rig.ms();
	}
	rig.slipPct = 40;
	for (int t = 0; t < 400; t++) {
		if (t % 20 == 7) {
			processCanRxVss(brakeFrame(0, 3), getTimeNowNt());
		}
		rig.ms();
	}
	EXPECT_GT(rig.request(), 50);

	int apply = rig.now();
	for (int t = 0; t < 100; t++) {
		if (t % 20 == 7) {
			processCanRxVss(brakeFrame(1, 3), getTimeNowNt());
		}
		rig.ms();
	}
	EXPECT_EQ(rig.maxRequest(apply + 7 + kTickMs), 0);
	EXPECT_EQ(rig.last().reason, Reason::Brake);
}

// BrakeApplied 3 (switch off, no valid wheel pressure): not a confirmed release for TC
TEST(TcFaults, BrakeAppliedWithoutPressureIsUnknown) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite();
	ASSERT_GT(rig.request(), 50);

	int at = rig.now();
	rig.brakeState = 3;
	rig.run(100);
	EXPECT_EQ(rig.maxRequest(at + 7 + kTickMs), 0);
	EXPECT_EQ(rig.last().reason, Reason::BrakeUnknown);
	// The rest of the firmware reads it as off, as before
	EXPECT_FALSE(engine->engineState.brakePedalState);
}

// Apply the brake, inject an invalid verdict, drop several frames, apply again,
// then released. TC stays out throughout and re-arms only after a released status has held
TEST(TcFaults, LoggedBrakeSequence) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.slipPct = 40;
	int start = rig.now();
	rig.brakeState = 1;
	rig.run(200);
	rig.brakeState = 2;
	rig.run(220);
	rig.sendBrake = false;
	rig.run(600);
	rig.sendBrake = true;
	rig.brakeState = 1;
	rig.run(200);
	EXPECT_EQ(rig.maxRequest(start + 7 + 50 + kTickMs), 0);

	int release = rig.now() + 7;
	rig.brakeState = 0;
	rig.run(400);
	int bite = -1;
	for (auto& k : rig.ticks) {
		if (k.t >= release && k.request > 0) {
			bite = k.t;
			break;
		}
	}
	ASSERT_GE(bite, 0);
	EXPECT_GE(bite, release + TractionController::kQualifyMs);
}

/*
 * Fault and recovery regressions with synthetic drivetrain inputs, air steps
 * and a linear retard curve ranging from 0 to 15 degrees.
 */

#include "stored_value_sensor.h"
#include "fuel_math.h"

namespace {

float stProduce() {
	auto& model = engine->module<TorqueModel>().unmock();
	model.onFastCallback();
	return (float)model.m_sparkReductionRequest;
}

float stConsume() {
	return engine->torqueReductionController.update();
}

void stWheels(float front, float rear, int invalidMask = 0) {
	processCanRxVss(wheelFrame(front, front, rear, rear, invalidMask), getTimeNowNt());
}

void stBrake(int combined) {
	processCanRxVss(brakeFrame(combined), getTimeNowNt());
}

// A receive thread that stopped (was preempted) after writing one wheel's sensor
void stWriteSensor(SensorType type, float kph) {
	auto sensor = Sensor::getSensorOfType(type);
	ASSERT_NE(sensor, nullptr);
	static_cast<StoredValueSensor*>(const_cast<Sensor*>(sensor))->setValidValue(kph, getTimeNowNt());
}

// At full cut on slip, then the rig stops: the test sends everything from here on
void stFullBite(Rig& rig) {
	rig.settle();
	rig.bite(65, 800);
	ASSERT_FLOAT_EQ(100, rig.request());
}

// The rig's retard for a request (its curve's bins are rounded to 0.01, so not exactly 15 deg * request)
float stRetard(float request) {
	return engine->torqueReductionController.getReduction(std::clamp(request, 0.0f, 1.0f)).retardDeg;
}

int firstBite(const Rig& rig, int fromMs) {
	for (auto& k : rig.ticks) {
		if (k.t >= fromMs && k.request > 0) {
			return k.t;
		}
	}
	return -1;
}

} // namespace

// F1: a wheel speed frame published wheel by wheel. TC works from the last complete frame whatever point the
// receive thread was preempted at: no slip appears from two frames that each have none.
TEST(TcStabilize, F1_NoSlipFromAPartlyPublishedFrame) {
	const SensorType order[] = {
			SensorType::WheelSpeedLF, SensorType::WheelSpeedRF, SensorType::WheelSpeedLR, SensorType::WheelSpeedRR};
	for (auto mode : {DrivenSlipMode::Average, DrivenSlipMode::Fastest, DrivenSlipMode::SameSide}) {
		for (bool frontDriven : {false, true}) {
			for (int published = 1; published <= 3; published++) {
				EngineTestHelper eth(engine_type_e::TEST_ENGINE);
				Rig rig(mode);
				engineConfiguration->tractionControl.drivenAxleIsFront = frontDriven;
				rig.settle();
				ASSERT_EQ(rig.request(), 0);

				// Every wheel 50, then a frame of all 40 stops after `published` wheels
				for (int i = 0; i < published; i++) {
					stWriteSensor(order[i], 40);
				}
				float request = stProduce();
				auto slip = engine->tractionController.getSlip();
				EXPECT_EQ(request, 0) << (int)mode << frontDriven << published;
				ASSERT_TRUE(slip.Valid);
				EXPECT_FLOAT_EQ(slip.Value.slipPercent, 0) << (int)mode << frontDriven << published;
				EXPECT_FLOAT_EQ(slip.Value.referenceSpeed, 50) << "the last complete frame";
				EXPECT_EQ(engine->tractionController.getState(), State::Armed);

				// The frame completes: still no slip, now from the new frame
				processCanRxVss(wheelFrame(40, 40, 40, 40), getTimeNowNt());
				EXPECT_EQ(stProduce(), 0);
				EXPECT_FLOAT_EQ(engine->tractionController.getSlip().Value.referenceSpeed, 40);
			}
		}
	}
}

// F1: the wheel sensors themselves still update one at a time, as before, for every other consumer
TEST(TcStabilize, F1_OtherConsumersStillSeeEachSensor) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	stWriteSensor(SensorType::WheelSpeedLF, 40);
	EXPECT_FLOAT_EQ(Sensor::get(SensorType::WheelSpeedLF).Value, 40);
	EXPECT_FLOAT_EQ(Sensor::get(SensorType::WheelSpeedRF).Value, 50);
}

// F2: a wheel flagged invalid between two checks is a fault, even when a good frame follows before TC looks
TEST(TcStabilize, F2_InvalidBetweenChecksIsAFault) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite(40, 400);
	ASSERT_GT(rig.request(), 50);
	ASSERT_EQ(engine->tractionController.tcFaultCount, 0);

	// Between two ticks: a frame with LR invalid, then a good one
	while (rig.now() % kTickMs != 1) {
		rig.ms();
	}
	stWheels(50, 70, 0b0100);
	stWheels(50, 70);
	rig.run(kTickMs);
	EXPECT_EQ(rig.last().state, State::FaultRecovery);
	EXPECT_EQ(rig.last().reason, Reason::WheelInvalid);
	EXPECT_EQ(engine->tractionController.tcFaultCount, 1);
}

// F2: a wheel fault while the torque model rejects its air sample (D11, TC not run) is still seen afterwards, in
// either order: TC requalifies before acting
TEST(TcStabilize, F2_WheelFaultDuringD11RejectionRequalifies) {
	for (bool wheelFirst : {false, true}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		stFullBite(rig);
		if (wheelFirst) {
			stWheels(50, 82.5, 1);
			engine->fuelComputer.invalidAirSample = true;
		} else {
			engine->fuelComputer.invalidAirSample = true;
			EXPECT_EQ(stProduce(), 0);
			stWheels(50, 82.5, 1);
		}
		EXPECT_EQ(stProduce(), 0);
		advanceTimeUs(4000);
		engine->fuelComputer.invalidAirSample = false;

		// Good frames from here on, still slipping
		int back = rig.now();
		rig.run(400);
		int bite = firstBite(rig, back);
		ASSERT_GE(bite, 0) << wheelFirst;
		EXPECT_GE(bite, back + TractionController::kQualifyMs) << wheelFirst;
	}
}

// F2: two frames too far apart for TC are a fault, even when no check happened while the gap was open. Exactly at
// the limit counts, in either order of frame and check.
TEST(TcStabilize, F2_GapBetweenTwoChecks) {
	struct Case {
		int gapUs;
		bool checkFirst;
		bool fault;
	};
	for (auto c :
		 {Case{99000, false, false},
		  Case{99999, false, false},
		  Case{100000, false, true},
		  Case{100000, true, true},
		  Case{101000, false, true},
		  Case{102000, false, true}}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		rig.settle();
		rig.bite(10, 300);
		ASSERT_EQ(rig.last().state, State::Intervening);
		rig.sendWheels = false;

		// The last frame, a check just before it turns stale, then the next frame and a check right after it
		stWheels(50, 55);
		advanceTimeUs(c.gapUs - 1);
		stProduce();
		advanceTimeUs(1);
		if (c.checkFirst) {
			stProduce();
		}
		stWheels(50, 55);
		advanceTimeUs(1);
		stProduce();
		auto state = engine->tractionController.getState();
		EXPECT_EQ(state != State::Intervening, c.fault) << c.gapUs << " " << c.checkFirst;
		EXPECT_EQ(engine->tractionController.tcFaultCount, c.fault ? 1 : 0) << c.gapUs;
	}
}

// F2/F5: no wheel rate across a fault or a gap. TC's slip rate (the derivative term) starts again only from two
// frames after it, 50 ms apart; the shared sensors' own rates are unchanged (they still span up to 500 ms).
TEST(TcStabilize, F2_NoRateAcrossAFaultOrGap) {
	for (bool gap : {false, true}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		rig.settle();
		rig.sendWheels = false;
		auto& tc = engine->tractionController;
		// Rear speeding up, rates known
		float rear = 50;
		for (int i = 0; i < 10; i++) {
			stWheels(50, rear += 2);
			stProduce();
			advanceTimeUs(20000);
		}
		ASSERT_TRUE(tc.getSlip().Value.slipSpeedRate.Valid);

		if (gap) {
			advanceTimeUs(90000);
		} else {
			stWheels(50, rear, 0b0001);
			stProduce();
			advanceTimeUs(20000);
		}
		// After a gap, the frame that ends it is the fault, so the first usable one is the next
		int firstRate = gap ? 80 : 60;
		for (int t = 0; t <= 80; t += 20) {
			stWheels(50, rear += 2);
			stProduce();
			EXPECT_EQ(tc.getSlip().Value.slipSpeedRate.Valid, t >= firstRate) << gap << " " << t;
			advanceTimeUs(20000);
		}
		EXPECT_TRUE(Sensor::getRate(SensorType::WheelSpeedLR).Valid) << "shared sensor rate";
	}
}

// F3: the actuator itself holds TC's part of a fault release to the deadline, whenever it runs. A consumer that
// resumes after a stall never applies more than the release would have left by then, and nothing once it's over.
TEST(TcStabilize, F3_ConsumerHonoursTheDeadlineAfterAStall) {
	for (int stallMs : {4, 100, 196, 199, 200, 201, 240, 510}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		stFullBite(rig);
		stWheels(50, 82.5, 1);
		ASSERT_EQ(stProduce(), 100);
		ASSERT_EQ(engine->tractionController.getState(), State::FaultRecovery);

		advanceTimeUs(stallMs * 1000);
		float applied = stConsume();
		float left = stRetard(1 - stallMs / (float)kR);
		EXPECT_LE(applied, left + 1e-3) << stallMs;
		if (stallMs >= 200) {
			EXPECT_EQ(applied, 0) << stallMs;
		}
		// And the producer, when it runs again, has nothing left either
		if (stallMs >= 200) {
			EXPECT_EQ(stProduce(), 0) << stallMs;
			EXPECT_EQ(stConsume(), 0) << stallMs;
		}
	}
}

// F3: the producer stalls instead (the consumer keeps running): the pending command decays to zero by the deadline
TEST(TcStabilize, F3_ProducerStallDuringRelease) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	stFullBite(rig);
	stWheels(50, 82.5, 1);
	ASSERT_EQ(stProduce(), 100);
	float previous = 15;
	for (int t = kTickMs; t <= 240; t += kTickMs) {
		advanceTimeUs(kTickMs * 1000);
		float applied = stConsume();
		EXPECT_LE(applied, previous + 1e-4) << t;
		EXPECT_LE(applied, stRetard(1 - t / (float)kR) + 1e-3) << t;
		previous = applied;
	}
	EXPECT_EQ(previous, 0);
}

// F3: no fault at all, the producer stalls during an intervention: the pending command lasts only as long as the
// wheel speeds it came from could, then is released by the same deadline
TEST(TcStabilize, F3_ProducerStallDuringIntervention) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	stFullBite(rig);
	stWheels(50, 82.5);
	ASSERT_EQ(stProduce(), 100);
	for (int t = kTickMs; t <= 320; t += kTickMs) {
		advanceTimeUs(kTickMs * 1000);
		float applied = stConsume();
		if (t < kT) {
			EXPECT_FLOAT_EQ(applied, 15) << t;
		}
		EXPECT_LE(applied, stRetard(1 - (t - kT) / (float)kR) + 1e-3) << t;
		if (t >= kT + kR) {
			EXPECT_EQ(applied, 0) << t;
		}
	}
}

// F3: the first check after the wheel speeds went silent comes late, after their own 500 ms timeout too (brake
// status still fresh and released): the release that began when they turned stale is over, nothing is applied
TEST(TcStabilize, F3_LateFirstCheckAfterTheGlobalTimeout) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	stFullBite(rig);
	stWheels(50, 82.5);
	advanceTimeUs(510000);
	ASSERT_FALSE(Sensor::get(SensorType::WheelSpeedLR).Valid);
	EXPECT_EQ(stProduce(), 0);
	EXPECT_NE(engine->tractionController.getState(), State::FaultRecovery);
	EXPECT_EQ(stConsume(), 0);
}

// F3: a fault arrives after a larger request was worked out but before it's used: the increase is never applied,
// and the release starts from what was actually applied
TEST(TcStabilize, F3_FaultBeforeAPendingIncreaseIsUsed) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite(10, 300);
	ASSERT_EQ(rig.last().state, State::Intervening);
	float applied = rig.last().retard;

	stWheels(50, 75);
	float pending = stProduce();
	ASSERT_GT(pending, rig.request());
	advanceTimeUs(1000);
	stWheels(50, 75, 0b1000);
	advanceTimeUs(3000);
	EXPECT_LE(stConsume(), applied + 1e-4);
	EXPECT_LE(stProduce(), rig.request() + 0.5f);
}

// F6: the fault release follows time, not callbacks. However far apart the callbacks are, each step is what the
// 200 ms envelope allows over that interval (0.5 points per ms of a full cut, plus the 0.5 point log resolution),
// nothing ever rises, and nothing is left at the deadline. With the nominal 4 ms tick (and up to 10 ms) that's
// within A4's 5 points per tick; beyond that, holding A4 would mean missing the deadline, and the deadline wins.
TEST(TcStabilize, F6_ReleaseFollowsTimeAtAnyCallbackInterval) {
	for (int dt : {2, 4, 8, 10, 12, 16, 20, 50}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		stFullBite(rig);
		stWheels(50, 82.5, 1);
		float previous = stProduce();
		ASSERT_EQ(previous, 100);
		for (int t = dt; t <= 260; t += dt) {
			advanceTimeUs(dt * 1000);
			float applied = stConsume();
			float next = stProduce();
			EXPECT_LE(next, previous) << dt << " " << t;
			EXPECT_LE(previous - next, 0.5f * dt + 0.5f) << dt << " " << t;
			if (dt <= 10) {
				EXPECT_LE(previous - next, 5) << "A4 at " << dt << " ms";
			}
			if (t >= kR) {
				EXPECT_EQ(next, 0) << dt << " " << t;
				EXPECT_EQ(applied, 0) << dt << " " << t;
			}
			previous = next;
		}
	}
}

// F4: after the CAN brake status wasn't a released brake, released frames must cover kQualifyMs with nothing else in
// between. On, in the middle of that, starts it over.
TEST(TcStabilize, F4_BrakeReleaseNeedsContinuousOff) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.brakeState = 2;
	rig.run(100);
	int unknown = rig.now();
	rig.slipPct = 40;
	rig.brakeState = 0;
	rig.run(40);
	rig.brakeState = 1;
	rig.run(80);
	int released = rig.now();
	rig.brakeState = 0;
	rig.run(400);

	EXPECT_EQ(rig.maxRequest(unknown, released + 7 + TractionController::kQualifyMs), 0);
	int bite = firstBite(rig, unknown);
	ASSERT_GE(bite, 0);
	EXPECT_LE(bite, released + 7 + TractionController::kQualifyMs + 2 * kTickMs);
}

// F4: the same after a normal brake application: the brake has to be off for kQualifyMs before TC acts
TEST(TcStabilize, F4_BrakeReleaseAfterBraking) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.brakeState = 1;
	rig.run(200);
	rig.slipPct = 40;
	int released = rig.now();
	rig.brakeState = 0;
	rig.run(400);
	int bite = firstBite(rig, released);
	ASSERT_GE(bite, 0);
	EXPECT_GE(bite, released + 7 + TractionController::kQualifyMs);
}

// F4: an invalid status between two checks, followed by a released one before TC looks, still starts it over
TEST(TcStabilize, F4_InvalidBetweenChecksStartsOver) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.slipPct = 40;
	rig.run(400);
	ASSERT_GT(rig.request(), 0);

	while (rig.now() % kTickMs != 1) {
		rig.ms();
	}
	int at = rig.now();
	stBrake(2);
	stBrake(0);
	rig.run(400);
	EXPECT_EQ(rig.maxRequest(at + 1, at + TractionController::kQualifyMs), 0);
	EXPECT_GT(rig.request(), 0);
}

// F4: one released frame, then silence: a retained status isn't a released brake held for kQualifyMs
TEST(TcStabilize, F4_OneReleasedFrameThenSilence) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.brakeState = 2;
	rig.run(100);
	rig.sendBrake = false;
	stBrake(0);
	rig.slipPct = 40;
	rig.run(600);
	EXPECT_EQ(rig.maxRequest(0), 0);
}

// F4: a gap in the released frames longer than kWheelMaxAgeMs starts qualification over
TEST(TcStabilize, F4_GapInReleasedFramesStartsOver) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.brakeState = 2;
	rig.run(100);
	rig.brakeState = 0;
	rig.run(60);
	rig.sendBrake = false;
	rig.run(120);
	int back = rig.now();
	rig.sendBrake = true;
	rig.slipPct = 40;
	rig.run(400);
	int bite = firstBite(rig, 0);
	ASSERT_GE(bite, 0);
	EXPECT_GE(bite, back + TractionController::kQualifyMs);
}

// F4: raw BrakeSwitch 3 (always on this car) with the combined BrakeApplied verdict: 0 permits, 1 and 2 don't, 3 (no
// valid wheel pressure) doesn't either
TEST(TcStabilize, F4_CombinedVerdictWithRawSwitchThree) {
	for (int combined : {0, 1, 2, 3}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		rig.sendBrake = false;
		for (int t = 0; t < 1400; t++) {
			if (t == 1000) {
				rig.slipPct = 40;
			}
			if (t % 20 == 7) {
				processCanRxVss(brakeFrame(combined, 3), getTimeNowNt());
			}
			rig.ms();
		}
		if (combined == 0) {
			EXPECT_GT(rig.request(), 50);
		} else {
			EXPECT_EQ(rig.maxRequest(0), 0) << combined;
		}
	}
}

// F5: requalification needs frames whose first and last are kQualifyMs apart: a burst followed by silence never
// requalifies, and at 20 ms frames that takes six frames, not five
TEST(TcStabilize, F5_QualificationSpansTheTime) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.invalidMask = 0b0001;
	rig.run(100);
	rig.invalidMask = 0;
	rig.sendWheels = false;
	// Five frames 4 ms apart, then nothing until they're stale
	for (int i = 0; i < 5; i++) {
		stWheels(50, 70);
		rig.run(4);
	}
	rig.run(120);
	EXPECT_EQ(rig.maxRequest(0), 0);

	rig.sendWheels = true;
	rig.slipPct = 40;
	int back = rig.now();
	rig.run(400);
	int bite = firstBite(rig, back);
	ASSERT_GE(bite, 0);
	EXPECT_GE(bite, back + TractionController::kQualifyMs);
}

// F5: a gear change while requalifying starts it over in the new gear
TEST(TcStabilize, F5_GearChangeRestartsQualification) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.slipPct = 40;
	rig.invalidMask = 0b0001;
	rig.run(100);
	rig.invalidMask = 0;
	rig.run(60);
	int shift = rig.now();
	rig.gear = 3;
	rig.run(600);
	int bite = firstBite(rig, 0);
	ASSERT_GE(bite, 0);
	// The gear detector sees the new gear at its next slow callback (within 50 ms)
	EXPECT_GE(bite, shift + TractionController::kQualifyMs);
	EXPECT_EQ(engine->module<GearDetector>()->get().value_or(0), 3);
}

// F7: an independent limit that is stronger than TC's release for a while: what it hid isn't TC's to bring back
// when it lets go. With partial overlap, TC's own part never grows.
TEST(TcStabilize, F7_MaskedReleaseNeverComesBack) {
	for (int limit : {54, 150, 250}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		stFullBite(rig);
		stWheels(50, 82.5, 1);
		ASSERT_EQ(stProduce(), 100);
		float tcBefore = 0;
		for (int t = kTickMs; t <= 240; t += kTickMs) {
			advanceTimeUs(kTickMs * 1000);
			engineConfiguration->torqueModel.engineMaximum = (t >= 40 && t < 80) ? limit : 0;
			stConsume();
			float request = stProduce();
			float tc = engine->torqueReductionController.getConsumedTractionRequest();
			if (t > kTickMs) {
				EXPECT_LE(tc, tcBefore + 1e-4) << limit << " " << t;
			}
			if (t >= 80) {
				// After the limit let go, nothing above TC's own part as it was while the limit held
				EXPECT_LE(request, 100 * tcBefore + 0.5f) << limit << " " << t;
			}
			tcBefore = tc;
		}
	}
}

// F7: an independent limit's spark cut (authorized) runs unchanged through a TC fault release, and TC adds no cut
TEST(TcStabilize, F7_IndependentCutUnaffectedByTcRelease) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	stFullBite(rig);
	// Switch to the independent full model, outside native TC permission.
	engineConfiguration->enableTorqueModel = true;
	for (auto& row : config->driverTorqueTable) {
		for (auto& cell : row) { cell = 360; }
	}
	config->torqueReductionAllowSparkCut = true;
	setLinearCurve(config->torqueReductionRetardReqBins, 0, 0.5f, 0.01f);
	engineConfiguration->torqueModel.engineMaximum = 54;
	auto& actuator = engine->torqueReductionController;
	stWheels(50, 82.5, 1);
	stProduce();
	float cut = -1;
	for (int t = kTickMs; t <= 300; t += kTickMs) {
		advanceTimeUs(kTickMs * 1000);
		actuator.update();
		stProduce();
		if (cut < 0) {
			cut = actuator.cutFraction;
			EXPECT_GT(cut, 0);
		}
		EXPECT_FLOAT_EQ(actuator.cutFraction, cut) << t;
	}
}

// F8: a live edit of the retard curve can't raise TC's retard: never in a release, and not on the tick of the edit
// during an intervention. Raised last cell, raised first cell, plateau.
TEST(TcStabilize, F8_CurveEditsNeverRaiseTcRetard) {
	for (int edit = 0; edit < 3; edit++) {
		for (bool release : {false, true}) {
			EngineTestHelper eth(engine_type_e::TEST_ENGINE);
			Rig rig;
			stFullBite(rig);
			stWheels(50, 82.5, release ? 1 : 0);
			stProduce();
			float before = stConsume();
			advanceTimeUs(kTickMs * 1000);
			stProduce();
			auto& retard = config->torqueReductionRetard;
			if (edit == 0) {
				retard[efi::size(retard) - 1] = 30;
			} else if (edit == 1) {
				retard[0] = retard[1];
			} else {
				for (size_t i = 3; i < efi::size(retard); i++) {
					retard[i] = 15;
				}
			}
			ASSERT_TRUE(TorqueReductionController::isCalibrationValid());
			float after = stConsume();
			EXPECT_LE(after, before + 1e-4) << edit << release;
			if (release) {
				for (int t = 2 * kTickMs; t <= 220; t += kTickMs) {
					advanceTimeUs(kTickMs * 1000);
					stProduce();
					float next = stConsume();
					EXPECT_LE(next, after + 1e-4) << edit << " " << t;
					after = next;
				}
				EXPECT_EQ(after, 0);
			}
		}
	}
}

// F8: an authorized cut can't start in a fault release, whatever the curve's last bin is edited to
TEST(TcStabilize, F8_NoTcCutInReleaseAfterEndpointEdit) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	stFullBite(rig);
	config->torqueReductionAllowSparkCut = true;
	auto& actuator = engine->torqueReductionController;
	stWheels(50, 82.5, 1);
	stProduce();
	for (int t = kTickMs; t <= 220; t += kTickMs) {
		advanceTimeUs(kTickMs * 1000);
		if (t == 12) {
			setLinearCurve(config->torqueReductionRetardReqBins, 0, 0.5f, 0.01f);
		}
		actuator.update();
		stProduce();
		EXPECT_EQ(actuator.cutRequested, 0) << t;
		EXPECT_EQ(actuator.cutFraction, 0) << t;
	}
}

// F9: fueling is the same with traction control off, on (cut-only) or with the full torque model, whatever air
// sample the model gets, and as before D11: a valid mass with a NaN load still fuels (20 ms in this fixture), a NaN
// mass gives none, valid samples around them are unaffected. Only the torque model rejects the invalid sample.
TEST(TcStabilize, F9_FuelingUnchangedByTorqueModelValidation) {
	for (int mode = 0; mode < 3; mode++) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		setupSimpleTestEngineWithMafAndTT_ONE_trigger(&eth);
		config->tcOperatingMode = mode == 1 ? TcOperatingMode::Shadow : TcOperatingMode::Disabled;
		engineConfiguration->enableTorqueModel = mode == 2;
		struct Sample {
			AirmassResult air;
			float pulse;
		};
		for (auto s :
			 {Sample{{1.3440001f, 50}, 20},
			  Sample{{1.3440001f, NAN}, 20},
			  Sample{{1.3440001f, 50}, 20},
			  Sample{{NAN, 50}, 0},
			  Sample{{1.3440001f, 50}, 20}}) {
			EXPECT_CALL(*eth.mockAirmass, getAirmass(testing::_, testing::_)).WillOnce(testing::Return(s.air));
			engine->periodicFastCallback();
			EXPECT_NEAR(engine->engineState.injectionDuration, s.pulse, 0.001) << mode;
			bool valid = std::isfinite(s.air.CylinderAirmass) && std::isfinite(s.air.EngineLoadPercent);
			EXPECT_EQ(engine->fuelComputer.invalidAirSample, !valid) << mode;
			if (valid) {
				EXPECT_FLOAT_EQ(engine->fuelComputer.sdAirMassInOneCylinder, s.air.CylinderAirmass);
			}
		}
	}
}

// F10: another decoder starts everything over: no old brake status or wheel speed survives, TC stands down and
// waits for the new source
TEST(TcStabilize, F10_DecoderChangeStartsOver) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	stFullBite(rig);
	engineConfiguration->canVssNbcType = MK100_UHP;
	stopCanVss();
	startCanVss(false);
	EXPECT_EQ(getCanBrakeStatus(), CanBrakeStatus::NeverReceived);
	EXPECT_FALSE(Sensor::get(SensorType::WheelSpeedLR).Valid);
	EXPECT_EQ(stProduce(), 0);
	EXPECT_EQ(stConsume(), 0);
}

// F10: a live edit of the decoder or its scaling (before any burn restarts CAN VSS): TC stands down at once
TEST(TcStabilize, F10_LiveSourceEditStandsDown) {
	for (int edit = 0; edit < 2; edit++) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		stFullBite(rig);
		if (edit == 0) {
			engineConfiguration->canVssNbcType = MK100_UHP;
		} else {
			engineConfiguration->canVssScaling = 1.1f;
		}
		EXPECT_EQ(stProduce(), 0) << edit;
		EXPECT_EQ(stConsume(), 0) << edit;
		// The brake status is from the old source too: that stands TC down at once
		auto reason = engine->tractionController.getReason();
		EXPECT_TRUE(reason == Reason::WheelMissing || reason == Reason::BrakeUnknown) << edit << " " << (int)reason;
	}
}

// Preserve preview evidence across a burn, but requalify the active path.
TEST(TcStabilize, F10_UnrelatedBurnKeepsEvidence) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite(40, 400);
	ASSERT_GT(rig.request(), 50);
	incrementGlobalConfigurationVersion();
	rig.run(40);
	EXPECT_EQ(rig.request(), 0);
	EXPECT_GT((float)engine->tractionController.shadowReduction, 50);
	EXPECT_EQ(engine->tractionController.tcFaultCount, 0);
}

// F11: engine protection that has just become visible takes TC's part away at the next ignition pass, before the
// torque model has run again
TEST(TcStabilize, F11_ProtectionTakesTcAwayAtTheConsumer) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	stFullBite(rig);
	stWheels(50, 82.5);
	stProduce();
	engine->module<LimpManager>().unmock().fatalError();
	EXPECT_EQ(stConsume(), 0);
}

// F12: a malformed-only fault doesn't log a wheel age; a rejected curve doesn't log a request it didn't use
TEST(TcStabilize, F12_TelemetryOnRejection) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	rig.bite(40, 400);
	processCanRxVss(wheelFrame(50, 50, 70, 70, 0, 5), getTimeNowNt());
	stWheels(50, 70);
	stProduce();
	EXPECT_EQ(engine->tractionController.getReason(), Reason::Malformed);
	EXPECT_EQ(engine->tractionController.wheelSpeedAge, 255);

	config->torqueReductionRetard[4] = -1;
	stConsume();
	EXPECT_EQ(engine->torqueReductionController.reductionRequest, 0);
	EXPECT_EQ(engine->torqueReductionController.retardApplied, 0);
}

/*
 * A pending fault expires at the first use after its deadline.
 * A pending command must also expire when its original CAN source changes
 * even if a new frame arrives before the consumer runs.
 */

namespace {

// The actuator adds nothing for TC: no retard, no cut, and the spark limiter skips nothing
void stExpectNoTcUse(const char* what) {
	auto& actuator = engine->torqueReductionController;
	EXPECT_EQ(actuator.update(), 0) << what;
	EXPECT_EQ((float)actuator.retardApplied, 0) << what;
	EXPECT_EQ((float)actuator.cutFraction, 0) << what;
	EXPECT_EQ(actuator.cutRequested, 0) << what;
	for (int i = 0; i < 12; i++) {
		EXPECT_FALSE(engine->torqueReductionSparkLimiter.shouldSkip()) << what;
	}
}

} // namespace

// F3: an invalid or malformed wheel frame arrives, and the torque model doesn't run again until later (or runs after
// the ignition pass). The deadline is the fault's: zero at the first use from 200 ms on, whichever runs first. A
// repeated fault and a fresh released brake don't buy more time.
TEST(TcFinal, F3_UnprocessedFaultExpiresAtFirstUse) {
	for (bool malformed : {false, true}) {
		for (int delay : {0, 4, 120, 196, 200, 240, 280}) {
			for (bool producerFirst : {false, true}) {
				EngineTestHelper eth(engine_type_e::TEST_ENGINE);
				Rig rig;
				stFullBite(rig);
				ASSERT_GT(stConsume(), 0);
				auto bad = wheelFrame(50, 50, 82.5, 82.5, malformed ? 0 : 1, malformed ? 7 : 8);
				processCanRxVss(bad, getTimeNowNt());
				advanceTimeUs(delay * 1000);
				processCanRxVss(bad, getTimeNowNt());
				stBrake(0);
				if (producerFirst) {
					stProduce();
				}
				if (delay >= kR) {
					stExpectNoTcUse("first use");
					EXPECT_EQ(stProduce(), 0);
					stExpectNoTcUse("next use");
				} else {
					EXPECT_LE(stConsume(), stRetard(1 - delay / (float)kR) + 1e-3)
							<< malformed << " " << delay << " " << producerFirst;
				}
			}
		}
	}
}

// F3: once a fault has been seen, nothing that comes later moves its deadline: not good frames, not the producer
// processing it late, not a second fault
TEST(TcFinal, F3_NothingExtendsAFaultDeadline) {
	for (int variant = 0; variant < 3; variant++) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		stFullBite(rig);
		stConsume();
		stWheels(50, 82.5, 1);
		// The ignition pass sees it first
		stConsume();
		for (int t = kTickMs; t <= kR + 2 * kTickMs; t += kTickMs) {
			advanceTimeUs(kTickMs * 1000);
			if (variant == 0) {
				// Good frames resume right away
				if (t % 20 == 0) {
					stWheels(50, 82.5);
					stBrake(0);
				}
			} else if (variant == 1 && t == 100) {
				// Another fault half way
				stWheels(50, 82.5, 0b1000);
			}
			// The torque model only from 120 ms (variant 2), else every tick, after the ignition pass
			float applied = stConsume();
			if (variant != 2 || t >= 120) {
				stProduce();
			}
			EXPECT_LE(applied, stRetard(1 - t / (float)kR) + 1e-3) << variant << " " << t;
			if (t >= kR) {
				EXPECT_EQ(applied, 0) << variant << " " << t;
			}
		}
	}
}

// F10: a change of decoder, wheel speed scaling or wheel to vehicle speed mode, with or without the burn that restarts
// CAN VSS: the command already worked out from the old source is never used. Then fresh wheel speeds alone don't let
// TC act (the brake status has to requalify too), and with both TC acts again.
TEST(TcFinal, F10_SourceChangeRetiresThePendingCommand) {
	for (int change = 0; change < 3; change++) {
		for (bool restart : {true, false}) {
			EngineTestHelper eth(engine_type_e::TEST_ENGINE);
			Rig rig;
			stFullBite(rig);
			if (change == 0) {
				engineConfiguration->canVssNbcType = MK100_UHP;
			} else if (change == 1) {
				engineConfiguration->canVssScaling = 1.1f;
			} else {
				engineConfiguration->wssToVssMode = WssToVssMode::AverageFront;
			}
			if (restart) {
				stopCanVss();
				startCanVss(false);
			}
			stExpectNoTcUse("first use after the change");
			EXPECT_EQ(stProduce(), 0) << change << restart;
			stExpectNoTcUse("next use");

			engineConfiguration->canVssNbcType = BMW_e90;
			engineConfiguration->canVssScaling = 1;
			engineConfiguration->wssToVssMode = WssToVssMode::AverageRear;
			stopCanVss();
			startCanVss(false);
			rig.sendBrake = false;
			int start = rig.now();
			rig.run(360);
			EXPECT_EQ(rig.maxRequest(start), 0) << "wheels without a new brake status " << change << restart;
			rig.sendBrake = true;
			rig.run(100);
			EXPECT_EQ(rig.request(), 0);
			rig.run(400);
			EXPECT_TRUE(engine->tcSession.generation());
			EXPECT_GT(rig.request(), 0) << change << restart;
		}
	}
}

/*
 * Callback jitter, demand changes and decoder handover exercise different limits.
 * These cases check what the controller actually consumes at each boundary.
 * The following rules apply together.
 *   D1 After an exceptional scheduling stall, absolute actuator expiry takes priority over the release-rate limit.
 *   D2 Intervention never increases on invalid evidence; a fixed reduction percentage is not kept by raising the
 *      absolute torque deficit.
 *   D3 A decoder change invalidates the previous brake qualification.
 *   D4 Normal grip recovery and exceptional fault recovery have different requirements.
 */

// Exercise 4, 8, 12, 16, 156, 4 and 4 ms callback intervals.
// Neither request nor retard may survive the 200 ms deadline.
// During fault release the elapsed interval bounds the step, with a five-point limit
// for intervals through 10 ms. Normal grip recovery follows a separate rate limit.
// See TcFaults.GripRecoveryUnchanged.
TEST(TcAdjudicated, R01_JitterAndConsumerDeadline) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	stFullBite(rig);
	stWheels(50, 82.5, 1);
	stBrake(0);
	float previous = stProduce();
	ASSERT_EQ(previous, 100);
	int elapsed = 0;
	for (int step : {4, 8, 12, 16, 156, 4, 4}) {
		advanceTimeUs(step * 1000);
		elapsed += step;
		float applied = stConsume();
		float next = stProduce();
		EXPECT_LE(next, previous) << elapsed;
		EXPECT_LE(previous - next, 0.5f * step + 0.5f) << "time envelope at +" << elapsed;
		if (step <= 10) {
			EXPECT_LE(previous - next, 5) << "A4 at +" << elapsed;
		}
		if (elapsed >= kR) {
			EXPECT_EQ(next, 0) << elapsed;
			EXPECT_EQ(applied, 0) << elapsed;
		}
		previous = next;
	}
}

// Raise demand from 81 to 648 Nm over 4 ms during a fault release.
// The absolute deficit must stay bounded even when the required percentage
// falls sharply.
TEST(TcAdjudicated, R02_DemandReapplication) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	stFullBite(rig);
	stWheels(50, 82.5, 1);
	stBrake(0);
	ASSERT_EQ(stProduce(), 100);
	advanceTimeUs(4000);
	engine->fuelComputer.sdAirMassInOneCylinder = 0.15f;
	float low = stProduce();
	float lowNm = low / 100 * 0.15f * 6 * 90;
	advanceTimeUs(4000);
	engine->fuelComputer.sdAirMassInOneCylinder = 1.2f;
	float high = stProduce();
	float highNm = high / 100 * 1.2f * 6 * 90;
	EXPECT_LE(high, low);
	// Within the 0.5 point log resolution at 648 Nm
	EXPECT_LE(highNm, lowNm + 0.005f * 648);
	EXPECT_GT(low, 90) << "the release itself is still near full at +8 ms";
}

// Switch from BMW to MK100 through the stop and start hooks without a new frame.
// The previous release verdict must expire. The new source starts at NeverReceived.
// The first use and all subsequent requests must be zero until the new wheel speeds
// and brake status have qualified.
TEST(TcAdjudicated, R10_DecoderSwitchDuringIntervention) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	stFullBite(rig);
	engineConfiguration->canVssNbcType = MK100_UHP;
	stopCanVss();
	startCanVss(false);
	EXPECT_EQ(getCanBrakeStatus(), CanBrakeStatus::NeverReceived);
	stExpectNoTcUse("first use after the switch");
	EXPECT_EQ(stProduce(), 0);
}

// Continue sending brake status every 20 ms while withholding wheel frames.
// A simultaneous brake gap would restart the independent release timer.
// Test the last usable wheel interval at 99 ms and the stale intervals at 100 and 101 ms.
// No rate calculation may cross a stale interval.
TEST(TcAdjudicated, GapBoundaryWithIndependentBrakeFrames) {
	for (int ms : {99, 100, 101}) {
		for (bool pollFirst : {false, true}) {
			EngineTestHelper eth(engine_type_e::TEST_ENGINE);
			Rig rig;
			rig.settle();
			stWheels(50, 50);
			stBrake(0);
			stProduce();
			for (int t = 1; t <= ms; t++) {
				advanceTimeUs(1000);
				if (t % 20 == 0) {
					stBrake(0);
				}
				if (pollFirst && t == ms) {
					stProduce();
				}
			}
			stWheels(50, 70);
			float request = stProduce();
			if (ms == 99) {
				EXPECT_GT(request, 0) << pollFirst;
			} else {
				EXPECT_EQ(request, 0) << ms << pollFirst;
				EXPECT_EQ(stConsume(), 0) << ms << pollFirst;
				EXPECT_FALSE(engine->tractionController.getSlip().Value.slipSpeedRate.Valid) << ms << pollFirst;
			}
		}
	}
}

// A pending positive retard must expire, with zero spark skips throughout.
TEST(TcAdjudicated, StalledConsumerCannotRevivePendingCut) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	stFullBite(rig);
	auto& actuator = engine->torqueReductionController;
	ASSERT_GT(actuator.update(), 0);
	ASSERT_FALSE(actuator.cutRequested);
	stWheels(50, 82.5, 1);
	stProduce();
	for (int i = 0; i < 49; i++) {
		advanceTimeUs(4000);
		stProduce();
	}
	advanceTimeUs(4000);
	stExpectNoTcUse("after the stall");
	EXPECT_EQ(stProduce(), 0);
}

TEST(TcAdjudicated, PermissionWithdrawnBeforeUse) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	stFullBite(rig);
	auto& actuator = engine->torqueReductionController;
	ASSERT_GT(actuator.update(), 0);
	ASSERT_FALSE(actuator.cutRequested);
	ASSERT_GT(stProduce(), 0);
	engine->tcSession.revoke(TcSession::Stop::Operator);
	EXPECT_EQ(actuator.update(), 0);
	EXPECT_FALSE(actuator.cutRequested);
	EXPECT_EQ((float)actuator.cutFraction, 0);
	for (int i = 0; i < 12; i++) {
		EXPECT_FALSE(engine->torqueReductionSparkLimiter.shouldSkip());
	}
}

/*
 * Check source ownership and the recovery budget. A wheel speed source
 * that is no longer selected cannot issue a command. The torque removed during
 * fault recovery must never increase at the actuator.
 */

namespace {

enum class SourceChange {
	None,
	Mk100,
	W202,
	CanOff,
	W202Restarted,
	Mx5,
	Scaling,
	Mode
};

void stChangeSource(SourceChange change) {
	switch (change) {
		case SourceChange::None:
			break;
		case SourceChange::Mk100:
			engineConfiguration->canVssNbcType = MK100_UHP;
			break;
		case SourceChange::W202:
			engineConfiguration->canVssNbcType = W202;
			break;
		case SourceChange::CanOff:
			engineConfiguration->enableCanVss = false;
			break;
		case SourceChange::W202Restarted:
			engineConfiguration->canVssNbcType = W202;
			stopCanVss();
			startCanVss(false);
			break;
		case SourceChange::Mx5:
			engineConfiguration->canVssNbcType = Mx5_NC;
			break;
		case SourceChange::Scaling:
			engineConfiguration->canVssScaling = 1.1f;
			break;
		case SourceChange::Mode:
			engineConfiguration->wssToVssMode = WssToVssMode::AverageFront;
			break;
	}
}

constexpr SourceChange kChanges[] = {
		SourceChange::Mk100,
		SourceChange::W202,
		SourceChange::CanOff,
		SourceChange::W202Restarted,
		SourceChange::Mx5,
		SourceChange::Scaling,
		SourceChange::Mode};

} // namespace

// F10: the real fast callback (ignition first, then the torque model), no new frames and no burn after a live change
// of the wheel speed source. Neither the pending command nor any new one from the old values is used. Unchanged,
// the same loop keeps acting (positive control).
TEST(TcFinal2, F10_RealFastLoopAfterASourceChange) {
	for (auto change :
		 {SourceChange::None,
		  SourceChange::Mk100,
		  SourceChange::W202,
		  SourceChange::CanOff,
		  SourceChange::W202Restarted,
		  SourceChange::Mx5,
		  SourceChange::Scaling,
		  SourceChange::Mode}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		stFullBite(rig);
		Sensor::setMockValue(SensorType::Map, 95);
		EXPECT_CALL(*eth.mockAirmass, getAirmass(testing::_, testing::_))
				.WillRepeatedly(testing::Return(AirmassResult{0.25f, 50}));
		stChangeSource(change);
		for (int pass = 0; pass < 4; pass++) {
			engine->periodicFastCallback();
			auto& actuator = engine->torqueReductionController;
			float next = engine->module<TorqueModel>()->m_sparkReductionRequest;
			if (change == SourceChange::None) {
				EXPECT_GT((float)actuator.retardApplied, 0) << pass;
				EXPECT_GT(next, 0) << pass;
			} else {
				EXPECT_EQ((float)actuator.retardApplied, 0) << (int)change << " " << pass;
				EXPECT_EQ(next, 0) << (int)change << " " << pass;
				EXPECT_EQ(actuator.getConsumedTractionRequest(), 0) << (int)change << " " << pass;
				EXPECT_EQ(actuator.cutRequested, 0) << (int)change << " " << pass;
			}
			advanceTimeUs(4000);
		}
	}
}

// F10: the same with the producer first, and with or without the restart: nothing in a release either (a release
// would hand back a cut made from the old source)
TEST(TcFinal2, F10_ProducerFirstNoReleaseFromAnOldSource) {
	for (auto change : kChanges) {
		for (bool restart : {false, true}) {
			EngineTestHelper eth(engine_type_e::TEST_ENGINE);
			Rig rig;
			stFullBite(rig);
			ASSERT_GT(stConsume(), 0);
			stChangeSource(change);
			if (restart) {
				stopCanVss();
				startCanVss(false);
			}
			for (int pass = 0; pass < 3; pass++) {
				advanceTimeUs(4000);
				EXPECT_EQ(stProduce(), 0) << (int)change << restart << pass;
				stExpectNoTcUse("after a source change");
			}
		}
	}
}

// F10: after a change to a source without CAN wheel speeds and back, TC needs both the wheel speeds and the brake
// status from the source in use again before it acts
TEST(TcFinal2, F10_RequalifiesOnTheCurrentSource) {
	for (auto change : {SourceChange::W202, SourceChange::CanOff, SourceChange::W202Restarted}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		stFullBite(rig);
		stChangeSource(change);
		rig.run(200);
		EXPECT_EQ(rig.maxRequest(rig.now() - 200), 0) << (int)change;

		engineConfiguration->canVssNbcType = BMW_e90;
		engineConfiguration->enableCanVss = true;
		stopCanVss();
		startCanVss(false);
		rig.sendBrake = false;
		int back = rig.now();
		rig.run(360);
		EXPECT_EQ(rig.maxRequest(back), 0) << "wheels without a brake status " << (int)change;
		rig.sendBrake = true;
		rig.run(100);
		EXPECT_EQ(rig.request(), 0);
		rig.run(400);
		EXPECT_TRUE(engine->tcSession.generation());
		EXPECT_GT(rig.request(), 0) << (int)change;
	}
}

// D2: in a fault release, the torque TC's part stands for as used by the actuator (fraction of the request's gross
// torque) never grows, through demand steps up and down, to within float rounding, not just within the 0.5 point
// log resolution
TEST(TcFinal2, D2_ConsumedDeficitNeverGrows) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	stFullBite(rig);
	stConsume();
	stWheels(50, 82.5, 1);
	stProduce();
	auto& actuator = engine->torqueReductionController;
	float previous = actuator.getConsumedTractionDeficit();
	for (float mass : {0.15f, 1.2f, 0.3f, 1.2f, 0.6f, 1.2f}) {
		advanceTimeUs(4000);
		engine->fuelComputer.sdAirMassInOneCylinder = mass;
		stProduce();
		stConsume();
		float deficit = actuator.getConsumedTractionDeficit();
		float modeled = mass * 6 * 90 * actuator.getConsumedTractionRequest();
		EXPECT_NEAR(deficit, modeled, 1e-3) << mass;
		EXPECT_LE(deficit, previous + 1e-3) << mass;
		previous = deficit;
	}
}

/*
 * When the ignition pass finds a new wheel fault
 * before the torque model does uses a request made for more gross torque. TC's torque there (consumed fraction x the
 * request's gross, a modeled Nm, not measured torque or retard) must not exceed what was last used, exactly in float,
 * at that first use and at every later one.
 */

namespace {

// Real fast callbacks with this airmass per cylinder (the rig's six cylinders, 90 Nm per gram: gross = mass x 540)
void stFastInputs(EngineTestHelper& eth, float& mass) {
	Sensor::setMockValue(SensorType::Map, 95);
	EXPECT_CALL(*eth.mockAirmass, getAirmass(testing::_, testing::_)).WillRepeatedly([&mass]() {
		return AirmassResult{mass, 50};
	});
}

// Intervening at gross 81 Nm, the next request (for highMass) made but not used yet, then a wheel fault (0 invalid,
// 1 malformed, 2 invalid then good) 1 ms later. Returns the deficit last used before the fault.
float stPendingThenFault(EngineTestHelper& eth, Rig& rig, float& mass, float highMass, int kind) {
	stFullBite(rig);
	// Enough injector for the high-air samples, so the duty protection doesn't stand TC down; nothing disabled
	engineConfiguration->injector.flow = 1000;
	mass = 0.15f;
	stFastInputs(eth, mass);
	engine->periodicFastCallback();
	advanceTimeUs(4000);
	mass = highMass;
	engine->periodicFastCallback();
	EXPECT_EQ(engine->tractionController.getState(), State::Intervening);
	float prior = engine->torqueReductionController.getConsumedTractionDeficit();
	EXPECT_GT(prior, 0);
	advanceTimeUs(1000);
	if (kind == 1) {
		processCanRxVss(wheelFrame(50, 50, 82.5, 82.5, 0, 7), getTimeNowNt());
	} else {
		stWheels(50, 82.5, 1);
	}
	if (kind == 2) {
		stWheels(50, 82.5);
	}
	advanceTimeUs(3000);
	return prior;
}

} // namespace

// With rising or falling demand, the first faulted use and the next must stay within the
// last used torque, in either order, for each kind of fault. No tolerance.
TEST(TcFinal3, D2_FirstFaultedUseKeepsTheDeficit) {
	for (float high : {0.15f, 0.16f, 0.3f, 1.2f, 0.1f, 0.05f}) {
		for (bool producerFirst : {false, true}) {
			for (int kind : {0, 1, 2}) {
				EngineTestHelper eth(engine_type_e::TEST_ENGINE);
				Rig rig;
				float mass;
				float prior = stPendingThenFault(eth, rig, mass, high, kind);
				auto& actuator = engine->torqueReductionController;
				float priorRetard = actuator.retardApplied;
				float priorFraction = actuator.getConsumedTractionRequest();
				if (producerFirst) {
					stProduce();
				}
				engine->periodicFastCallback();
				EXPECT_TRUE(engine->module<LimpManager>()->allowInjection());
				EXPECT_TRUE(engine->module<LimpManager>()->allowIgnition());
				EXPECT_EQ(engine->tractionController.getState(), State::FaultRecovery);
				float used = actuator.getConsumedTractionDeficit();
				EXPECT_EQ(used, high * 6 * 90 * actuator.getConsumedTractionRequest());
				EXPECT_LE(used, prior) << high << " " << producerFirst << " " << kind;
				EXPECT_LE(actuator.getConsumedTractionRequest(), priorFraction);
				EXPECT_LE((float)actuator.retardApplied, priorRetard);
				EXPECT_FALSE(actuator.cutRequested);
				advanceTimeUs(4000);
				engine->periodicFastCallback();
				EXPECT_LE(actuator.getConsumedTractionDeficit(), used) << high << " " << producerFirst << " " << kind;
			}
		}
	}
}

// Repeat demand changes under both callback orders, with three fixed
// patterns and a pseudo-random one: the used torque never rises, not even by one float step, and is zero by the
// deadline
TEST(TcFinal3, D2_RepeatedDemandNeverRises) {
	for (bool loop : {false, true}) {
		for (int pattern = 0; pattern < 4; pattern++) {
			EngineTestHelper eth(engine_type_e::TEST_ENGINE);
			Rig rig;
			stFullBite(rig);
			float mass = 0.6f;
			if (loop) {
				engineConfiguration->injector.flow = 1000;
				stFastInputs(eth, mass);
			}
			auto& actuator = engine->torqueReductionController;
			stWheels(50, 82.5, 1);
			stBrake(0);
			ASSERT_EQ(stProduce(), 100);
			float previous = actuator.getConsumedTractionDeficit();
			uint32_t seed = 12345;
			for (int step = 1; step <= 52; step++) {
				advanceTimeUs(4000);
				if (step % 5 == 0) {
					stBrake(0);
				}
				const float seq[] = {0.15f, 1.2f, 0.3f, 1.2f, 0.6f, 1.2f};
				seed = seed * 1103515245 + 12345;
				mass = pattern == 0 ? seq[(step - 1) % 6]
					 : pattern == 1 ? (step % 2 ? 0.15f : 1.2f)
					 : pattern == 2 ? 0.14f + (float)((step * 127) % 103) / 100.0f
									: 0.05f + (float)(seed >> 16 & 0x7fff) / 32767.0f * 1.2f;
				if (loop) {
					engine->periodicFastCallback();
				} else {
					engine->fuelComputer.sdAirMassInOneCylinder = mass;
					stProduce();
					actuator.update();
				}
				float value = actuator.getConsumedTractionDeficit();
				EXPECT_GE(value, 0);
				EXPECT_LE(value, previous) << loop << " " << pattern << " " << step;
				if (step >= 50) {
					EXPECT_EQ(value, 0) << loop << " " << pattern;
				}
				EXPECT_FALSE(actuator.cutRequested);
				previous = value;
			}
		}
	}
}

// The bound itself, over awkward values: the result times gross never exceeds the deficit in float, is never more
// than asked for, and gives up no more than a few float steps below the exact quotient
TEST(TcFinal3, D2_WithinDeficitIsExact) {
	uint32_t seed = 1;
	auto next = [&] {
		seed = seed * 1664525 + 1013904223;
		return (float)(seed >> 8) / (float)(1 << 24);
	};
	for (int i = 0; i < 200000; i++) {
		float gross = 0.001f + next() * 2000;
		float deficit = next() * gross * 1.5f;
		float fraction = next();
		float bounded = TorqueReductionController::withinDeficit(fraction, deficit, gross);
		ASSERT_LE(bounded * gross, deficit) << gross << " " << deficit << " " << fraction;
		ASSERT_LE(bounded, fraction);
		ASSERT_GE(bounded, 0);
		if (fraction * gross > deficit) {
			// Within 4 float steps of the exact quotient
			float floor = deficit / gross;
			for (int k = 0; k < 4; k++) {
				floor = std::nextafter(floor, 0.0f);
			}
			ASSERT_GE(bounded, floor) << gross << " " << deficit;
		} else {
			ASSERT_EQ(bounded, fraction);
		}
	}
	// No gross, or no deficit
	EXPECT_EQ(TorqueReductionController::withinDeficit(0.5f, 10, 0), 0.5f);
	EXPECT_EQ(TorqueReductionController::withinDeficit(0.5f, 10, NAN), 0.5f);
	EXPECT_EQ(TorqueReductionController::withinDeficit(0.5f, 0, 100), 0);
	EXPECT_EQ(TorqueReductionController::withinDeficit(0, 0, 100), 0);
}

// The first faulted use with a larger pending request, combined with the other rules that apply there: a stalled
// callback (the deadline), a source change, a live edit raising the curve, engine protection, an independent limit
// (its part stays), and zero demand
TEST(TcFinal3, D2_FaultEntryWithTheOtherRules) {
	for (int variant = 0; variant < 6; variant++) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		float mass;
		if (variant == 4) {
			engineConfiguration->torqueModel.engineMaximum = 54;
		}
		float prior = stPendingThenFault(eth, rig, mass, 0.3f, 0);
		auto& actuator = engine->torqueReductionController;
		float priorRetard = actuator.retardApplied;
		switch (variant) {
			case 0:
				advanceTimeUs(240000);
				break;
			case 1:
				engineConfiguration->canVssNbcType = W202;
				break;
			case 2:
				config->torqueReductionRetard[efi::size(config->torqueReductionRetard) - 1] = 30;
				break;
			case 3:
				engine->module<LimpManager>().unmock().fatalError();
				break;
			case 5:
				mass = 0;
				break;
		}
		engine->periodicFastCallback();
		float used = actuator.getConsumedTractionDeficit();
		EXPECT_LE(used, prior) << variant;
		EXPECT_FALSE(std::isnan(used)) << variant;
		if (variant == 0 || variant == 1 || variant == 3) {
			EXPECT_EQ(used, 0) << variant;
			EXPECT_EQ(actuator.getConsumedTractionRequest(), 0) << variant;
		}
		if (variant == 2) {
			EXPECT_LE((float)actuator.retardApplied, priorRetard) << "a raised curve doesn't raise TC's retard";
		}
		if (variant == 4) {
			// 162 Nm gross against the independent 54 Nm: two thirds stays the independent limit's
			EXPECT_TRUE(engine->module<TorqueModel>()->limitedByEngineMax);
			EXPECT_GE((float)actuator.reductionRequest, 100 * (162 - 54) / 162.0f - 0.5f);
		}
		EXPECT_FALSE(actuator.cutRequested) << variant;
	}
}

// A complete 0x0CE can be unusable despite all four fields decoding successfully. A pending request
// at a higher gross must still respect the 81 Nm last consumed, even with no producer between frame and use.
TEST(TcContract, DecodedZeroBeforeIgnition) {
	for (float high : {0.1f, 0.15f, 0.16f, 0.30f}) {
		for (bool producerFirst : {false, true}) {
			for (bool overwritten : {false, true}) {
				EngineTestHelper eth(engine_type_e::TEST_ENGINE);
				Rig rig;
				stFullBite(rig);
				float mass = 0.15f;
				stFastInputs(eth, mass);
				auto& actuator = engine->torqueReductionController;
				engine->periodicFastCallback();
				advanceTimeUs(4000);
				mass = high;
				engine->periodicFastCallback();
				ASSERT_EQ(81, actuator.getConsumedTractionDeficit());
				ASSERT_EQ(100, (float)engine->module<TorqueModel>()->m_sparkReductionRequest);
				advanceTimeUs(1000);
				processCanRxVss(wheelFrame(0, 50, 82.5, 82.5), getTimeNowNt());
				if (overwritten) {
					stWheels(50, 82.5);
				}
				advanceTimeUs(3000);
				if (producerFirst) {
					stProduce();
				}
				engine->periodicFastCallback();
				EXPECT_EQ(engine->tractionController.getState(), State::FaultRecovery);
				EXPECT_EQ(engine->tractionController.getReason(), Reason::Implausible);
				float used = actuator.getConsumedTractionDeficit();
				EXPECT_GT(used, 0);
				EXPECT_EQ(used, high * 6 * 90 * actuator.getConsumedTractionRequest());
				EXPECT_LE(used, 81);
				EXPECT_FALSE(actuator.cutRequested);
				advanceTimeUs(4000);
				engine->periodicFastCallback();
				EXPECT_LE(actuator.getConsumedTractionDeficit(), used);
			}
		}
	}
}

TEST(TcContract, VetoRetiresPendingAuthority) {
	for (int fault = 0; fault < 6; fault++) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		stFullBite(rig);
		auto& actuator = engine->torqueReductionController;
		ASSERT_GT(actuator.getConsumedTractionDeficit(), 0);
		auto saved = config->torqueReductionRetard[4];
		switch (fault) {
			case 0:
				config->tcOperatingMode = TcOperatingMode::Disabled;
				break;
			case 1:
				stBrake(1);
				break;
			case 2:
				stBrake(2);
				stBrake(0);
				break;
			case 3:
				engine->fuelComputer.invalidAirSample = true;
				break;
			case 4:
				config->torqueReductionRetard[4] = -1;
				break;
			case 5:
				engine->engineState.brakePedalState = true;
				break;
		}
		stExpectNoTcUse("veto before producer");
		EXPECT_EQ(0, actuator.getConsumedTractionDeficit());
		EXPECT_EQ(0, actuator.getConsumedTractionRequest());
		config->tcOperatingMode = TcOperatingMode::Active;
		engine->fuelComputer.invalidAirSample = false;
		engine->engineState.brakePedalState = false;
		config->torqueReductionRetard[4] = saved;
		stBrake(0);
		stExpectNoTcUse("clearing the input does not restore an old request");
	}
}

/*
 * CAN1 association (every build): the CAN VSS source's frames count only from CAN1; the same IDs on CAN2 are ignored
 * and counted.
 */
TEST(TcCanBus, OnlyCan1Counts) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	rig.settle();
	CanWheelSnapshot before;
	ASSERT_TRUE(getCanWheelSnapshot(before));
	processCanRxVss(wheelFrame(10, 10, 90, 90), getTimeNowNt(), CanBusIndex::Bus1);
	processCanRxVss(brakeFrame(1), getTimeNowNt(), CanBusIndex::Bus1);
	processCanRxVss(stdFrame(0x123), getTimeNowNt(), CanBusIndex::Bus1);
	CanWheelSnapshot after;
	ASSERT_TRUE(getCanWheelSnapshot(after));
	EXPECT_EQ(after.wheelFrames, before.wheelFrames);
	EXPECT_EQ(after.brakeFrames, before.brakeFrames);
	EXPECT_EQ(after.wheelNt, before.wheelNt);
	EXPECT_EQ(after.otherBusFrames, before.otherBusFrames + 2) << "the two source IDs, not the unrelated one";
	EXPECT_FLOAT_EQ(Sensor::get(SensorType::WheelSpeedLF).Value, 50);
	processCanRxVss(wheelFrame(40, 40, 40, 40), getTimeNowNt(), CanBusIndex::Bus0);
	ASSERT_TRUE(getCanWheelSnapshot(after));
	EXPECT_EQ(after.wheelFrames, before.wheelFrames + 1);
}

/*
 * Shadow-only build: traction control computes what it would do, and none of it reaches an actuator. Each scenario runs
 * twice through the real fast callback with the same inputs, TC enabled and TC disabled, and every engine output must
 * be identical, while TC's hypothetical request shows it would have acted.
 */
namespace {

struct EngineOutputs {
	float advance, pulse, retard, cut, throttle, sparkRequest;
	float cylIgnition[6];
	float cylFuel[6];
	bool skip;
	bool operator==(const EngineOutputs& o) const {
		return memcmp(this, &o, sizeof(*this)) == 0;
	}
};

struct ShadowRun {
	std::vector<EngineOutputs> outputs;
	float maxShadow = 0;
	float maxShadowRetard = 0;
	float maxActualTc = 0;
};

enum class Disturbance {
	None,
	Malformed,
	Implausible,
	Stall,
	CurveEdit,
	SourceChange,
	Toggle,
	Can2,
	AuthorizedCut,
	Independent,
	FullModel
};

ShadowRun runShadowScenario(bool tcEnabled, Disturbance d) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	EngineOutputs zero{};
	(void)zero;
	Rig rig(DrivenSlipMode::Average, false);
	engineConfiguration->injector.flow = 1000;
	config->tcOperatingMode = tcEnabled ? TcOperatingMode::Shadow : TcOperatingMode::Disabled;
	if (d == Disturbance::AuthorizedCut) {
		config->torqueReductionAllowSparkCut = true;
		setLinearCurve(config->torqueReductionRetardReqBins, 0, 0.5f, 0.01f);
	}
	if (d == Disturbance::Independent) {
		engineConfiguration->torqueModel.engineMaximum = 120;
	}
	if (d == Disturbance::FullModel) {
		engineConfiguration->enableTorqueModel = true;
		for (auto& row : config->driverTorqueTable) {
			for (auto& cell : row) {
				cell = 300;
			}
		}
	}
	incrementGlobalConfigurationVersion();
	float mass = 0.6f;
	Sensor::setMockValue(SensorType::Map, 95);
	Sensor::setMockValue(SensorType::AcceleratorPedal, 80);
	EXPECT_CALL(*eth.mockAirmass, getAirmass(testing::_, testing::_)).WillRepeatedly([&mass]() {
		return AirmassResult{mass, 50};
	});
	ShadowRun run;
	float front = 50;
	for (int t = 0; t < 2000; t++) {
		// Straight for a second, then the rear spins 65 % for the rest
		float rear = t < 1000 ? front : front * 1.65f;
		int phase = t % 20;
		bool frames = !(d == Disturbance::Stall && t >= 1300 && t < 1800);
		if (frames && phase == 0) {
			int mask = (d == Disturbance::Malformed && t > 1200 && t % 100 == 0) ? 0 : 0;
			int dlc = (d == Disturbance::Malformed && t > 1200 && t % 100 == 0) ? 5 : 8;
			float lf = (d == Disturbance::Implausible && t > 1200) ? 0 : front;
			processCanRxVss(wheelFrame(lf, front, rear, rear, mask, dlc), getTimeNowNt());
			if (d == Disturbance::Can2) {
				processCanRxVss(wheelFrame(front, front, front * 3, front * 3), getTimeNowNt(), CanBusIndex::Bus1);
			}
		}
		if (frames && phase == 7) {
			processCanRxVss(brakeFrame(0), getTimeNowNt());
		}
		Sensor::setMockValue(SensorType::Rpm, rear * kRevPerKm / 60 * kGears[1] * kFinal);
		if (t % 50 == 0) {
			engine->module<GearDetector>().unmock().onSlowCallback();
			engine->updateSwitchInputs();
		}
		if (d == Disturbance::CurveEdit && t == 1400) {
			config->torqueReductionRetard[efi::size(config->torqueReductionRetard) - 1] = 30;
		}
		if (d == Disturbance::SourceChange && t == 1400) {
			engineConfiguration->canVssNbcType = W202;
		}
		if (d == Disturbance::SourceChange && t == 1600) {
			engineConfiguration->canVssNbcType = BMW_e90;
		}
		if (d == Disturbance::Toggle && tcEnabled && t > 1200 && t % 40 == 0) {
			config->tcOperatingMode = !TcSession::observing() ? TcOperatingMode::Shadow : TcOperatingMode::Disabled;
		}
		if (t % kTickMs == 0) {
			engine->periodicFastCallback();
			auto& actuator = engine->torqueReductionController;
			EngineOutputs o{};
			o.advance = engine->outputChannels.ignitionAdvance;
			o.pulse = engine->engineState.injectionDuration;
			o.retard = actuator.retardApplied;
			o.cut = actuator.cutFraction;
			o.throttle = engine->module<TorqueModel>()->getThrottleRequest();
			o.sparkRequest = engine->module<TorqueModel>()->m_sparkReductionRequest;
			for (int c = 0; c < engine->engineState.cylinderCount && c < 6; c++) {
				o.cylIgnition[c] = engine->cylinders[c].getIgnitionTimingBtdc();
				o.cylFuel[c] = engine->cylinders[c].getInjectionMass();
			}
			o.skip = engine->torqueReductionSparkLimiter.shouldSkip();
			run.outputs.push_back(o);
			auto& tc = engine->tractionController;
			run.maxShadow = std::max(run.maxShadow, (float)tc.shadowReduction);
			run.maxShadowRetard = std::max(run.maxShadowRetard, (float)tc.shadowRetard);
			run.maxActualTc = std::max(
					{run.maxActualTc,
					 (float)actuator.tcActualReduction,
					 (float)actuator.tcActualRetard,
					 actuator.getConsumedTractionRequest()});
			EXPECT_EQ(tc.shadowOnly, (int)EFI_TC_SHADOW_ONLY);
		}
		advanceTimeUs(1000);
	}
	return run;
}

} // namespace

TEST(TcShadow, NoEngineOutputChangesUnderAnyDisturbance) {
	for (auto d :
		 {Disturbance::None,
		  Disturbance::Malformed,
		  Disturbance::Implausible,
		  Disturbance::Stall,
		  Disturbance::CurveEdit,
		  Disturbance::SourceChange,
		  Disturbance::Toggle,
		  Disturbance::Can2,
		  Disturbance::AuthorizedCut,
		  Disturbance::Independent,
		  Disturbance::FullModel}) {
		auto on = runShadowScenario(true, d);
		auto off = runShadowScenario(false, d);
		ASSERT_EQ(on.outputs.size(), off.outputs.size());
		int differing = 0;
		for (size_t i = 0; i < on.outputs.size(); i++) {
			differing += !(on.outputs[i] == off.outputs[i]);
		}
		EXPECT_EQ(differing, 0) << "scenario " << (int)d;
		EXPECT_EQ(on.maxActualTc, 0) << (int)d;
		printf("SHADOW scenario=%d maxHypothetical=%.1f%% maxHypotheticalRetard=%.1fdeg actualTc=%.1f differing=%d\n",
			   (int)d,
			   on.maxShadow,
			   on.maxShadowRetard,
			   on.maxActualTc,
			   differing);
		if (d == Disturbance::None || d == Disturbance::AuthorizedCut || d == Disturbance::Can2) {
			// TC would have intervened hard
			EXPECT_GT(on.maxShadow, 50) << (int)d;
		}
	}
}

// The telemetry a shadow log needs, at full hypothetical intervention
TEST(TcShadow, TelemetryAtFullHypotheticalIntervention) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig(DrivenSlipMode::Average, false);
	rig.settle();
	rig.bite(65, 800);
	auto& tc = engine->tractionController;
	auto& actuator = engine->torqueReductionController;
	EXPECT_EQ(tc.shadowOnly, (int)EFI_TC_SHADOW_ONLY);
	EXPECT_EQ(tc.getState(), State::Intervening);
	EXPECT_GT((float)tc.shadowReduction, 90);
	EXPECT_GT((float)tc.shadowRetard, 10);
	EXPECT_EQ((float)actuator.tcActualReduction, 0);
	EXPECT_EQ((float)actuator.tcActualRetard, 0);
	EXPECT_EQ((float)actuator.retardApplied, 0);
	EXPECT_EQ((float)engine->module<TorqueModel>()->m_sparkReductionRequest, 0);
	EXPECT_FALSE(engine->module<TorqueModel>()->limitedByTraction);
	EXPECT_TRUE(tc.wheelValidLf && tc.wheelValidRf && tc.wheelValidLr && tc.wheelValidRr);
	EXPECT_EQ(tc.brakeStatus, (int)CanBrakeStatus::Off);
	EXPECT_GT((float)tc.slipMeasured, 50);
	EXPECT_GT((float)tc.slipTarget, 0);
	EXPECT_EQ(engine->module<GearDetector>()->get().value_or(0), 2);
	uint8_t sequence = tc.wheelFrameSequence;
	rig.run(40);
	EXPECT_EQ((uint8_t)(tc.wheelFrameSequence - sequence), 2);
}

#include "engine_controller.h"

TEST(TcActive, InvalidCurveWarnsWithoutFatalError) {
	for (bool tc : {false, true}) {
		for (bool model : {false, true}) {
			EngineTestHelper eth(engine_type_e::TEST_ENGINE);
			config->tcOperatingMode = tc ? TcOperatingMode::Shadow : TcOperatingMode::Disabled;
			engineConfiguration->enableTorqueModel = model;
			setLinearCurve(config->torqueReductionRetardReqBins, 0, 1, 0.01);
			copyArray(config->torqueReductionRetard, {0, 2, 4, 6, 8, 10, 12, 11});
			setLinearCurve(config->driverTorquePedalBins, 0, 100, 1);
			setLinearCurve(config->driverTorqueRpmBins, 0, 8000, 1);
			int warnings = eth.getWarningCounter();
			EXPECT_TRUE(validateConfig());
			EXPECT_FALSE(hasFirmwareError());
			EXPECT_EQ(eth.getWarningCounter() - warnings, int(tc || model));
			engine->periodicFastCallback();
			EXPECT_TRUE(engine->tractionController.curveInvalid);
			EXPECT_EQ(engine->torqueReductionController.getConsumedTractionRequest(), 0);
			EXPECT_FALSE(hasFirmwareError());
		}
	}
}

TEST(TcActive, IntentCannotGrant) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig r(DrivenSlipMode::Average, false);
	r.settle();
	r.bite(65, 800);
	EXPECT_GT((float)engine->tractionController.shadowReduction, 50);
	EXPECT_TRUE(engine->tractionController.previewValid);
	EXPECT_FALSE(engine->tcSession.generation());
	EXPECT_EQ(r.request(), 0);
	for (auto& tick : r.ticks) {
		EXPECT_EQ(tick.retard, 0);
		EXPECT_EQ(tick.cut, 0);
	}
}

TEST(TcActive, AutomaticQualification) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig r;
	r.slipPct = 65;
	r.run(100);
	EXPECT_EQ(r.request(), 0);
	EXPECT_EQ(engine->torqueReductionController.getConsumedTractionRequest(), 0);
	r.settle();
	r.bite(65, 800);
	EXPECT_EQ(r.last().retard > 0, !EFI_TC_SHADOW_ONLY);
	EXPECT_EQ(r.last().cut, 0);
}

TEST(TcActive, RevokeBetweenIssueAndUse) {
	for (int i = 0; i < 9; i++) {
		SCOPED_TRACE(i);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig r;
		r.settle();
		r.bite(65, 800);
		auto& a = engine->torqueReductionController;
		ASSERT_GT(a.getConsumedTractionRequest(), 0);
		switch (i) {
			case 0: config->tcOperatingMode = TcOperatingMode::Shadow; break;
			case 1: engine->tcSession.revoke(TcSession::Stop::Reset); break;
			case 2: incrementGlobalConfigurationVersion(); break;
			case 3: engineConfiguration->enableCanVss = false; stopCanVss(); break;
			case 4: config->tcOperatingMode = TcOperatingMode::Disabled; break;
			case 5: config->torqueReductionAllowSparkCut = true; break;
			case 6: config->torqueReductionRetard[5] = -1; break;
			case 7: engine->OnTriggerSynchronizationLost(); break;
			case 8: engineConfiguration->enableTorqueModel = true; break;
		}
		EXPECT_EQ(a.update(), 0);
		EXPECT_FALSE(engine->tcSession.generation());
		EXPECT_EQ(a.getConsumedTractionDeficit(), 0);
		EXPECT_FLOAT_EQ(a.tcActualRetard, 0);
		EXPECT_FLOAT_EQ(a.tcActualReduction, 0);
		EXPECT_FALSE(a.cutRequested);
		config->tcOperatingMode = TcOperatingMode::Active;
		r.run(60);
		EXPECT_EQ(a.getConsumedTractionRequest(), 0);
		if (i == 0) {
			EXPECT_GT((float)engine->tractionController.shadowReduction, 50);
		}
	}
}

TEST(TcActive, SyncLossAndOverlappingPass) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig r;
	auto& log = engine->tractionController;
	const auto start = log.fastPasses;
	engine->rpmCalculator.setRpmValue(500);
	EXPECT_EQ(log.fastPasses, start + 1);
	engine->OnTriggerSynchronizationLost();
	EXPECT_FALSE(engine->tcSession.generation());
	engine->rpmCalculator.setRpmValue(500);
	EXPECT_EQ(log.fastPasses, start + 2);
	engine->OnTriggerSynchronizationLost();
	ASSERT_TRUE(engine->fastOwner.enter());
	engine->rpmCalculator.setRpmValue(500);
	EXPECT_EQ(log.fastPasses, start + 2);
	EXPECT_EQ(log.fastOverlaps, 1);
	engine->fastOwner.leave();
	engine->periodicFastCallback();
	EXPECT_EQ(log.fastPasses, start + 3);
	EXPECT_EQ(engine->torqueReductionController.getConsumedTractionRequest(), 0);
}

TEST(TcActive, BusyPassRetiresQueuedDemand) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig r;
	r.settle();
	r.bite(65, 800);
	ASSERT_GT(r.request(), 0);
	ASSERT_TRUE(engine->fastOwner.enter());
	engine->periodicFastCallback();
	EXPECT_FALSE(engine->tcSession.generation());
	engine->module<TorqueModel>().unmock().onFastCallback();
	engine->fastOwner.leave();
	EXPECT_EQ(engine->torqueReductionController.update(), 0);
	EXPECT_EQ(engine->tractionController.fastOverlaps, 1);
}

TEST(TcActive, InterruptedFastProducer) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig r;
	stFullBite(r);
	auto& log = engine->tractionController;
	auto passes = log.fastPasses;
	bool interrupted = false;
	Sensor::setMockValue(SensorType::Map, 95);
	EXPECT_CALL(*eth.mockAirmass, getAirmass(testing::_, testing::_)).WillRepeatedly([&]() {
		if (!interrupted) {
			interrupted = true;
			engine->rpmCalculator.setRpmValue(500); // actual sync entry inside the running pass
			EXPECT_EQ(log.fastPasses, passes);
			EXPECT_EQ(log.fastOverlaps, 1);
		}
		return AirmassResult{0.6f, 50};
	});
	engine->periodicFastCallback();
	EXPECT_TRUE(interrupted);
	EXPECT_EQ(log.fastPasses, passes + 1);
	EXPECT_FALSE(engine->tcSession.generation());
	EXPECT_EQ(engine->torqueReductionController.update(), 0);
	EXPECT_EQ(engine->torqueReductionController.getConsumedTractionDeficit(), 0);
	engine->OnTriggerSynchronizationLost();
	engine->rpmCalculator.setRpmValue(500);
	EXPECT_EQ(log.fastPasses, passes + 2);
	EXPECT_EQ(log.fastOverlaps, 1);
}

TEST(TcActive, ModeChangeRetiresReleaseBudget) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig r;
	stFullBite(r);
	auto& a = engine->torqueReductionController;
	ASSERT_GT(a.getConsumedTractionDeficit(), 0);
	stWheels(50, 82.5, 1);
	stProduce();
	ASSERT_EQ(engine->activeTraction.getState(), State::FaultRecovery);
	config->tcOperatingMode = TcOperatingMode::Shadow;
	EXPECT_EQ(a.update(), 0);
	config->tcOperatingMode = TcOperatingMode::Active;
	r.run(80);
	EXPECT_EQ(a.getConsumedTractionDeficit(), 0);
	EXPECT_EQ(a.update(), 0);
	EXPECT_FALSE(engine->activeTraction.tracking());
}

TEST(TcActive, ShortBrakeSharedFaultEvidence) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig r;
	stFullBite(r);
	CanWheelSnapshot before, after;
	ASSERT_TRUE(getCanWheelSnapshot(before));
	processCanRxVss(stdFrame(0x19e, 3),getTimeNowNt());
	ASSERT_TRUE(getCanWheelSnapshot(after));
	EXPECT_EQ(after.malformedFrames, before.malformedFrames + 1);
	EXPECT_EQ(engine->torqueReductionController.update(), 0);
	EXPECT_FALSE(engine->torqueReductionController.cutRequested);
}

TEST(TcActive, TimingAndStackBounds) {
	uint8_t area[] = {0x55, 0x55, 0x55, 0, 0x55};
	EXPECT_EQ(countStackFill(area, 0, 0x55), 0);
	EXPECT_EQ(countStackFill(area, 2, 0x55), 2);
	EXPECT_EQ(countStackFill(area, sizeof(area), 0x55), 3);
	EXPECT_EQ(countStackFill(area + 3, 2, 0x55), 0);

	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& log = engine->tractionController;
	advanceTimeUs(1000);
	engine->periodicFastCallback();
	log.fastGapUs = 0;
	advanceTimeUs(4000);
	engine->periodicFastCallback();
	EXPECT_EQ(log.fastGapUs, 4000);
	advanceTimeUs(70000);
	engine->periodicFastCallback();
	EXPECT_EQ(log.fastGapUs, 65535);
	advanceTimeUs(4000);
	engine->periodicFastCallback();
	EXPECT_EQ(log.fastGapUs, 65535);
}

TEST(TcActive, InterruptedStartupEvidence) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig r;
	auto wheel = [] { processCanRxVss(wheelFrame(0, 0, 0, 0), getTimeNowNt()); };
	auto brake = [] { processCanRxVss(brakeFrame(0), getTimeNowNt()); };
	wheel();
	brake();
	processCanRxVss(stdFrame(0x19e, 3), getTimeNowNt());
	stProduce();
	EXPECT_FALSE(engine->tcSession.generation());
	wheel();
	stProduce();
	EXPECT_FALSE(engine->tcSession.generation());
	brake();
	processCanRxVss(stdFrame(0xce, 7), getTimeNowNt());
	brake();
	stProduce();
	EXPECT_FALSE(engine->tcSession.generation());
	wheel();
	stProduce();
	EXPECT_EQ(engine->tcSession.generation() != 0, !EFI_TC_SHADOW_ONLY);
	EXPECT_EQ(stConsume(), 0);
}

TEST(TcV3, TunerStudioModeWriteAndBurn) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig r(DrivenSlipMode::Average, false);
	engineConfiguration->enableTractionControl = false;
	::testing::NiceMock<MockTsChannel> channel;
	TunerStudio ts;
	auto select = [&](uint8_t value) {
		ts.handleWriteChunkCommand(&channel, offsetof(persistent_config_s, tcOperatingMode), 1, &value);
		EXPECT_EQ(static_cast<uint8_t>(config->tcOperatingMode), value);
		EXPECT_EQ(engine->torqueReductionController.update(), 0);
		EXPECT_FALSE(engine->tcSession.generation());
	};
	auto& log = engine->tractionController;
	r.settle();
	r.bite(65, 800);
	EXPECT_GT((float)log.shadowRetard, 0);
	EXPECT_EQ(r.last().retard, 0);
	select(2);
	r.run(400);
	EXPECT_EQ(log.selectedMode, 2);
	EXPECT_EQ(log.effectiveMode, 0);
	EXPECT_EQ(r.last().retard, 0);
	onBurnRequest();
	engine->tcSession.persistenceComplete(engine->tcSession.pageRevision(), true);
	r.run(100);
	EXPECT_EQ(r.last().retard, 0);
	r.run(600);
	EXPECT_EQ(log.effectiveMode, EFI_TC_SHADOW_ONLY ? 0 : 2);
	EXPECT_EQ(log.intervening, !EFI_TC_SHADOW_ONLY);
	EXPECT_EQ(r.last().retard > 0, !EFI_TC_SHADOW_ONLY);
	EXPECT_EQ(r.last().cut, 0);
	select(1);
	r.run(20);
	EXPECT_EQ(log.effectiveMode, 1);
	EXPECT_FALSE(log.previewValid);
	EXPECT_FALSE(log.intervening);
	onBurnRequest();
	select(255);
	onBurnRequest();
	r.run(400);
	EXPECT_EQ(log.grantResult, 5);
	EXPECT_EQ(log.effectiveMode, 1);
	EXPECT_EQ(r.last().retard, 0);
}

TEST(TcV3, InvalidCalibrationCannotAct) {
	for (int i = 0; i < 16; i++) {
		SCOPED_TRACE(i);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig r;
		auto& c = *engineConfiguration;
		switch (i) {
			case 0: c.tractionControl.slipPid.pFactor = NAN; break;
			case 1: c.tractionControl.slipPid.maxValue = 0; break;
			case 2: c.driveWheelRevPerKm = 0; break;
			case 3: c.tractionControl.minimumSpeed = 101; break;
			case 4: config->slipTargetSpeedBins[2] = 0; break;
			case 5: config->slipTargetTrimBins[1] = 0; break;
			case 6: config->slipTargetTable[0][0] = 25.5f; break;
			case 7: config->torqueReductionAllowSparkCut = true; break;
			case 8: c.tractionControl.drivenAxleIsFront = true; break;
			case 9: config->torqueReductionRetard[2] = -1; break;
			case 10: c.canVssScaling = 2; break;
			case 11: c.tractionControl.drivenSlipMode = static_cast<DrivenSlipMode>(3); break;
			case 12: c.tractionControl.slipPid.dFactor = -1; break;
			case 13: c.finalGearRatio = 0; break;
			case 14: config->luaScript[0] = ' '; break;
			case 15: c.brakePedalPin = Gpio::Invalid; break;
		}
		incrementGlobalConfigurationVersion();
		r.settle();
		r.bite(65, 400);
		EXPECT_FALSE(engine->tcSession.generation());
		EXPECT_EQ(engine->tractionController.grantResult, EFI_TC_SHADOW_ONLY ? 6 : 5);
		for (auto& tick : r.ticks) {
			EXPECT_EQ(tick.retard, 0);
			EXPECT_EQ(tick.cut, 0);
		}
	}
}

TEST(TcV3, BootAndOrdinaryEditRequalify) {
	for (int boot = 0; boot < 2; boot++) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig r;
		configStepsReset();
		r.settle();
		r.bite(65, 400);
		EXPECT_EQ(r.last().retard, 0);
		configStepsStartupFinished();
		r.run(100);
		EXPECT_EQ(r.last().retard, 0);
		r.run(600);
		EXPECT_EQ(r.last().retard > 0, !EFI_TC_SHADOW_ONLY);
		engineConfiguration->injector.flow = 1000;
		onBurnRequest();
		EXPECT_EQ(engine->torqueReductionController.update(), 0);
		r.run(100);
		EXPECT_EQ(r.last().retard, 0);
		r.run(600);
		EXPECT_EQ(r.last().retard > 0, !EFI_TC_SHADOW_ONLY);
	}
}

TEST(TcV31, PersistenceBoundary) {
	for (uint8_t passive : {0, 1}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		TunerStudio ts;
		::testing::NiceMock<MockTsChannel> channel;
		auto& session = engine->tcSession;
		auto select = [&](uint8_t value) {
			ts.handleWriteChunkCommand(&channel, offsetof(persistent_config_s, tcOperatingMode), 1, &value);
			EXPECT_EQ(engine->torqueReductionController.update(), 0);
			EXPECT_FALSE(session.generation());
		};
		auto inhibited = [&] {
			int start = rig.now();
			rig.run(500);
			EXPECT_FALSE(session.generation());
			EXPECT_EQ(rig.maxRequest(start), 0);
			EXPECT_EQ(rig.last().retard, 0);
		};
		rig.settle();
		rig.bite(65, 800);
		ASSERT_EQ(rig.last().retard > 0, !EFI_TC_SHADOW_ONLY);
		select(passive);
		inhibited();
		select(2);
		incrementGlobalConfigurationVersion(); // console set or emulator change
		inhibited();
		onBurnRequest(); // acknowledged, deferred or interrupted
		inhibited();
		auto pending = session.pageRevision();
		session.persistenceComplete(pending, false);
		incrementGlobalConfigurationVersion();
		inhibited();
		// Partial sync omitting mode, then a stale completion and a fresh automatic burn.
		uint8_t byte = *reinterpret_cast<uint8_t*>(config);
		ts.handleWriteChunkCommand(&channel, 0, 1, &byte);
		EXPECT_NE(session.pageRevision(), pending);
		session.persistenceComplete(pending, true);
		onBurnRequest();
		inhibited();
		session.persistenceComplete(session.pageRevision(), true);
		rig.run(100);
		EXPECT_EQ(rig.last().retard, 0);
		rig.run(600);
		EXPECT_EQ(rig.last().retard > 0, !EFI_TC_SHADOW_ONLY);
		EXPECT_EQ(rig.last().cut, 0);
	}
}

namespace {
// Byte-addressable stand-in for the two flash sectors. Run the firmware's
// record validation, copy selection and write sequencing above the driver.
class TcPersistence : public ::testing::Test {
protected:
	using Mode = TcOperatingMode;
	using Record = ConfigurationStorage::Record;
	using Result = ConfigurationStorage::SaveResult;
	using FlashState = ConfigurationStorage::FlashState;
	enum class Fault { None, BeforeErase, Torn, SilentCorruption, Replace, AfterWrite };

	static constexpr ConfigurationStorage::Copies pair{0x10000, 0x20000};
	Record primary{}, backup{}, page{};
	uint32_t revision = 0;
	uintptr_t failAt = 0;
	Fault fault = Fault::None;
	int writes = 0;

	void prepare(Mode mode) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		memcpy(&primary.persistentConfiguration, config, sizeof(*config));
		primary.persistentConfiguration.tcOperatingMode = mode;
		primary.persistentConfiguration.engineConfiguration.vehicleName[0] = 'a';
		primary.version = FLASH_DATA_VERSION;
		primary.size = sizeof(primary);
		primary.value = crc32(&primary.persistentConfiguration, sizeof(*config));
		memcpy(&backup, &primary, sizeof(backup));
		memcpy(&page, &primary, sizeof(page));
		writes = 0;
	}

	// Recreate the controller, load the surviving engine tune and run real
	// wheel/brake qualification and a slip episode through the actuator.
	void restart(Mode expected, bool verified, char marker = 'a') {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		configStepsReset();
		auto& session = engine->tcSession;
		session.pageChanging();
		auto loaded = pair.load(*this, page);
		ASSERT_EQ(loaded.state, FlashState::Ok);
		ASSERT_EQ(loaded.redundant, verified);
		memcpy(config, &page.persistentConfiguration, sizeof(*config));
		ASSERT_EQ(config->tcOperatingMode, expected);
		ASSERT_EQ(engineConfiguration->vehicleName[0], marker);
		session.persistenceComplete(session.pageRevision(), loaded.redundant);
		ASSERT_FALSE(session.generation());
		configStepsStartupFinished();
		rig.settle();
		rig.bite(65, 800);
		const bool active = verified && expected == Mode::Active && !EFI_TC_SHADOW_ONLY;
		EXPECT_EQ(session.generation() != 0, active);
		EXPECT_EQ(rig.maxRetard() > 0, active);
		EXPECT_EQ(rig.last().cut, 0);
		auto& log = engine->tractionController;
		EXPECT_EQ(log.effectiveMode, active ? 2 : expected == Mode::Disabled ? 1 : 0);
		EXPECT_EQ(log.grantResult == 7, !verified);
		if (!active) {
			EXPECT_EQ(rig.maxRequest(0), 0);
		}
	}

public:
	bool current() const {
		return revision == engine->tcSession.pageRevision();
	}

	Record& sector(uintptr_t address) {
		EXPECT_TRUE(address == pair.first || address == pair.second);
		return address == pair.first ? primary : backup;
	}

	bool read(uintptr_t address, Record& out) {
		memcpy(&out, &sector(address), sizeof(out));
		return true;
	}

	bool matches(uintptr_t address, const Record& expected) {
		return memcmp(&sector(address), &expected, sizeof(expected)) == 0;
	}

	bool write(uintptr_t address, const Record& data) {
		writes++;
		auto& target = sector(address);
		auto failure = address == failAt ? fault : Fault::None;
		if (failure == Fault::BeforeErase) {
			return false;
		}
		if (failure == Fault::Torn) {
			memcpy(&target, &data, offsetof(Record, value));
			target.value = UINT32_MAX;
			return false;
		}
		memcpy(&target, &data, sizeof(target));
		if (failure == Fault::SilentCorruption) {
			target.value ^= 1;
		} else if (failure == Fault::Replace) {
			engine->tcSession.pageChanging();
			config->tcOperatingMode = Mode::Disabled;
		}
		return failure != Fault::AfterWrite;
	}
};
} // namespace

TEST_F(TcPersistence, MatchingAndConflictingSelections) {
	for (auto a : {Mode::Active, Mode::Shadow, Mode::Disabled}) {
		prepare(a);
		for (auto b : {Mode::Active, Mode::Shadow, Mode::Disabled}) {
			SCOPED_TRACE(static_cast<int>(a) * 10 + static_cast<int>(b));
			backup.persistentConfiguration.tcOperatingMode = b;
			backup.value = crc32(&backup.persistentConfiguration, sizeof(persistent_config_s));
			restart(a, a == b);
		}
	}
}

TEST_F(TcPersistence, PreserveLoadedVersionWithoutChangingTheTune) {
	constexpr int stored = 20250102;
	constexpr int running = 20260102;
	for (int invalid : {0, 1, 2}) {
		SCOPED_TRACE(invalid);
		prepare(Mode::Shadow);
		primary.persistentConfiguration.engineConfiguration.byFirmwareVersion = stored;
		primary.value = crc32(&primary.persistentConfiguration, sizeof(persistent_config_s));
		memcpy(&backup, &primary, sizeof(backup));
		if (invalid) {
			sector(invalid == 1 ? pair.first : pair.second).value ^= 1;
		}

		auto loaded = pair.load(*this, page);
		ASSERT_EQ(loaded.state, FlashState::Ok);
		ASSERT_EQ(loaded.redundant, invalid == 0);
		const auto& expected = invalid == 1 ? backup : primary;
		loaded.applyFirmwareVersion(page, running, true);
		EXPECT_EQ(memcmp(&page, &expected, sizeof(page)), 0);
		EXPECT_EQ(ConfigurationStorage::validate(page), FlashState::Ok);

		// Outside the preserving profile retain the original load behavior.
		loaded.applyFirmwareVersion(page, running, false);
		EXPECT_EQ(page.persistentConfiguration.engineConfiguration.byFirmwareVersion, running);
	}
	for (auto failure : {FlashState::BlankChip, FlashState::CrcFailed, FlashState::IncompatibleVersion}) {
		// The loader chose defaults instead of a valid record.
		page.persistentConfiguration.engineConfiguration.byFirmwareVersion = 0;
		ConfigurationStorage::LoadResult{failure, false}.applyFirmwareVersion(page, running, true);
		EXPECT_EQ(page.persistentConfiguration.engineConfiguration.byFirmwareVersion, running);
	}
}

TEST_F(TcPersistence, BothActiveWithSameCrcAndDifferentBytes) {
	prepare(Mode::Active);
	// These equal-length strings collide under CRC32. A matching mode and
	// checksum, even with independently validated headers, are insufficient.
	memcpy(primary.persistentConfiguration.engineConfiguration.vehicleName, "plumless", 9);
	memcpy(backup.persistentConfiguration.engineConfiguration.vehicleName, "buckeroo", 9);
	primary.value = crc32(&primary.persistentConfiguration, sizeof(persistent_config_s));
	backup.value = crc32(&backup.persistentConfiguration, sizeof(persistent_config_s));
	ASSERT_EQ(primary.value, backup.value);
	restart(Mode::Active, false, 'p');
}

TEST_F(TcPersistence, CorruptOrMissingCopy) {
	for (auto address : {pair.first, pair.second}) {
		for (int field = 0; field < 4; field++) {
			prepare(Mode::Active);
			auto& bad = sector(address);
			switch (field) {
				case 0: bad.value ^= 1; break;
				case 1: bad.size--; break;
				case 2: bad.version--; break;
				case 3: bad.persistentConfiguration.engineConfiguration.vehicleName[0] = 'b'; break;
			}
			restart(Mode::Active, false);
		}
	}
	prepare(Mode::Active);
	for (auto second : {uintptr_t(0), pair.first, pair.first + 4}) {
		const ConfigurationStorage::Copies incomplete{pair.first, second};
		auto load = incomplete.load(*this, page);
		EXPECT_EQ(load.state, FlashState::Ok);
		EXPECT_FALSE(load.redundant);
	}
	primary.value ^= 1;
	backup.value ^= 1;
	auto load = pair.load(*this, page);
	EXPECT_EQ(load.state, FlashState::CrcFailed);
	EXPECT_FALSE(load.redundant);
	backup.value = UINT32_MAX;
	EXPECT_EQ(pair.load(*this, page).state, FlashState::BlankChip);
}

TEST_F(TcPersistence, InterruptedSavesAndPowerCycles) {
	for (auto from : {Mode::Shadow, Mode::Disabled, Mode::Active}) {
		for (auto to : {Mode::Shadow, Mode::Disabled, Mode::Active}) {
			if (from != Mode::Active && to != Mode::Active) {
				continue;
			}
			for (auto which : {pair.first, pair.second}) {
				for (auto issue : {Fault::BeforeErase, Fault::Torn, Fault::SilentCorruption, Fault::Replace,
								   Fault::AfterWrite, Fault::None}) {
					SCOPED_TRACE(::testing::Message() << int(from) << "->" << int(to) << " @" << which
													 << " fault=" << int(issue));
					prepare(from);
					failAt = which;
					fault = issue;
					{
						EngineTestHelper eth(engine_type_e::TEST_ENGINE);
						Rig rig;
						auto& session = engine->tcSession;
						session.pageChanging();
						page.persistentConfiguration.tcOperatingMode = to;
						page.persistentConfiguration.engineConfiguration.vehicleName[0] = 'b';
						memcpy(config, &page.persistentConfiguration, sizeof(*config));
						onBurnRequest();
						revision = session.pageRevision();
						session.persistenceStarted(revision);
						auto result = pair.save(*this, page);
						bool firstFailed = issue != Fault::None && which == pair.first;
						EXPECT_EQ(writes, firstFailed ? 1 : 2);
						EXPECT_EQ(result, issue == Fault::None ? Result::Redundant
															   : firstFailed ? Result::FailedFirst : Result::FailedSecond);
						session.persistenceComplete(revision, result == Result::Redundant);
						rig.settle();
						rig.bite(65, 800);
						bool active = issue == Fault::None && to == Mode::Active && !EFI_TC_SHADOW_ONLY;
						EXPECT_EQ(rig.maxRetard() > 0, active);
						EXPECT_EQ(session.generation() != 0, active);
						EXPECT_EQ(engine->tractionController.grantResult == 7, issue != Fault::None);
					}

					// Decide expected recovery from bytes reaching each sector,
					// independently of the return value of the write operation.
					bool completed = issue == Fault::None || issue == Fault::Replace || issue == Fault::AfterWrite;
					bool newPair = issue == Fault::None || (which == pair.second && completed);
					bool oldPair = which == pair.first && issue == Fault::BeforeErase;
					bool newPrimary = which == pair.second || completed;
					restart(newPrimary ? to : from, oldPair || newPair, newPrimary ? 'b' : 'a');
				}
			}
		}
	}
}

TEST_F(TcPersistence, FailedRetryRevokesAndRepairRequalifies) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	auto& session = engine->tcSession;
	rig.settle();
	rig.bite(65, 800);
	ASSERT_EQ(rig.last().retard > 0, !EFI_TC_SHADOW_ONLY);
	session.persistenceStarted(session.pageRevision());
	auto& actuator = engine->torqueReductionController;
	EXPECT_EQ(actuator.update(), 0);
	EXPECT_FALSE(session.generation());
	rig.run(500);
	EXPECT_EQ(rig.last().retard, 0);
	EXPECT_EQ(engine->tractionController.grantResult, 7);
	session.persistenceComplete(session.pageRevision(), false);
	onBurnRequest();
	rig.run(500);
	EXPECT_EQ(rig.last().retard, 0);
	EXPECT_EQ(engine->tractionController.grantResult, 7);

	// An independent limit remains effective despite the TC inhibit.
	actuator.setReductionRequest(0.5f);
	EXPECT_FLOAT_EQ(actuator.update(), stRetard(0.5f));
	EXPECT_EQ(actuator.getConsumedTractionRequest(), 0);
	actuator.setReductionRequest(0);
	session.persistenceComplete(session.pageRevision(), true);
	rig.run(100);
	EXPECT_EQ(rig.last().retard, 0);
	rig.run(600);
	EXPECT_EQ(rig.last().retard > 0, !EFI_TC_SHADOW_ONLY);
	EXPECT_NE(engine->tractionController.grantResult, 7);
}

#include "spark_logic.h"
#include "knock_logic.h"
#include "harness/output_recorder.h"

// Between producer ticks the cached cylinder value can still contain a retired
// intervention. Revoke without another torque update or cylinder write.
TEST(TcIgnitionAuthority, RevokeBeforeChargeKeepsIndependentKnock) {
	if (EFI_TC_SHADOW_ONLY) {
		GTEST_SKIP() << "Requires the Active controller";
	}
	for (int revokeUs : {0, 500}) {
		for (int knock : {0, 10}) {
			EngineTestHelper eth(engine_type_e::TEST_ENGINE);
			Rig rig;
			stFullBite(rig);
			engineConfiguration->ignitionMode = IM_WASTED_SPARK;
			engineConfiguration->isIgnitionEnabled = true;
			engineConfiguration->isInjectionEnabled = false;
			engineConfiguration->minimumIgnitionTiming = -10;
			engineConfiguration->maximumIgnitionTiming = 60;
			prepareOutputSignals();
			engine->rpmCalculator.oneDegreeUs = 1e6f / 6000;
			engine->ignitionState.sparkDwell = 3;
			engine->ignitionState.dwellAngle = 18;
			for (auto& c : engine->cylinders) {
				c.setIgnitionTimingBtdc(25);
			}
			initializeIgnitionActions();
			auto tc = stConsume();
			ASSERT_NEAR(15, tc, .001);
			auto permission = engine->torqueReductionController.timingAuthority(tc);
			for (auto& c : engine->cylinders) {
				c.setIgnitionTimingBtdc(25 - tc, permission);
			}
			engine->module<KnockController>()->m_knockRetard = knock;
			ASSERT_NEAR(10, engine->cylinders[1].getIgnitionTimingBtdc(), .001);
			EXPECT_NEAR(25, engine->cylinders[1].getNonTractionTimingBtdc(), .001);
			const auto start = getTimeNowUs();
			OutputRecorder out;
			for (int t = 0; t <= 10000; t += 1000) {
				if (revokeUs > t - 1000 && revokeUs <= t) {
					eth.setTimeAndInvokeEventsUs(start + revokeUs);
					engine->tcSession.revoke(TcSession::Stop::Operator);
					EXPECT_NEAR(25, engine->cylinders[1].getIgnitionTimingBtdc(), .001);
				}
				eth.setTimeAndInvokeEventsUs(start + t);
				float p = 432 + 6 * t / 1000;
				EnginePhaseInfo phase{getTimeNowNt(), getTriggerCentral()->toTrgPhase({p}),
									  getTriggerCentral()->toTrgPhase({p + 6}), {p}, {p + 6}};
				engine->module<TriggerScheduler>()->onEnginePhase(1000, phase);
				onTriggerEventSparkLogic(phase);
			}
			for (int pin : {1, 4}) {
				auto edges = out.pulses(OutputKind::Coil, pin);
				ASSERT_EQ(1u, edges.size());
				const auto& pulse = edges[0];
				EXPECT_FALSE(pulse.stillActive);
				EXPECT_GE(pulse.endUs - pulse.startUs, 2399);
				EXPECT_LE(pulse.endUs - pulse.startUs, 4500);
				EXPECT_NEAR(knock ? 5500 : 3833, pulse.endUs - start, 2) << revokeUs;
			}
			EXPECT_EQ(0, engine->scheduler.size());
			EXPECT_EQ(0, engine->module<TriggerScheduler>()->getQueueSizeForUnitTest());
		}
	}
}

// A real knock calculation must use the advance that would remain if
// traction control withdrew between detection and the protected spark.
TEST(TcIgnitionAuthority, KnockResponseIsIndependentOfTraction) {
	if (EFI_TC_SHADOW_ONLY) {
		GTEST_SKIP() << "Requires the Active controller";
	}
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Rig rig;
	stFullBite(rig);
	engineConfiguration->knockRetardAggression = 10;
	engineConfiguration->minimumIgnitionTiming = -10;
	engineConfiguration->maximumIgnitionTiming = 60;
	auto tc = stConsume();
	ASSERT_NEAR(15, tc, .001);
	auto& cylinder = engine->cylinders[1];
	cylinder.setIgnitionTimingBtdc(25 - tc, engine->torqueReductionController.timingAuthority(tc));
	ASSERT_NEAR(10, cylinder.getIgnitionTimingBtdc(), .001);
	auto& knock = engine->module<KnockController>();
	knock->m_knockThreshold = 20;
	knock->m_maximumRetard = 8;
	ASSERT_TRUE(knock->onKnockSenseCompleted(1, 0, 30, getTimeNowNt()));
	// 10% of the independent distance between 25 BTDC and 20 ATDC.
	EXPECT_NEAR(4.5, knock->getKnockRetard(), .001);
	engine->tcSession.revoke(TcSession::Stop::Operator);
	EXPECT_NEAR(20.5, cylinder.getIgnitionTimingBtdc() - knock->getKnockRetard(), .001);
}

TEST(TcCachedTiming, FastLoopToKnockAndPageEdit) {
	if (EFI_TC_SHADOW_ONLY) {
		GTEST_SKIP() << "Requires the Active controller";
	}
	for (uint8_t requested : {0, 1}) {
		SCOPED_TRACE(int(requested));
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		Rig rig;
		engineConfiguration->timingMode = TM_FIXED;
		engineConfiguration->fixedTiming = 25;
		engineConfiguration->minimumIgnitionTiming = -10;
		engineConfiguration->maximumIgnitionTiming = 60;
		engineConfiguration->knockRetardAggression = 10;
		engineConfiguration->injector.flow = 1000;
		setTable(config->ignTrims[0].table, -2);
		stFullBite(rig);
		float mass = 0.15f;
		stFastInputs(eth, mass);
		engine->periodicFastCallback();
		auto& cylinder = engine->cylinders[0];
		auto& knock = engine->module<KnockController>();
		ASSERT_NEAR((float)engine->torqueReductionController.tcActualRetard, 15, 0.01);
		ASSERT_NEAR(cylinder.getIgnitionTimingBtdc(), 8, 0.01);

		// Trigger a real knock callback, then change the mode without
		// refreshing the actuator or the per-cylinder fast-loop cache.
		knock->m_knockThreshold = -100;
		knock->m_maximumRetard = 20;
		knock->m_knockRetard = 0;
		ASSERT_TRUE(knock->onKnockSenseCompleted(0, 0, -20, getTimeNowNt()));
		EXPECT_NEAR(knock->getKnockRetard(), 4.3, 0.01);

		::testing::NiceMock<MockTsChannel> channel;
		TunerStudio ts;
		ts.handleWriteChunkCommand(&channel, offsetof(persistent_config_s, tcOperatingMode), 1, &requested);
		ASSERT_EQ(0u, engine->tcSession.generation());
		const auto timing = cylinder.getIgnitionTimingBtdc();
		const auto advance = cylinder.getAngleOffset() - cylinder.getSparkAngle(-knock->getKnockRetard());
		EXPECT_NEAR(timing, 23, 0.01);
		EXPECT_NEAR(advance, 18.7, 0.01);
		EXPECT_EQ(stConsume(), 0);
	}
}

#include "flash_interlock.h"
#include "spark_logic.h"

TEST(FlashInterlock, RejectMotionPendingWorkAndOrphanHigh) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	// Mock GPIO objects outlive EngineTestHelper. Establish the cold pin
	// levels before explicitly injecting each orphan HIGH below.
	for (size_t i = 0; i < MAX_CYLINDER_COUNT; i++) {
		enginePins.coils[i].setLow();
		enginePins.trailingCoils[i].setLow();
	}
	auto& rotation = engine->rpmCalculator;
	auto& trigger = engine->triggerCentral;
	auto& ignition = engine->ignitionEvents;
	EXPECT_TRUE(FlashInterlock(true));
	trigger.directSelfStimulation = true;
	EXPECT_FALSE(FlashInterlock(true));
	EXPECT_TRUE(FlashInterlock(false));
	trigger.directSelfStimulation = false;
	trigger.isSpinningJustForWatchdog = true;
	EXPECT_FALSE(FlashInterlock(true));
	trigger.isSpinningJustForWatchdog = false;
	engineConfiguration->isFasterEngineSpinUpEnabled = true;
	rotation.setSpinningUp(getTimeNowNt());
	ASSERT_TRUE(rotation.isStopped());
	ASSERT_TRUE(rotation.isSpinningUp());
	EXPECT_FALSE(FlashInterlock(true));
	rotation.setRpmValue(600);
	EXPECT_FALSE(FlashInterlock(true));
	rotation.setStopSpinning();
	ignition.elements[0].trailing.state = SparkPulse::State::Pending;
	EXPECT_FALSE(FlashInterlock(true));
	ignition.elements[0].trailing.state = SparkPulse::State::Idle;
	enginePins.coils[0].setHigh();
	EXPECT_FALSE(FlashInterlock(true));
	enginePins.coils[0].setLow();
	enginePins.trailingCoils[0].setHigh();
	EXPECT_FALSE(FlashInterlock(true));
	enginePins.trailingCoils[0].setLow();
	EXPECT_TRUE(FlashInterlock(true));
}

TEST(FlashInterlock, ExclusiveWithSparkBenchIncludingCancellation) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& pin = enginePins.coils[0];
	pin.setLow();
	{
		FlashInterlock writer(true);
		ASSERT_TRUE(writer);
		EXPECT_TRUE(FlashInterlock::readyToErase());
		engine->triggerCentral.isSpinningJustForWatchdog = true;
		EXPECT_FALSE(FlashInterlock::readyToErase());
		EXPECT_TRUE(FlashInterlock::busy());
		engine->triggerCentral.isSpinningJustForWatchdog = false;
		EXPECT_FALSE(FlashInterlock(true));
		EXPECT_FALSE(FlashInterlock::requestBench());
		EXPECT_TRUE(FlashInterlock::busy());
	}
	EXPECT_FALSE(FlashInterlock::busy());
	EXPECT_FALSE(FlashInterlock::readyToErase());
	ASSERT_TRUE(FlashInterlock::requestBench());
	EXPECT_FALSE(FlashInterlock(true));
	const auto now = getTimeNowNt();
	EXPECT_TRUE(FlashInterlock::pulse(&pin, now + US2NT(50), now + US2NT(3050)));
	eth.moveTimeForwardAndInvokeEventsUs(100);
	EXPECT_TRUE(pin.getLogicValue());
	FlashInterlock::finishBench();
	EXPECT_TRUE(FlashInterlock::drivingBenchCoil());
	EXPECT_TRUE(FlashInterlock::busy());
	EXPECT_FALSE(FlashInterlock(true));
	advanceTimeUs(3000);
	EXPECT_FALSE(FlashInterlock::drivingBenchCoil());
	EXPECT_TRUE(FlashInterlock::busy());
	eth.executeActions();
	EXPECT_FALSE(pin.getLogicValue());
	EXPECT_FALSE(FlashInterlock::drivingBenchCoil());
	EXPECT_FALSE(FlashInterlock::busy());
	EXPECT_TRUE(FlashInterlock(true));
}

TEST(FlashInterlock, MutualExclusionWithRealScheduledIgnition) {
	for (bool writeFirst : {false, true}) {
		SCOPED_TRACE(writeFirst);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		setCylinderCount(6);
		engineConfiguration->ignitionMode = IM_WASTED_SPARK;
		engineConfiguration->isIgnitionEnabled = true;
		engineConfiguration->isInjectionEnabled = false;
		prepareOutputSignals();
		for (int i = 0; i < 6; i++) {
			engine->cylinders[i].setIgnitionTimingBtdc(10);
		}
		engine->rpmCalculator.oneDegreeUs = 1e6f / 6000;
		engine->ignitionState.sparkDwell = 3;
		engine->ignitionState.dwellAngle = 18;
		initializeIgnitionActions();
		{
			FlashInterlock writer(writeFirst);
			ASSERT_TRUE(writer);
			onTriggerEventSparkLogic({getTimeNowNt(), getTriggerCentral()->toTrgPhase({450}),
									  getTriggerCentral()->toTrgPhase({474}), {450}, {474}});
			EXPECT_EQ(engine->scheduler.size() > 0, !writeFirst);
			EXPECT_FALSE(FlashInterlock(true));
			eth.moveTimeForwardAndInvokeEventsUs(800);
			EXPECT_EQ(enginePins.coils[1].getLogicValue(), !writeFirst);
			EXPECT_EQ(enginePins.coils[4].getLogicValue(), !writeFirst);
			EXPECT_FALSE(FlashInterlock(true));
			eth.moveTimeForwardAndInvokeEventsUs(6000);
		}
		EXPECT_FALSE(enginePins.coils[1].getLogicValue());
		EXPECT_FALSE(enginePins.coils[4].getLogicValue());
		EXPECT_EQ(engine->scheduler.size(), 0);
		EXPECT_TRUE(FlashInterlock(true));
	}
}

TEST(FlashInterlock, RejectOutOfRangeSparkBenchDuration) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& pin = enginePins.coils[0];
	pin.setLow();
	ASSERT_TRUE(FlashInterlock::requestBench());
	const auto start = getTimeNowNt() + US2NT(50);
	EXPECT_FALSE(FlashInterlock::pulse(&pin, start, start + US2NT(10001)));
	eth.moveTimeForwardAndInvokeEventsUs(1000);
	EXPECT_FALSE(pin.getLogicValue());
	FlashInterlock::finishBench();
	eth.moveTimeForwardAndInvokeEventsUs(11000);
	EXPECT_FALSE(pin.getLogicValue());
	EXPECT_FALSE(FlashInterlock::busy());
}

TEST(FlashInterlock, ValidateSparkTestBeforeNumericConversion) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setCylinderCount(6);
	EXPECT_TRUE(FlashInterlock::validSparkTest(1, 0.1f, 0, 1));
	EXPECT_TRUE(FlashInterlock::validSparkTest(6, 10, 2000, 50));
	EXPECT_FALSE(FlashInterlock::validSparkTest(7, 3, 500, 3));
	EXPECT_FALSE(FlashInterlock::validSparkTest(1, 10.1f, 500, 3));
	EXPECT_FALSE(FlashInterlock::validSparkTest(1, 3, 2001, 3));
	EXPECT_FALSE(FlashInterlock::validSparkTest(1, 3, 500, 51));
	EXPECT_FALSE(FlashInterlock::validSparkTest(1, 3, 500, 1.5f));
	for (float value : {-1.f, NAN, INFINITY}) {
		EXPECT_FALSE(FlashInterlock::validSparkTest(value, 3, 500, 3));
		EXPECT_FALSE(FlashInterlock::validSparkTest(1, value, 500, 3));
		EXPECT_FALSE(FlashInterlock::validSparkTest(1, 3, value, 3));
		EXPECT_FALSE(FlashInterlock::validSparkTest(1, 3, 500, value));
	}
}
