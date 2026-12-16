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
