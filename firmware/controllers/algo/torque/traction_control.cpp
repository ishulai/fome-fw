/*
 * @file traction_control.cpp
 *
 * @see traction_control.h
 */

#include "pch.h"

#include "traction_control.h"
#include "gppwm_channel.h"
#include "config_steps.h"
#include "can_vss.h"
#include "torque_reduction_controller.h"

namespace {
// A wheel's speed, and how fast it's changing if its sensor tracks that
struct Wheel {
	float speed;
	expected<float> rate;
};

enum WheelIndex {
	LF,
	RF,
	LR,
	RR
};
} // namespace

// The wheels TC reads, whichever axle is driven, in the order of TractionController::Wheels
static constexpr SensorType kWheels[] = {
		SensorType::WheelSpeedLF,
		SensorType::WheelSpeedRF,
		SensorType::WheelSpeedLR,
		SensorType::WheelSpeedRR,
};

static expected<Wheel> readWheel(const TractionController::Wheels& wheels, int i) {
	if (!wheels.speed[i]) {
		return unexpected;
	}

	return Wheel{wheels.speed[i].Value, wheels.rate[i]};
}

// Combine two wheel-speed sensors into one axle speed, degrading to whichever single wheel is valid
// (one dead sensor). unexpected only when neither wheel reads. useFastest takes the faster wheel
// instead of the mean: on an open diff a peeling wheel runs away in speed while the planted one
// stays put, so the mean halves the slip and hides the event - max() catches it. Wheel speed is a
// velocity (additive), so the mean is the arithmetic mean; a geometric/harmonic mean would bias
// toward the slower wheel, the wrong direction for peel detection. The rate follows the speed.
static expected<Wheel> combinePair(const TractionController::Wheels& wheels, int a, int b, bool useFastest) {
	auto wa = readWheel(wheels, a);
	auto wb = readWheel(wheels, b);

	if (wa && wb) {
		if (useFastest) {
			return wa.Value.speed >= wb.Value.speed ? wa : wb;
		}

		expected<float> rate = unexpected;
		if (wa.Value.rate && wb.Value.rate) {
			rate = (wa.Value.rate.Value + wb.Value.rate.Value) / 2;
		}

		return Wheel{(wa.Value.speed + wb.Value.speed) / 2, rate};
	}
	if (wa) {
		return wa;
	}
	if (wb) {
		return wb;
	}
	return unexpected;
}

static TractionController::SlipInfo makeSlip(const Wheel& driven, const Wheel& reference) {
	expected<float> slipSpeedRate = unexpected;
	if (driven.rate && reference.rate) {
		slipSpeedRate = driven.rate.Value - reference.rate.Value;
	}

	float slip = (driven.speed - reference.speed) / reference.speed * 100;
	return {slip, driven.speed, reference.speed, slipSpeedRate};
}

// Slip of one side of the car: its driven wheel against the undriven wheel in line with it. In a
// corner both wheels on one side run at nearly the same radius, so the inside/outside speed
// difference (track / radius, ~15% in a 10 m hairpin) cancels. What's left is the rear running
// slightly inside the front, about wheelbase^2 / (2 radius^2): ~3% at 10 m, reading as a little
// less slip, the safe direction.
static expected<TractionController::SlipInfo>
sideSlip(const TractionController::Wheels& wheels, int driven, int reference) {
	auto d = readWheel(wheels, driven);
	auto r = readWheel(wheels, reference);

	if (!d || !r || r.Value.speed <= 0) {
		return unexpected;
	}

	return makeSlip(d.Value, r.Value);
}

static bool readCan(CanWheelSnapshot& s) {
	return engineConfiguration->enableCanVss && getCanWheelSnapshot(s);
}

static bool isConfiguredSource(const CanWheelSnapshot& s) {
	return s.source == engineConfiguration->canVssNbcType && s.wssToVss == engineConfiguration->wssToVssMode &&
		   s.scaling == engineConfiguration->canVssScaling;
}

/*static*/ bool TractionController::readEvidence(uint32_t& faults, uint32_t& source) {
	CanWheelSnapshot s;
	if (!readCan(s)) {
		faults = source = 0;
		return true;
	}
	faults = s.faultEvidence();
	source = s.sourceGeneration;
	return isConfiguredSource(s);
}

TractionController::Wheels TractionController::readWheels(const CanWheelSnapshot* can) const {
	Wheels wheels;
	for (int i = 0; i < 4; i++) {
		if (can) {
			// One frame, and the rates TC worked out from the frames it saw
			wheels.speed[i] = can->wheelFrames ? can->wheels[i] : SensorResult(unexpected);
			wheels.rate[i] = m_rates[i].get();
		} else if (!canVssOwnsWheelSensors()) {
			// Wheel speeds from elsewhere (Lua, ...)
			wheels.speed[i] = Sensor::get(kWheels[i]);
			wheels.rate[i] = Sensor::getRate(kWheels[i]);
		} else {
			// CAN VSS's sensors without its frames: what they hold is from a source no longer selected
			wheels.speed[i] = UnexpectedCode::Configuration;
		}
	}
	return wheels;
}

expected<TractionController::SlipInfo> TractionController::getSlip() const {
	CanWheelSnapshot s;
	return getSlip(readWheels(readCan(s) ? &s : nullptr));
}

expected<TractionController::SlipInfo> TractionController::getSlip(const Wheels& wheels) const {
	auto& cfg = engineConfiguration->tractionControl;

	// drivenAxleIsFront: true = Front, false = Rear. The opposite (undriven) axle is the slip reference.
	bool frontDriven = cfg.drivenAxleIsFront;

	int drivenL = frontDriven ? LF : LR;
	int drivenR = frontDriven ? RF : RR;
	int refL = frontDriven ? LR : LF;
	int refR = frontDriven ? RR : RF;

	// The undriven axle is free-rolling with both wheels near-equal, so its mean is the vehicle's
	// speed. It gates arming in every mode.
	auto reference = combinePair(wheels, refL, refR, false);

	// No ground truth, or too slow to define a meaningful slip ratio: disarm.
	if (!reference) {
		return unexpected;
	}
	if (reference.Value.speed <= 0 || reference.Value.speed < cfg.minimumSpeed) {
		return unexpected;
	}

	if (cfg.drivenSlipMode == DrivenSlipMode::SameSide) {
		// Whichever side slips more. A side with a dead wheel drops out and the other side carries on.
		auto left = sideSlip(wheels, drivenL, refL);
		auto right = sideSlip(wheels, drivenR, refR);

		if (left && right) {
			return left.Value.slipPercent >= right.Value.slipPercent ? left : right;
		}
		if (left) {
			return left;
		}
		if (right) {
			return right;
		}

		// Neither side has both of its wheels: fall back to comparing the axles
	}

	auto driven = combinePair(wheels, drivenL, drivenR, cfg.drivenSlipMode == DrivenSlipMode::Fastest);
	if (!driven) {
		return unexpected;
	}

	return makeSlip(driven.Value, reference.Value);
}

float TractionController::getTargetSlip(float refSpeed) {
	// X axis is an optional trim source (e.g. a driver "TC dial"); unset reads 0 -> first column.
	float trim = readGppwmChannel(engineConfiguration->tractionControl.slipTargetYAxis).value_or(0);
	if (!(trim >= -32768 && trim <= 32767)) {
		return NAN;
	}
	slipTargetYAxisValue = trim;

	// Table is indexed [speed][trim]: speed is the row (Y) axis, trim the column (X).
	float target = interpolate3d(
			config->slipTargetTable, config->slipTargetSpeedBins, refSpeed, config->slipTargetTrimBins, trim);

	return std::clamp<float>(target, 0, engineConfiguration->tractionControl.slipTargetMax);
}

expected<float> TractionController::disarm() {
	m_tracking = false;
	m_armed = false;
	axleTorqueLimit = 0;
	engineTorqueLimit = 0;
	m_releasePhase = ReleasePhase::None;
	m_lastDeficit = 0;
	m_lastOwnDeficit = 0;
	return unexpected;
}

expected<float> TractionController::stop(State state, Reason reason) {
	m_state = state;
	m_reason = reason;
	m_releaseDeficit = 0;
	m_releaseOwnDeficit = 0;
	return disarm();
}

static int64_t msToNt(int ms) {
	return MS2NT(ms).count();
}

static TractionController::Reason wheelReason(UnexpectedCode code) {
	switch (code) {
		// The sensor's own timeout (500 ms) is longer than TC's, so Timeout is rare here
		case UnexpectedCode::Timeout:
			return TractionController::Reason::WheelStale;
		case UnexpectedCode::Unknown:
		case UnexpectedCode::Configuration:
			return TractionController::Reason::WheelMissing;
		default:
			return TractionController::Reason::WheelInvalid;
	}
}

void TractionController::resetEvidence() {
	for (auto& rate : m_rates) {
		rate.reset();
	}
	m_brakeOff = false;
}

TractionController::Reason TractionController::checkWheels(efitick_t nowNt, int gear, const CanWheelSnapshot* can) {
	Reason reason = Reason::None;
	// The fault began at the earliest time anything says it could have
	efitick_t faultNt = nowNt;
	auto fault = [&](Reason wheel, efitick_t atNt) {
		// Report the most specific problem: an explicit invalid beats a clock problem beats staleness
		if (reason == Reason::None || wheel == Reason::WheelInvalid ||
			(wheel == Reason::Timing && reason != Reason::WheelInvalid)) {
			reason = wheel;
		}
		faultNt = std::min(faultNt, atNt);
	};

	m_lowSpeedSeen = false;

	// Where the wheel speeds come from: the selected CAN source (its generation), or sensors that aren't CAN VSS's (0).
	// Any change, including to or from 0, or a selected source the data doesn't come from (a live edit not applied
	// yet, CAN VSS's sensors without its frames): nothing that came before counts, the brake status included
	uint32_t source = can ? can->sourceGeneration : 0;
	bool usable = can ? isConfiguredSource(*can) : !canVssOwnsWheelSensors();
	m_sourceChanged = !usable || (m_haveSource && source != m_sourceGeneration);
	m_haveSource = true;
	m_sourceGeneration = source;
	if (m_sourceChanged) {
		fault(Reason::WheelMissing, nowNt);
		m_wheelFrameCount = 0;
		resetEvidence();
	}

	efitick_t frameNt;
	bool newFrame;
	if (can) {
		// The latest frame, published whole: all four wheels and their time belong together (see CanWheelSnapshot)
		if (!m_sourceChanged && m_seen) {
			// Since the last check, whatever the latest frame says now: a wheel flagged invalid, a malformed frame
			// with one of the source's IDs, or two frames too far apart for TC
			if (can->invalidWheelFrames != m_invalidFrames) {
				// Just the latest frame: it says when. Otherwise one came after the last check.
				bool latest = can->invalidWheelFrames - m_invalidFrames == 1 && can->wheelFrames &&
							  !(can->wheels[0] && can->wheels[1] && can->wheels[2] && can->wheels[3]);
				fault(Reason::WheelInvalid, latest ? can->wheelNt : m_lastCheckNt);
			}
			if (can->implausibleFrames != m_implausibleFrames) {
				fault(Reason::Implausible, m_lastCheckNt);
			}
			m_lowSpeedSeen = can->lowSpeedFrames != m_lowSpeedFrames;
			if (can->malformedFrames != m_malformedCount) {
				fault(Reason::Malformed, m_lastCheckNt);
			}
			if (m_wheelFrameCount && can->wheelFrames != m_wheelFrameCount &&
				can->wheelNt - m_frameNt >= msToNt(kWheelMaxAgeMs)) {
				fault(Reason::WheelStale, m_frameNt + msToNt(kWheelMaxAgeMs));
			}
		}

		newFrame = can->wheelFrames != m_wheelFrameCount;
		frameNt = can->wheelNt;
		if (!can->wheelFrames) {
			fault(Reason::WheelMissing, nowNt);
		}

		m_seen = true;
		m_invalidFrames = can->invalidWheelFrames;
		m_implausibleFrames = can->implausibleFrames;
		m_lowSpeedFrames = can->lowSpeedFrames;
		m_malformedCount = can->malformedFrames;
		m_wheelFrameCount = can->wheelFrames;
		m_evidence = can->faultEvidence();
	} else {
		// No frame: the oldest of the four readings, the one that limits how fresh the slip is
		frameNt = nowNt;
		for (auto type : kWheels) {
			if (auto updated = Sensor::getLastUpdate(type)) {
				if (updated.Value > nowNt) {
					fault(Reason::Timing, nowNt);
				} else {
					frameNt = std::min(frameNt, updated.Value);
				}
			} else if (Sensor::get(type)) {
				// Valid, but nothing says how old it is: can't be used for TC
				fault(Reason::WheelMissing, nowNt);
			}
		}
		newFrame = frameNt > m_frameNt;
		m_evidence = 0;
	}
	m_lastCheckNt = nowNt;

	m_wheels = readWheels(can);
	wheelValidLf = m_wheels.speed[LF].Valid;
	wheelValidRf = m_wheels.speed[RF].Valid;
	wheelValidLr = m_wheels.speed[LR].Valid;
	wheelValidRr = m_wheels.speed[RR].Valid;
	wheelFrameSequence = can ? can->wheelFrames : 0;
	otherBusFrames = can ? can->otherBusFrames : 0;
	for (auto& speed : m_wheels.speed) {
		if (!speed) {
			fault(wheelReason(speed.Code), can ? frameNt : nowNt);
		}
	}

	if (frameNt > nowNt) {
		fault(Reason::Timing, nowNt);
	} else if (nowNt - frameNt >= msToNt(kWheelMaxAgeMs)) {
		// For silence the fault began when the latest reading turned stale, even if this check runs late
		fault(Reason::WheelStale, frameNt + msToNt(kWheelMaxAgeMs));
	}

	if (reason == Reason::None) {
		const auto& w = m_wheels.speed;
		auto condition = wheelCondition(w[LF].Value, w[RF].Value, w[LR].Value, w[RR].Value);
		if (condition == Reason::LowSpeed) {
			m_lowSpeedSeen = true;
		} else if (condition != Reason::None) {
			fault(condition, frameNt);
		}
	}

	m_frameNt = frameNt;
	m_faultNt = faultNt;
	wheelSpeedAge = reason != Reason::None ? 255 : std::min<int64_t>(255, NT2US(nowNt - frameNt) / 1000);

	if (reason != Reason::None) {
		if (m_wheelsWereGood && tcFaultCount < 255) {
			tcFaultCount++;
		}
		m_wheelsWereGood = false;
		// Requalification starts over, and no rate spans the fault
		m_qualifyFrames = 0;
		for (auto& rate : m_rates) {
			rate.reset();
		}
		m_wheels = readWheels(can);
		return reason;
	}

	m_wheelsWereGood = true;

	if (newFrame) {
		if (can) {
			for (int i = 0; i < 4; i++) {
				m_rates[i].update(m_wheels.speed[i].Value, frameNt, MS2NT(kWheelMaxAgeMs));
			}
			m_wheels = readWheels(can);
		}

		// Qualification: consecutive good frames, from the first to the last at least kQualifyMs, in one gear
		if (m_qualifyFrames == 0 || gear != m_qualifyGear) {
			m_qualifyFrames = 0;
			m_qualifyStartNt = frameNt;
			m_qualifyGear = gear;
		}
		m_qualifyLastNt = frameNt;
		if (m_qualifyFrames < kQualifyFrames) {
			m_qualifyFrames++;
		}
	}

	return Reason::None;
}

// The four valid wheel speeds against each other. Cornering geometry spreads them by the track over the radius:
// even the inside rear of a 4.5 m radius turn (full lock) turns at about two thirds of the outside front. A wheel
// at less than half the faster undriven wheel's speed is a sensor reading wrong (a dead sensor reading a valid zero,
// a frozen value) or a locked wheel, and no slip worked out from it can be trusted: the mean of the undriven axle
// would halve the reference speed and read as 100 % slip. A driven wheel spinning faster than the rest is never
// caught here: that's what TC is for. Neither is a car below the minimum speed, stopped or reversing.
TractionController::Reason TractionController::wheelCondition(float lf, float rf, float lr, float rr) {
	if (!std::isfinite(lf) || !std::isfinite(rf) || !std::isfinite(lr) || !std::isfinite(rr)) {
		return Reason::WheelInvalid;
	}
	const auto& cfg = engineConfiguration->tractionControl;
	float left = cfg.drivenAxleIsFront ? lr : lf;
	float right = cfg.drivenAxleIsFront ? rr : rf;
	float reference = std::max(left, right);
	if (reference <= 0 || reference < cfg.minimumSpeed) {
		return Reason::LowSpeed;
	}

	float slowest = std::min({lf, rf, lr, rr});
	if (slowest < kMinWheelSpeedRatio * reference) {
		return Reason::Implausible;
	}
	return (left + right) / 2 < cfg.minimumSpeed ? Reason::LowSpeed : Reason::None;
}

TractionController::Reason TractionController::getBrakeInhibit(efitick_t nowNt, const CanWheelSnapshot* can) {
	// No brake switch wired, and the CAN vehicle sends a brake status: that's the brake input. When it isn't
	// saying "released" (invalid, timed out, never received), the brake state falls back to Lua's, which
	// defaults to released. TC doesn't take that as a released brake. A brake switch or another vehicle's CAN
	// keeps the existing behaviour.
	bool canBrake = can && !isBrainPinValid(engineConfiguration->brakePedalPin) && canVssProvidesBrakeStatus();

	CanBrakeStatus status = CanBrakeStatus::NeverReceived;
	if (canBrake) {
		// Every check, before anything can return: a released brake counts only once released frames have
		// covered kQualifyMs with nothing else among them. Anything else, or a gap, starts that over.
		if (can->brakeFrames) {
			status = nowNt - can->brakeNt >= msToNt(500) ? CanBrakeStatus::Timeout : can->brake;
		}

		if (status != CanBrakeStatus::Off || can->notOffBrakeFrames != m_notOffBrakeFrames) {
			m_brakeOff = false;
		} else if (can->brakeFrames != m_brakeFrames) {
			if (!m_brakeOff || can->brakeNt - m_brakeOffLastNt >= msToNt(kWheelMaxAgeMs)) {
				m_brakeOff = true;
				m_brakeOffStartNt = can->brakeNt;
			}
			m_brakeOffLastNt = can->brakeNt;
		}
		m_brakeFrames = can->brakeFrames;
		m_notOffBrakeFrames = can->notOffBrakeFrames;
	}
	brakeStatus = static_cast<uint8_t>(status);

	// Braking: the driver isn't asking for drive torque, and ABS pulls the undriven wheels well below
	// road speed, which reads as huge slip on the driven axle. Stand down.
	if (engine->engineState.brakePedalState) {
		return Reason::Brake;
	}

	if (!canBrake) {
		return Reason::None;
	}

	if (status == CanBrakeStatus::On) {
		return Reason::Brake;
	}

	bool released = m_brakeOff && m_brakeOffLastNt - m_brakeOffStartNt >= msToNt(kQualifyMs);
	return released ? Reason::None : Reason::BrakeUnknown;
}

static bool hasClutchInput() {
	return isBrainPinValid(engineConfiguration->clutchUpPin) || isBrainPinValid(engineConfiguration->clutchDownPin) ||
		   Sensor::hasSensor(SensorType::ClutchPosition);
}

TractionController::Reason
TractionController::getInhibit(float torqueRequested, efitick_t nowNt, const CanWheelSnapshot* can) {
	if (auto brake = getBrakeInhibit(nowNt, can); brake != Reason::None) {
		return brake;
	}

	// With a clutch input, TC only acts with the clutch engaged: a torque cut through a slipping or open clutch
	// means nothing. A down switch alone can only say "not pressed to the floor", which counts. Without an input,
	// the gear detector is all there is: it loses the gear once rpm and road speed stop matching (see below).
	if (hasClutchInput()) {
		auto clutch = engine->engineState.clutchState;
		if (clutch != ClutchState::Engaged && clutch != ClutchState::EngagedOrMiddle) {
			return Reason::Clutch;
		}
	}

	// Engine protection (rev limit, oil pressure, boost cut, Lua, ...) owns fuel and spark while it cuts. TC
	// adds nothing on top of it, and doesn't pick up where it left off afterwards.
	if (!engine->module<LimpManager>()->allowIgnition() || !engine->module<LimpManager>()->allowInjection()) {
		return Reason::Protection;
	}

	if (!std::isfinite(torqueRequested)) {
		return Reason::InvalidDemand;
	}
	// D11: nothing beyond what the torque channels can carry
	if (torqueRequested > 2000) {
		return Reason::OutOfRange;
	}

	// D12: with a rejected retard curve the actuator drops every request. TC stands down rather than leave a
	// residual that a later repair of the curve would put back.
	if (!TorqueReductionController::isCalibrationValid()) {
		return Reason::InvalidCalibration;
	}

	return Reason::None;
}

void TractionController::beginRelease(efitick_t startNt, Reason reason, bool countTowardLatch) {
	m_state = State::FaultRecovery;
	m_reason = reason;
	m_releaseStartNt = startNt;
	m_releaseDeficit = m_lastDeficit;
	m_releaseFraction0 = m_lastDeficit / m_lastRequest;
	m_releaseFraction = m_releaseFraction0;
	m_releaseOwnDeficit = m_lastOwnDeficit;

	// The slip loop doesn't run again until TC re-arms, and then it starts released
	m_armed = false;
	m_releasePhase = ReleasePhase::None;
	axleTorqueLimit = 0;

	if (countTowardLatch) {
		// Repeated input faults that each leave a cut to release: stop after kLatchFaults in kLatchWindowMs
		for (int i = kLatchFaults - 1; i > 0; i--) {
			m_faultReleaseNt[i] = m_faultReleaseNt[i - 1];
		}
		m_faultReleaseNt[0] = startNt;
		m_faultReleases = std::min(m_faultReleases + 1, kLatchFaults);
		if (m_faultReleases >= kLatchFaults && startNt - m_faultReleaseNt[kLatchFaults - 1] < msToNt(kLatchWindowMs)) {
			m_latched = true;
		}
	}
}

expected<float> TractionController::continueRelease(float torqueRequested, float otherLimits, efitick_t nowNt) {
	float elapsedMs = NT2USF(nowNt - m_releaseStartNt) / 1000;
	float envelope = std::clamp(1 - elapsedMs / kFaultReleaseMs, 0.0f, 1.0f);

	// The deficit only ever shrinks. As a fraction of the request (what spark retard follows) it falls along the
	// envelope from where it started, and is never more than last tick's. In Nm it is never more than last
	// tick's either: a rising request doesn't bring back more cut. And it never takes the engine below the torque
	// floor.
	// What another limit takes away anyway isn't TC's: once a part of the deficit has been hidden below another
	// limit, it doesn't come back when that limit lets go.
	float floorRoom = std::max(0.0f, torqueRequested - engineConfiguration->tractionControl.engineTorqueFloor);
	float hidden = std::max(0.0f, torqueRequested - otherLimits);
	float fraction = std::min(m_releaseFraction0 * envelope, m_releaseFraction);
	float deficit = std::min({fraction * torqueRequested, m_releaseDeficit, floorRoom, m_releaseOwnDeficit + hidden});

	if (!(deficit > 0) || elapsedMs >= kFaultReleaseMs) {
		// Done: the cut is gone by the deadline whatever the inputs did meanwhile
		return idle(m_reason);
	}

	m_releaseDeficit = deficit;
	m_releaseFraction = deficit / torqueRequested;
	m_releaseOwnDeficit = std::min(m_releaseOwnDeficit, std::max(0.0f, deficit - hidden));

	float ceiling = torqueRequested - deficit;
	engineTorqueLimit = ceiling;
	return ceiling;
}

expected<float> TractionController::idle(Reason reason) {
	if (m_needsQualify || m_latched) {
		return stop(m_latched ? State::Inhibited : State::Qualifying, m_latched ? Reason::RepeatedFaults : reason);
	}

	return stop(State::Armed, reason);
}

bool TractionController::beginQualification() {
	// Use this controller's own snapshot to avoid an extra CAN frame on the fast stack.
	auto& frame = m_snapshot;
	if (!readCan(frame) || !isConfiguredSource(frame) || !frame.wheelSinceFault || !frame.brakeSinceFault) {
		return false;
	}
	setDisabled();
	m_needsQualify = true;
	m_qualifyFrames = 0;
	m_wheelFrameCount = frame.wheelFrames;
	m_brakeFrames = frame.brakeFrames;
	m_notOffBrakeFrames = frame.notOffBrakeFrames;
	m_haveSource = false;
	m_frameNt = frame.wheelNt;
	m_tracking = false;
	m_slipPid.reset();
	return true;
}

void TractionController::setDisabled() {
	m_tracking = false;
	// Driver disable: immediate, and the next enable starts afresh (the repeated-fault latch included)
	m_latched = false;
	m_faultReleases = 0;
	// The next enable starts over on what it sees, the released brake included
	m_seen = false;
	resetEvidence();
	stop(State::Disabled, Reason::None);
	m_authority = {};
	tcState = static_cast<uint8_t>(m_state);
	tcReason = static_cast<uint8_t>(m_reason);
}

void TractionController::setInhibited(Reason reason) {
	stop(State::Inhibited, reason);
	m_authority = {};
	tcState = static_cast<uint8_t>(m_state);
	tcReason = static_cast<uint8_t>(m_reason);
}

expected<float> TractionController::getTorqueLimit(float torqueRequested, float otherLimits) {
	auto result = computeTorqueLimit(torqueRequested, otherLimits);

	// How long the actuator may use TC's part of this request: to the end of the release, or of the release that
	// would follow if no fresher wheel speeds came
	m_authority = {};
	m_authority.evidence = m_evidence;
	m_authority.producedNt = getTimeNowNt();
	m_authority.source = m_sourceGeneration;
	if (m_state == State::FaultRecovery) {
		m_authority.releaseNt = m_releaseStartNt;
	} else if (result) {
		m_authority.releaseNt = m_frameNt + msToNt(kWheelMaxAgeMs);
	}
	if (m_authority.releaseNt) {
		m_authority.expiresNt = m_authority.releaseNt + msToNt(kFaultReleaseMs);
	}

	tcState = static_cast<uint8_t>(m_state);
	tcReason = static_cast<uint8_t>(m_reason);
	releasePhase = static_cast<uint8_t>(m_releasePhase);
	shadowOnly = EFI_TC_SHADOW_ONLY;

	return result;
}

// Both calls run serially in the fast loop. Either may observe a fault first. This is the sole gate into
// recovery. Only distinct published frames advance evidence, and only computeTorqueLimit advances the PID.
TractionController::Decision TractionController::observe(Inputs& inputs, float torqueRequested, efitick_t nowNt) {
	if (!TcSession::observing()) {
		setDisabled();
		return Decision::Inhibit;
	}

	m_tracking = false;
	inputs.gear = engine->module<GearDetector>()->get().value_or(0);
	const int gear = inputs.gear;

	// One snapshot of wheel and brake evidence per observation, including when another gate inhibits TC.
	const CanWheelSnapshot* can = readCan(m_snapshot) ? &m_snapshot : nullptr;
	// A slow gear verdict has no event timestamp. Use the previous observation as the earliest possible loss.
	efitick_t previousCheck = m_lastCheckNt;
	Reason wheels = checkWheels(nowNt, gear, can);
	if (wheels != Reason::None) {
		m_needsQualify = true;
	}

	// A new wheel speed source: nothing worked out from the old one may act, not even a release of the cut it made
	// (the actuator voids that already). TC acts again only on wheel speeds and brake status from the new source.
	if (m_sourceChanged) {
		stop(State::Inhibited, Reason::WheelMissing);
		return Decision::Inhibit;
	}

	// These take TC's contribution away at once, fault release included
	if (auto inhibit = getInhibit(torqueRequested, nowNt, can); inhibit != Reason::None) {
		stop(State::Inhibited, inhibit);
		return Decision::Inhibit;
	}

	if (wheels != Reason::None && m_state != State::FaultRecovery) {
		if (m_lastOwnDeficit > 0 && m_lastRequest > 0) {
			// Cutting when the inputs went. The release starts when the fault began, at the earliest the evidence
			// allows (for silence, when the last frame turned stale), even if this tick runs late.
			beginRelease(std::min(nowNt, m_faultNt), wheels, true);
		} else {
			stop(State::Inhibited, wheels);
			return Decision::Inhibit;
		}
	}

	if (m_state == State::FaultRecovery) {
		// Requalification counts frames from the end of the release
		m_qualifyFrames = 0;
		if (!(torqueRequested > 0)) {
			// Nothing requested: nothing to hand back
			idle(m_reason);
			return Decision::Inhibit;
		}
		return Decision::Release;
	}

	if (m_needsQualify) {
		bool qualified = m_qualifyFrames >= kQualifyFrames &&
						 m_qualifyLastNt - m_qualifyStartNt >= msToNt(kQualifyMs) && gear == m_qualifyGear;
		if (!qualified || m_latched) {
			idle(Reason::None);
			return Decision::Inhibit;
		}
		m_needsQualify = false;
	}

	// No demand, nothing to limit. The slip loop starts released when demand returns.
	if (!(torqueRequested > 0)) {
		stop(State::Armed, Reason::None);
		return Decision::Inhibit;
	}

	// Slip needs a valid reference axle above the minimum speed; the axle<->engine conversion needs a known gear
	// ratio. Either missing means there's nothing safe to publish.
	auto& slip = inputs.slip;
	slip = getSlip(m_wheels);
	auto& ratio = inputs.ratio;
	ratio = engine->module<GearDetector>()->getTotalRatioInCurrentGear();

	if (m_lastOwnDeficit > 0) {
		// Cutting last tick
		if (!ratio || gear != m_gear) {
			// The gear changed or went under the cut: a shift, neutral, the clutch, or the gear detector losing the
			// speed it works from. Whether the driveline is still coupled is unknown (a clutch input saying it isn't
			// has already removed the cut above), and the old cut belongs to the old ratio. Hand it back in the
			// engine domain, then wait for steady data before acting in the new gear. Shifts don't count as faults.
			m_needsQualify = true;
			m_qualifyFrames = 0;
			beginRelease(previousCheck, ratio ? Reason::GearChanged : Reason::GearLost, false);
			return Decision::Release;
		}
		if (!slip || m_lowSpeedSeen) {
			// Slowed below the minimum speed while cutting
			beginRelease(previousCheck, Reason::LowSpeed, false);
			return Decision::Release;
		}
	}

	if (!slip || !ratio) {
		stop(State::Armed, Reason::None);
		return Decision::Inhibit;
	}

	// D11: the axle domain and the logged values must stay representable
	if (!(ratio.Value > 0 && torqueRequested * ratio.Value <= 60000) ||
		!(slip.Value.slipPercent >= -3276 && slip.Value.slipPercent <= 3276 && slip.Value.drivenSpeed >= 0 &&
		  slip.Value.drivenSpeed <= 6553 && slip.Value.referenceSpeed <= 6553) ||
		!std::isfinite(slip.Value.slipSpeedRate.value_or(0))) {
		stop(State::Inhibited, Reason::OutOfRange);
		return Decision::Inhibit;
	}

	inputs.target = getTargetSlip(slip.Value.referenceSpeed);
	if (!(inputs.target >= 0 && inputs.target <= 100)) {
		stop(State::Inhibited, Reason::OutOfRange);
		return Decision::Inhibit;
	}
	m_tracking = true;
	return Decision::Track;
}

bool TractionController::authorizeConsumption(TractionAuthority& pending, efitick_t nowNt) {
	if (!TcSession::observing()) {
		setDisabled();
		return false;
	}
	if (!(pending.grossNm > 0) || !std::isfinite(pending.grossNm)) {
		return false;
	}

	Inputs inputs;
	float demand = TorqueModel::pendingDemand(m_lastRequest);
	auto decision = observe(inputs, demand, nowNt);
	if (decision == Decision::Inhibit || pending.source != m_sourceGeneration) {
		return false;
	}
	if (decision == Decision::Release) {
		// The stale deadline belongs to this pending request. A newly discovered fault may shorten it,
		// never extend it. Keep the same origin when the producer takes over.
		if (m_evidence != pending.evidence) {
			m_releaseStartNt = std::min(m_releaseStartNt, pending.producedNt);
		}
		m_releaseStartNt = std::min(m_releaseStartNt, pending.releaseNt);
		pending.releaseNt = m_releaseStartNt;
		pending.expiresNt = std::min<efitick_t>(pending.expiresNt, m_releaseStartNt + msToNt(kFaultReleaseMs));
	}
	return nowNt < pending.expiresNt;
}

expected<float> TractionController::computeTorqueLimit(float torqueRequested, float otherLimits) {
	auto& cfg = engineConfiguration->tractionControl;
	efitick_t nowNt = getTimeNowNt();
	Inputs inputs;
	switch (observe(inputs, torqueRequested, nowNt)) {
		case Decision::Inhibit:
			return unexpected;
		case Decision::Release:
			return continueRelease(torqueRequested, otherLimits, nowNt);
		case Decision::Track:
			break;
	}
	const auto& slip = inputs.slip;
	const auto& ratio = inputs.ratio;
	m_gear = inputs.gear;

	slipMeasured = slip.Value.slipPercent;
	drivenSpeed = slip.Value.drivenSpeed;
	referenceSpeed = slip.Value.referenceSpeed;

	const float dt = FAST_CALLBACK_PERIOD_MS / 1000.0f;

	// The whole controller lives in the axle domain (gear-independent), so convert the engine-domain request to
	// axle-domain so we can use it as the upper limit for the traction control output
	float axleDemand = torqueRequested * ratio.Value;

	// Target a slip *ratio* (peak grip sits at a roughly constant ratio, independent of speed) but
	// control on slip *speed* in kph. The plant gain from axle torque to slip speed is r / I_eff -
	// independent of vehicle speed - whereas the gain to slip ratio carries a 1/v from the percent
	// normalization. Converting the ratio target to a speed setpoint moves that 1/v into the
	// setpoint, where it cancels exactly, leaving the loop gain speed-independent. So the PID gains
	// are axle-Nm per kph and need no speed scheduling.
	float targetPct = inputs.target;
	slipTarget = targetPct;

	float slipSpeed = slip.Value.drivenSpeed - slip.Value.referenceSpeed; // kph
	float targetSpeed = targetPct * slip.Value.referenceSpeed * 0.01f;	  // kph

	if (!m_slipPid.isSame(&cfg.slipPid)) {
		m_slipPid.initPidClass(&cfg.slipPid);
		m_armed = false;
	}

	// On the arm transition (disarmed last tick) start released and tracking the rail, with no
	// carried-over cut.
	if (!m_armed) {
		m_released = true;
		m_prevCut = 0;
		m_belowTargetSec = 0;
		m_armed = true;
	}

	// How fast slip speed is changing, from the wheel sensors' own rates. The wheel speeds update
	// slower than this loop, so differencing slip here would give zero on most ticks and a spike when
	// a reading lands. With no rate available, D does nothing.
	float slipRateValue = slip.Value.slipSpeedRate.value_or(0); // kph/s
	slipRate = std::clamp(slipRateValue, -3000.0f, 3000.0f);	// the log channel's range

	// Dynamic anti-windup: the integrator can't wind above the live axle demand (idle-PID pattern).
	// When the request falls - or an upshift drops the ratio - iTermMax falls with it.
	m_slipPid.iTermMax = axleDemand;
	m_slipPid.iTermMin = 0;
	// error = targetSpeed - slipSpeed. D on -slipRate anticipates a fast onset, with no derivative
	// kick when the target moves.
	m_slipPid.setDTermOverride(-slipRateValue);

	// Conditional integration. While TC isn't actually limiting (last cycle's output sat at the
	// rail), pin the integrator to the rail so the released ceiling tracks the pedal with zero lag:
	// a fast tip-in is followed immediately instead of being clipped while the integral catches up.
	// P and D can still pull the output below the rail this same tick to start a bite; once it's
	// limiting we stop pinning and let the integrator hold the cut. This is clamping anti-windup
	// against the driver-demand rail.
	if (m_released) {
		m_slipPid.iTerm = axleDemand;
	}

	float rawAxle = m_slipPid.getOutput(targetSpeed, slipSpeed, dt);
	float rawCeiling = std::clamp<float>(rawAxle, 0, axleDemand);

	// Rate-limit the cut depth (gap below the rail), not the absolute ceiling. Expressed relative to
	// the rail, a moving rail (tip-in / upshift) produces no artificial motion, so the limit only
	// ever shapes the slip-driven cut: grow fast (bite, engageRate default unlimited), shrink slowly
	// (handback, releaseRate) so a wheel hooking up doesn't dump torque back and re-break traction.
	float rawCut = axleDemand - rawCeiling;

	// Handback. Once slip is back under target, hold the cut for releaseHoldTime - a few cycles of
	// wheel hop, which swings slip above and below target every ~40 ms - then hand all of it back at
	// releaseRate. Left to the PID, the handback would run at I * (target - slip), which is tiny when
	// slip sits just under a target of a few kph: the cut lingers for seconds.
	bool belowTarget = slipSpeed < targetSpeed;
	m_belowTargetSec = belowTarget ? m_belowTargetSec + dt : 0;

	bool limiting = m_prevCut > 0;
	bool handingBack = limiting && belowTarget && m_belowTargetSec * 1000 >= cfg.releaseHoldTime;
	bool holding = limiting && belowTarget && !handingBack;

	float wantedCut = rawCut;
	if (handingBack) {
		wantedCut = 0;
	} else if (holding) {
		wantedCut = std::max(rawCut, m_prevCut);
	}

	float cut = std::min(limitRateOfChange(wantedCut, m_prevCut, cfg.engageRate, cfg.releaseRate, dt), axleDemand);
	if (!std::isfinite(cut)) {
		return stop(State::Inhibited, Reason::OutOfRange);
	}
	m_prevCut = cut;

	if (holding || handingBack) {
		// The ceiling came from the hold/handback, not the PID. Bring the integrator to it, so if slip
		// comes back the next bite starts from where the ceiling actually is.
		m_slipPid.iTerm = axleDemand - cut;
	}

	m_releasePhase = ReleasePhase::None;
	if (handingBack) {
		m_releasePhase = ReleasePhase::HandingBack;
	} else if (holding) {
		m_releasePhase = ReleasePhase::Holding;
	}

	float axleCeiling = axleDemand - cut;
	// Released next tick iff we're back at the rail (no cut), i.e. TC isn't limiting.
	m_released = cut <= 0;
	axleTorqueLimit = axleCeiling;

	// Back to the engine domain for arbitration, with the stall floor applied as an engine-domain
	// clamp (a minimum-RPM concern, not an axle one).
	float engineCeiling = std::max(axleCeiling / ratio.Value, (float)cfg.engineTorqueFloor);
	if (!(engineCeiling >= 0 && engineCeiling <= 3276)) {
		return stop(State::Inhibited, Reason::OutOfRange);
	}
	engineTorqueLimit = engineCeiling;

	// What a fault release would start from
	m_lastRequest = torqueRequested;
	m_lastDeficit = std::max(0.0f, torqueRequested - engineCeiling);
	m_lastOwnDeficit = std::max(0.0f, std::min(torqueRequested, otherLimits) - engineCeiling);
	m_state = m_releasePhase != ReleasePhase::None ? State::Recovering
			: m_lastDeficit > 0					   ? State::Intervening
												   : State::Armed;
	m_reason = Reason::None;

	return engineCeiling;
}

bool TcSession::observing() {
	return config->tcOperatingMode == TcOperatingMode::Shadow || config->tcOperatingMode == TcOperatingMode::Active;
}

// Validate the supported MK60E5 rear-drive profile at startup and at the end of a configuration change.
// Keep table scans out of both the producer and the ignition consumer.
static bool validTractionCalibration() {
	const auto& c = *engineConfiguration;
	const auto& tc = c.tractionControl;
	const auto& pid = tc.slipPid;
	auto validGain = [](float gain) { return gain >= 0 && gain <= 10000; };
	if (tc.drivenAxleIsFront || tc.drivenSlipMode > DrivenSlipMode::SameSide || tc.slipTargetYAxis > GPPWM_TurboSpeed ||
		!validGain(pid.pFactor) || !validGain(pid.iFactor) || !validGain(pid.dFactor) ||
		pid.minValue < 0 || pid.maxValue <= pid.minValue || pid.maxValue > 30000 || pid.offset != 0 ||
		tc.minimumSpeed > 100 || tc.slipTargetMax > 100 || tc.engineTorqueFloor > 1000 ||
		tc.engageRate > 60000 || tc.releaseRate > 60000 || tc.releaseHoldTime > 2000 ||
		!(c.driveWheelRevPerKm >= 100 && c.driveWheelRevPerKm <= 1000) ||
		!(c.finalGearRatio > 0 && c.finalGearRatio <= 10) ||
		c.totalGearsCount < 1 || c.totalGearsCount > efi::size(c.gearRatio)) {
		return false;
	}
	float previous = 11;
	for (int i = 0; i < c.totalGearsCount; i++) {
		float ratio = c.gearRatio[i];
		if (!(ratio > 0 && ratio <= 10 && ratio < previous)) {
			return false;
		}
		previous = ratio;
	}
	auto axisValid = [](const auto& axis, int low, int high) {
		for (auto point : axis) {
			if (point < low || point > high) {
				return false;
			}
			low = point + 1;
		}
		return true;
	};
	if (!axisValid(config->slipTargetSpeedBins, 0, 250) || !axisValid(config->slipTargetTrimBins, -1000, 1000)) {
		return false;
	}
	for (const auto& row : config->slipTargetTable) {
		for (float target : row) {
			if (target > 25) {
				return false;
			}
		}
	}
	return TorqueReductionController::isCalibrationValid();
}

static bool profileAllowed() {
	const auto& c = *engineConfiguration;
	return !EFI_TC_SHADOW_ONLY && config->tcOperatingMode == TcOperatingMode::Active &&
		   !c.enableTorqueModel && !config->torqueReductionAllowSparkCut && config->luaScript[0] == 0 &&
		   c.brakePedalPin == Gpio::Unassigned && c.enableCanVss && c.canVssNbcType == BMW_e90 &&
		   c.wssToVssMode == WssToVssMode::AverageRear && c.canVssScaling == 1 && !hasFirmwareError();
}

uint32_t TcSession::generation() const {
	chibios_rt::CriticalSectionLocker lock;
	return m_generation;
}

void TcSession::revoke(Stop why) {
	chibios_rt::CriticalSectionLocker lock;
	m_generation = 0;
	m_reason = why;
	if (++m_epoch == 0) {
		++m_epoch;
	}
	if (why == Stop::Config) {
		m_applied = false;
	}
	if (why == Stop::Latch) {
		m_latched = true;
	}
}

// Application also runs for console edits. Only a validated load or a completed
// save of this same page can establish Active after a controller write.
void TcSession::pageChanging() {
	chibios_rt::CriticalSectionLocker lock;
	revoke(Stop::Config);
	++m_pageRevision;
	m_savedActive = false;
}

uint32_t TcSession::pageRevision() const {
	chibios_rt::CriticalSectionLocker lock;
	return m_pageRevision;
}

void TcSession::persistenceStarted(uint32_t revision) {
	chibios_rt::CriticalSectionLocker lock;
	if (revision == m_pageRevision) {
		// A retry without an edit can erase a previously good pair. Retire its
		// authority before the first erase, even on flash-while-running boards.
		// If the page is replaced mid-write, its stale completion will be
		// ignored. Keep reporting unverified copies until a fresh verification.
		m_storageFault = true;
		m_savedActive = false;
		revoke(Stop::Storage);
	}
}

void TcSession::persistenceComplete(uint32_t revision, bool redundant) {
	chibios_rt::CriticalSectionLocker lock;
	if (revision != m_pageRevision) {
		return;
	}
	m_storageFault = !redundant;
	m_savedActive = redundant && config->tcOperatingMode == TcOperatingMode::Active;
	if (!redundant) {
		revoke(Stop::Storage);
	}
}

void TcSession::configurationApplied(bool rebootRequired) {
	bool valid = !rebootRequired && validTractionCalibration();
	chibios_rt::CriticalSectionLocker lock;
	m_valid = valid;
	m_applied = true;
}

void TcSession::updateMode() {
	if (check()) {
		return;
	}

	uint32_t epoch;
	{
		chibios_rt::CriticalSectionLocker lock;
		if (!m_applied || !isStartupFinished() || engine->fastOwner.interrupted()) {
			return;
		}
		if (config->tcOperatingMode == TcOperatingMode::Disabled) {
			m_latched = false;
		}
		if (!m_savedActive || !m_valid || m_latched || config->tcOperatingMode != TcOperatingMode::Active) {
			return;
		}
		epoch = m_epoch;
	}

	// Seed the counters only. Contract5 requires fresh post-transition wheel and brake dwell.
	if (!profileAllowed() || engine->tractionController.latched() || !TorqueReductionController::isCalibrationValid() ||
		!engine->activeTraction.beginQualification()) {
		return;
	}
	engine->torqueReductionController.retireTraction();
	engine->tractionController.intervening = false;
	chibios_rt::CriticalSectionLocker lock;
	if (epoch == m_epoch && profileAllowed()) {
		m_generation = epoch;
	}
}

bool TcSession::check() {
	if (!generation()) {
		return false;
	}
	if (!profileAllowed() || !TorqueReductionController::isCalibrationValid()) {
		revoke(Stop::Profile);
	} else if (engine->activeTraction.latched()) {
		revoke(Stop::Latch);
	}
	return generation() != 0;
}

void TcSession::publish() {
	auto& log = engine->tractionController;
	auto& active = engine->activeTraction;
	log.shadowOnly = EFI_TC_SHADOW_ONLY;
	log.intent = observing();
	log.curveInvalid = !TorqueReductionController::isCalibrationValid();
	bool allowed = profileAllowed();
	chibios_rt::CriticalSectionLocker lock;
	log.selectedMode = static_cast<uint8_t>(config->tcOperatingMode);
	auto passive = observing() ? TcOperatingMode::Shadow : TcOperatingMode::Disabled;
	log.effectiveMode = static_cast<uint8_t>(m_generation ? TcOperatingMode::Active : passive);
	log.permission = m_generation != 0;
	log.grantGeneration = m_epoch;
	log.grantResult = 0;
	if (m_storageFault) {
		log.grantResult = 7;
	} else if (!observing() && config->tcOperatingMode != TcOperatingMode::Disabled) {
		log.grantResult = 5;
	} else if (config->tcOperatingMode == TcOperatingMode::Active) {
		if (EFI_TC_SHADOW_ONLY) {
			log.grantResult = 6;
		} else if (!m_applied || !m_savedActive) {
			log.grantResult = 3;
		} else if (!m_valid || !allowed || log.curveInvalid) {
			log.grantResult = 5;
		} else if (m_latched || (!m_generation && log.latched())) {
			log.grantResult = 4;
		} else {
			log.grantResult = m_generation ? 2 : 1;
		}
	}
	log.revokeReason = static_cast<uint8_t>(m_reason);
	log.activeState = m_generation ? static_cast<uint8_t>(active.getState()) : 0;
	log.activeReason = m_generation ? static_cast<uint8_t>(active.getReason()) : 0;
	log.eligible = m_generation && active.tracking();
}
