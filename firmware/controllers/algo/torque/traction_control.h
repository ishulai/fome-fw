/*
 * @file traction_control.h
 *
 * Closed-loop traction control. Measures wheel slip (driven axle vs the undriven
 * reference axle) and publishes a brake-torque ceiling that plugs into the torque
 * model as a limit producer (see TorqueModel::applyTorqueLimits). The controller
 * works in the axle domain - it computes an absolute permitted axle torque from a
 * PID on slip error, clamped to the live torque request, then converts back to an
 * engine-torque ceiling via the current gear ratio. Requires gear detection.
 *
 * Full design rationale: traction_control.md at the repository root.
 */

#pragma once

#include "traction_control_state_generated.h"
#include "efi_pid.h"
#include "rate_sensor.h"
#include "torque_reduction_controller.h"

#include "can_vss.h"

class TractionController : public traction_control_state_s {
public:
	enum class ReleasePhase : uint8_t {
		// Released, or the slip PID is biting
		None = 0,
		// Slip is under target, holding the cut for releaseHoldTime
		Holding = 1,
		// Handing the cut back at releaseRate
		HandingBack = 2,
	};

	// What the controller is doing, logged as tcState. When an input fails while TC is cutting, the cut is
	// handed back by a fixed deadline: never all at once, never growing, and never extended by the input coming
	// and going. TC acts again only once the inputs have requalified.
	enum class State : uint8_t {
		// Disabled or unknown operating mode
		Disabled = 0,
		// Inputs good, no cut: watching slip. Also below the minimum speed, or without a gear
		Armed = 1,
		// The slip loop is cutting torque
		Intervening = 2,
		// Slip is back under target: holding the cut, then handing it back at releaseRate
		Recovering = 3,
		// The inputs were lost while cutting: the cut decays to zero by a fixed deadline, whatever the inputs do
		FaultRecovery = 4,
		// Something rules TC out (tcReason says what): no cut
		Inhibited = 5,
		// The wheel speeds are back after a fault: waiting for enough fresh frames before arming
		Qualifying = 6,
	};

	// Why TC is inhibited or recovering from a fault, logged as tcReason
	enum class Reason : uint8_t {
		None = 0,
		// Brake pedal pressed
		Brake = 1,
		// Wheel speeds: a wheel is invalid (flagged by its sensor), stale (no fresh reading for kWheelMaxAgeMs),
		// or has never had a reading
		WheelInvalid = 2,
		WheelStale = 3,
		WheelMissing = 4,
		// A CAN frame with a wheel speed source's ID was malformed
		Malformed = 5,
		// A wheel reading is newer than now: the clock or timestamp can't be trusted
		Timing = 6,
		// No gear while cutting, or the gear changed
		GearLost = 7,
		GearChanged = 8,
		// The torque request isn't a number
		InvalidDemand = 9,
		// Engine protection is cutting fuel or spark
		Protection = 10,
		// Too many faults in a short time: TC stays off until it is disabled and enabled again
		RepeatedFaults = 11,
		// Below the minimum speed while cutting
		LowSpeed = 12,
		// The brake input is the vehicle's CAN brake status, and it isn't saying "released": invalid, timed out
		// or never received. Lua's brake state doesn't stand in for it.
		BrakeUnknown = 13,
		// A clutch input is configured, and it doesn't say the clutch is engaged
		Clutch = 14,
		// A wheel is turning at less than half the speed of the faster undriven wheel: no corner does that, so a
		// sensor is reading wrong (a dead sensor reading zero) or the wheel is locked
		Implausible = 15,
		// A value TC works with is outside what can be used or logged (D11 range guards)
		OutOfRange = 16,
		// The torque reduction retard curve is invalid, so the actuator drops every request (D12)
		InvalidCalibration = 17,
	};

	// The slowest a wheel may turn, as a fraction of the faster undriven wheel, while that wheel is at or above
	// the minimum speed
	static constexpr float kMinWheelSpeedRatio = 0.5f;

	// TC-only fault timing. Experimental values, not calibrated against vehicle CAN timing.
	// A wheel reading at least this old is unusable for TC (the sensors' own 500 ms timeout is unchanged)
	static constexpr int kWheelMaxAgeMs = 100;
	// A cut in place when the inputs are lost reaches zero this long after the fault
	static constexpr int kFaultReleaseMs = 200;
	// After a fault, TC arms again once this many new wheel speed frames have arrived, the first and last at least
	// this far apart, all in the same gear. After the CAN brake status wasn't a released brake, it needs released
	// frames this far apart, none of them more than kWheelMaxAgeMs apart, and nothing else in between.
	static constexpr int kQualifyFrames = 5;
	static constexpr int kQualifyMs = 100;
	// This many fault releases within this long and TC stays inhibited until it is disabled
	static constexpr int kLatchFaults = 3;
	static constexpr int kLatchWindowMs = 10000;

	// TC is off: no contribution, and nothing (a fault release, the repeated-fault latch) carried into the next
	// enable. getTorqueLimit() does this itself; the torque model calls it when it doesn't run at all.
	void setDisabled();
	bool beginQualification();
	bool latched() const { return m_latched; }
	bool tracking() const { return m_tracking; }
	// Something outside TC rejected its inputs (the torque model's D11 guards): no contribution, and no fault
	// release left to resume
	void setInhibited(Reason reason);

	State getState() const {
		return m_state;
	}

	Reason getReason() const {
		return m_reason;
	}

	// The four wheel speeds TC works from, LF RF LR RR, and their rates of change, all from one frame
	struct Wheels {
		SensorResult speed[4] = {unexpected, unexpected, unexpected, unexpected};
		SensorResult rate[4] = {unexpected, unexpected, unexpected, unexpected};
	};

	// Slip measurement, broken out so it can be tested in isolation. unexpected means
	// "disarmed": no valid reference axle, or below the minimum speed.
	struct SlipInfo {
		float slipPercent;
		float drivenSpeed;
		float referenceSpeed;
		// Rate of change of slip speed (driven - reference), kph/s, from the wheel speed sensors'
		// own rates. unexpected if a wheel involved doesn't have one.
		expected<float> slipSpeedRate;
	};
	expected<SlipInfo> getSlip() const;
	expected<SlipInfo> getSlip(const Wheels& wheels) const;

	// 2D target-slip lookup (reference speed Y, trim channel X) clamped to slipTargetMax.
	// Side-effect free for testing.
	float getTargetSlip(float refSpeed);

	// Producer entry point, called every fast tick from TorqueModel::applyTorqueLimits.
	// Returns the engine-domain torque ceiling, or unexpected when disarmed (no limit). otherLimits: the request
	// limited by everything else, so that what the other limits take away anyway never counts as TC's own (it isn't
	// TC's to hand back, or to bring back in a fault release when they let go).
	expected<float> getTorqueLimit(float torqueRequested) {
		return getTorqueLimit(torqueRequested, torqueRequested);
	}
	expected<float> getTorqueLimit(float torqueRequested, float otherLimits);

	// What the actuator may still do with TC's part of the last request when it uses it (see TractionAuthority)
	const TractionAuthority& getAuthority() const {
		return m_authority;
	}
	// Decoder diagnostics only. Authorization requires the complete observation below.
	static bool readEvidence(uint32_t& faults, uint32_t& source);

	// Same fast-loop owner as getTorqueLimit. Can revoke or shorten, never issue a request.
	bool authorizeConsumption(TractionAuthority& pending, efitick_t nowNt);

	// Pure, also evaluated at CAN publication so a later good frame cannot hide a fault.
	static Reason wheelCondition(float lf, float rf, float lr, float rr);

	ReleasePhase getReleasePhase() const {
		return m_releasePhase;
	}

private:
	enum class Decision { Inhibit, Release, Track };
	struct Inputs {
		int gear = 0;
		expected<float> ratio = unexpected;
		expected<SlipInfo> slip = unexpected;
		float target = 0;
	};
	// Scratch belongs exclusively to the fast owner. Decoder publishers never access it.
	CanWheelSnapshot m_snapshot;
	bool m_tracking = false;
	Decision observe(Inputs& inputs, float demand, efitick_t nowNt);
	expected<float> computeTorqueLimit(float torqueRequested, float otherLimits);

	// Park the controller in its released state and report "no limit".
	expected<float> disarm();
	// Remove TC's contribution at once, in the given state
	expected<float> stop(State state, Reason reason);

	// The wheel speeds as they are now: from the CAN snapshot when there is one, else from the sensors
	Wheels readWheels(const CanWheelSnapshot* can) const;

	// Whether the wheel speeds are fit to act on, Reason::None if they are. Reads them into m_wheels, notes when a
	// fault began (m_faultNt), counts new frames for requalification and logs the wheels' age.
	Reason checkWheels(efitick_t nowNt, int gear, const CanWheelSnapshot* can);
	// Conditions that remove TC's contribution at once, whatever it's doing
	Reason getInhibit(float torqueRequested, efitick_t nowNt, const CanWheelSnapshot* can);
	Reason getBrakeInhibit(efitick_t nowNt, const CanWheelSnapshot* can);
	// Start over on wheel speed and brake evidence: rates, and released brake qualification
	void resetEvidence();

	// Bounded release of the cut in place at a fault, in the engine domain (no slip, no gear ratio needed)
	void beginRelease(efitick_t startNt, Reason reason, bool countTowardLatch);
	expected<float> continueRelease(float torqueRequested, float otherLimits, efitick_t nowNt);
	// Where TC goes when it isn't cutting: Armed, or waiting to requalify after a fault
	expected<float> idle(Reason reason);

	// TC's own deficit below the request at the last tick it acted on valid inputs, engine Nm, and that request.
	// This is what a fault release starts from. Of the deficit, the part below the other limits: what TC itself
	// took away.
	float m_lastDeficit = 0;
	float m_lastRequest = 0;
	float m_lastOwnDeficit = 0;
	// Gear the slip loop last ran in
	int m_gear = 0;

	State m_state = State::Disabled;
	Reason m_reason = Reason::None;

	// Fault release
	efitick_t m_releaseStartNt = 0;
	float m_releaseDeficit = 0;
	float m_releaseFraction0 = 0;
	float m_releaseFraction = 0;
	// Of the release deficit, the most that's still TC's own (not hidden below another limit). It never grows.
	float m_releaseOwnDeficit = 0;

	// Requalification after a fault
	bool m_needsQualify = false;
	int m_qualifyFrames = 0;
	efitick_t m_qualifyStartNt = 0;
	efitick_t m_qualifyLastNt = 0;
	int m_qualifyGear = 0;
	// Timestamp of the frame the wheel speeds came from (the oldest reading, without CAN), at the last check
	efitick_t m_frameNt = 0;
	// When the current wheel speed fault began, at the earliest
	efitick_t m_faultNt = 0;
	bool m_wheelsWereGood = true;
	Wheels m_wheels;
	TractionAuthority m_authority;

	// Which wheel speed source the last check used (m_sourceGeneration: a CAN source's generation, 0 for sensors that
	// aren't CAN VSS's), and whether this check found it changed or unusable
	bool m_haveSource = false;
	bool m_sourceChanged = false;
	// CAN: what the last check saw (m_seen), so that what happened between two checks counts too
	bool m_seen = false;
	efitick_t m_lastCheckNt = 0;
	uint32_t m_sourceGeneration = 0;
	uint32_t m_wheelFrameCount = 0;
	uint32_t m_invalidFrames = 0;
	uint32_t m_malformedCount = 0;
	uint32_t m_implausibleFrames = 0;
	bool m_lowSpeedSeen = false;
	uint32_t m_lowSpeedFrames = 0;
	uint32_t m_evidence = 0;
	// The wheels' rates, from the frames TC saw: none across a gap, a fault or a change of source
	RateTracker m_rates[4] = {
			RateTracker(MS2NT(50)), RateTracker(MS2NT(50)), RateTracker(MS2NT(50)), RateTracker(MS2NT(50))};

	// CAN brake status: released frames since a run of them began (m_brakeOff), and what was last seen
	bool m_brakeOff = false;
	efitick_t m_brakeOffStartNt = 0;
	efitick_t m_brakeOffLastNt = 0;
	uint32_t m_brakeFrames = 0;
	uint32_t m_notOffBrakeFrames = 0;

	// When the last kLatchFaults fault releases began
	efitick_t m_faultReleaseNt[kLatchFaults] = {};
	int m_faultReleases = 0;
	bool m_latched = false;

	Pid m_slipPid;

	// Previous rate-limited cut depth: axle torque held below the demand rail. The asymmetric rate
	// limit acts on this gap (not the absolute ceiling), so a moving rail tracks instantly and the
	// limit only ever shapes the slip-driven cut.
	float m_prevCut = 0;
	// How long slip has been continuously below target, for the release hold.
	float m_belowTargetSec = 0;
	ReleasePhase m_releasePhase = ReleasePhase::None;
	// Whether TC was armed last tick, to seed state cleanly on the arm transition.
	bool m_armed = false;
	// Whether last cycle's output sat at the rail (TC not limiting). While released the integrator is
	// pinned to the rail so the ceiling tracks the pedal with no lag (clamping anti-windup).
	bool m_released = true;
};
