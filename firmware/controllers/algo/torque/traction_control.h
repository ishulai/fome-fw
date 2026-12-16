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

	// Pure, also evaluated at CAN publication so a later good frame cannot hide a fault.
	static Reason wheelCondition(float lf, float rf, float lr, float rr);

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

	// 2D target-slip lookup (reference speed Y, trim channel X) clamped to slipTargetMax.
	// Side-effect free for testing.
	float getTargetSlip(float refSpeed);

	// Producer entry point, called every fast tick from TorqueModel::applyTorqueLimits.
	// Returns the engine-domain torque ceiling, or unexpected when disarmed (no limit).
	expected<float> getTorqueLimit(float torqueRequested);

	ReleasePhase getReleasePhase() const {
		return m_releasePhase;
	}

private:
	// Park the controller in its released state and report "no limit".
	expected<float> disarm();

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
