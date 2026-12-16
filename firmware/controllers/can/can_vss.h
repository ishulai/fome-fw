/**
 * @file	can_vss.h
 *
 * @date Apr 19, 2020
 * @author Alex Miculescu, (c) 2020
 */

#pragma once

#include "can.h"

// Configuration sequence step, see config_steps.cpp
void stopCanVss();
void startCanVss(bool isStartup);

void setCanVss(int type);

// Only frames from CAN1 count (wheel speeds, brake status, vehicle speed): the same IDs on another bus are someone
// else's, and are only counted (CanWheelSnapshot::otherBusFrames)
void processCanRxVss(const CANRxFrame& frame, efitick_t nowNt, CanBusIndex bus = CanBusIndex::Bus0);

/*
 * With the MK60e5 (BMW_e90), the wheel speeds (SensorType::WheelSpeed{LF,RF,LR,RR}), and the VehicleSpeed
 * averaged from them, read as:
 *   valid                      the latest wheel speed frame, less than 500 ms old, gave this speed. Zero and
 *                              negative (reverse) speeds are real readings.
 *   UnexpectedCode::Unknown    no wheel speed frame since CAN VSS started
 *   UnexpectedCode::High/Low   the latest wheel speed frame flagged this wheel invalid (a value outside the
 *                              module's range). The other wheels in it are unaffected. VehicleSpeed is invalid
 *                              when any wheel it averages is.
 *   UnexpectedCode::Timeout    no wheel speed frame for 500 ms
 * A malformed frame (too short, too long, remote) changes no value or timestamp, it just counts in
 * getCanVssMalformedFrameCount(). Frames with an extended ID aren't MK60e5 frames, whatever their low bits.
 */

// Brake pedal switch state, if the selected vehicle's CAN bus provides one: the last valid verdict, until 500 ms
// after the frame that carried it. A frame saying the module doesn't know doesn't refresh it.
expected<bool> getCanBrakePedalState();

// What the brake status frames say, for a consumer that has to tell missing brake information apart from the
// module saying it doesn't know
enum class CanBrakeStatus : uint8_t {
	// No brake status frame since CAN VSS started, or the selected vehicle doesn't send one
	NeverReceived,
	// The latest brake status frame, less than 500 ms old, says the brake is off or on
	Off,
	On,
	// The latest brake status frame, less than 500 ms old, says the brake state is unknown (MK60e5: BLS invalid)
	Invalid,
	// The latest brake status frame is 500 ms old or more
	Timeout,
	// The latest brake status frame, less than 500 ms old, says the brake light switch is off but no wheel pressure
	// is valid (MK60e5 BrakeApplied 3): a brake applied hard enough to show only in the pressures wouldn't be seen.
	// getCanBrakePedalState() reads it as off, as before.
	OffWithoutPressure,
};

CanBrakeStatus getCanBrakeStatus();

// Whether CAN VSS is running for a vehicle whose bus carries a brake status frame (BMW E8x/E9x, MK 100 UHP). With
// no brake switch wired, that frame is then the brake input (see Engine::updateSwitchInputs()).
bool canVssProvidesBrakeStatus();

// How many frames with one of the selected vehicle's IDs were ignored as malformed
uint32_t getCanVssMalformedFrameCount();

// The latest wheel speed frame and brake status frame as the receive thread published them, for a consumer that
// mustn't mix readings from different frames (traction control). The wheel sensors are written one at a time, so a
// reader that preempts the receive thread between them sees some wheels from the new frame and some from the old
// one. This is published, and copied, in one piece.
struct CanWheelSnapshot {
	// What decodes the frames. sourceGeneration changes whenever CAN VSS (re)starts or any of these change: nothing
	// below then continues from what came before.
	uint32_t sourceGeneration = 0;
	can_vss_nbc_e source = BMW_e46;
	WssToVssMode wssToVss = WssToVssMode::None;
	float scaling = 0;

	// Wheel speed frames decoded since the start (0: none yet), when the latest came, and its wheels LF RF LR RR,
	// scaled. A wheel the frame flagged invalid has the error code.
	uint32_t wheelFrames = 0;
	efitick_t wheelNt = 0;
	SensorResult wheels[4] = {unexpected, unexpected, unexpected, unexpected};
	// Wheel speed frames since the start that flagged any wheel invalid
	uint32_t invalidWheelFrames = 0;
	// Separate from decoder errors. Preserve TC observations even if a good frame follows before the fast loop.
	uint32_t implausibleFrames = 0;
	uint32_t lowSpeedFrames = 0;
	// See getCanVssMalformedFrameCount()
	uint32_t malformedFrames = 0;
	// A malformed source frame invalidates stationary evidence until both streams refresh.
	bool wheelSinceFault = false;
	bool brakeSinceFault = false;

	// Brake status frames since the start (0: none yet), when the latest came and what it said, and how many since
	// the start said anything but Off
	uint32_t brakeFrames = 0;
	efitick_t brakeNt = 0;
	CanBrakeStatus brake = CanBrakeStatus::NeverReceived;
	uint32_t notOffBrakeFrames = 0;
	// Frames with one of the selected vehicle's IDs that came on a bus other than CAN1, ignored
	uint32_t otherBusFrames = 0;

	// Changes with every wheel speed fault (a wheel flagged invalid, a malformed frame), whether or not a consumer saw
	// the frame. A change of source is sourceGeneration, separately.
	uint32_t faultEvidence() const {
		return invalidWheelFrames + malformedFrames;
	}
};

// false when CAN VSS isn't running, or the selected vehicle doesn't send wheel speeds
bool getCanWheelSnapshot(CanWheelSnapshot& out);

// Whether the wheel speed sensors are CAN VSS's own (it registered them), whatever decoder is selected now. When they
// are and getCanWheelSnapshot() has nothing (a decoder without wheel speeds, or CAN VSS switched off but not stopped
// yet), what they hold came from a source that is no longer selected.
bool canVssOwnsWheelSensors();
