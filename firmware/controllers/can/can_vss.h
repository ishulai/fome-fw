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

void processCanRxVss(const CANRxFrame& frame, efitick_t nowNt);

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
};

CanBrakeStatus getCanBrakeStatus();

// How many frames with one of the selected vehicle's IDs were ignored as malformed
uint32_t getCanVssMalformedFrameCount();
