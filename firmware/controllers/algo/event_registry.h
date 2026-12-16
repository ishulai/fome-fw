/**
 * @file	event_registry.h
 *
 * @date Nov 27, 2013
 * @author Andrey Belomutskiy, (c) 2012-2020
 */

#pragma once

#include "global.h"
#include "efi_gpio.h"
#include "scheduler.h"
#include "trigger_structure.h"

struct AngleBasedEvent {
	scheduling_s scheduling;
	action_s action;
	/**
	 * Trigger-based scheduler maintains a linked list of all pending tooth-based events.
	 */
	AngleBasedEvent* next = nullptr;

	TrgPhase eventPhase;
	bool ignitionRelease = false;

	void setAngle(EngPhase angle);

	bool shouldSchedule(const EnginePhaseInfo& phase) const;
	float getAngleFromNow(const EnginePhaseInfo& phase) const;
};

#define MAX_OUTPUTS_FOR_IGNITION 2

// A slot can have one primary and one delayed trailing pulse in flight.
// The charge record is free at callback entry. Reuse it for a hard release
// before setting any pin HIGH, independent of the angle-based release.
struct SparkPulse {
	enum class State : uint8_t { Idle, Pending, EarlyRelease, Charging };
	State state = State::Idle;
	uint16_t generation = 0;
	// A retargeted normal release cannot invalidate the hard deadline.
	uint16_t cutoffGeneration = 0;
	uint16_t mask = 0;
	efitick_t deadline;
	scheduling_s charge;
};

class IgnitionEvent {
public:
	uint16_t calculateIgnitionOutputMask() const;

	angle_t calculateSparkAngle() const;
	angle_t unwrappedTarget(bool* clamped = nullptr) const;

	SparkPulse primary;
	AngleBasedEvent sparkEvent;
	bool finishingOldPlan = false;

	SparkPulse trailing;
	efidur_t trailingDelay;
	float requestedDwell = 0;
	float intendedDwell = 0;
	uint8_t sparksRemaining = 0;
	scheduling_s trailingSparkFire;

	floatms_t sparkDwell = 0;
	float dwellAngle = 0;
	float preparedDuration = 0;
	float preparedTarget = 0;

	// For a firing slot, the same mechanical passage can straddle angle
	// zero. Nominal TDC is independent of the timing or dwell command.
	uint32_t passage = 0;
	uint32_t mechanicalTdc = 0;
	uint32_t consumedTdc = 0;
	uint16_t consumedMask = 0;
	bool waitingForTooth = false;
	float target = 0;

	// this timer allows us to measure actual dwell time
	Timer actualDwellTimer;

	/**
	 * [0, cylindersCount)
	 */
	int cylinderIndex = 0;
	char* name = nullptr;

	int8_t cylinderNumber = 0;

	// Track whether coil charge was intentionally skipped (spark limiter)
	bool wasSparkLimited = false;

	ignition_mode_e m_ignitionMode = IM_INDIVIDUAL_COILS;
};

class IgnitionEventList {
public:
	/**
	 * ignition events, per cylinder
	 */
	IgnitionEvent elements[MAX_CYLINDER_COUNT];
	uint16_t chargedMask = 0;
	uint16_t trailingMask = 0;
	bool isReady = false;
	uint16_t tracking = 0;
	// Uncommitted slots whose live HIGH was still ahead. A prior
	// observation is valid only on the next contiguous tooth.
	uint16_t futureStarts = 0;
	uint16_t priorFutureStarts = 0;
	EnginePhaseInfo tooth{};
	float degreeUs = 0;
	uint32_t turn = 0;
	float phaseAdjustment = 0;
	bool haveTooth = false;

	void onTooth(const EnginePhaseInfo& phase);
	void releaseFailed(AngleBasedEvent* timer);
	bool isQuiescent() const;

	// Discard obsolete angle plans while finishing coils already charging.
	void discardPhase();
	// During first assignment, cancel unstarted work but let charged
	// companions finish. Shutdown or removal must also discharge outputs.
	void invalidate(uint16_t primary = UINT16_MAX, uint16_t trailing = UINT16_MAX, bool pendingOnly = false);
};

IgnitionEventList* getIgnitionEvents();
