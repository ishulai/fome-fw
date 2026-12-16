/*
 * @file spark_logic.cpp
 *
 * @date Sep 15, 2016
 * @author Andrey Belomutskiy, (c) 2012-2020
 */

#include "pch.h"

#include "spark_logic.h"

#include "event_queue.h"

#include "knock_logic.h"

#if EFI_ENGINE_CONTROL

/**
 * @param cylinderIndex from 0 to cylinderCount, not cylinder number
 */
static int getIgnitionPinForIndex(int cylinderIndex, ignition_mode_e ignitionMode) {
	switch (ignitionMode) {
		case IM_ONE_COIL:
			return 0;
		case IM_WASTED_SPARK: {
			if (engine->engineState.cylinderCount == 1) {
				// we do not want to divide by zero
				return 0;
			}
			return cylinderIndex % (engine->engineState.cylinderCount / 2);
		}
		case IM_INDIVIDUAL_COILS:
			return cylinderIndex;
		case IM_TWO_COILS:
			return cylinderIndex % 2;

		default:
			firmwareError(
					ObdCode::CUSTOM_OBD_IGNITION_MODE,
					"Invalid ignition mode getIgnitionPinForIndex(): %d",
					engineConfiguration->ignitionMode);
			return 0;
	}
}

angle_t OneCylinder::getSparkAngle(angle_t lateAdjustment) const {
	// Compute the final ignition timing including all "late" adjustments
	angle_t finalIgnitionTiming = m_timingAdvance + lateAdjustment;

	// 10 ATDC ends up as 710, convert it to -10 so we can log and clamp correctly
	if (finalIgnitionTiming > 360) {
		finalIgnitionTiming -= 720;
	}

	// Clamp the final ignition timing to the configured limits
	// finalIgnitionTiming is deg BTDC
	// minimumIgnitionTiming limits maximium retard
	// maximumIgnitionTiming limits maximum advance
	finalIgnitionTiming = std::clamp<float>(
			finalIgnitionTiming,
			engineConfiguration->minimumIgnitionTiming,
			engineConfiguration->maximumIgnitionTiming);

	engine->outputChannels.ignitionAdvanceCyl[m_cylinderNumber] = finalIgnitionTiming;

	return
			// Negate because timing *before* TDC, and we schedule *after* TDC
			-finalIgnitionTiming
			// Offset by this cylinder's position in the cycle
			+ getAngleOffset();
}

uint16_t IgnitionEvent::calculateIgnitionOutputMask() const {
	const int index = getIgnitionPinForIndex(cylinderIndex, m_ignitionMode);
	const int coilIndex = getCylinderNumberAtIndex(index);

	uint16_t outputsMask = 1 << coilIndex;

	// If wasted spark, find the paired coil in addition to "main" output for this cylinder.
	// Skip in pairedOddFireWastedSpark mode: a single physical coil is shared between companion cylinders, so only the
	// first-half (lower firing-order index) cylinder slot gets a pin assigned and we drive only that one OutputPin from
	// both events.
	if (m_ignitionMode == IM_WASTED_SPARK && !engineConfiguration->pairedOddFireWastedSpark) {
		int secondIndex = index + engine->engineState.cylinderCount / 2;
		int secondCoilIndex = getCylinderNumberAtIndex(secondIndex);
		outputsMask |= 1 << secondCoilIndex;
	}

	return outputsMask;
}

angle_t IgnitionEvent::calculateSparkAngle() const {
	angle_t sparkAngle = engine->cylinders[cylinderNumber].getSparkAngle(
			// Pull any extra timing for knock retard
			-engine->module<KnockController>()->getKnockRetard());

	efiAssert(ObdCode::CUSTOM_SPARK_ANGLE_1, !std::isnan(sparkAngle), "sparkAngle#1", 0);
	wrapAngle(sparkAngle, "findAngle#2", ObdCode::CUSTOM_ERR_6550);

	return sparkAngle;
}

static void prepareCylinderIgnitionSchedule(angle_t dwellAngleDuration, floatms_t sparkDwell, IgnitionEvent& event) {
	// todo: clean up this implementation? does not look too nice as is.

	const int realCylinderNumber = getCylinderNumberAtIndex(event.cylinderIndex);

	// let's save planned duration so that we can later compare it with reality
	event.sparkDwell = sparkDwell;

	// Stash which cylinder we're scheduling so that knock sensing knows which
	// cylinder just fired
	event.cylinderNumber = realCylinderNumber;

	auto sparkAngle = event.calculateSparkAngle();

	auto ignitionMode = getCurrentIgnitionMode();

	// On an odd cylinder (or odd fire) wasted spark engine, map outputs as if in sequential.
	// During actual scheduling, the events just get scheduled every 360 deg instead
	// of every 720 deg.
	if (ignitionMode == IM_WASTED_SPARK && engine->engineState.useOddFireWastedSpark) {
		ignitionMode = IM_INDIVIDUAL_COILS;
	}

	angle_t dwellStartAngle = sparkAngle - dwellAngleDuration;
	efiAssertVoid(ObdCode::CUSTOM_ERR_6590, !std::isnan(dwellStartAngle), "findAngle#5");

	assertAngleRange(dwellStartAngle, "findAngle dwellStartAngle", ObdCode::CUSTOM_ERR_6550);
	wrapAngle(dwellStartAngle, "findAngle#7", ObdCode::CUSTOM_ERR_6550);

	event.m_ignitionMode = ignitionMode;
	event.dwellAngle = dwellStartAngle;

	engine->outputChannels.currentIgnitionMode = static_cast<uint8_t>(ignitionMode);
}

using PulseState = SparkPulse::State;

static void beginPulse(SparkPulse& pulse, IgnitionContext& ctx, efitick_t deadline) {
	// A callback is valid only for this use of the slot. All records are
	// retired synchronously before reuse, including before generation wrap.
	ctx.generation = (pulse.generation + 1) & 0x3fff;
	pulse.generation = ctx.generation;
	pulse.mask = ctx.outputsMask;
	pulse.deadline = deadline;
	pulse.state = PulseState::Pending;
}

static bool matches(const SparkPulse& pulse, IgnitionContext ctx) {
	return pulse.state != PulseState::Idle && pulse.generation == ctx.generation && pulse.mask == ctx.outputsMask;
}

static void retirePulse(SparkPulse& pulse, scheduling_s& release, uint16_t& owners, IgnitionOutputPin* pins) {
	if (pulse.state == PulseState::Charging) {
		forEachSetBit(pulse.mask, [pins](size_t idx) { pins[idx].setLow(); });
		owners &= ~pulse.mask;
	}
	pulse.state = PulseState::Idle;
	engine->scheduler.cancel(&pulse.charge);
	engine->scheduler.cancel(&release);
}

static void retirePrimary(IgnitionEvent& event) {
	retirePulse(event.primary, event.sparkEvent.scheduling, engine->ignitionEvents.chargedMask, enginePins.coils);
	engine->module<TriggerScheduler>()->unschedule(&event.sparkEvent);
}

static void retireTrailing(IgnitionEvent& event) {
	retirePulse(event.trailing, event.trailingSparkFire, engine->ignitionEvents.trailingMask, enginePins.trailingCoils);
}

void IgnitionEventList::discardPhase() {
	chibios_rt::CriticalSectionLocker csl;
	isReady = false;
	for (auto& event : elements) {
		// No new edges from an old plan except to discharge an owned coil.
		event.sparksRemaining = 0;
		if (event.trailing.state != PulseState::Idle && event.trailing.state != PulseState::Charging) {
			retireTrailing(event);
		}

		auto& pulse = event.primary;
		if (pulse.state == PulseState::Idle) {
			continue;
		}
		if (pulse.state != PulseState::Charging) {
			retirePrimary(event);
			continue;
		}

		event.finishingOldPlan = true;
		// Keep an existing absolute release (including an underdwell retry).
		// A queued angle must not be interpreted in a different phase after
		// resync. Convert it using the pre-error tooth clock, never the bad
		// edge or a new RPM estimate. The cutoff stays armed in either case.
		auto& scheduler = engine->module<TriggerScheduler>();
		if (scheduler->unschedule(&event.sparkEvent)) {
			auto predicted = scheduler->predictRelease(event.sparkEvent, pulse.deadline);
			if (predicted > getTimeNowNt() && predicted < pulse.deadline) {
				engine->scheduler.schedule("finish spark", &event.sparkEvent.scheduling, predicted, event.sparkEvent.action);
			}
		}
	}
}

void IgnitionEventList::invalidate(uint16_t primary, uint16_t trailing) {
	chibios_rt::CriticalSectionLocker csl;
	isReady = false;
	for (auto& event : elements) {
		if (event.primary.state != PulseState::Idle && (event.primary.mask & primary)) {
			retirePrimary(event);
		}
		if (event.trailing.state != PulseState::Idle && (event.trailing.mask & trailing)) {
			retireTrailing(event);
		}
	}
}

// The timer executor may dispatch synchronously, even inside schedule().
// Never publish HIGH unless the independent release was accepted and is
// still in the future. A companion cannot reset another pulse's dwell.
static bool armCutoff(SparkPulse& pulse, IgnitionContext ctx, uint16_t& owners, void (*release)(IgnitionContext)) {
	if (!engineConfiguration->isIgnitionEnabled || !getLimpManager()->allowIgnition() ||
		(owners & pulse.mask) || getTimeNowNt() >= pulse.deadline) {
		return false;
	}

	ctx.isOverdwellProtect = true;
	if (!engine->scheduler.schedule("overdwell", &pulse.charge, pulse.deadline, {release, ctx}) ||
		!matches(pulse, ctx) || getTimeNowNt() >= pulse.deadline || (owners & pulse.mask)) {
		return false;
	}

	owners |= pulse.mask;
	pulse.state = PulseState::Charging;
	return true;
}

static void fireTrailingSpark(IgnitionContext ctx) {
	chibios_rt::CriticalSectionLocker csl;
	auto& event = engine->ignitionEvents.elements[ctx.eventIndex];
	if (matches(event.trailing, ctx)) {
		if (ctx.isOverdwellProtect && event.trailing.state == PulseState::Charging) {
			engine->outputChannels.overdwellSparkCounter++;
		}
		retireTrailing(event);
	}
}

static void chargeTrailingSpark(IgnitionContext ctx) {
	chibios_rt::CriticalSectionLocker csl;
	auto& event = engine->ignitionEvents.elements[ctx.eventIndex];
	auto& pulse = event.trailing;
	if (!matches(pulse, ctx) || pulse.state != PulseState::Pending) {
		return;
	}
	if (!engineConfiguration->enableTrailingSparks ||
		!armCutoff(pulse, ctx, engine->ignitionEvents.trailingMask, fireTrailingSpark)) {
		if (matches(pulse, ctx)) {
			retireTrailing(event);
		}
		return;
	}
	forEachSetBit(ctx.outputsMask, [](size_t idx) { enginePins.trailingCoils[idx].setHigh(); });
}

static void startTrailing(IgnitionEvent& event, IgnitionContext ctx, efitick_t now) {
	// One delayed copy of the main pulse, even when multispark is enabled.
	// Freeze the offset for both edges so RPM slew cannot reverse them.
	event.trailingDelay = -1;
	if (!engineConfiguration->enableTrailingSparks || event.trailing.state != PulseState::Idle) {
		return;
	}
	auto start = getTimeAfterAngle(now, engine->engineState.trailingSparkAngle);
	if (start < now) {
		return;
	}
	event.trailingDelay = start - now;
	ctx.outputsMask = 1u << event.cylinderNumber;
	beginPulse(event.trailing, ctx, event.primary.deadline + event.trailingDelay);
	if (!engine->scheduler.schedule("trailing", &event.trailing.charge, start, {chargeTrailingSpark, ctx})) {
		retireTrailing(event);
	}
}

static void finishTrailing(IgnitionEvent& event, IgnitionContext ctx, efitick_t now) {
	if (event.trailingDelay < 0 || event.trailing.state == PulseState::Idle) {
		return;
	}
	ctx.generation = event.trailing.generation;
	ctx.outputsMask = event.trailing.mask;
	ctx.isOverdwellProtect = false;
	if (!engine->scheduler.schedule("trailing fire", &event.trailingSparkFire, now + event.trailingDelay,
									{fireTrailingSpark, ctx})) {
		retireTrailing(event);
	}
}

static bool scheduleCharge(IgnitionEvent& event, IgnitionContext& ctx, efitick_t start, float dwellMs) {
	if (!std::isfinite(dwellMs) || dwellMs <= 0 || MSF2NT(1.5f * dwellMs) >= static_cast<float>(UINT32_MAX)) {
		return false;
	}

	// Use the live dwell for protection, even if the prepared dwell was
	// longer. Neither tooth arrival nor minimum dwell may extend this time.
	auto deadline = start + (uint32_t)MSF2NT(1.5f * dwellMs);
	if (deadline <= getTimeNowNt()) {
		return false;
	}

	beginPulse(event.primary, ctx, deadline);
	if (!engine->scheduler.schedule("dwell", &event.primary.charge, start, {turnSparkPinHigh, ctx})) {
		retirePrimary(event);
		return false;
	}
	return matches(event.primary, ctx);
}

void fireSparkAndPrepareNextSchedule(IgnitionContext ctx) {
	chibios_rt::CriticalSectionLocker csl;
	auto& event = engine->ignitionEvents.elements[ctx.eventIndex];
	auto& pulse = event.primary;
	if (!matches(pulse, ctx)) {
		return;
	}

	if (pulse.state != PulseState::Charging) {
		if (ctx.isOverdwellProtect || !pulse.charge.action) {
			retirePrimary(event);
		} else {
			// Recalculated advance, equal deadlines, or a tooth arriving
			// early. Defer the request to HIGH. No previous timer is valid.
			pulse.state = PulseState::EarlyRelease;
		}
		return;
	}

	efitick_t nowNt = getTimeNowNt();
	float actualDwellMs = event.actualDwellTimer.getElapsedSeconds(nowNt) * 1e3;
	float minDwell = 0.8f * event.intendedDwell;
	if (!ctx.isOverdwellProtect && nowNt < pulse.deadline && actualDwellMs < minDwell) {
		event.sparksRemaining = 0;
		float extraTimeUs = std::max(10.0f, (minDwell - actualDwellMs) * 1e3f);
		// If the minimum cannot be reached in time, let the cutoff win.
		if (USF2NT(extraTimeUs) < static_cast<float>(UINT32_MAX)) {
			efitick_t retry = nowNt + (uint32_t)USF2NT(extraTimeUs);
			if (retry < pulse.deadline) {
				engine->scheduler.schedule("firing", &event.sparkEvent.scheduling, retry,
										   {fireSparkAndPrepareNextSchedule, ctx});
			}
		}
		return;
	}

	retirePrimary(event);
	if (ctx.isOverdwellProtect) {
		engine->outputChannels.overdwellSparkCounter++;
	}
#if EFI_UNIT_TEST
	if (engine->onIgnitionEvent) {
		engine->onIgnitionEvent(ctx, false);
	}
#endif
#if EFI_TUNER_STUDIO
	engine->outputChannels.dwellAccuracyRatio = actualDwellMs / event.intendedDwell;
#endif
	if (!ctx.isExtraSpark) {
		finishTrailing(event, ctx, nowNt);
	}
	if (event.finishingOldPlan) {
		// Recovery owns the next plan. Do not open a knock window, launch
		// another spark, or overwrite a plan prepared after resync.
		return;
	}

	angle_t dwellAngleDuration = engine->ignitionState.dwellAngle;
	floatms_t sparkDwell = engine->ignitionState.getDwell();
	if (!std::isfinite(dwellAngleDuration) || !std::isfinite(sparkDwell)) {
		return;
	}

	bool scheduled = false;
	if (event.sparksRemaining && !ctx.isOverdwellProtect && nowNt < pulse.deadline && getLimpManager()->allowIgnition()) {
		event.sparksRemaining--;
		ctx.isExtraSpark = true;
		const auto& extra = engine->engineState.multispark;
		efitick_t start = nowNt + extra.delay;
		event.intendedDwell = extra.dwellMs;
		if (scheduleCharge(event, ctx, start, extra.dwellMs)) {
			scheduled = engine->scheduler.schedule("firing", &event.sparkEvent.scheduling, start + extra.dwell,
												   {fireSparkAndPrepareNextSchedule, ctx});
			if (!scheduled && matches(event.primary, ctx)) {
				retirePrimary(event);
			}
		}
	}
	if (!scheduled) {
		prepareCylinderIgnitionSchedule(dwellAngleDuration, sparkDwell, event);
	}
	engine->onSparkFireKnockSense(event.cylinderNumber);
}

void turnSparkPinHigh(IgnitionContext ctx) {
	chibios_rt::CriticalSectionLocker csl;
	auto& event = engine->ignitionEvents.elements[ctx.eventIndex];
	auto& pulse = event.primary;
	if (!matches(pulse, ctx) || pulse.state == PulseState::Charging) {
		return;
	}

	bool early = pulse.state == PulseState::EarlyRelease;
	if (!armCutoff(pulse, ctx, engine->ignitionEvents.chargedMask, fireSparkAndPrepareNextSchedule)) {
		if (matches(pulse, ctx)) {
			retirePrimary(event);
		}
		return;
	}

	efitick_t nowNt = getTimeNowNt();
	event.actualDwellTimer.reset(nowNt);
	forEachSetBit(ctx.outputsMask, [](size_t idx) { enginePins.coils[idx].setHigh(); });

#if EFI_UNIT_TEST
	if (engine->onIgnitionEvent) {
		engine->onIgnitionEvent(ctx, true);
	}
#endif
	if (!ctx.isExtraSpark) {
		startTrailing(event, ctx, nowNt);
	}
	if (early) {
		fireSparkAndPrepareNextSchedule(ctx);
	}
}

static void scheduleSparkEvent(
		bool limitedSpark,
		IgnitionEvent& event,
		float dwellMs,
		EngPhase dwellAngle,
		EngPhase sparkAngle,
		const EnginePhaseInfo& phase) {
	float angleOffset = dwellAngle - phase.currentEngPhase;
	if (angleOffset < 0) {
		angleOffset += engine->engineState.engineCycle;
	}

	chibios_rt::CriticalSectionLocker csl;
	// A cancelled pending HIGH has no cutoff and no owner. Do not let
	// its angle entry or a consumed early release block the next cycle.
	if ((event.primary.state == PulseState::Pending || event.primary.state == PulseState::EarlyRelease) &&
		!event.primary.charge.action) {
		retirePrimary(event);
	}
	if (event.primary.state != PulseState::Idle || !engine->ignitionEvents.isReady) {
		return;
	}

	engine->engineState.sparkCounter++;
	event.wasSparkLimited = limitedSpark;
	if (limitedSpark || !std::isfinite(event.sparkDwell) || event.sparkDwell <= 0) {
		// No unowned LOW, stale dwell report, or knock window on a cut.
		prepareCylinderIgnitionSchedule(engine->ignitionState.dwellAngle, dwellMs, event);
		return;
	}

	IgnitionContext ctx;
	ctx.outputsMask = event.calculateIgnitionOutputMask();
	ctx.eventIndex = event.cylinderIndex;
	event.sparksRemaining = engine->engineState.multispark.count;
	event.intendedDwell = event.sparkDwell;
	event.finishingOldPlan = false;
	if (scheduleCharge(event, ctx, getTimeAfterAngle(phase.timestamp, angleOffset), dwellMs)) {
		engine->module<TriggerScheduler>()->scheduleOrQueue(
				&event.sparkEvent, sparkAngle, {fireSparkAndPrepareNextSchedule, ctx}, phase);
	}
}

void initializeIgnitionActions() {
	IgnitionEventList& list = engine->ignitionEvents;
	angle_t dwellAngle = engine->ignitionState.dwellAngle;
	floatms_t sparkDwell = engine->ignitionState.getDwell();
	if (std::isnan(engine->cylinders[0].getIgnitionTimingBtdc()) || std::isnan(dwellAngle)) {
		// error should already be reported
		// need to invalidate previous ignition schedule
		list.isReady = false;
		return;
	}

	for (size_t cylinderIndex = 0; cylinderIndex < engine->engineState.cylinderCount; cylinderIndex++) {
		list.elements[cylinderIndex].cylinderIndex = cylinderIndex;
		prepareCylinderIgnitionSchedule(dwellAngle, sparkDwell, list.elements[cylinderIndex]);
	}
	list.isReady = true;
}

static void prepareIgnitionSchedule() {
	ScopePerf perf(PE::PrepareIgnitionSchedule);

	operation_mode_e operationMode = getEngineRotationState()->getOperationMode();
	float maxAllowedDwellAngle = (int)(getEngineCycle(operationMode) / 2); // the cast is about making Coverity happy

	if (getCurrentIgnitionMode() == IM_ONE_COIL) {
		maxAllowedDwellAngle = getEngineCycle(operationMode) / engine->engineState.cylinderCount / 1.1;
	}

	if (engine->ignitionState.dwellAngle == 0) {
		warning(ObdCode::CUSTOM_ZERO_DWELL, "dwell is zero?");
	}
	if (engine->ignitionState.dwellAngle > maxAllowedDwellAngle) {
		warning(ObdCode::CUSTOM_DWELL_TOO_LONG, "dwell angle too long: %.2f", engine->ignitionState.dwellAngle);
	}

	// todo: add some check for dwell overflow? like 4 times 6 ms while engine cycle is less then that

	initializeIgnitionActions();
}

void onTriggerEventSparkLogic(const EnginePhaseInfo& phase) {
	ScopePerf perf(PE::OnTriggerEventSparkLogic);

	if (!engineConfiguration->isIgnitionEnabled) {
		return;
	}

	bool limitedSpark = !getLimpManager()->allowIgnition().value;

	const floatms_t dwellMs = engine->ignitionState.getDwell();
	if (!std::isfinite(dwellMs) || dwellMs <= 0) {
		warning(ObdCode::CUSTOM_DWELL, "invalid dwell to handle: %.2f", dwellMs);
		return;
	}

	if (!engine->ignitionEvents.isReady) {
		prepareIgnitionSchedule();
	}

	/**
	 * Ignition schedule is defined once per revolution
	 * See initializeIgnitionActions()
	 */

	// Only apply odd cylinder count wasted logic if:
	// - odd cyl count
	// - current mode is wasted spark
	// - four stroke
	bool enableOddCylinderWastedSpark =
			engine->engineState.useOddFireWastedSpark && getCurrentIgnitionMode() == IM_WASTED_SPARK;

	if (engine->ignitionEvents.isReady) {
		for (size_t i = 0; i < engine->engineState.cylinderCount; i++) {
			auto& event = engine->ignitionEvents.elements[i];

			angle_t dwellAngle = event.dwellAngle;

			angle_t sparkAngleAdjust = 0;

			bool isOddCylWastedEvent = false;
			if (enableOddCylinderWastedSpark) {
				auto dwellAngleWastedEvent = dwellAngle + 360;
				if (dwellAngleWastedEvent > 720) {
					dwellAngleWastedEvent -= 720;
				}

				// Check whether this event hits 360 degrees out from now (ie, wasted spark),
				// and if so, twiddle the dwell and spark angles so it happens now instead
				isOddCylWastedEvent = isPhaseInRange(EngPhase{dwellAngleWastedEvent}, phase);

				if (isOddCylWastedEvent) {
					dwellAngle = dwellAngleWastedEvent;

					sparkAngleAdjust = 360;
				}
			}

			if (!isOddCylWastedEvent && !isPhaseInRange(EngPhase{dwellAngle}, phase)) {
				continue;
			}

			angle_t sparkAngle = sparkAngleAdjust + event.calculateSparkAngle();
			if (sparkAngle > 720) {
				sparkAngle -= 720;
			}
			if (std::isnan(sparkAngle)) {
				warning(ObdCode::CUSTOM_ADVANCE_SPARK, "NaN advance");
				continue;
			}

#if EFI_LAUNCH_CONTROL
			if (engine->softSparkLimiter.shouldSkip()) {
				continue;
			}

			if (engine->torqueReductionSparkLimiter.shouldSkip()) {
				continue;
			}
#endif // EFI_LAUNCH_CONTROL

#if EFI_ANTILAG_SYSTEM && EFI_LAUNCH_CONTROL
			if (engine->ALSsoftSparkLimiter.shouldSkip()) {
				continue;
			}
			auto ALSSkipRatio = engineConfiguration->ALSSkipRatio;
			engine->ALSsoftSparkLimiter.setTargetSkipRatio(ALSSkipRatio);
#endif // EFI_ANTILAG_SYSTEM

			scheduleSparkEvent(limitedSpark, event, dwellMs, {dwellAngle}, {sparkAngle}, phase);
		}
	}
}

/**
 * Number of sparks per physical coil
 * @see getNumberOfInjections
 */
int getNumberOfSparks(ignition_mode_e mode) {
	switch (mode) {
		case IM_ONE_COIL:
			return engine->engineState.cylinderCount;
		case IM_TWO_COILS:
			return engine->engineState.cylinderCount / 2;
		case IM_INDIVIDUAL_COILS:
			return 1;
		case IM_WASTED_SPARK:
			return 2;
		default:
			firmwareError(ObdCode::CUSTOM_ERR_IGNITION_MODE, "Unexpected ignition_mode_e %d", mode);
			return 1;
	}
}

/**
 * @see getInjectorDutyCycle
 */
percent_t getCoilDutyCycle(float rpm) {
	floatms_t totalPerCycle = engine->ignitionState.getDwell() * getNumberOfSparks(getCurrentIgnitionMode());
	floatms_t engineCycleDuration =
			getCrankshaftRevolutionTimeMs(rpm) * (getEngineRotationState()->getOperationMode() == TWO_STROKE ? 1 : 2);
	return 100 * totalPerCycle / engineCycleDuration;
}

#endif // EFI_ENGINE_CONTROL
