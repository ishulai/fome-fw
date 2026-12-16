/*
 * @file spark_logic.cpp
 *
 * @date Sep 15, 2016
 * @author Andrey Belomutskiy, (c) 2012-2020
 */

#include "pch.h"

#include "spark_logic.h"

#include "event_queue.h"
#include "flash_interlock.h"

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

void OneCylinder::setIgnitionTimingBtdc(angle_t deg, const TimingAuthority& authority) {
	// Publish the advance and the permission that produced it together.
	chibios_rt::CriticalSectionLocker csl;
	m_timingAdvance = deg;
	m_authority = authority;
}

angle_t OneCylinder::getIgnitionTimingBtdc() const {
	chibios_rt::CriticalSectionLocker csl;
	if (m_authority.sessionRetard && engine->tcSession.generation() != m_authority.generation) {
		return m_timingAdvance + m_authority.sessionRetard;
	}
	if (m_authority.tractionRetard && getTimeNowNt() >= m_authority.expires) {
		return m_timingAdvance + m_authority.tractionRetard;
	}
	return m_timingAdvance;
}

angle_t OneCylinder::getNonTractionTimingBtdc() const {
	chibios_rt::CriticalSectionLocker csl;
	if (m_authority.sessionRetard && engine->tcSession.generation() != m_authority.generation) {
		return m_timingAdvance + m_authority.sessionRetard;
	}
	return m_timingAdvance + m_authority.tractionRetard;
}

angle_t OneCylinder::getSparkAngle(angle_t lateAdjustment, bool* clamped) const {
	// Compute the final ignition timing including all "late" adjustments
	angle_t finalIgnitionTiming = getIgnitionTimingBtdc() + lateAdjustment;

	// 10 ATDC ends up as 710, convert it to -10 so we can log and clamp correctly
	if (finalIgnitionTiming > 360) {
		finalIgnitionTiming -= 720;
	}

	// Clamp the final ignition timing to the configured limits
	// finalIgnitionTiming is deg BTDC
	// minimumIgnitionTiming limits maximium retard
	// maximumIgnitionTiming limits maximum advance
	const auto requested = finalIgnitionTiming;
	finalIgnitionTiming = std::clamp<float>(
			finalIgnitionTiming,
			engineConfiguration->minimumIgnitionTiming,
			engineConfiguration->maximumIgnitionTiming);

	if (clamped) {
		*clamped = finalIgnitionTiming != requested;
	}
	if (std::isfinite(finalIgnitionTiming)) {
		engine->outputChannels.ignitionAdvanceCyl[m_cylinderNumber] = finalIgnitionTiming;
	}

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

angle_t IgnitionEvent::unwrappedTarget(bool* clamped) const {
	return engine->cylinders[cylinderNumber].getSparkAngle(
			// Pull any extra timing for knock retard
			-engine->module<KnockController>()->getKnockRetard(), clamped);
}

angle_t IgnitionEvent::calculateSparkAngle() const {
	angle_t sparkAngle = unwrappedTarget();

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

	event.preparedDuration = dwellAngleDuration;
	event.preparedTarget = event.unwrappedTarget();
	auto sparkAngle = event.preparedTarget;
	wrapAngle(sparkAngle, "findAngle#2", ObdCode::CUSTOM_ERR_6550);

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

// Sticky across samples. Multiple notices can describe a single pulse.
enum SparkLimit : uint8_t {
	Clamped = 1, ShortLead = 2, Minimum = 4, Cutoff = 8,
	InFlightChange = 16, Rejected = 32, PhaseLost = 64, ProtectionAtRisk = 128
};

static void notice(uint8_t reason) {
	auto& log = engine->torqueReductionController;
	log.sparkLimitFlags |= reason;
	++log.sparkLimitCount;
}

static void beginPulse(SparkPulse& pulse, IgnitionContext& ctx, efitick_t deadline) {
	// A callback is valid only for this use of the slot. All records are
	// retired synchronously before reuse, including before generation wrap.
	ctx.generation = (pulse.generation + 1) & 0x3fff;
	pulse.generation = ctx.generation;
	pulse.cutoffGeneration = ctx.generation;
	pulse.mask = ctx.outputsMask;
	pulse.deadline = deadline;
	pulse.state = PulseState::Pending;
}

static bool matches(const SparkPulse& pulse, IgnitionContext ctx) {
	const auto generation = ctx.isOverdwellProtect ? pulse.cutoffGeneration : pulse.generation;
	return pulse.state != PulseState::Idle && generation == ctx.generation && pulse.mask == ctx.outputsMask;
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
	engine->ignitionEvents.tracking &= ~(1u << event.cylinderIndex);
	event.waitingForTooth = false;
	retirePulse(event.primary, event.sparkEvent.scheduling, engine->ignitionEvents.chargedMask, enginePins.coils);
	engine->module<TriggerScheduler>()->unschedule(&event.sparkEvent);
}

static void retireTrailing(IgnitionEvent& event) {
	retirePulse(event.trailing, event.trailingSparkFire, engine->ignitionEvents.trailingMask, enginePins.trailingCoils);
}

bool IgnitionEventList::isQuiescent() const {
	if (chargedMask || trailingMask || tracking) {
		return false;
	}
	for (const auto& event : elements) {
		if (event.primary.state != PulseState::Idle || event.trailing.state != PulseState::Idle ||
			event.primary.charge.action || event.sparkEvent.scheduling.action ||
			event.trailing.charge.action || event.trailingSparkFire.action || event.waitingForTooth) {
			return false;
		}
	}
	return true;
}

void IgnitionEventList::discardPhase() {
	chibios_rt::CriticalSectionLocker csl;
	isReady = false;
	priorFutureStarts = futureStarts = 0;
	tracking = 0;
	for (auto& event : elements) {
		// No new edges from an old plan except to discharge an owned coil.
		event.sparksRemaining = 0;
		event.waitingForTooth = false;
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
		notice(PhaseLost | ProtectionAtRisk);
	}
	// A timer insertion may dispatch another already-due HIGH inline.
	// Finish retiring the entire old phase before the first insertion.
	for (auto& event : elements) {
		auto& pulse = event.primary;
		if (pulse.state != PulseState::Charging) {
			continue;
		}
		// Keep an existing absolute release (including an underdwell retry).
		// A queued angle must not be interpreted in a different phase after
		// resync. Convert it using the pre-error tooth clock, never the bad
		// edge or a new RPM estimate. The cutoff stays armed in either case.
		auto& scheduler = engine->module<TriggerScheduler>();
		if (scheduler->unschedule(&event.sparkEvent)) {
			auto predicted = scheduler->predictRelease(event.sparkEvent, pulse.deadline);
			if (predicted > getTimeNowNt() && predicted < pulse.deadline) {
				if (!engine->scheduler.schedule("finish spark", &event.sparkEvent.scheduling, predicted,
												event.sparkEvent.action)) {
					notice(Rejected);
				}
			}
		}
	}
}

void IgnitionEventList::invalidate(uint16_t primary, uint16_t trailing, bool pendingOnly) {
	chibios_rt::CriticalSectionLocker csl;
	isReady = false;
	priorFutureStarts = futureStarts = 0;
	const bool reset = !pendingOnly && primary == UINT16_MAX && trailing == UINT16_MAX;
	if (reset) {
		haveTooth = false;
	}
	for (auto& event : elements) {
		if (reset) {
			event.consumedMask = 0;
		}
		if (event.waitingForTooth) {
			event.waitingForTooth = false;
			tracking &= ~(1u << event.cylinderIndex);
		}
		// A delayed copy can still be waiting even after the main LOW.
		if (event.trailing.state == PulseState::Pending && (event.primary.mask & primary)) {
			retireTrailing(event);
		}
		if (event.primary.state != PulseState::Idle && (event.primary.mask & primary)) {
			if (pendingOnly && event.primary.state == PulseState::Charging) {
				event.sparksRemaining = 0;
			} else {
				notice(PhaseLost | ProtectionAtRisk);
				retirePrimary(event);
			}
		}
		if (event.trailing.state != PulseState::Idle && (event.trailing.mask & trailing) &&
			(!pendingOnly || event.trailing.state != PulseState::Charging)) {
			retireTrailing(event);
		}
	}
}

// The timer executor may dispatch synchronously, even inside schedule().
// Never publish HIGH unless the independent release was accepted and is
// still in the future. A companion cannot reset another pulse's dwell.
static bool armCutoff(SparkPulse& pulse, IgnitionContext ctx, uint16_t& owners, void (*release)(IgnitionContext)) {
	if (FlashInterlock::busy() || !engineConfiguration->isIgnitionEnabled || !getLimpManager()->allowIgnition() ||
		(owners & pulse.mask) || getTimeNowNt() >= pulse.deadline) {
		notice(Rejected);
		return false;
	}

	ctx.isOverdwellProtect = true;
	if (!engine->scheduler.schedule("overdwell", &pulse.charge, pulse.deadline, {release, ctx}) ||
		!matches(pulse, ctx) || getTimeNowNt() >= pulse.deadline || (owners & pulse.mask) ||
		FlashInterlock::busy() || !engineConfiguration->isIgnitionEnabled || !getLimpManager()->allowIgnition()) {
		notice(Rejected);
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
			notice(Cutoff);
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
	if (FlashInterlock::busy() || !engineConfiguration->enableTrailingSparks ||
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
	const float ticks = USF2NT(engine->rpmCalculator.oneDegreeUs * engine->engineState.trailingSparkAngle);
	if (!(engine->rpmCalculator.oneDegreeUs > 0 && ticks >= 0 && ticks < static_cast<float>(INT32_MAX))) {
		notice(Rejected);
		return;
	}
	auto start = now + static_cast<int32_t>(ticks);
	event.trailingDelay = start - now;
	ctx.outputsMask = 1u << event.cylinderNumber;
	beginPulse(event.trailing, ctx, event.primary.deadline + event.trailingDelay);
	if (!engine->scheduler.schedule("trailing", &event.trailing.charge, start, {chargeTrailingSpark, ctx})) {
		notice(Rejected);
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
		notice(Rejected);
		if (matches(event.trailing, ctx) && event.trailing.state != PulseState::Charging) {
			retireTrailing(event);
		}
	}
}

static bool scheduleCharge(IgnitionEvent& event, IgnitionContext& ctx, efitick_t start, float dwellMs) {
	if (!std::isfinite(dwellMs) || dwellMs <= 0 || MSF2NT(1.5f * dwellMs) >= static_cast<float>(UINT32_MAX)) {
		notice(Rejected);
		return false;
	}

	// Use the live dwell for protection, even if the prepared dwell was
	// longer. Neither tooth arrival nor minimum dwell may extend this time.
	auto deadline = start + (uint32_t)MSF2NT(1.5f * dwellMs);
	if (deadline <= getTimeNowNt()) {
		notice(Rejected);
		return false;
	}

	beginPulse(event.primary, ctx, deadline);
	if (!engine->scheduler.schedule("dwell", &event.primary.charge, start, {turnSparkPinHigh, ctx})) {
		notice(Rejected);
		retirePrimary(event);
		return false;
	}
	return matches(event.primary, ctx);
}

void IgnitionEventList::releaseFailed(AngleBasedEvent* timer) {
	chibios_rt::CriticalSectionLocker csl;
	for (auto& event : elements) {
		if (&event.sparkEvent == timer) {
			notice(Rejected | ProtectionAtRisk);
			event.sparksRemaining = 0;
			if (event.primary.state != PulseState::Charging) {
				retirePrimary(event);
			}
			return;
		}
	}
}

// Unwrapped distance to this specific TDC's spark. In particular, a target
// which moved behind us must not be queued nearly a whole cycle later.
static float distanceToTarget(const IgnitionEvent& event) {
	const auto& list = engine->ignitionEvents;
	const auto turns = static_cast<int32_t>(event.passage - list.turn);
	return event.target + 360.0f * turns - list.tooth.currentEngPhase.angle;
}

static void scheduleRelease(IgnitionEvent& event, IgnitionContext ctx) {
	auto& list = engine->ignitionEvents;
	const auto distance = distanceToTarget(event);
	event.sparkEvent.ignitionRelease = true;
	const auto target = EngPhase{wrapAngleMethod(event.target + 360.0f * static_cast<int32_t>(event.passage - list.turn))};
	const action_s release{fireSparkAndPrepareNextSchedule, ctx};
	if (distance <= 0) {
		event.sparkEvent.setAngle(target);
		if (!engine->scheduler.schedule("late spark", &event.sparkEvent.scheduling, getTimeNowNt(), release)) {
			list.releaseFailed(&event.sparkEvent);
		}
	} else {
		engine->module<TriggerScheduler>()->scheduleOrQueue(&event.sparkEvent, target, release, list.tooth);
	}
}

static void consumePassage(IgnitionEvent& event) {
	event.consumedMask = event.calculateIgnitionOutputMask();
	event.consumedTdc = event.mechanicalTdc;
}

// The prepared angle identifies a firing opportunity, not an immutable
// start time. Choose HIGH and LOW together while both can still move.
static void planPrimary(IgnitionEvent& event, float target, float dwellMs, float preparedOffset = -1) {
	auto& list = engine->ignitionEvents;
	const auto& phase = list.tooth;
	const float clock = list.degreeUs;
	if (event.primary.state != PulseState::Idle || event.waitingForTooth) {
		retirePrimary(event);
	}
	if (FlashInterlock::busy() || !engineConfiguration->isIgnitionEnabled || !getLimpManager()->allowIgnition() ||
		!(clock > 0 && std::isfinite(clock) && dwellMs > 0 && std::isfinite(dwellMs) && std::isfinite(target))) {
		notice(Rejected);
		consumePassage(event);
		return;
	}

	event.target = target;
	event.requestedDwell = dwellMs;
	const auto distance = distanceToTarget(event);
	// A late request for more energy cannot make the elapsed portion of
	// the stroke available again. Retain the previous shorter nominal for
	// this one pulse only if its minimum still fits and the new one does
	// not. Replan BOTH edges so a target beyond the old cutoff from now
	// can still be met. Never extend a deadline on an energized output.
	if (event.sparkDwell > 0 && event.sparkDwell < dwellMs) {
		const float elapsed = std::max(0.0f, NT2USF(getTimeNowNt() - phase.timestamp));
		const float remaining = distance * clock - elapsed;
		if (remaining >= 800 * event.sparkDwell && remaining < 800 * dwellMs) {
			dwellMs = event.sparkDwell;
			notice(ShortLead);
		}
	}
	event.intendedDwell = dwellMs;
	const float dwellUs = dwellMs * 1000;
	// Preserve the prepared HIGH exactly when it gives between minimum and
	// nominal dwell. Allow for float rounding at the nominal boundary.
	float startOffset = distance - dwellUs / clock;
	const float preparedLeadUs = (distance - preparedOffset) * clock;
	if (preparedOffset >= 0 && preparedLeadUs >= 0.8f * dwellUs && preparedLeadUs <= dwellUs + 0.1f) {
		startOffset = preparedOffset;
	}

	float toothWidth = phase.nextEngPhase - phase.currentEngPhase;
	if (toothWidth <= 0) {
		toothWidth += engine->engineState.engineCycle;
	}
	if (startOffset >= toothWidth) {
		// No output, timer or owner until the start is within the current
		// tooth. Later teeth can change both the clock and the command.
		event.waitingForTooth = true;
		list.tracking |= 1u << event.cylinderIndex;
		return;
	}

	if (distance * clock < 0.8f * dwellUs) {
		notice(ShortLead);
	}
	const float ticks = USF2NT(std::max(0.0f, startOffset) * clock);
	if (!(ticks >= 0 && ticks < static_cast<float>(INT32_MAX))) {
		notice(Rejected);
		consumePassage(event);
		return;
	}
	IgnitionContext ctx;
	ctx.outputsMask = event.calculateIgnitionOutputMask();
	ctx.eventIndex = event.cylinderIndex;
	list.tracking |= 1u << event.cylinderIndex;
	// A fresh command observed at the old HIGH callback can move nominal
	// HIGH into the past. Never backdate the new charge in this case.
	efitick_t start = phase.timestamp + static_cast<int32_t>(ticks);
	if (preparedOffset < 0) {
		start = std::max(start, getTimeNowNt());
	}
	if (scheduleCharge(event, ctx, start, dwellMs)) {
		scheduleRelease(event, ctx);
	} else if (event.primary.state == PulseState::Idle && !event.waitingForTooth) {
		list.tracking &= ~(1u << event.cylinderIndex);
	}
}

// Once HIGH, only the normal release may move. Each replacement gets a
// fresh token. No path here can cancel, replace or extend the cutoff.
static void retarget(IgnitionEvent& event, float target) {
	notice(InFlightChange);
	event.target = target;
	engine->module<TriggerScheduler>()->unschedule(&event.sparkEvent);
	engine->scheduler.cancel(&event.sparkEvent.scheduling);
	IgnitionContext ctx;
	ctx.outputsMask = event.primary.mask;
	ctx.eventIndex = event.cylinderIndex;
	ctx.generation = (event.primary.generation + 1) & 0x3fff;
	event.primary.generation = ctx.generation;
	scheduleRelease(event, ctx);
}

static float readTarget(const IgnitionEvent& event) {
	bool clamped;
	const auto target = event.unwrappedTarget(&clamped);
	if (clamped) {
		const auto& cylinder = engine->cylinders[event.cylinderNumber];
		float independent = cylinder.getNonTractionTimingBtdc() - engine->module<KnockController>()->getKnockRetard();
		if (independent > 360) {
			independent -= 720;
		}
		notice(Clamped | (independent < engineConfiguration->minimumIgnitionTiming ? ProtectionAtRisk : 0));
	}
	return target;
}

void IgnitionEventList::onTooth(const EnginePhaseInfo& phase) {
	chibios_rt::CriticalSectionLocker csl;
	const float adjustment = getTriggerCentral()->triggerState.m_phaseAdjustment;
	if (haveTooth) {
		const float shift = adjustment - phaseAdjustment;
		if (!shift && phase.timestamp == tooth.timestamp && phase.currentEngPhase == tooth.currentEngPhase) {
			return;
		}
		// Cam acquisition changes the engine angle without advancing the
		// crank. Count the wrap after removing the change of coordinates.
		const float delta = phase.currentEngPhase - tooth.currentEngPhase - shift;
		const auto turnsPerCycle = engine->engineState.engineCycle > 360 ? 2u : 1u;
		if (delta < 0 || (!delta && tooth.currentEngPhase == tooth.nextEngPhase)) {
			turn += turnsPerCycle;
		} else if (delta >= engine->engineState.engineCycle) {
			turn -= turnsPerCycle;
		}
	}
	const bool contiguous = haveTooth && adjustment == phaseAdjustment && phase.timestamp > tooth.timestamp &&
							phase.currentEngPhase == tooth.nextEngPhase;
	priorFutureStarts = contiguous ? futureStarts : 0;
	futureStarts = 0;
	phaseAdjustment = adjustment;
	haveTooth = true;
	tooth = phase;
	const float previousClock = degreeUs;
	degreeUs = engine->rpmCalculator.oneDegreeUs;
	// An insertion may synchronously finish another tracked event.
	forEachSetBit(tracking, [&](size_t i) {
		if (!(tracking & (1u << i))) {
			return;
		}
		auto& event = elements[i];
		const auto target = readTarget(event);
		if (event.primary.state == PulseState::Charging) {
			if (std::isfinite(target) && target != event.target) {
				retarget(event, target);
			}
		} else if (!event.waitingForTooth && !event.primary.charge.action) {
			retirePrimary(event);
		} else if (event.waitingForTooth || target != event.target || degreeUs != previousClock ||
				   event.requestedDwell != engine->ignitionState.getDwell()) {
			planPrimary(event, target, engine->ignitionState.getDwell());
		}
	});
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
	if (!ctx.isOverdwellProtect && !ctx.isExtraSpark && nowNt < pulse.deadline &&
		(engine->ignitionEvents.tracking & (1u << ctx.eventIndex))) {
		// A request can also arrive between the last tooth and the LOW
		// callback. A later target still gets any remaining time budget.
		const auto target = readTarget(event);
		if (std::isfinite(target) && target != event.target) {
			if (target > event.target) {
				retarget(event, target);
				return;
			}
			notice(InFlightChange);
		}
	}
	// Use the timer's whole microseconds directly. Converting elapsed
	// seconds through milliseconds can round a 40 us deficit below 40,
	// causing an early retry and a second minimum retry interval.
	const float actualDwellUs = event.actualDwellTimer.getElapsedUs(nowNt);
	const float minDwellUs = 800.0f * event.intendedDwell;
	if (!ctx.isOverdwellProtect && nowNt < pulse.deadline && actualDwellUs < minDwellUs) {
		notice(Minimum);
		event.sparksRemaining = 0;
		const float extraTimeUs = std::max(10.0f, std::ceil(minDwellUs - actualDwellUs));
		// If the minimum cannot be reached in time, let the cutoff win.
		if (USF2NT(extraTimeUs) < static_cast<float>(UINT32_MAX)) {
			efitick_t retry = nowNt + (uint32_t)USF2NT(extraTimeUs);
			if (retry < pulse.deadline) {
				if (!engine->scheduler.schedule("firing", &event.sparkEvent.scheduling, retry,
												{fireSparkAndPrepareNextSchedule, ctx})) {
					notice(Rejected | ProtectionAtRisk);
				}
			}
		}
		return;
	}

	retirePrimary(event);
	if (ctx.isOverdwellProtect) {
		notice(Cutoff | ProtectionAtRisk);
		engine->outputChannels.overdwellSparkCounter++;
	}
#if EFI_UNIT_TEST
	if (engine->onIgnitionEvent) {
		engine->onIgnitionEvent(ctx, false);
	}
#endif
#if EFI_TUNER_STUDIO
	engine->outputChannels.dwellAccuracyRatio = actualDwellUs / (1000.0f * event.intendedDwell);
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
				engine->ignitionEvents.releaseFailed(&event.sparkEvent);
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
	if (!ctx.isExtraSpark && (engine->ignitionEvents.tracking & (1u << ctx.eventIndex))) {
		const auto target = readTarget(event);
		const auto dwellMs = engine->ignitionState.getDwell();
		if (target != event.target || dwellMs != event.requestedDwell) {
			planPrimary(event, target, dwellMs);
			return;
		}
	}
	if (!armCutoff(pulse, ctx, engine->ignitionEvents.chargedMask, fireSparkAndPrepareNextSchedule)) {
		if (matches(pulse, ctx)) {
			retirePrimary(event);
		}
		return;
	}

	efitick_t nowNt = getTimeNowNt();
	if (!ctx.isExtraSpark) {
		consumePassage(event);
	}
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

// Locate either an ordinary or an odd-cylinder wasted start. Return the
// offset and the unwrapped turn on which this slot's TDC occurs.
static bool locateStart(
		float start, float duration, float target, bool odd, float& offset, uint32_t& passage) {
	const auto& list = engine->ignitionEvents;
	const auto& phase = list.tooth;
	if (odd) {
		const auto second = start < 360 ? start + 360 : start - 360;
		if (isPhaseInRange(EngPhase{second}, phase)) {
			start = second;
		}
	}
	if (!isPhaseInRange(EngPhase{start}, phase)) {
		return false;
	}
	offset = start - phase.currentEngPhase.angle;
	if (offset < 0) {
		offset += engine->engineState.engineCycle;
	}
	// This difference is a whole multiple of 360, including odd wasted
	// starts and preparations that cross the cycle boundary.
	const float turnOffset = phase.currentEngPhase.angle + offset + duration - target;
	if (!(std::abs(turnOffset) < 3600)) {
		return false;
	}
	passage = list.turn + static_cast<int32_t>(std::round(turnOffset / 360));
	return true;
}

static bool skipSpark() {
#if EFI_LAUNCH_CONTROL
	if (engine->softSparkLimiter.shouldSkip() || engine->torqueReductionSparkLimiter.shouldSkip()) {
		return true;
	}
#if EFI_ANTILAG_SYSTEM
	if (engine->ALSsoftSparkLimiter.shouldSkip()) {
		return true;
	}
	engine->ALSsoftSparkLimiter.setTargetSkipRatio(engineConfiguration->ALSSkipRatio);
#endif
#endif
	return false;
}

static void rememberFutureStart(IgnitionEvent& event, bool observed, bool limitedSpark,
								float latest, float untilLatest) {
	auto& list = engine->ignitionEvents;
	chibios_rt::CriticalSectionLocker csl;
	if (!list.isReady || limitedSpark || FlashInterlock::busy()) {
		return;
	}
	if (!observed) {
		// The same unwrapped TDC is retained until a start is admitted
		// or the observation chain breaks. No timer or output is owned.
		const auto turns = std::round((list.tooth.currentEngPhase.angle + untilLatest - latest) / 360);
		event.passage = list.turn + static_cast<int32_t>(turns);
	}
	list.futureStarts |= 1u << event.cylinderIndex;
}

static void scheduleSparkEvent(bool limitedSpark, IgnitionEvent& event, float dwellMs, bool odd,
							   float duration, float searchWidth) {
	auto& list = engine->ignitionEvents;
	if (event.waitingForTooth || event.primary.state != PulseState::Idle) {
		return;
	}
	float offset;
	uint32_t passage;
	const auto bit = 1u << event.cylinderIndex;
	if (!locateStart(event.dwellAngle, event.preparedDuration, event.preparedTarget, odd, offset, passage)) {
		// A newly advanced target (including TC retirement) may need a
		// start on an earlier tooth. The configured timing range bounds
		// the possible start window. Avoid a live timing calculation on
		// most teeth, especially at high cylinder counts.
		const auto tdc = engine->cylinders[event.cylinderNumber].getAngleOffset();
		const auto latestTarget = tdc - engineConfiguration->minimumIgnitionTiming;
		const auto latest = latestTarget - duration;
		const auto here = list.tooth.currentEngPhase.angle;
		const auto period = odd ? 360.0f : engine->engineState.engineCycle;
		bool observed = list.priorFutureStarts & bit;
		float untilLatest = latest - here;
		if (observed) {
			untilLatest += 360.0f * static_cast<int32_t>(event.passage - list.turn);
			// A shorter dwell may bring the preceding passage back
			// into range. History for its successor cannot cover it.
			if (untilLatest >= period) {
				observed = false;
			}
		}
		if (!observed) {
			untilLatest = wrapAngleMethod(latest - here);
			if (odd && untilLatest >= 360) {
				untilLatest -= 360;
			}
		}
		if (untilLatest > searchWidth) {
			// Even the earliest legal start is still ahead. A change
			// in dwell or speed can move that entire window past us
			// by the next tooth, so retain the same proof of approach.
			rememberFutureStart(event, observed, limitedSpark, latest, untilLatest);
			return;
		}
		const auto liveTarget = event.unwrappedTarget();
		if (!std::isfinite(liveTarget) || duration > engine->engineState.engineCycle) {
			return;
		}
		const auto start = wrapAngleMethod(liveTarget - duration);
		if (!locateStart(start, duration, liveTarget, odd, offset, passage)) {
			// A withdrawal of retard can move nominal HIGH behind the
			// crank between teeth. Only recover a passage seen approaching
			// on the preceding tooth. The first observation after sync,
			// a skipped tooth or a fresh preparation cannot prove that.
			const auto remaining = untilLatest + liveTarget - latestTarget;
			if (remaining > 0) {
				rememberFutureStart(event, observed, limitedSpark, latest, untilLatest);
				return;
			}
			if (!observed) {
				return;
			}
			passage = event.passage;
			offset = 0;
		}
	}

	chibios_rt::CriticalSectionLocker csl;
	if (FlashInterlock::busy() || !list.isReady || event.waitingForTooth || event.primary.state != PulseState::Idle) {
		return;
	}
	list.priorFutureStarts &= ~bit;
	list.futureStarts &= ~bit;

	// A 360-degree cam correction can transfer the very same physical
	// passage to a companion slot. Compare crank TDC and pin membership
	// across slots. Intentional multisparks never enter this admission.
	const auto mask = event.calculateIgnitionOutputMask();
	const float tdc = engine->cylinders[event.cylinderNumber].getAngleOffset() - list.phaseAdjustment;
	const auto mechanicalTdc = passage * (360u * 64u) + static_cast<int32_t>(std::round(tdc * 64));
	for (const auto& previous : list.elements) {
		if ((mask & previous.consumedMask) && previous.consumedTdc == mechanicalTdc) {
			return;
		}
	}
	event.mechanicalTdc = mechanicalTdc;
	event.passage = passage;
	if (skipSpark()) {
		consumePassage(event);
		return;
	}
	engine->engineState.sparkCounter++;
	event.wasSparkLimited = limitedSpark;
	if (limitedSpark || !std::isfinite(event.sparkDwell) || event.sparkDwell <= 0) {
		// A cut consumes the passage even if timing changes before TDC.
		consumePassage(event);
		prepareCylinderIgnitionSchedule(engine->ignitionState.dwellAngle, dwellMs, event);
		return;
	}

	event.sparksRemaining = engine->engineState.multispark.count;
	event.finishingOldPlan = false;
	planPrimary(event, readTarget(event), dwellMs, offset);
}

void initializeIgnitionActions() {
	IgnitionEventList& list = engine->ignitionEvents;
	list.priorFutureStarts = list.futureStarts = 0;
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

	auto& list = engine->ignitionEvents;
	// Normally observed by TriggerScheduler before any timer handoff.
	// Also handle direct ignition dispatch on initial synchronization.
	list.onTooth(phase);
	if (!list.isReady || !(list.degreeUs > 0 && std::isfinite(list.degreeUs))) {
		return;
	}
	const bool odd = engine->engineState.useOddFireWastedSpark && getCurrentIgnitionMode() == IM_WASTED_SPARK;
	const float duration = 1000.0f * dwellMs / list.degreeUs;
	if (!(duration > 0 && std::isfinite(duration) && duration <= engine->engineState.engineCycle)) {
		return;
	}
	float width = phase.nextEngPhase - phase.currentEngPhase;
	if (width <= 0) {
		width += engine->engineState.engineCycle;
	}
	const float searchWidth = width + engineConfiguration->maximumIgnitionTiming -
							  engineConfiguration->minimumIgnitionTiming + 0.001f;
	for (size_t i = 0; i < engine->engineState.cylinderCount; i++) {
		scheduleSparkEvent(limitedSpark, list.elements[i], dwellMs, odd, duration, searchWidth);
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
