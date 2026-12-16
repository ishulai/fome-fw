#include "pch.h"

#include "event_queue.h"

#include "utlist.h"

bool TriggerScheduler::assertNotInList(AngleBasedEvent* head, AngleBasedEvent* element) {
	/* this code is just to validate state, no functional load*/
	decltype(head) current;
	int counter = 0;
	LL_FOREACH2(head, current, next) {
		if (++counter > QUEUE_LENGTH_LIMIT) {
			firmwareError(ObdCode::CUSTOM_ERR_LOOPED_QUEUE, "Looped queue?");
			return false;
		}

		if (current == element) {
			/**
			 * for example, this might happen in case of sudden RPM change if event
			 * was not scheduled by angle but was scheduled by time. In case of scheduling
			 * by time with slow RPM the whole next fast revolution might be within the wait
			 */
			warning(ObdCode::CUSTOM_RE_ADDING_INTO_EXECUTION_QUEUE, "re-adding element into event_queue");
			return true;
		}
	}

	return false;
}

void TriggerScheduler::schedule(AngleBasedEvent* event, EngPhase angle, action_s action) {
	event->setAngle(angle);

	schedule(event, action);
}

static void dispatchAngle(AngleBasedEvent* event, const EnginePhaseInfo& phase, action_s action) {
	if (!event->ignitionRelease) {
		scheduleByAngle(&event->scheduling, phase.timestamp, event->getAngleFromNow(phase), action);
		return;
	}
	const float degreeUs = engine->rpmCalculator.oneDegreeUs;
	const float ticks = USF2NT(degreeUs * event->getAngleFromNow(phase));
	if (degreeUs > 0 && ticks >= 0 && ticks < static_cast<float>(INT32_MAX) &&
		engine->scheduler.schedule("angle", &event->scheduling, phase.timestamp + static_cast<int32_t>(ticks), action)) {
		return;
	}
#if EFI_ENGINE_CONTROL
	engine->ignitionEvents.releaseFailed(event);
#endif
}

/**
 * Schedules 'action' to occur at engine cycle angle 'angle'.
 *
 * @return true if event corresponds to current tooth and was time-based scheduler
 *         false if event was put into queue for scheduling at a later tooth
 */
bool TriggerScheduler::scheduleOrQueue(
		AngleBasedEvent* event, EngPhase angle, action_s action, const EnginePhaseInfo& phase) {
	event->setAngle(angle);

	if (event->shouldSchedule(phase)) {
		// If a previous cycle left this event sitting in the queue, drop it before scheduling by
		// time. Otherwise onEnginePhase would later find the stale entry, cancel the timer we're
		// about to arm, and re-fire whatever stale action the entry still carries.
		unschedule(event);

		// if we're due now, just schedule the event
		dispatchAngle(event, phase, action);

		return true;
	} else {
		// The first scheduling tooth may also be the last before a fault.
		chibios_rt::CriticalSectionLocker csl;
		rememberTooth(phase);
		schedule(event, action);

		return false;
	}
}

void TriggerScheduler::schedule(AngleBasedEvent* event, action_s action) {
	chibios_rt::CriticalSectionLocker csl;
	if (!assertNotInList(m_angleBasedEventsHead, event) && !assertNotInList(m_due, event)) {
		event->action = action;
		// Preserve insertion order across the tooth-to-time handoff.
		LL_APPEND2(m_angleBasedEventsHead, event, next);
	}
}

bool TriggerScheduler::unschedule(AngleBasedEvent* event) {
	chibios_rt::CriticalSectionLocker csl;
	auto remove = [event](AngleBasedEvent*& head) {
		for (auto** link = &head; *link; link = &(*link)->next) {
			if (*link == event) {
				*link = event->next;
				event->next = nullptr;
				return true;
			}
		}
		return false;
	};
	return remove(m_angleBasedEventsHead) || remove(m_due);
}

// Snapshot once per tooth with a pending angle. Conversion is only
// needed on a phase fault, never per cylinder on the normal path.
void TriggerScheduler::rememberTooth(const EnginePhaseInfo& phase) {
	m_lastPhase = phase;
	m_lastDegreeUs = engine->rpmCalculator.oneDegreeUs;
}

efitick_t TriggerScheduler::predictRelease(const AngleBasedEvent& event, efitick_t limit) const {
	chibios_rt::CriticalSectionLocker csl;
	// A missed angle can wrap almost an entire cycle. Fail closed on
	// invalid clocks and prohibit out-of-range float-to-int conversions.
	float ticks = USF2NT(event.getAngleFromNow(m_lastPhase) * m_lastDegreeUs);
	if (ticks > 0 && ticks < static_cast<float>(INT32_MAX)) {
		return m_lastPhase.timestamp + (int32_t)ticks;
	}
	return limit;
}

void TriggerScheduler::flush() {
	chibios_rt::CriticalSectionLocker csl;

	// The events themselves are statically allocated and get a fresh 'next' when re-appended,
	// so dropping the head is enough to empty the queue.
	m_angleBasedEventsHead = nullptr;
	m_due = nullptr;
}

void TriggerScheduler::onEngineStop() {
	flush();
}

void TriggerScheduler::onEnginePhase(float rpm, const EnginePhaseInfo& phase) {
	if (rpm == 0 || !EFI_SHAFT_POSITION_INPUT) {
		// this might happen for instance in case of a single trigger event after a pause
		return;
	}

#if EFI_ENGINE_CONTROL
	// A pending start can move when a better speed estimate arrives.
	// A superseded angle must be retired before selecting due releases.
	engine->ignitionEvents.onTooth(phase);
#endif

	// Keep both lists visible to unschedule(). Inserting a due timer can
	// immediately execute another coil's cutoff, even under the system lock.
	// A detached local list would resurrect that coil's cancelled release.
	{
		chibios_rt::CriticalSectionLocker csl;
		if (!m_angleBasedEventsHead) {
			return;
		}
		rememberTooth(phase);
		auto** tail = &m_due;
		while (*tail) {
			tail = &(*tail)->next;
		}
		auto** link = &m_angleBasedEventsHead;
		while (auto* current = *link) {
			if (!current->shouldSchedule(phase)) {
				link = &current->next;
				continue;
			}
			*link = current->next;
			current->next = nullptr;
			*tail = current;
			tail = &current->next;
		}
	}

	while (true) {
		chibios_rt::CriticalSectionLocker csl;
		auto* current = m_due;
		if (!current) {
			break;
		}
		m_due = current->next;
		current->next = nullptr;
		// Replace only the normal timer. The ignition cutoff has separate storage.
		engine->scheduler.cancel(&current->scheduling);
		dispatchAngle(current, phase, current->action);
	}
}

void AngleBasedEvent::setAngle(EngPhase angle) {
	eventPhase = getTriggerCentral()->toTrgPhase(angle);
}

bool AngleBasedEvent::shouldSchedule(const EnginePhaseInfo& phase) const {
	return isPhaseInRange(eventPhase, phase);
}

float AngleBasedEvent::getAngleFromNow(const EnginePhaseInfo& phase) const {
	float angleOffset = eventPhase - phase.currentTrgPhase;
	if (angleOffset < 0) {
		angleOffset += engine->engineState.engineCycle;
	}

	return angleOffset;
}

#if EFI_UNIT_TEST
// todo: reduce code duplication with another 'getElementAtIndexForUnitText'
AngleBasedEvent* TriggerScheduler::getElementAtIndexForUnitTest(int index) {
	AngleBasedEvent* current;

	LL_FOREACH2(m_angleBasedEventsHead, current, next) {
		if (index == 0) {
			return current;
		}
		index--;
	}
	firmwareError("getElementAtIndexForUnitText: null");
	return nullptr;
}

int TriggerScheduler::getQueueSizeForUnitTest() const {
	int count = 0;

	AngleBasedEvent* current;
	LL_FOREACH2(m_angleBasedEventsHead, current, next) {
		count++;
	}

	return count;
}
#endif /* EFI_UNIT_TEST */
