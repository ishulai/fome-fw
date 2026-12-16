#pragma once

class TriggerScheduler : public EngineModule {
public:
	void schedule(AngleBasedEvent* event, EngPhase angle, action_s action);

	bool scheduleOrQueue(AngleBasedEvent* event, EngPhase angle, action_s action, const EnginePhaseInfo& phase);

	void onEnginePhase(float rpm, const EnginePhaseInfo& phase) override;
	void onEngineStop() override;

	/**
	 * Forget every pending angle-based event, because the schedule they belong to is gone -
	 * the engine stopped, or the trigger configuration changed underneath us. Without this
	 * the entries would sit in the queue until their angle came around again, which for a
	 * stopped engine is never.
	 *
	 * This only drops the queue entries. Any timer already armed on an event (overdwell
	 * protection, in particular) is deliberately left running so it can still de-energize
	 * a coil that is currently charging.
	 */
	void flush();

	/**
	 * Take one event out of the queue, if it's there. For when the event's action has run some
	 * other way, so its angle shouldn't run it again.
	 */
	bool unschedule(AngleBasedEvent* event);

	// Convert an orphaned angle using the last accepted tooth, before a
	// decoder fault can change the clock or establish a different phase.
	efitick_t predictRelease(const AngleBasedEvent& event, efitick_t limit) const;

	// For unit tests
	AngleBasedEvent* getElementAtIndexForUnitTest(int index);
	int getQueueSizeForUnitTest() const;

private:
	void rememberTooth(const EnginePhaseInfo& phase);
	EnginePhaseInfo m_lastPhase{};
	float m_lastDegreeUs = 0;

	void schedule(AngleBasedEvent* event, action_s action);

	bool assertNotInList(AngleBasedEvent* head, AngleBasedEvent* element);

	/**
	 * That's the linked list of pending events scheduled in relation to trigger
	 * At the moment we iterate over the whole list while looking for events for specific
	 * trigger index We can make it an array of lists per trigger index, but that would take
	 * some RAM and probably not needed yet.
	 */
	AngleBasedEvent* m_angleBasedEventsHead = nullptr;
	// Still cancellable while a preceding event dispatches inline.
	AngleBasedEvent* m_due = nullptr;
};
