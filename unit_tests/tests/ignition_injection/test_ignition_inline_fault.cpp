// Match SingleTimerExecutor::onInserted: an insertion outside timer dispatch
// may run a different, already-due callback even inside the critical section.
#include "pch.h"
#include "spark_logic.h"
#include "harness/output_recorder.h"

namespace {
class DispatchDueOnInsert final : public Scheduler {
public:
	bool schedule(const char* msg, scheduling_s* node, efitick_t time, action_s action) override {
		auto& q = engine->scheduler;
		q.setMockExecutor(nullptr);
		const bool inserted = q.schedule(msg, node, time, action);
		executed += q.executeAll(getTimeNowUs());
		q.setMockExecutor(this);
		return inserted;
	}

	void cancel(scheduling_s* node) override {
		auto& q = engine->scheduler;
		q.setMockExecutor(nullptr);
		q.cancel(node);
		q.setMockExecutor(this);
	}

	int executed = 0;
};

EnginePhaseInfo faultTooth(float start) {
	const float end = start + 6;
	return {getTimeNowNt(), getTriggerCentral()->toTrgPhase({start}), getTriggerCentral()->toTrgPhase({end}),
			{start}, {end}};
}
} // namespace

TEST(IgnitionFaultOrder, RetireAllPendingBeforeAnyInlineDispatch) {
	// Six-cylinder, 25 us/degree, 3.5 ms dwell (140 degrees), 10 BTDC.
	// Slot zero charges at 570, queued to fire at 710. Slot one charges
	// at 690, with a different wasted pair. The trigger handoff at the
	// decoder error preempts timer dispatch just as the latter HIGH is due.
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setTimeNowUs(100000);
	setCylinderCount(6);
	engineConfiguration->ignitionMode = IM_WASTED_SPARK;
	engineConfiguration->isIgnitionEnabled = true;
	engineConfiguration->isInjectionEnabled = false;
	engineConfiguration->enableTrailingSparks = false;
	engine->engineState.multispark.count = 0;
	prepareOutputSignals();
	for (int i = 0; i < 6; i++) {
		enginePins.coils[i].setLow();
		engine->cylinders[i].setIgnitionTimingBtdc(10);
	}
	engine->rpmCalculator.oneDegreeUs = 25;
	engine->ignitionState.sparkDwell = 3.5f;
	engine->ignitionState.dwellAngle = 140;
	initializeIgnitionActions();

	OutputRecorder recorder;
	for (int phase = 568; phase <= 688; phase += 6) {
		auto tooth = faultTooth(phase);
		engine->module<TriggerScheduler>()->onEnginePhase(6666.667f, tooth);
		onTriggerEventSparkLogic(tooth);
		if (phase < 688) {
			eth.moveTimeForwardAndInvokeEventsUs(150);
		}
	}
	ASSERT_TRUE(enginePins.coils[0].getLogicValue());
	ASSERT_TRUE(enginePins.coils[5].getLogicValue());
	ASSERT_FALSE(enginePins.coils[1].getLogicValue());
	ASSERT_FALSE(enginePins.coils[4].getLogicValue());
	eth.moveTimeForwardUs(51); // one us past HIGH for slot one, interrupt takes priority
	ASSERT_NE(nullptr, engine->scheduler.getHead());
	ASSERT_LE(engine->scheduler.getHead()->momentX, getTimeNowUs());
	DispatchDueOnInsert executor;
	engine->scheduler.setMockExecutor(&executor);
	engine->triggerCentral.triggerState.onTriggerError();
	engine->scheduler.setMockExecutor(nullptr);
	printf("INLINE_FAULT dispatched=%d pending_high=%u\n", executor.executed,
		   (unsigned)enginePins.coils[1].getLogicValue());
	eth.moveTimeForwardAndInvokeEventsUs(20000);
	for (int pin : {1, 4}) {
		EXPECT_TRUE(recorder.pulses(OutputKind::Coil, pin).empty()) << "orphan HIGH on pin " << pin;
	}
	for (int pin : {0, 5}) {
		auto pulses = recorder.pulses(OutputKind::Coil, pin);
		ASSERT_EQ(1u, pulses.size());
		EXPECT_FALSE(pulses[0].stillActive);
		EXPECT_NEAR(100050, pulses[0].startUs, 1);
		EXPECT_NEAR(103550, pulses[0].endUs, 1);
	}
	EXPECT_EQ(0, engine->scheduler.size());
	EXPECT_EQ(0, engine->module<TriggerScheduler>()->getQueueSizeForUnitTest());
}
