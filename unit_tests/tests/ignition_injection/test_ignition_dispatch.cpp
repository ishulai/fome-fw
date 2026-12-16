#include "pch.h"
#include "spark_logic.h"
#include "harness/output_recorder.h"

namespace {
// Exercise the real event queue, replacing exactly one scheduling operation.
// This models a failed insertion or a changed permission before returning
// from the executor. No ignition callback or pin write is synthesized.
class InterceptIgnition final : public Scheduler {
public:
	enum class Fault { Revoke, RejectTrailing, RejectRelease, RejectTrailingCutoff };

	explicit InterceptIgnition(Fault injectedFault) : fault(injectedFault) {
		engine->scheduler.setMockExecutor(this);
	}

	~InterceptIgnition() {
		engine->scheduler.setMockExecutor(nullptr);
	}

	bool schedule(const char* msg, scheduling_s* node, efitick_t time, action_s action) override {
		auto& event = engine->ignitionEvents.elements[4];
		if ((fault == Fault::RejectTrailing && node == &event.trailingSparkFire) ||
			(fault == Fault::RejectRelease && node == &event.sparkEvent.scheduling) ||
			(fault == Fault::RejectTrailingCutoff && node == &event.trailing.charge && !strcmp(msg, "overdwell"))) {
			intercepts++;
			return false;
		}
		auto& q = engine->scheduler;
		q.setMockExecutor(nullptr);
		bool ok = q.schedule(msg, node, time, action);
		q.setMockExecutor(this);
		if (fault == Fault::Revoke && node == &event.primary.charge && !strcmp(msg, "overdwell")) {
			intercepts++;
			getLimpManager()->fatalError();
		}
		return ok;
	}

	void cancel(scheduling_s* node) override {
		auto& q = engine->scheduler;
		q.setMockExecutor(nullptr);
		q.cancel(node);
		q.setMockExecutor(this);
	}

	int intercepts = 0;

private:
	Fault fault;
};

EnginePhaseInfo dispatchWindow(float start, float end) {
	return {getTimeNowNt(), getTriggerCentral()->toTrgPhase({start}), getTriggerCentral()->toTrgPhase({end}),
			{start}, {end}};
}

void dispatchSetup() {
	setTimeNowUs(100000);
	setCylinderCount(6);
	engineConfiguration->ignitionMode = IM_WASTED_SPARK;
	engineConfiguration->isIgnitionEnabled = true;
	engineConfiguration->isInjectionEnabled = false;
	engineConfiguration->minimumIgnitionTiming = -10;
	engineConfiguration->maximumIgnitionTiming = 50;
	engineConfiguration->enableTrailingSparks = true;
	engine->engineState.trailingSparkAngle = 6;
	engine->engineState.multispark.count = 0;
	prepareOutputSignals();
	for (int i = 0; i < 6; i++) {
		enginePins.coils[i].setLow();
		enginePins.trailingCoils[i].setLow();
		engine->cylinders[i].setIgnitionTimingBtdc(10);
	}
	engine->rpmCalculator.oneDegreeUs = 1e6f / 6000;
	engine->ignitionState.sparkDwell = 3;
	engine->ignitionState.dwellAngle = 18;
	initializeIgnitionActions();
}

void dispatchIdle() {
	EXPECT_EQ(0, engine->scheduler.size());
	EXPECT_EQ(0, engine->module<TriggerScheduler>()->getQueueSizeForUnitTest());
	EXPECT_EQ(0, engine->ignitionEvents.chargedMask);
	EXPECT_EQ(0, engine->ignitionEvents.trailingMask);
	for (int i = 0; i < 6; i++) {
		EXPECT_FALSE(enginePins.coils[i].getLogicValue());
		EXPECT_FALSE(enginePins.trailingCoils[i].getLogicValue());
	}
}
} // namespace

TEST(IgnitionDispatch, RecheckPermissionAfterCutoffArm) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	dispatchSetup();
	OutputRecorder recorder;
	InterceptIgnition intercept(InterceptIgnition::Fault::Revoke);
	onTriggerEventSparkLogic(dispatchWindow(450, 474));
	eth.moveTimeForwardAndInvokeEventsUs(20000);
	ASSERT_EQ(1, intercept.intercepts);
	ASSERT_FALSE(getLimpManager()->allowIgnition());
	EXPECT_TRUE(recorder.pulses(OutputKind::Coil).empty());
	EXPECT_TRUE(recorder.pulses(OutputKind::TrailingCoil).empty());
	dispatchIdle();
}

TEST(IgnitionDispatch, FailedTrailingReleaseDoesNotAdvanceEdge) {
	// Trailing HIGH at 101333. A failed attempt to queue trailing LOW
	// during the primary release at 103333 must not itself produce LOW.
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	dispatchSetup();
	OutputRecorder recorder;
	InterceptIgnition intercept(InterceptIgnition::Fault::RejectTrailing);
	onTriggerEventSparkLogic(dispatchWindow(450, 474));
	eth.moveTimeForwardAndInvokeEventsUs(20000);
	ASSERT_EQ(1, intercept.intercepts);
	auto main = recorder.pulses(OutputKind::Coil, 1);
	auto copy = recorder.pulses(OutputKind::TrailingCoil, 1);
	ASSERT_EQ(1u, main.size());
	ASSERT_EQ(1u, copy.size());
	EXPECT_FALSE(copy[0].stillActive);
	EXPECT_NEAR(1000, copy[0].startUs - main[0].startUs, 1);
	EXPECT_GE(copy[0].endUs, main[0].endUs + 999);
	EXPECT_LE(copy[0].durationMs(), 4.501f);
	dispatchIdle();
}

TEST(IgnitionDispatch, FailedTrailingCutoffDoesNotCharge) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	dispatchSetup();
	OutputRecorder recorder;
	InterceptIgnition intercept(InterceptIgnition::Fault::RejectTrailingCutoff);
	onTriggerEventSparkLogic(dispatchWindow(450, 474));
	eth.moveTimeForwardAndInvokeEventsUs(20000);
	ASSERT_EQ(1, intercept.intercepts);
	EXPECT_TRUE(recorder.pulses(OutputKind::TrailingCoil).empty());
	for (int pin : {1, 4}) {
		auto main = recorder.pulses(OutputKind::Coil, pin);
		ASSERT_EQ(1u, main.size());
		EXPECT_NEAR(3, main[0].durationMs(), 0.002f);
	}
	dispatchIdle();
}

TEST(IgnitionDispatch, RejectedReleaseLeavesNoUnprotectedHigh) {
	for (bool sameTooth : {true, false}) {
		SCOPED_TRACE(sameTooth);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		dispatchSetup();
		engineConfiguration->enableTrailingSparks = false;
		OutputRecorder recorder;
		InterceptIgnition intercept(InterceptIgnition::Fault::RejectRelease);
		onTriggerEventSparkLogic(dispatchWindow(450, sameTooth ? 474 : 456));
		if (!sameTooth) {
			eth.moveTimeForwardAndInvokeEventsUs(3000);
			ASSERT_TRUE(enginePins.coils[1].getLogicValue());
			engine->module<TriggerScheduler>()->onEnginePhase(1000, dispatchWindow(468, 474));
		}
		eth.moveTimeForwardAndInvokeEventsUs(20000);
		ASSERT_GE(intercept.intercepts, 1);
		// Before HIGH it is also acceptable to reject the entire event.
		auto a = recorder.pulses(OutputKind::Coil, 1);
		auto b = recorder.pulses(OutputKind::Coil, 4);
		ASSERT_EQ(a.size(), b.size());
		if (!sameTooth || !a.empty()) {
			ASSERT_EQ(1u, a.size());
			EXPECT_EQ(a[0].startUs, b[0].startUs);
			EXPECT_EQ(a[0].endUs, b[0].endUs);
			EXPECT_FALSE(a[0].stillActive);
			EXPECT_GE(a[0].durationMs(), 2.999f);
			EXPECT_LE(a[0].durationMs(), 4.501f);
		}
		dispatchIdle();
	}
}

#include "flash_interlock.h"

TEST(IgnitionDispatch, SkippedBenchPulseCannotSuppressOrReleaseNewOwner) {
	for (bool cancel : {false, true}) {
		SCOPED_TRACE(cancel);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		dispatchSetup();
		engineConfiguration->enableTrailingSparks = false;
		OutputRecorder recorder;
		ASSERT_TRUE(FlashInterlock::requestBench());
		const auto now = getTimeNowNt();
		EXPECT_TRUE(FlashInterlock::pulse(&enginePins.coils[1], now + US2NT(50), now + US2NT(1500)));
		eth.moveTimeForwardAndInvokeEventsUs(10);
		if (cancel) {
			FlashInterlock::finishBench();
		} else {
			engine->triggerCentral.isSpinningJustForWatchdog = true;
		}
		eth.moveTimeForwardAndInvokeEventsUs(90);
		EXPECT_FALSE(FlashInterlock::busy());
		EXPECT_TRUE(recorder.pulses(OutputKind::Coil).empty());
		onTriggerEventSparkLogic(dispatchWindow(450, 474));
		eth.moveTimeForwardAndInvokeEventsUs(1700);
		EXPECT_TRUE(enginePins.coils[1].getLogicValue());
		EXPECT_TRUE(enginePins.coils[4].getLogicValue());
		eth.moveTimeForwardAndInvokeEventsUs(10000);
		FlashInterlock::finishBench();
		for (int pin : {1, 4}) {
			auto pulses = recorder.pulses(OutputKind::Coil, pin);
			ASSERT_EQ(1u, pulses.size());
			EXPECT_NEAR(100433, pulses[0].startUs, 1);
			EXPECT_NEAR(103433, pulses[0].endUs, 1);
			EXPECT_FALSE(pulses[0].stillActive);
		}
		dispatchIdle();
		EXPECT_FALSE(FlashInterlock::busy());
	}
}

TEST(IgnitionDispatch, OldBenchReleaseCannotStealNewBenchCharge) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	dispatchSetup();
	OutputRecorder recorder;
	const auto now = getTimeNowNt();
	ASSERT_TRUE(FlashInterlock::requestBench());
	EXPECT_TRUE(FlashInterlock::pulse(&enginePins.coils[1], now + US2NT(50), now + US2NT(1500)));
	FlashInterlock::finishBench();
	eth.moveTimeForwardAndInvokeEventsUs(10);
	ASSERT_TRUE(FlashInterlock::requestBench());
	EXPECT_TRUE(FlashInterlock::pulse(&enginePins.coils[1], now + US2NT(100), now + US2NT(3000)));
	eth.moveTimeForwardAndInvokeEventsUs(1990);
	EXPECT_TRUE(enginePins.coils[1].getLogicValue());
	EXPECT_TRUE(FlashInterlock::busy());
	FlashInterlock::finishBench();
	EXPECT_FALSE(FlashInterlock(true));
	eth.moveTimeForwardAndInvokeEventsUs(2000);
	EXPECT_FALSE(FlashInterlock::busy());
	EXPECT_TRUE(FlashInterlock(true));
	auto pulses = recorder.pulses(OutputKind::Coil, 1);
	ASSERT_EQ(1u, pulses.size());
	EXPECT_EQ(100100, pulses[0].startUs);
	EXPECT_EQ(103000, pulses[0].endUs);
	EXPECT_FALSE(pulses[0].stillActive);
	dispatchIdle();
}

TEST(IgnitionDispatch, WatchdogStopCannotReleaseNewEngineOwner) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	dispatchSetup();
	engineConfiguration->enableTrailingSparks = false;
	enginePins.coils[1].initPin("watchdog ignition", Gpio::A6);
	ASSERT_TRUE(enginePins.coils[1].isInitialized());
	OutputRecorder recorder;
	// Model trigger + dwell interrupts after the slow thread's stopped
	// decision, before the GPIO sweep. No further tooth will arrive.
	engine->triggerCentral.isSpinningJustForWatchdog = true;
	onTriggerEventSparkLogic(dispatchWindow(450, 474));
	eth.moveTimeForwardAndInvokeEventsUs(1000);
	EXPECT_TRUE(enginePins.coils[1].getLogicValue());
	EXPECT_FALSE(enginePins.stopPins());
	EXPECT_TRUE(enginePins.coils[1].getLogicValue());
	eth.moveTimeForwardAndInvokeEventsUs(5000);
	enginePins.coils[1].deInit();
	for (int pin : {1, 4}) {
		auto pulses = recorder.pulses(OutputKind::Coil, pin);
		ASSERT_EQ(1u, pulses.size());
		EXPECT_NEAR(100333, pulses[0].startUs, 1);
		EXPECT_NEAR(103333, pulses[0].endUs, 1);
		EXPECT_FALSE(pulses[0].stillActive);
	}
	dispatchIdle();
}

TEST(IgnitionDispatch, WatchdogStopCannotReleaseNewBenchOwner) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	dispatchSetup();
	enginePins.coils[1].initPin("watchdog ignition", Gpio::A6);
	ASSERT_TRUE(enginePins.coils[1].isInitialized());
	OutputRecorder recorder;
	ASSERT_TRUE(FlashInterlock::requestBench());
	const auto now = getTimeNowNt();
	EXPECT_TRUE(FlashInterlock::pulse(&enginePins.coils[1], now + US2NT(50), now + US2NT(3050)));
	eth.moveTimeForwardAndInvokeEventsUs(1000);
	FlashInterlock::finishBench();
	EXPECT_TRUE(enginePins.coils[1].getLogicValue());
	EXPECT_FALSE(enginePins.stopPins());
	EXPECT_TRUE(enginePins.coils[1].getLogicValue());
	eth.moveTimeForwardAndInvokeEventsUs(5000);
	// A stray high with no valid owner must still be shut off.
	enginePins.coils[1].setHigh();
	EXPECT_TRUE(enginePins.stopPins());
	EXPECT_FALSE(enginePins.coils[1].getLogicValue());
	enginePins.coils[1].deInit();
	auto pulses = recorder.pulses(OutputKind::Coil, 1);
	ASSERT_EQ(2u, pulses.size());
	EXPECT_EQ(100050, pulses[0].startUs);
	EXPECT_EQ(103050, pulses[0].endUs);
	EXPECT_FALSE(pulses[0].stillActive);
	EXPECT_FALSE(pulses[1].stillActive);
	dispatchIdle();
}

TEST(IgnitionDispatch, MappingChangeRetiresBenchOwnerBeforePinReuse) {
	for (int elapsed : {0, 10, 1000}) {
		SCOPED_TRACE(elapsed);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		dispatchSetup();
		auto& pin = enginePins.coils[1];
		pin.initPin("bench old", Gpio::A6);
		ASSERT_TRUE(pin.isInitialized());
		ASSERT_TRUE(FlashInterlock::requestBench());
		const auto now = getTimeNowNt();
		if (elapsed) {
			EXPECT_TRUE(FlashInterlock::pulse(&pin, now + US2NT(50), now + US2NT(3050)));
			eth.moveTimeForwardAndInvokeEventsUs(elapsed);
		}
		EXPECT_EQ(elapsed > 50, pin.getLogicValue());
		engineConfiguration->ignitionPins[1] = Gpio::A7;
		enginePins.unregisterPins();
		EXPECT_FALSE(pin.isInitialized());
		EXPECT_FALSE(pin.getLogicValue());
		EXPECT_FALSE(FlashInterlock::busy());
		pin.initPin("bench new", Gpio::A7);
		eth.moveTimeForwardAndInvokeEventsUs(100);
		// Neither a queued HIGH nor the old worker's next iteration
		// may follow an OutputPin object to its new physical pad.
		EXPECT_FALSE(pin.getLogicValue());
		EXPECT_FALSE(FlashInterlock::pulse(&pin, now + US2NT(1200), now + US2NT(4000)));
		FlashInterlock::finishBench();
		eth.moveTimeForwardAndInvokeEventsUs(6000);
		EXPECT_FALSE(pin.getLogicValue());
		EXPECT_FALSE(FlashInterlock::busy());
		pin.deInit();
		dispatchIdle();
	}
}

TEST(IgnitionDispatch, UnrelatedRemapPreservesOwnedBenchRelease) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	dispatchSetup();
	auto& pin = enginePins.coils[1];
	pin.initPin("bench retained", Gpio::A6);
	engineConfiguration->ignitionPins[1] = Gpio::A6;
	engineConfiguration->ignitionPinMode = OM_DEFAULT;
	enginePins.coils[2].initPin("bench other", Gpio::A7);
	engineConfiguration->ignitionPins[2] = Gpio::Unassigned;
	ASSERT_TRUE(FlashInterlock::requestBench());
	const auto now = getTimeNowNt();
	EXPECT_TRUE(FlashInterlock::pulse(&pin, now + US2NT(50), now + US2NT(3050)));
	eth.moveTimeForwardAndInvokeEventsUs(1000);
	enginePins.unregisterPins();
	EXPECT_TRUE(pin.getLogicValue());
	EXPECT_TRUE(FlashInterlock::busy());
	eth.moveTimeForwardAndInvokeEventsUs(3000);
	EXPECT_FALSE(pin.getLogicValue());
	EXPECT_FALSE(FlashInterlock::busy());
	FlashInterlock::finishBench();
	pin.deInit();
	dispatchIdle();
}

TEST(IgnitionDispatch, AbortedSpinUpAllowsRetryOnlyAfterMotionTimeout) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	dispatchSetup();
	engineConfiguration->isFasterEngineSpinUpEnabled = true;
	eth.fireRise(5);
	auto& rpm = engine->rpmCalculator;
	rpm.setSpinningUp(getTimeNowNt());
	ASSERT_TRUE(rpm.isSpinningUp());
	ASSERT_TRUE(rpm.isStopped()); // Zero RPM is insufficient for storage admission.
	ASSERT_TRUE(engine->triggerCentral.engineMovedRecently());
	engine->periodicSlowCallback();
	EXPECT_TRUE(rpm.isSpinningUp());
	EXPECT_FALSE(FlashInterlock(true));
	advanceTimeUs(10000000);
	ASSERT_FALSE(engine->triggerCentral.engineMovedRecently());
	engine->periodicSlowCallback();
	EXPECT_EQ(STOPPED, rpm.getState());
	EXPECT_FALSE(engine->triggerCentral.isSpinningJustForWatchdog);
	EXPECT_TRUE(FlashInterlock(true));
}

// A pin-only edit does not necessarily rebuild the cylinder layout.
// An interrupt may also arm a fresh timer between stop and start.
TEST(IgnitionDispatch, PendingEnginePulseCannotFollowFirstPinAssignment) {
	for (bool trailing : {false, true}) {
		for (bool inGap : {false, true}) {
			SCOPED_TRACE(trailing);
			SCOPED_TRACE(inGap);
			EngineTestHelper eth(engine_type_e::TEST_ENGINE);
			dispatchSetup();
			auto& pin = trailing ? enginePins.trailingCoils[1] : enginePins.coils[1];
			ASSERT_FALSE(pin.isInitialized());
			auto& mapping = trailing ? engineConfiguration->trailingCoilPins[1] : engineConfiguration->ignitionPins[1];
			if (inGap) {
				mapping = Gpio::A7;
				enginePins.unregisterPins();
			}
			onTriggerEventSparkLogic(dispatchWindow(450, 474));
			eth.moveTimeForwardAndInvokeEventsUs(trailing ? 800 : 100);
			ASSERT_FALSE(pin.getLogicValue());
			if (!inGap) {
				mapping = Gpio::A7;
				enginePins.unregisterPins();
			}
			pin.initPin("new ignition", Gpio::A7);
			eth.moveTimeForwardAndInvokeEventsUs(800);
			EXPECT_FALSE(pin.getLogicValue()) << "previous delayed HIGH followed first assignment";
			eth.moveTimeForwardAndInvokeEventsUs(6000);
			pin.deInit();
			dispatchIdle();
		}
	}
}

TEST(IgnitionDispatch, NewPinCannotShortenChargedCompanionOrInheritExtraSpark) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	dispatchSetup();
	engineConfiguration->enableTrailingSparks = false;
	auto& extra = engine->engineState.multispark;
	extra.count = 1;
	extra.delay = efidur_t{(uint32_t)USF2NT(500)};
	extra.dwell = efidur_t{(uint32_t)USF2NT(1000)};
	extra.dwellMs = 1;
	auto& companion = enginePins.coils[4];
	auto& added = enginePins.coils[1];
	engineConfiguration->ignitionPinMode = OM_DEFAULT;
	engineConfiguration->ignitionPins[4] = Gpio::A6;
	companion.initPin("existing companion", Gpio::A6);
	OutputRecorder recorder;
	onTriggerEventSparkLogic(dispatchWindow(450, 474));
	eth.moveTimeForwardAndInvokeEventsUs(800);
	ASSERT_TRUE(companion.getLogicValue());
	ASSERT_FALSE(added.isInitialized());
	engineConfiguration->ignitionPins[1] = Gpio::A7;
	enginePins.unregisterPins();
	added.initPin("new companion", Gpio::A7);
	EXPECT_TRUE(companion.getLogicValue());
	EXPECT_FALSE(added.getLogicValue());
	eth.moveTimeForwardAndInvokeEventsUs(6000);
	added.deInit();
	companion.deInit();
	dispatchIdle();
	const auto pulses = recorder.pulses(OutputKind::Coil, 4);
	ASSERT_EQ(1u, pulses.size());
	EXPECT_NEAR(100333, pulses[0].startUs, 1);
	EXPECT_NEAR(103333, pulses[0].endUs, 1);
	EXPECT_FALSE(pulses[0].stillActive);
	EXPECT_EQ(1u, recorder.pulses(OutputKind::Coil, 1).size());
}
