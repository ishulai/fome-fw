#include "pch.h"
#include "spark_logic.h"
#include "harness/output_recorder.h"

namespace {
void retirementSetup() {
	// Six cylinders, slot 4 (pins 1 and 4) at 480. Charge target 452,
	// release 470. Simulated tooth 450 to 474. Trailing +6 degrees.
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

void retirementTooth() {
	onTriggerEventSparkLogic({getTimeNowNt(), getTriggerCentral()->toTrgPhase({450}),
							  getTriggerCentral()->toTrgPhase({474}), {450}, {474}});
}

void retirementCheck() {
	EXPECT_EQ(0, engine->scheduler.size());
	EXPECT_EQ(0, engine->module<TriggerScheduler>()->getQueueSizeForUnitTest());
	for (int pin : {1, 4}) {
		EXPECT_FALSE(enginePins.coils[pin].getLogicValue());
		EXPECT_FALSE(enginePins.trailingCoils[pin].getLogicValue());
	}
}
} // namespace

TEST(IgnitionRetirement, PrimaryPinRemovalCancelsUnstartedTrailingCopy) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	retirementSetup();
	enginePins.coils[1].initPin("main", Gpio::A6);
	engineConfiguration->ignitionPins[1] = Gpio::Unassigned;
	ASSERT_TRUE(enginePins.coils[1].isInitialized());
	OutputRecorder recorder;
	retirementTooth();
	eth.moveTimeForwardAndInvokeEventsUs(800);
	ASSERT_TRUE(enginePins.coils[1].getLogicValue());
	ASSERT_FALSE(enginePins.trailingCoils[1].getLogicValue());
	enginePins.unregisterPins();
	ASSERT_FALSE(enginePins.coils[1].isInitialized());
	eth.moveTimeForwardAndInvokeEventsUs(12000);
	for (const auto& pulse : recorder.pulses(OutputKind::TrailingCoil, 1)) {
		printf("ORPHAN_TRAILING high=%lld low=%lld\n", (long long)pulse.startUs, (long long)pulse.endUs);
	}
	EXPECT_TRUE(recorder.pulses(OutputKind::TrailingCoil, 1).empty());
	retirementCheck();
}

TEST(IgnitionRetirement, PendingExtraCancelledOnDecoderErrorOrInhibit) {
	for (int fault : {0, 1, 2}) {
		SCOPED_TRACE(fault);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		retirementSetup();
		engineConfiguration->enableTrailingSparks = false;
		auto& extra = engine->engineState.multispark;
		extra.count = 3;
		extra.delay = US2NT(500);
		extra.dwell = US2NT(1000);
		extra.dwellMs = 1;
		OutputRecorder recorder;
		retirementTooth();
		eth.moveTimeForwardAndInvokeEventsUs(3600);
		ASSERT_FALSE(enginePins.coils[1].getLogicValue());
		ASSERT_GT(engine->scheduler.size(), 0);
		if (fault == 0) {
			engine->triggerCentral.triggerState.onTriggerError();
		} else if (fault == 1) {
			getLimpManager()->fatalError();
		} else {
			engineConfiguration->isIgnitionEnabled = false;
		}
		eth.moveTimeForwardAndInvokeEventsUs(12000);
		for (int pin : {1, 4}) {
			auto pulses = recorder.pulses(OutputKind::Coil, pin);
			ASSERT_EQ(1u, pulses.size());
			EXPECT_NEAR(3, pulses[0].durationMs(), 0.002f);
		}
		retirementCheck();
	}
}

TEST(IgnitionRetirement, PendingTrailingCancelledOnHardInhibit) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	retirementSetup();
	OutputRecorder recorder;
	retirementTooth();
	eth.moveTimeForwardAndInvokeEventsUs(800);
	ASSERT_TRUE(enginePins.coils[1].getLogicValue());
	getLimpManager()->fatalError();
	eth.moveTimeForwardAndInvokeEventsUs(12000);
	EXPECT_TRUE(recorder.pulses(OutputKind::TrailingCoil, 1).empty());
	for (int pin : {1, 4}) {
		auto pulses = recorder.pulses(OutputKind::Coil, pin);
		ASSERT_EQ(1u, pulses.size());
		EXPECT_NEAR(3, pulses[0].durationMs(), 0.002f);
	}
	retirementCheck();
}
