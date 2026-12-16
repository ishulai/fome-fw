#include "pch.h"
#include "spark_logic.h"
#include "harness/output_recorder.h"

namespace {
void prepareCamShift() {
	setTimeNowUs(100000);
	setCylinderCount(6);
	engineConfiguration->ignitionMode = IM_WASTED_SPARK;
	engineConfiguration->isIgnitionEnabled = true;
	engineConfiguration->isInjectionEnabled = false;
	engineConfiguration->minimumIgnitionTiming = -10;
	engineConfiguration->maximumIgnitionTiming = 50;
	engineConfiguration->enableTrailingSparks = false;
	engine->engineState.multispark.count = 0;
	prepareOutputSignals();
	for (int i = 0; i < 6; i++) {
		enginePins.coils[i].setLow();
		engine->cylinders[i].setIgnitionTimingBtdc(25);
	}
	engine->rpmCalculator.oneDegreeUs = 1e6f / 6000;
	engine->ignitionState.sparkDwell = 3;
	engine->ignitionState.dwellAngle = 18;
	initializeIgnitionActions();
}

// Keep the actual trigger coordinates continuous through a cam phase correction.
// On a wasted pair, changing which member is on compression does not cause a
// second mechanical TDC. A new primary spark for the same pair must wait 360°.
void exerciseCamShift(int shiftAt, bool pending) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	prepareCamShift();
	auto& trigger = engine->triggerCentral;
	auto& state = trigger.triggerState;
	ASSERT_FLOAT_EQ(0, state.m_phaseAdjustment);
	ASSERT_EQ(1, getCylinderNumberAtIndex(4));
	ASSERT_EQ(4, getCylinderNumberAtIndex(1));
	if (pending) {
		// A 25 degree retard known before charging. Both members agree on
		// 0 BTDC, so the shift cannot legitimately advance the target.
		engine->cylinders[1].setIgnitionTimingBtdc(0);
	}
	engine->cylinders[4].setIgnitionTimingBtdc(0);
	OutputRecorder recorder;
	for (int angle = 432; angle < 894; angle += 6) {
		if (angle == shiftAt) {
			int remainder = 1 - state.getCrankSynchronizationCounter() % 2;
			ASSERT_FLOAT_EQ(360, trigger.syncAndReport(2, remainder));
		}
		// Compute trigger space from the mechanically continuous input
		// independent of the current phase adjustment.
		auto tooth = [&](int mechanical) -> TrgPhase {
			return {wrapAngleMethod(mechanical + trigger.triggerShape.tdcPosition +
									engineConfiguration->globalTriggerAngleOffset)};
		};
		const auto now = tooth(angle);
		const auto next = tooth(angle + 6);
		EnginePhaseInfo phase{getTimeNowNt(), now, next, trigger.toEngPhase(now), trigger.toEngPhase(next)};
		engine->module<TriggerScheduler>()->onEnginePhase(1000, phase);
		onTriggerEventSparkLogic(phase);
		eth.moveTimeForwardAndInvokeEventsUs(1000);
	}
	for (int pin : {1, 4}) {
		auto pulses = recorder.pulses(OutputKind::Coil, pin);
		for (auto& pulse : pulses) {
			printf("CAM_SHIFT correction=%d pending=%u pin=%d high=%lld low=%lld\n", shiftAt, unsigned(pending), pin,
				   (long long)pulse.startUs, (long long)pulse.endUs);
			EXPECT_FALSE(pulse.stillActive);
			EXPECT_LE(pulse.durationMs(), 4.501f);
		}
		ASSERT_EQ(2u, pulses.size()) << "pin " << pin;
		EXPECT_NEAR(pending ? 108000 : 103833, pulses[0].endUs, 1);
		// Both 0 BTDC when pending. Otherwise the second TDC now uses
		// cylinder 1's 25 degrees with correction, cylinder 4's 0 without it.
		EXPECT_NEAR(pending || !shiftAt ? 168000 : 163833, pulses[1].endUs, 1);
	}
	EXPECT_EQ(0, engine->scheduler.size());
	EXPECT_EQ(0, engine->module<TriggerScheduler>()->getQueueSizeForUnitTest());
}
} // namespace

TEST(IgnitionCamShift, ContinuousCrankControl) {
	exerciseCamShift(0, false);
}

TEST(IgnitionCamShift, CompanionCannotRefireSamePassage) {
	exerciseCamShift(456, false);
}

TEST(IgnitionCamShift, PendingRetardMustNotFireEarlyAfterSync) {
	exerciseCamShift(438, true);
}

TEST(IgnitionCamShift, PreexistingTrimOnCompanion) {
	// Both trims are already in the prepared plan. No timing edit during
	// this trace, so a second charge here is a phase ownership problem.
	for (bool shift : {false, true}) {
		SCOPED_TRACE(shift);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		prepareCamShift();
		auto& trigger = engine->triggerCentral;
		engine->cylinders[4].setIgnitionTimingBtdc(0);
		initializeIgnitionActions();
		OutputRecorder recorder;
		for (int angle = 432; angle < 894; angle += 6) {
			if (shift && angle == 456) {
				int remainder = 1 - trigger.triggerState.getCrankSynchronizationCounter() % 2;
				ASSERT_FLOAT_EQ(360, trigger.syncAndReport(2, remainder));
			}
			auto tooth = [&](int mechanical) -> TrgPhase {
				return {wrapAngleMethod(mechanical + trigger.triggerShape.tdcPosition +
										engineConfiguration->globalTriggerAngleOffset)};
			};
			const auto now = tooth(angle);
			const auto next = tooth(angle + 6);
			EnginePhaseInfo phase{getTimeNowNt(), now, next, trigger.toEngPhase(now), trigger.toEngPhase(next)};
			engine->module<TriggerScheduler>()->onEnginePhase(1000, phase);
			onTriggerEventSparkLogic(phase);
			eth.moveTimeForwardAndInvokeEventsUs(1000);
		}
		for (int pin : {1, 4}) {
			const auto pulses = recorder.pulses(OutputKind::Coil, pin);
			for (auto& pulse : pulses) {
				printf("CAM_TRIM shift=%u pin=%d high=%lld low=%lld\n", unsigned(shift), pin,
					   (long long)pulse.startUs, (long long)pulse.endUs);
				EXPECT_FALSE(pulse.stillActive);
				EXPECT_NEAR(3, pulse.durationMs(), 0.002f);
			}
			ASSERT_EQ(2u, pulses.size()) << "pin " << pin;
			EXPECT_NEAR(103833, pulses[0].endUs, 1);
			EXPECT_NEAR(shift ? 163833 : 168000, pulses[1].endUs, 1);
		}
		EXPECT_EQ(0, engine->scheduler.size());
		EXPECT_EQ(0, engine->module<TriggerScheduler>()->getQueueSizeForUnitTest());
	}
}

TEST(IgnitionCamShift, PreserveEnergizedReleaseAcrossPhaseCorrection) {
	// At 438 degrees HIGH already occurred, and the release angle has
	// not yet reached the tooth that will convert it into an absolute time.
	exerciseCamShift(438, false);
}

TEST(IgnitionCamShift, PreserveConvertedReleaseAcrossPhaseCorrection) {
	// At 456 degrees the old LOW has already executed. Trigger a cam shift
	// just after the tooth at 450 degrees while that LOW is armed instead.
	for (bool reverse : {false, true}) {
		SCOPED_TRACE(reverse);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		prepareCamShift();
		auto& trigger = engine->triggerCentral;
		auto& state = trigger.triggerState;
		const int remainder = state.getCrankSynchronizationCounter() % 2;
		if (reverse) {
			ASSERT_FLOAT_EQ(360, trigger.syncAndReport(2, 1 - remainder));
		}
		engine->cylinders[reverse ? 1 : 4].setIgnitionTimingBtdc(0);
		initializeIgnitionActions();
		OutputRecorder recorder;
		for (int angle = 432; angle < 894; angle += 6) {
			auto tooth = [&](int mechanical) -> TrgPhase {
				return {wrapAngleMethod(mechanical + trigger.triggerShape.tdcPosition +
										engineConfiguration->globalTriggerAngleOffset)};
			};
			const auto now = tooth(angle);
			const auto next = tooth(angle + 6);
			EnginePhaseInfo phase{getTimeNowNt(), now, next, trigger.toEngPhase(now), trigger.toEngPhase(next)};
			engine->module<TriggerScheduler>()->onEnginePhase(1000, phase);
			onTriggerEventSparkLogic(phase);
			if (angle == 450) {
				ASSERT_TRUE(enginePins.coils[1].getLogicValue());
				ASSERT_FLOAT_EQ(reverse ? 0 : 360, trigger.syncAndReport(2, reverse ? remainder : 1 - remainder));
			}
			eth.moveTimeForwardAndInvokeEventsUs(1000);
		}
		for (int pin : {1, 4}) {
			const auto pulses = recorder.pulses(OutputKind::Coil, pin);
			ASSERT_EQ(2u, pulses.size());
			EXPECT_NEAR(103833, pulses[0].endUs, 1);
			EXPECT_NEAR(163833, pulses[1].endUs, 1);
			for (const auto& pulse : pulses) {
				EXPECT_NEAR(3, pulse.durationMs(), 0.002f);
				EXPECT_FALSE(pulse.stillActive);
			}
		}
		EXPECT_EQ(0, engine->scheduler.size());
		EXPECT_EQ(0, engine->module<TriggerScheduler>()->getQueueSizeForUnitTest());
	}
}
