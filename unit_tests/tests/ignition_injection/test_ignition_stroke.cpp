// Exercise the actual trigger-to-angle-to-timer handoff. Count physical logical
// edges per firing opportunity, including teeth AFTER the first spark.
#include "pch.h"
#include "spark_logic.h"
#include "harness/output_recorder.h"

namespace {
EnginePhaseInfo strokeTooth(int degrees, int width = 6) {
	EngPhase now{static_cast<float>(degrees % 720)};
	EngPhase next{static_cast<float>((degrees + width) % 720)};
	return {getTimeNowNt(), getTriggerCentral()->toTrgPhase(now), getTriggerCentral()->toTrgPhase(next), now, next};
}

void strokeClock(int rpm, float ms) {
	engine->rpmCalculator.oneDegreeUs = 1e6f / (6 * rpm);
	engine->ignitionState.sparkDwell = ms;
	engine->ignitionState.dwellAngle = 0.006f * rpm * ms;
}

void strokeSetup(int cylinderCount, int rpm, float advance, float ms) {
	setTimeNowUs(100000);
	setCylinderCount(cylinderCount);
	engineConfiguration->ignitionMode = IM_WASTED_SPARK;
	engineConfiguration->isIgnitionEnabled = true;
	engineConfiguration->isInjectionEnabled = false;
	engineConfiguration->minimumIgnitionTiming = -10;
	engineConfiguration->maximumIgnitionTiming = 50;
	engineConfiguration->enableTrailingSparks = false;
	engine->engineState.multispark.count = 0;
	prepareOutputSignals();
	for (int i = 0; i < cylinderCount; i++) {
		enginePins.coils[i].setLow();
		enginePins.trailingCoils[i].setLow();
		engine->cylinders[i].setIgnitionTimingBtdc(advance);
	}
	strokeClock(rpm, ms);
	initializeIgnitionActions();
}

void strokeStep(EngineTestHelper& eth, int rpm, int start, int durationUs) {
	auto tooth = strokeTooth(start);
	engine->module<TriggerScheduler>()->onEnginePhase(rpm, tooth);
	onTriggerEventSparkLogic(tooth);
	eth.moveTimeForwardAndInvokeEventsUs(durationUs);
}

void checkPairOnce(const OutputRecorder& recorder) {
	for (int pin : {1, 4}) {
		auto pulses = recorder.pulses(OutputKind::Coil, pin);
		EXPECT_EQ(1u, pulses.size()) << "pin " << pin;
		for (const auto& p : pulses) {
			printf("STROKE pin=%d high=%lld low=%lld open=%u\n", pin, (long long)p.startUs,
				   (long long)p.endUs, (unsigned)p.stillActive);
			EXPECT_FALSE(p.stillActive);
			EXPECT_LE(p.durationMs(), 4.501f);
		}
		EXPECT_FALSE(enginePins.coils[pin].getLogicValue());
	}
	EXPECT_EQ(0, engine->scheduler.size());
	EXPECT_EQ(0, engine->module<TriggerScheduler>()->getQueueSizeForUnitTest());
}
} // namespace

TEST(IgnitionStroke, RetardWhileChargingMustNotRepeatStroke) {
	// 25 BTDC, 1000 RPM, 3 ms. Initial HIGH at 437 and LOW planned at 455.
	// A 25 degree retard applied while charging puts the *next* HIGH at 462
	// if the same stroke can be selected again. No multispark requested.
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	strokeSetup(6, 1000, 25, 3);
	OutputRecorder recorder;
	for (int angle = 408; angle < 516; angle += 6) {
		if (angle == 444) {
			ASSERT_TRUE(enginePins.coils[1].getLogicValue());
			engine->cylinders[1].setIgnitionTimingBtdc(0);
		}
		strokeStep(eth, 1000, angle, 1000);
	}
	checkPairOnce(recorder);
}

TEST(IgnitionStroke, DwellDropMustNotRepeatStroke) {
	// No retard change. An early cutoff for stale 6 ms preparation must
	// not cause another charge for the same compression stroke.
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	strokeSetup(6, 1000, 25, 6);
	strokeClock(1000, 2);
	OutputRecorder recorder;
	for (int angle = 408; angle < 516; angle += 6) {
		strokeStep(eth, 1000, angle, 1000);
	}
	checkPairOnce(recorder);
}

TEST(IgnitionStroke, RetardAcrossCycleBoundary) {
	// Cylinder 1 at 720 TDC. The old target is 695 and a new target of
	// 728 (8 ATDC) has crossed the cycle boundary, but belongs to this TDC.
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	strokeSetup(6, 1000, 25, 3);
	OutputRecorder recorder;
	for (int angle = 648; angle < 774; angle += 6) {
		if (angle == 684) {
			ASSERT_TRUE(enginePins.coils[0].getLogicValue());
			engine->cylinders[0].setIgnitionTimingBtdc(-8);
		}
		strokeStep(eth, 1000, angle, 1000);
	}
	for (int pin : {0, 5}) {
		auto pulses = recorder.pulses(OutputKind::Coil, pin);
		ASSERT_EQ(1u, pulses.size()) << "pin " << pin;
		EXPECT_FALSE(pulses[0].stillActive);
		EXPECT_LE(pulses[0].durationMs(), 4.501f);
	}
}

TEST(IgnitionStroke, OddWastedKeepsBothOccurrences) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	strokeSetup(3, 1000, 10, 3);
	ASSERT_TRUE(engine->engineState.useOddFireWastedSpark);
	OutputRecorder recorder;
	for (int angle = 312; angle < 1152; angle += 6) {
		strokeStep(eth, 1000, angle, 1000);
	}
	auto pulses = recorder.pulses(OutputKind::Coil, 0);
	ASSERT_EQ(3u, pulses.size());
	for (size_t i = 0; i < pulses.size(); i++) {
		const auto& p = pulses[i];
		EXPECT_FALSE(p.stillActive);
		EXPECT_NEAR(103333 + 60000 * static_cast<int>(i), p.startUs, 1);
		EXPECT_NEAR(3, p.durationMs(), 0.002f);
	}
}

TEST(IgnitionStroke, NativeTickLowWordWrap) {
	// The mock clock is an extended timestamp. Cross its low 32-bit
	// word in mid-charge. This does not test the target timer hardware.
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	strokeSetup(6, 1000, 25, 3);
	constexpr int crossing = (int)(UINT32_MAX / US_TO_NT_MULTIPLIER);
	setTimeNowUs(crossing - 2000);
	OutputRecorder recorder;
	for (int angle = 432; angle < 480; angle += 6) {
		strokeStep(eth, 1000, angle, 1000);
	}
	checkPairOnce(recorder);
	auto pulses = recorder.pulses(OutputKind::Coil, 1);
	ASSERT_EQ(1u, pulses.size());
	EXPECT_NEAR(crossing - 1167, pulses[0].startUs, 1);
	EXPECT_NEAR(crossing + 1833, pulses[0].endUs, 1);
}
