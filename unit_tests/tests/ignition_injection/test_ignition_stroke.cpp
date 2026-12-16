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

// The previous preparation contains
// the 15-degree retard. Its withdrawal becomes visible after the nominal
// unretarded HIGH but with enough time for >=80% nominal dwell.
TEST(IgnitionStroke, RecoverReachableAdvanceAfterPreparedRetard) {
	for (int restore : {432, 438}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		strokeSetup(6, 1000, 10, 3);
		OutputRecorder recorder;
		for (int angle = 408; angle < 516; angle += 6) {
			if (angle == restore) {
				engine->cylinders[1].setIgnitionTimingBtdc(25);
			}
			strokeStep(eth, 1000, angle, 1000);
		}
		checkPairOnce(recorder);
		for (int pin : {1, 4}) {
			auto pulses = recorder.pulses(OutputKind::Coil, pin);
			ASSERT_EQ(1u, pulses.size());
			EXPECT_NEAR(107833, pulses[0].endUs, 2) << "restore " << restore;
			EXPECT_GE(pulses[0].endUs - pulses[0].startUs, 2399);
		}
	}
}

TEST(IgnitionStroke, RecoverAtTimingLimitAndAcrossZero) {
	for (bool wraps : {false, true}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		strokeSetup(6, 1000, wraps ? -10 : 35, 3);
		OutputRecorder recorder;
		// 480 - 50 = 430, or 720 + 2 = 722. In each case 16 degrees
		// remain, 2 degrees after the new nominal start.
		const int restore = wraps ? 706 : 414;
		for (int angle = restore - 30; angle < restore + 54; angle += 6) {
			if (angle == restore) {
				engine->cylinders[wraps ? 0 : 1].setIgnitionTimingBtdc(wraps ? -2 : 50);
			}
			strokeStep(eth, 1000, angle, 1000);
		}
		for (int pin : {wraps ? 0 : 1, wraps ? 5 : 4}) {
			auto pulses = recorder.pulses(OutputKind::Coil, pin);
			ASSERT_EQ(1u, pulses.size());
			EXPECT_NEAR(105000, pulses[0].startUs, 2);
			EXPECT_NEAR(107667, pulses[0].endUs, 2);
			EXPECT_FALSE(pulses[0].stillActive);
		}
	}
}

TEST(IgnitionStroke, LateAdvanceStillRequiresMinimumDwell) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	strokeSetup(6, 1000, 10, 3);
	OutputRecorder recorder;
	for (int angle = 408; angle < 516; angle += 6) {
		if (angle == 444) {
			// Only 11 degrees remain, less than 2.4 ms.
			engine->cylinders[1].setIgnitionTimingBtdc(25);
		}
		strokeStep(eth, 1000, angle, 1000);
	}
	checkPairOnce(recorder);
	for (int pin : {1, 4}) {
		auto pulses = recorder.pulses(OutputKind::Coil, pin);
		ASSERT_EQ(1u, pulses.size());
		EXPECT_NEAR(106000, pulses[0].startUs, 2);
		EXPECT_NEAR(108400, pulses[0].endUs, 2);
	}
	EXPECT_TRUE(engine->torqueReductionController.sparkLimitFlags & 2);
	EXPECT_TRUE(engine->torqueReductionController.sparkLimitFlags & 4);
}

TEST(IgnitionStroke, NoAdvanceRecoveryWithoutContiguousPermission) {
	enum class Gap { First, MissedTooth, Disabled, Error, Reprepared };
	for (auto gap : {Gap::First, Gap::MissedTooth, Gap::Disabled, Gap::Error, Gap::Reprepared}) {
		SCOPED_TRACE(static_cast<int>(gap));
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		strokeSetup(6, 1000, 10, 3);
		OutputRecorder recorder;
		if (gap != Gap::First) {
			strokeStep(eth, 1000, 426, 1000);
			if (gap != Gap::MissedTooth) {
				engineConfiguration->isIgnitionEnabled = gap != Gap::Disabled;
				strokeStep(eth, 1000, 432, 1000);
				engineConfiguration->isIgnitionEnabled = true;
			}
			if (gap == Gap::Error) {
				engine->triggerCentral.triggerState.onTriggerError();
			} else if (gap == Gap::Reprepared) {
				initializeIgnitionActions();
			}
		}
		engine->cylinders[1].setIgnitionTimingBtdc(25);
		// The old prepared start at 452 is still ahead. Do not invent
		// a retroactive charge for the 437 start at first sight.
		strokeStep(eth, 1000, 438, 1000);
		strokeStep(eth, 1000, 444, 1000);
		for (int pin : {1, 4}) {
			EXPECT_TRUE(recorder.pulses(OutputKind::Coil, pin).empty());
			EXPECT_FALSE(enginePins.coils[pin].getLogicValue());
		}
	}
}

TEST(IgnitionStroke, RecoveredStartHonorsSkipForWholePassage) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	strokeSetup(6, 1000, 10, 3);
	OutputRecorder recorder;
	for (int angle = 408; angle < 516; angle += 6) {
		if (angle == 438) {
			engine->cylinders[1].setIgnitionTimingBtdc(25);
			engine->softSparkLimiter.setTargetSkipRatio(1);
		} else if (angle == 444) {
			engine->cylinders[1].setIgnitionTimingBtdc(10);
			engine->softSparkLimiter.setTargetSkipRatio(0);
		}
		strokeStep(eth, 1000, angle, 1000);
	}
	for (int pin : {1, 4}) {
		EXPECT_TRUE(recorder.pulses(OutputKind::Coil, pin).empty());
		EXPECT_FALSE(enginePins.coils[pin].getLogicValue());
	}
}

// An increase in live dwell moves
// the earliest possible start window relative to the preceding tooth.
TEST(IgnitionStroke, ReachableAdvanceWithDwellIncrease) {
	for (float nominal : {3.0f, 2.0f}) {
		SCOPED_TRACE(nominal);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		strokeSetup(6, 1000, 35, nominal);
		OutputRecorder recorder;
		for (int angle = 384; angle < 468; angle += 6) {
			if (angle == 414) {
				strokeClock(1000, 3);
				engine->cylinders[1].setIgnitionTimingBtdc(50);
			}
			strokeStep(eth, 1000, angle, 1000);
		}
		checkPairOnce(recorder);
		for (int pin : {1, 4}) {
			auto pulses = recorder.pulses(OutputKind::Coil, pin);
			ASSERT_EQ(1u, pulses.size());
			EXPECT_NEAR(107667, pulses[0].endUs, 2);
		}
	}
}

TEST(IgnitionStroke, ReachableAdvanceWithSpeedIncrease) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	strokeSetup(6, 1000, 35, 3);
	OutputRecorder recorder;
	for (int angle = 378; angle < 408; angle += 6) {
		strokeStep(eth, 1000, angle, 1000);
	}
	strokeClock(1500, 3);
	engine->cylinders[1].setIgnitionTimingBtdc(50);
	for (int angle = 408; angle < 468; angle += 6) {
		strokeStep(eth, 1500, angle, 667);
	}
	checkPairOnce(recorder);
	for (int pin : {1, 4}) {
		auto pulses = recorder.pulses(OutputKind::Coil, pin);
		ASSERT_EQ(1u, pulses.size());
		EXPECT_NEAR(105000, pulses[0].startUs, 2);
		EXPECT_NEAR(107445, pulses[0].endUs, 2);
	}
}

TEST(IgnitionStroke, ShorterDwellCannotBorrowNextPassageHistory) {
	for (bool reachable : {false, true}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		strokeSetup(6, 1000, 20, 5);
		OutputRecorder recorder;
		// At 462 even the latest possible HIGH (460) has passed.
		strokeStep(eth, 1000, 462, 1000);
		strokeClock(1000, 3);
		if (reachable) {
			engine->cylinders[1].setIgnitionTimingBtdc(-10);
		}
		for (int angle = 468; angle < 516; angle += 6) {
			strokeStep(eth, 1000, angle, 1000);
		}
		for (int pin : {1, 4}) {
			auto pulses = recorder.pulses(OutputKind::Coil, pin);
			ASSERT_EQ(reachable ? 1u : 0u, pulses.size());
			if (reachable) {
				EXPECT_NEAR(101667, pulses[0].startUs, 2);
				EXPECT_NEAR(104667, pulses[0].endUs, 2);
			}
		}
	}
}

TEST(IgnitionStroke, FortyMicrosecondDeficitNeedsOnlyOneRetry) {
	for (int rpm : {430, 1000}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		strokeSetup(6, rpm, 10, 3);
		OutputRecorder recorder;
		// Publish the advance 2360 us before the desired release.
		const double restore = 455 - 2360 * rpm * 0.000006;
		for (int a = -6; a <= 24; a += 6) {
			eth.setTimeAndInvokeEventsUs(110000 + llround(a * 1e6 / (6 * rpm)));
			if (a == 0) {
				engine->cylinders[1].setIgnitionTimingBtdc(25);
			}
			EngPhase p{static_cast<float>(restore + a)}, q{static_cast<float>(restore + a + 6)};
			EnginePhaseInfo phase{getTimeNowNt(), getTriggerCentral()->toTrgPhase(p),
								  getTriggerCentral()->toTrgPhase(q), p, q};
			engine->module<TriggerScheduler>()->onEnginePhase(rpm, phase);
			onTriggerEventSparkLogic(phase);
		}
		checkPairOnce(recorder);
		for (int pin : {1, 4}) {
			auto pulses = recorder.pulses(OutputKind::Coil, pin);
			ASSERT_EQ(1u, pulses.size());
			EXPECT_EQ(110000, pulses[0].startUs);
			EXPECT_EQ(112400, pulses[0].endUs);
		}
	}
}
