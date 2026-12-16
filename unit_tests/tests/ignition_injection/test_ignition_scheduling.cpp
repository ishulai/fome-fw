/*
 * @file test_ignition_scheduling.cpp
 *
 * @date Nov 17, 2019
 * @author Andrey Belomutskiy, (c) 2012-2020
 */

#include "pch.h"
#include "spark_logic.h"
#include "harness/output_recorder.h"

using ::testing::_;

TEST(ignition, twoCoils) {
	EngineTestHelper eth(engine_type_e::FRANKENSO_BMW_M73_F);

	// let's recalculate with zero timing so that we can focus on relation advance between cylinders
	for (auto& c : engine->cylinders) {
		c.setIgnitionTimingBtdc(0);
	}
	initializeIgnitionActions();

	// first one to fire uses first coil
	EXPECT_EQ(engine->ignitionEvents.elements[0].calculateIgnitionOutputMask(), (1 << 0));
	// each subsequent event fires coil 1/6 alternating
	EXPECT_EQ(engine->ignitionEvents.elements[1].calculateIgnitionOutputMask(), (1 << 6));
	EXPECT_EQ(engine->ignitionEvents.elements[2].calculateIgnitionOutputMask(), (1 << 0));
	EXPECT_EQ(engine->ignitionEvents.elements[3].calculateIgnitionOutputMask(), (1 << 6));
	EXPECT_EQ(engine->ignitionEvents.elements[4].calculateIgnitionOutputMask(), (1 << 0));
	EXPECT_EQ(engine->ignitionEvents.elements[5].calculateIgnitionOutputMask(), (1 << 6));
	EXPECT_EQ(engine->ignitionEvents.elements[6].calculateIgnitionOutputMask(), (1 << 0));
	EXPECT_EQ(engine->ignitionEvents.elements[7].calculateIgnitionOutputMask(), (1 << 6));
	EXPECT_EQ(engine->ignitionEvents.elements[8].calculateIgnitionOutputMask(), (1 << 0));
	EXPECT_EQ(engine->ignitionEvents.elements[9].calculateIgnitionOutputMask(), (1 << 6));
	EXPECT_EQ(engine->ignitionEvents.elements[10].calculateIgnitionOutputMask(), (1 << 0));
	EXPECT_EQ(engine->ignitionEvents.elements[11].calculateIgnitionOutputMask(), (1 << 6));

	ASSERT_EQ(engine->ignitionEvents.elements[0].calculateSparkAngle(), 0);
	ASSERT_EQ(engine->ignitionEvents.elements[0].calculateIgnitionOutputMask(), (1 << 0));

	ASSERT_EQ(engine->ignitionEvents.elements[1].calculateSparkAngle(), 720 / 12);
	ASSERT_EQ(engine->ignitionEvents.elements[1].calculateIgnitionOutputMask(), (1 << 6));

	ASSERT_EQ(engine->ignitionEvents.elements[3].calculateSparkAngle(), 3 * 720 / 12);
	ASSERT_EQ(engine->ignitionEvents.elements[3].calculateIgnitionOutputMask(), (1 << 6));
}

TEST(ignition, trailingSpark) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->isFasterEngineSpinUpEnabled = false;

	EXPECT_CALL(*eth.mockAirmass, getAirmass(_, _)).WillRepeatedly(Return(AirmassResult{0.1008f, 50.0f}));

	setupSimpleTestEngineWithMafAndTT_ONE_trigger(&eth);
	setCylinderCount(1);
	engineConfiguration->firingOrder = FO_1;
	engineConfiguration->isInjectionEnabled = false;
	engineConfiguration->isIgnitionEnabled = true;

	// Fire trailing spark 10 degrees after main spark
	engine->engineState.trailingSparkAngle = 10;

	engineConfiguration->injectionMode = IM_SEQUENTIAL;

	setWholeTimingTable(0);

	eth.fireTriggerEventsWithDuration(20);
	// still no RPM since need to cycles measure cycle duration
	eth.fireTriggerEventsWithDuration(20);
	ASSERT_EQ(3000, Sensor::getOrZero(SensorType::Rpm)) << "RPM#0";

	/**
	 * Trigger up - scheduling fuel for full engine cycle
	 */
	eth.smartFireRise(20);

	// Primary coil should be high
	EXPECT_EQ(enginePins.coils[0].getLogicValue(), true);
	EXPECT_EQ(enginePins.trailingCoils[0].getLogicValue(), false);

	// The TDC callback and normal spark now coexist with the independent cutoff.
	ASSERT_EQ(engine->scheduler.size(), 3);
	auto& main = engine->ignitionEvents.elements[0];
	ASSERT_TRUE(main.primary.charge.action);
	ASSERT_TRUE(main.sparkEvent.scheduling.action);
	EXPECT_TRUE(bit_cast<IgnitionContext>(main.primary.charge.action.getArgument()).isOverdwellProtect);
	EXPECT_FALSE(bit_cast<IgnitionContext>(main.sparkEvent.scheduling.action.getArgument()).isOverdwellProtect);

	// execute all actions
	eth.executeActions();

	// Primary and secondary coils should be low - primary just fired
	EXPECT_EQ(enginePins.coils[0].getLogicValue(), false);
	EXPECT_EQ(enginePins.trailingCoils[0].getLogicValue(), false);

	// Now enable trailing sparks
	engineConfiguration->enableTrailingSparks = true;

	// Fire trigger fall - should schedule ignition chargings (rising edges)
	eth.fireFall(20);
	eth.moveTimeForwardMs(18);
	eth.executeActions();

	// Primary low, scheduling trailing
	EXPECT_EQ(enginePins.coils[0].getLogicValue(), true);
	EXPECT_EQ(enginePins.trailingCoils[0].getLogicValue(), false);

	eth.moveTimeForwardMs(2);
	eth.executeActions();

	// and secondary coils should be low
	EXPECT_EQ(enginePins.trailingCoils[0].getLogicValue(), true);

	// Fire trigger rise - should schedule ignition firings
	eth.fireRise(0);
	eth.moveTimeForwardMs(1);
	eth.executeActions();

	// Primary goes low, scheduling trailing
	EXPECT_EQ(enginePins.coils[0].getLogicValue(), false);
	EXPECT_EQ(enginePins.trailingCoils[0].getLogicValue(), true);

	eth.moveTimeForwardMs(1);
	eth.executeActions();
	// secondary coils should be low
	EXPECT_EQ(enginePins.trailingCoils[0].getLogicValue(), false);
}

TEST(ignition, CylinderTimingTrim) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);

	// Base timing 15 degrees
	setTable(config->ignitionTable, 15);

	// negative numbers retard timing, positive advance
	setTable(config->ignTrims[0].table, -4);
	setTable(config->ignTrims[1].table, -2);
	setTable(config->ignTrims[2].table, 2);
	setTable(config->ignTrims[3].table, 4);

	// run the ignition math
	engine->periodicFastCallback();

	// Check that each cylinder gets the expected timing
	float unadjusted = 15;
	EXPECT_NEAR(engine->cylinders[0].getIgnitionTimingBtdc(), unadjusted - 4, EPS4D);
	EXPECT_NEAR(engine->cylinders[1].getIgnitionTimingBtdc(), unadjusted - 2, EPS4D);
	EXPECT_NEAR(engine->cylinders[2].getIgnitionTimingBtdc(), unadjusted + 2, EPS4D);
	EXPECT_NEAR(engine->cylinders[3].getIgnitionTimingBtdc(), unadjusted + 4, EPS4D);
}

TEST(ignition, oddCylinderWastedSpark) {
	testing::StrictMock<MockExecutor> mockExec;

	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engine->scheduler.setMockExecutor(&mockExec);
	setCylinderCount(1);
	engineConfiguration->firingOrder = FO_1;
	engineConfiguration->ignitionMode = IM_WASTED_SPARK;

	efitick_t nowNt1 = getTimeNowNt() + 1000000;
	efitick_t nowNt2 = nowNt1 + US2NT(36000);

	engine->rpmCalculator.oneDegreeUs = 100;

	{
		testing::InSequence is;

		// Should schedule one dwell+fire pair:
		// Dwell 5 deg from now
		float nt1deg = USF2NT(engine->rpmCalculator.oneDegreeUs);
		efitick_t startTime = nowNt1 + nt1deg * 5;
		EXPECT_CALL(mockExec, schedule(testing::NotNull(), _, startTime, _)).WillOnce(testing::Return(true));
		// Spark 15 deg from now
		efitick_t endTime = startTime + nt1deg * 10;
		EXPECT_CALL(mockExec, schedule(testing::NotNull(), _, endTime, _)).WillOnce(testing::Return(true));

		// The mock never dispatches. Explicitly retire its two timers before slot reuse.
		EXPECT_CALL(mockExec, cancel(_)).Times(2);

		// Should schedule second dwell+fire pair, the out of phase copy
		// Dwell 5 deg from now
		startTime = nowNt2 + nt1deg * 5;
		EXPECT_CALL(mockExec, schedule(testing::NotNull(), _, startTime, _)).WillOnce(testing::Return(true));
		// Spark 15 deg from now
		endTime = startTime + nt1deg * 10;
		EXPECT_CALL(mockExec, schedule(testing::NotNull(), _, endTime, _)).WillOnce(testing::Return(true));
	}

	engine->ignitionState.sparkDwell = 1;

	// dwell should start at 15 degrees ATDC and firing at 25 deg ATDC
	engine->ignitionState.dwellAngle = 10;
	engine->cylinders[0].setIgnitionTimingBtdc(-25);
	engine->engineState.useOddFireWastedSpark = true;
	engineConfiguration->minimumIgnitionTiming = -25;

	// expect to schedule the on-phase dwell and spark (not the wasted spark copy)
	onTriggerEventSparkLogic({nowNt1, {10}, {30}, {10}, {30}});

	engine->ignitionEvents.invalidate();

	// expect to schedule second events, the out-of-phase dwell and spark (the wasted spark copy)
	onTriggerEventSparkLogic({nowNt2, {370}, {390}, {370}, {390}});
	engine->scheduler.setMockExecutor(nullptr);
}

TEST(ignition, oddCylinderWastedSparkEdges) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setCylinderCount(1);
	engineConfiguration->ignitionMode = IM_WASTED_SPARK;
	engine->rpmCalculator.oneDegreeUs = 100;
	engine->ignitionState.sparkDwell = 1;

	// dwell should start at 15 degrees ATDC and firing at 25 deg ATDC
	engine->ignitionState.dwellAngle = 10;
	engine->cylinders[0].setIgnitionTimingBtdc(-25);
	engine->engineState.useOddFireWastedSpark = true;
	engineConfiguration->minimumIgnitionTiming = -25;

	// Actually dispatch the first pair before reusing its slot 360 degrees later.
	OutputRecorder recorder;
	for (float phase : {10.f, 370.f}) {
		auto start = getTimeNowUs();
		onTriggerEventSparkLogic({getTimeNowNt(), {phase}, {phase + 20}, {phase}, {phase + 20}});
		eth.moveTimeForwardAndInvokeEventsUs(36000);
		auto pulses = recorder.pulses(OutputKind::Coil, 0);
		ASSERT_EQ(1u, pulses.size());
		EXPECT_EQ(start + 500, pulses.front().startUs);
		EXPECT_EQ(start + 1500, pulses.front().endUs);
		EXPECT_FALSE(pulses.front().stillActive);
		recorder.clear();
	}
}

TEST(ignition, coilDutyCycleIssue977) {
	EngineTestHelper eth(engine_type_e::FORD_ASPIRE_1996);

	int rpm = 2000;
	engine->rpmCalculator.setRpmValue(rpm);
	engine->ignitionState.updateDwell(rpm, false);
	ASSERT_EQ(4, engine->ignitionState.getDwell()) << "running dwell";

	ASSERT_NEAR(26.66666, getCoilDutyCycle(rpm), 0.0001);
}

TEST(ignition, dwellFollowsRpm) {
	EngineTestHelper eth(engine_type_e::FORD_ASPIRE_1996);

	engineConfiguration->crankingTimingAngle = 31;

	int rpm = 2000;
	engine->rpmCalculator.setRpmValue(rpm);
	engine->ignitionState.updateDwell(rpm, false);
	EXPECT_NEAR_M4(4, engine->ignitionState.getDwell());

	engine->rpmCalculator.setRpmValue(6000);
	engine->ignitionState.updateDwell(6000, false);
	EXPECT_NEAR_M4(3.25, engine->ignitionState.getDwell());
}

TEST(ignition, crankingAdvanceAutoTaper) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);

	engineConfiguration->useSeparateAdvanceForCranking = false;
	engineConfiguration->timingMode = TM_FIXED;
	engineConfiguration->fixedTiming = 20;
	engineConfiguration->crankingTimingAngle = 10;
	engineConfiguration->cranking.rpm = 400;

	auto& ign = engine->ignitionState;

	// Held at the cranking angle up to half the cranking RPM
	EXPECT_NEAR(10, ign.getAdvance(50, 100, true), EPS4D);
	EXPECT_NEAR(10, ign.getAdvance(200, 100, true), EPS4D);

	// Tapers linearly to running timing at the cranking RPM
	EXPECT_NEAR(15, ign.getAdvance(300, 100, true), EPS4D);
	EXPECT_NEAR(20, ign.getAdvance(400, 100, true), EPS4D);

	// A low RPM reading earlier on doesn't change the taper later
	EXPECT_NEAR(10, ign.getAdvance(20, 100, true), EPS4D);
	EXPECT_NEAR(10, ign.getAdvance(200, 100, true), EPS4D);
	EXPECT_NEAR(15, ign.getAdvance(300, 100, true), EPS4D);
}

namespace {
EnginePhaseInfo sparkTooth(float start, float end) {
	return {getTimeNowNt(), getTriggerCentral()->toTrgPhase({start}), getTriggerCentral()->toTrgPhase({end}),
			{start}, {end}};
}

void prepareSix(float rpm, float advance, float dwell = 6) {
	setCylinderCount(6);
	for (int pin : {1, 4}) {
		enginePins.coils[pin].setLow();
		enginePins.trailingCoils[pin].setLow();
	}
	engineConfiguration->ignitionMode = IM_WASTED_SPARK;
	engineConfiguration->isIgnitionEnabled = true;
	engineConfiguration->isInjectionEnabled = false;
	engineConfiguration->maximumIgnitionTiming = 50;
	prepareOutputSignals();
	for (auto& cylinder : engine->cylinders) {
		cylinder.setIgnitionTimingBtdc(advance);
	}
	engine->ignitionState.sparkDwell = dwell;
	engine->ignitionState.dwellAngle = 0.006f * rpm * dwell;
	initializeIgnitionActions();
}

void runTransition(float prepRpm, float rpm, float advance = 18.66f) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setTimeNowUs(500000);
	prepareSix(prepRpm, 10 + (prepRpm - 200) * 0.00465f);
	auto& event = engine->ignitionEvents.elements[4];
	ASSERT_EQ(0x12, event.calculateIgnitionOutputMask());
	ASSERT_GE(event.dwellAngle, 456);
	ASSERT_LT(event.dwellAngle, 462);
	// Prior slot age is illustrative. Only actual pin writes determine success.
	event.actualDwellTimer.reset(getTimeNowNt() - US2NT(322945));
	engine->rpmCalculator.oneDegreeUs = 1e6f / (6 * rpm);
	engine->ignitionState.sparkDwell = 3;
	engine->ignitionState.dwellAngle = 0.018f * rpm;
	engine->cylinders[1].setIgnitionTimingBtdc(advance);
	OutputRecorder recorder;
	onTriggerEventSparkLogic(sparkTooth(456, 462));
	eth.moveTimeForwardAndInvokeEventsUs(20000);
	// HIGH is already due at this tooth. The release request precedes
	// 80% of live dwell, so expect precisely the live minimum, not the
	// old 6 ms minimum or a forced 4.5 ms cutoff.
	EXPECT_EQ(4u, recorder.writes().size());
	EXPECT_EQ(0u, recorder.redundantOffCount(OutputKind::Coil));
	for (int pin : {1, 4}) {
		auto pulses = recorder.pulses(OutputKind::Coil, pin);
		ASSERT_EQ(1u, pulses.size());
		EXPECT_FALSE(pulses.front().stillActive);
		EXPECT_FALSE(enginePins.coils[pin].getLogicValue());
		EXPECT_LE(pulses.front().durationMs(), 4.501f);
		EXPECT_EQ(500000, pulses.front().startUs);
		EXPECT_NEAR(502400, pulses.front().endUs, 1);
	}
	EXPECT_EQ(0, engine->scheduler.size());
	EXPECT_EQ(0, engine->module<TriggerScheduler>()->getQueueSizeForUnitTest());
}
} // namespace

TEST(IgnitionOrder, Reversed) {
	runTransition(234, 430);
}

TEST(IgnitionOrder, Control) {
	runTransition(237, 430);
}

TEST(IgnitionOrder, ReversalBoundary) {
	for (int rpm : {430, 444}) {
		for (int preparation = 230; preparation <= 242; preparation++) {
			SCOPED_TRACE(::testing::Message() << "prep " << preparation << " schedule " << rpm);
			runTransition(preparation, rpm);
		}
	}
}

namespace {
// At 500 RPM, prepare charge at 461 and release at 470. A 300 us/degree
// scheduling clock puts HIGH exactly 1500 us after the 456 degree tooth.
void preparePair() {
	setTimeNowUs(100000);
	prepareSix(500, 10, 3);
	engine->rpmCalculator.oneDegreeUs = 300;
}

void checkPair(OutputRecorder& recorder, int start, int duration) {
	for (int pin : {1, 4}) {
		auto pulses = recorder.pulses(OutputKind::Coil, pin);
		ASSERT_EQ(1u, pulses.size());
		EXPECT_FALSE(pulses[0].stillActive);
		EXPECT_EQ(start, pulses[0].startUs);
		EXPECT_NEAR(duration, pulses[0].endUs - pulses[0].startUs, 1);
		EXPECT_FALSE(enginePins.coils[pin].getLogicValue());
	}
	EXPECT_EQ(0u, recorder.redundantOffCount(OutputKind::Coil));
	EXPECT_EQ(0, engine->scheduler.size());
	EXPECT_EQ(0, engine->module<TriggerScheduler>()->getQueueSizeForUnitTest());
}

void noOp(void*) {}
} // namespace

TEST(IgnitionOrder, EqualAndQuantizedDeadlines) {
	for (bool otherHead : {false, true}) {
		for (int step = -10; step <= 10; step++) {
			SCOPED_TRACE(::testing::Message() << "head " << otherHead << " step " << step);
			EngineTestHelper eth(engine_type_e::TEST_ENGINE);
			preparePair();
			// The queue treats ties at the head differently from ties behind it.
			scheduling_s other;
			if (otherHead) {
				engine->scheduler.schedule("earlier", &other, getTimeNowNt() + US2NT(100), {noOp, nullptr});
			}
			engine->cylinders[1].setIgnitionTimingBtdc(19 + step * 0.0005f);
			OutputRecorder recorder;
			onTriggerEventSparkLogic(sparkTooth(456, 462));
			eth.moveTimeForwardAndInvokeEventsUs(20000);
			for (int pin : {1, 4}) {
				auto pulses = recorder.pulses(OutputKind::Coil, pin);
				ASSERT_EQ(1u, pulses.size());
				EXPECT_FALSE(pulses[0].stillActive);
				EXPECT_EQ(100000, pulses[0].startUs);
				EXPECT_NEAR(2405, pulses[0].endUs - pulses[0].startUs, 6);
			}
			EXPECT_EQ(0u, recorder.redundantOffCount(OutputKind::Coil));
			EXPECT_EQ(0, engine->scheduler.size());
		}
	}
}

TEST(IgnitionOrder, QueuedReleaseCannotExtendLimit) {
	// Normal tooth, missing tooth, rapid deceleration, late tooth and
	// accelerated arrival before the previously scheduled charge.
	for (int edge : {3600, -1, 5400, 7000, 500}) {
		SCOPED_TRACE(edge);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		preparePair();
		OutputRecorder recorder;
		auto before = engine->outputChannels.overdwellSparkCounter;
		onTriggerEventSparkLogic(sparkTooth(456, 462));
		auto& scheduler = engine->module<TriggerScheduler>();
		ASSERT_EQ(1, scheduler->getQueueSizeForUnitTest());
		if (edge >= 0) {
			eth.moveTimeForwardAndInvokeEventsUs(edge);
			engine->rpmCalculator.oneDegreeUs = edge == 5400 ? 1000 : 300;
			scheduler->onEnginePhase(500, sparkTooth(468, 474));
		}
		eth.moveTimeForwardAndInvokeEventsUs(20000);
		if (edge == 500) {
			for (auto& pulse : recorder.pulses(OutputKind::Coil)) {
				EXPECT_NEAR(2405, pulse.endUs - pulse.startUs, 6);
			}
			ASSERT_EQ(2u, recorder.pulses(OutputKind::Coil).size());
			EXPECT_EQ(0, engine->scheduler.size());
		} else {
			checkPair(recorder, 101500, edge == 3600 ? 2700 : 4500);
		}
		EXPECT_EQ(before + (edge == -1 || edge >= 5400), engine->outputChannels.overdwellSparkCounter);
	}
}

TEST(IgnitionOrder, CancelNormalReleaseAndLoseTeeth) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	preparePair();
	OutputRecorder recorder;
	onTriggerEventSparkLogic(sparkTooth(456, 474));
	eth.moveTimeForwardAndInvokeEventsUs(1600);
	ASSERT_TRUE(enginePins.coils[1].getLogicValue());
	engine->scheduler.cancel(&engine->ignitionEvents.elements[4].sparkEvent.scheduling);
	eth.moveTimeForwardAndInvokeEventsUs(20000);
	checkPair(recorder, 101500, 4500);
}

TEST(IgnitionOrder, LossRecoveryAndStaleActions) {
	for (int lostAt : {500, 2300}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		preparePair();
		OutputRecorder recorder;
		onTriggerEventSparkLogic(sparkTooth(456, 474));
		auto& event = engine->ignitionEvents.elements[4];
		auto high = event.primary.charge.action;
		auto low = event.sparkEvent.scheduling.action;
		ASSERT_TRUE(high && low);
		eth.moveTimeForwardAndInvokeEventsUs(lostAt);
		auto pending = event.primary.charge.action;
		if (lostAt == 500) {
			engine->triggerCentral.triggerState.onTriggerError();
			EXPECT_TRUE(recorder.writes().empty());
		} else {
			engine->OnTriggerSynchronizationLost();
			checkPair(recorder, 101500, 800);
		}
		EXPECT_EQ(0, engine->scheduler.size());
		EXPECT_FALSE(engine->ignitionEvents.isReady);
		recorder.clear();
		engine->rpmCalculator.oneDegreeUs = 300;
		onTriggerEventSparkLogic(sparkTooth(456, 474));
		high.execute();
		low.execute();
		EXPECT_TRUE(recorder.writes().empty());
		eth.moveTimeForwardAndInvokeEventsUs(1700);
		pending.execute();
		low.execute();
		ASSERT_TRUE(enginePins.coils[1].getLogicValue());
		eth.moveTimeForwardAndInvokeEventsUs(10000);
		checkPair(recorder, 101500 + lostAt, 2700);
	}
}

TEST(IgnitionOrder, CutBeforeAndDuringCharge) {
	for (int cutAt : {-1, 400, 2000}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		preparePair();
		OutputRecorder recorder;
		if (cutAt < 0) {
			getLimpManager()->fatalError();
		}
		onTriggerEventSparkLogic(sparkTooth(456, 474));
		if (cutAt >= 0) {
			eth.moveTimeForwardAndInvokeEventsUs(cutAt);
			getLimpManager()->fatalError();
		}
		eth.moveTimeForwardAndInvokeEventsUs(20000);
		if (cutAt < 1500) {
			EXPECT_TRUE(recorder.writes().empty());
			EXPECT_EQ(0, engine->scheduler.size());
		} else {
			checkPair(recorder, 101500, 2700);
		}
	}
}

TEST(IgnitionOrder, CompanionCannotStealPair) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	preparePair();
	OutputRecorder recorder;
	onTriggerEventSparkLogic(sparkTooth(456, 462));
	eth.moveTimeForwardAndInvokeEventsUs(2000);
	ASSERT_TRUE(enginePins.coils[1].getLogicValue());
	// Slot 1 aliases slot 4. Compress the intervening rotation to force overlap.
	onTriggerEventSparkLogic(sparkTooth(96, 114));
	eth.moveTimeForwardAndInvokeEventsUs(20000);
	checkPair(recorder, 101500, 4500);
	EXPECT_EQ(4u, recorder.writes().size());
	recorder.clear();
	onTriggerEventSparkLogic(sparkTooth(96, 114));
	eth.moveTimeForwardAndInvokeEventsUs(10000);
	checkPair(recorder, 123500, 2700);
}

TEST(IgnitionOrder, TrailingBoundWithoutFutureTrigger) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	preparePair();
	engineConfiguration->enableTrailingSparks = true;
	engine->engineState.trailingSparkAngle = 2;
	OutputRecorder recorder;
	onTriggerEventSparkLogic(sparkTooth(456, 462));
	eth.moveTimeForwardAndInvokeEventsUs(2300);
	ASSERT_TRUE(enginePins.trailingCoils[1].getLogicValue());
	engine->rpmCalculator.oneDegreeUs = 2000;
	eth.moveTimeForwardAndInvokeEventsUs(20000);
	checkPair(recorder, 101500, 4500);
	auto pulses = recorder.pulses(OutputKind::TrailingCoil, 1);
	ASSERT_EQ(1u, pulses.size());
	EXPECT_FALSE(pulses[0].stillActive);
	EXPECT_EQ(102100, pulses[0].startUs);
	EXPECT_EQ(106600, pulses[0].endUs);
}

TEST(IgnitionOrder, FailedCutoffCannotCharge) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	preparePair();
	OutputRecorder recorder;
	onTriggerEventSparkLogic(sparkTooth(456, 474));
	// The real event queue dispatched HIGH. Refuse just its attempt to arm protection.
	testing::NiceMock<MockExecutor> rejected;
	EXPECT_CALL(rejected, schedule(testing::StrEq("overdwell"), _, _, _)).WillOnce(Return(false));
	engine->scheduler.setMockExecutor(&rejected);
	eth.moveTimeForwardAndInvokeEventsUs(1600);
	engine->scheduler.setMockExecutor(nullptr);
	eth.moveTimeForwardAndInvokeEventsUs(10000);
	EXPECT_TRUE(recorder.writes().empty());
	EXPECT_EQ(0, engine->scheduler.size());
}

TEST(IgnitionOrder, CancelPendingChargeThenReuse) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	preparePair();
	OutputRecorder recorder;
	onTriggerEventSparkLogic(sparkTooth(456, 462));
	auto& event = engine->ignitionEvents.elements[4];
	auto staleHigh = event.primary.charge.action;
	engine->scheduler.cancel(&event.primary.charge);
	eth.moveTimeForwardAndInvokeEventsUs(20000);
	EXPECT_TRUE(recorder.writes().empty());
	onTriggerEventSparkLogic(sparkTooth(456, 474));
	staleHigh.execute();
	EXPECT_TRUE(recorder.writes().empty());
	eth.moveTimeForwardAndInvokeEventsUs(20000);
	checkPair(recorder, 121500, 2700);
}

TEST(IgnitionOrder, ExpiredChargeIsDropped) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	preparePair();
	OutputRecorder recorder;
	onTriggerEventSparkLogic(sparkTooth(456, 474));
	eth.moveTimeForwardUs(8000);
	eth.executeActions();
	EXPECT_TRUE(recorder.writes().empty());
	EXPECT_EQ(0, engine->scheduler.size());
}

TEST(IgnitionOrder, EarlyTargetOnPreviousTooth) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	preparePair();
	engine->cylinders[1].setIgnitionTimingBtdc(25);
	OutputRecorder recorder;
	onTriggerEventSparkLogic(sparkTooth(456, 462));
	eth.moveTimeForwardAndInvokeEventsUs(20000);
	checkPair(recorder, 100000, 2400);
}

TEST(IgnitionOrder, DecoderFaultPreservesRelease) {
	// Same-tooth timer, queued angle and angle already converted by a subsequent tooth.
	for (int kind : {0, 1, 2}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		preparePair();
		engine->engineState.multispark.count = 2;
		OutputRecorder recorder;
		onTriggerEventSparkLogic(sparkTooth(456, kind ? 462 : 474));
		eth.moveTimeForwardAndInvokeEventsUs(1800);
		if (kind == 2) {
			// A faster last tooth puts the release at 104000, before the old projection.
			eth.moveTimeForwardAndInvokeEventsUs(1800);
			engine->rpmCalculator.oneDegreeUs = 200;
			engine->module<TriggerScheduler>()->onEnginePhase(833, sparkTooth(468, 474));
		}
		ASSERT_TRUE(enginePins.coils[1].getLogicValue());
		engine->triggerCentral.triggerState.onTriggerError();
		engine->triggerCentral.triggerState.onTriggerError();
		ASSERT_TRUE(enginePins.coils[1].getLogicValue());
		ASSERT_EQ(0, engine->module<TriggerScheduler>()->getQueueSizeForUnitTest());

		// A different phase on recovery must not fire the old angle or steal its timer.
		engine->rpmCalculator.oneDegreeUs = 100;
		initializeIgnitionActions();
		engine->module<TriggerScheduler>()->onEnginePhase(1667, sparkTooth(470, 476));
		eth.moveTimeForwardAndInvokeEventsUs(20000);
		checkPair(recorder, 101500, kind == 2 ? 2500 : 2700);
	}
}

TEST(IgnitionOrder, DecoderFaultWithoutFurtherTeeth) {
	for (int advance : {0, 10, 16}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		preparePair();
		engine->cylinders[1].setIgnitionTimingBtdc(advance);
		OutputRecorder recorder;
		onTriggerEventSparkLogic(sparkTooth(456, 462));
		eth.moveTimeForwardAndInvokeEventsUs(2600);
		engine->triggerCentral.triggerState.onTriggerError();
		eth.moveTimeForwardAndInvokeEventsUs(20000);
		if (advance == 0) {
			// The later coherent start still needs a tooth. Discard it.
			EXPECT_TRUE(recorder.writes().empty());
			EXPECT_EQ(0, engine->scheduler.size());
			EXPECT_EQ(0, engine->module<TriggerScheduler>()->getQueueSizeForUnitTest());
		} else if (advance == 10) {
			checkPair(recorder, 101500, 2700);
		} else {
			// The projected edge already passed before the error.
			checkPair(recorder, 100000, 4500);
		}
	}
}

TEST(IgnitionOrder, DecoderFaultDuringMinimumDwellRetry) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	preparePair();
	engine->cylinders[1].setIgnitionTimingBtdc(20);
	OutputRecorder recorder;
	onTriggerEventSparkLogic(sparkTooth(456, 474));
	eth.moveTimeForwardAndInvokeEventsUs(1700);
	ASSERT_TRUE(enginePins.coils[1].getLogicValue());
	ASSERT_TRUE(engine->ignitionEvents.elements[4].sparkEvent.scheduling.action);
	engine->triggerCentral.triggerState.onTriggerError();
	eth.moveTimeForwardAndInvokeEventsUs(20000);
	checkPair(recorder, 100000, 2400);
}

TEST(IgnitionOrder, DecoderFaultDuringTrailing) {
	for (int fault : {1800, 2300}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		preparePair();
		engineConfiguration->enableTrailingSparks = true;
		engine->engineState.trailingSparkAngle = 2;
		OutputRecorder recorder;
		onTriggerEventSparkLogic(sparkTooth(456, 462));
		eth.moveTimeForwardAndInvokeEventsUs(fault);
		engine->triggerCentral.triggerState.onTriggerError();
		eth.moveTimeForwardAndInvokeEventsUs(20000);
		checkPair(recorder, 101500, 2700);
		auto trailing = recorder.pulses(OutputKind::TrailingCoil, 1);
		if (fault < 2100) {
			EXPECT_TRUE(trailing.empty());
		} else {
			ASSERT_EQ(1u, trailing.size());
			EXPECT_EQ(102100, trailing[0].startUs);
			EXPECT_EQ(104800, trailing[0].endUs);
		}
	}
}

TEST(IgnitionOrder, WatchdogLayoutAndPinRemoval) {
	for (int path : {0, 1, 2}) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		preparePair();
		if (path == 2) {
			enginePins.coils[1].initPin("test ignition", Gpio::A6);
			engineConfiguration->ignitionPins[1] = Gpio::Unassigned;
			ASSERT_TRUE(enginePins.coils[1].isInitialized());
		}
		OutputRecorder recorder;
		onTriggerEventSparkLogic(sparkTooth(456, 462));
		eth.moveTimeForwardAndInvokeEventsUs(2300);
		ASSERT_TRUE(enginePins.coils[1].getLogicValue());
		if (path == 0) {
			engine->triggerCentral.isSpinningJustForWatchdog = true;
			engine->efiWatchdog();
		} else if (path == 1) {
			prepareOutputSignals();
		} else {
			enginePins.unregisterPins();
			EXPECT_FALSE(enginePins.coils[1].isInitialized());
		}
		eth.moveTimeForwardAndInvokeEventsUs(20000);
		checkPair(recorder, 101500, path == 1 ? 2700 : 800);
	}
}

TEST(IgnitionOrder, TrailingIsOneDelayedCopyOfMain) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	preparePair();
	engineConfiguration->enableTrailingSparks = true;
	engine->engineState.trailingSparkAngle = 2;
	auto& extra = engine->engineState.multispark;
	extra.delay = efidur_t{(uint32_t)USF2NT(500)};
	extra.dwell = efidur_t{(uint32_t)USF2NT(1000)};
	extra.dwellMs = 1;
	extra.count = 2;
	OutputRecorder recorder;
	onTriggerEventSparkLogic(sparkTooth(456, 474));
	eth.moveTimeForwardAndInvokeEventsUs(2300);
	engine->rpmCalculator.oneDegreeUs = 100;
	eth.moveTimeForwardAndInvokeEventsUs(10000);

	auto main = recorder.pulses(OutputKind::Coil, 1);
	auto trailing = recorder.pulses(OutputKind::TrailingCoil, 1);
	ASSERT_EQ(3u, main.size());
	ASSERT_EQ(1u, trailing.size());
	EXPECT_EQ(101500, main[0].startUs);
	EXPECT_EQ(104200, main[0].endUs);
	EXPECT_EQ(main[0].startUs + 600, trailing[0].startUs);
	EXPECT_EQ(main[0].endUs + 600, trailing[0].endUs);
	EXPECT_EQ(105700, main[1].endUs);
	EXPECT_EQ(107200, main[2].endUs);
	EXPECT_EQ(0, engine->scheduler.size());
}

TEST(IgnitionOrder, RetardAtAndBeyondDwellBudget) {
	// Known before HIGH. The two edges must move together, even when the
	// target exceeds the budget of the old start.
	for (int retard = 0; retard <= 25; retard++) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		setTimeNowUs(100000);
		prepareSix(1000, 25, 3);
		engine->rpmCalculator.oneDegreeUs = 1e6f / 6000;
		engine->cylinders[1].setIgnitionTimingBtdc(25 - retard);
		OutputRecorder recorder;
		onTriggerEventSparkLogic(sparkTooth(432, 438));
		for (int phase = 438; phase <= 492; phase += 6) {
			eth.moveTimeForwardAndInvokeEventsUs(1000);
			auto tooth = sparkTooth(phase, phase + 6);
			engine->module<TriggerScheduler>()->onEnginePhase(1000, tooth);
			onTriggerEventSparkLogic(tooth);
		}
		for (int pin : {1, 4}) {
			auto pulses = recorder.pulses(OutputKind::Coil, pin);
			ASSERT_EQ(1u, pulses.size());
			EXPECT_FALSE(pulses[0].stillActive);
			EXPECT_NEAR(100000 + (5 + retard) * 1000.0 / 6, pulses[0].startUs, 1.01);
			EXPECT_NEAR(100000 + (23 + retard) * 1000.0 / 6, pulses[0].endUs, 1.01);
			EXPECT_NEAR(3000, pulses[0].endUs - pulses[0].startUs, 1);
		}
		EXPECT_EQ(0u, recorder.redundantOffCount(OutputKind::Coil));
		EXPECT_EQ(0, engine->scheduler.size());
		EXPECT_EQ(0, engine->module<TriggerScheduler>()->getQueueSizeForUnitTest());
	}
}

TEST(IgnitionOrder, DecoderFaultUsesLastAcceptedTooth) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	preparePair();
	OutputRecorder recorder;
	onTriggerEventSparkLogic(sparkTooth(456, 462));
	eth.moveTimeForwardAndInvokeEventsUs(2100);
	// 6 degrees in 2100 us, with another 8 to the target.
	engine->rpmCalculator.oneDegreeUs = 350;
	engine->module<TriggerScheduler>()->onEnginePhase(476, sparkTooth(462, 468));
	eth.moveTimeForwardAndInvokeEventsUs(300);
	engine->rpmCalculator.oneDegreeUs = 25; // Bad edge, never accepted by the scheduler.
	engine->triggerCentral.triggerState.onTriggerError();
	eth.moveTimeForwardAndInvokeEventsUs(20000);
	checkPair(recorder, 101500, 3400);
}

TEST(IgnitionOrder, RetargetInvalidatesReleaseButKeepsOriginalCutoff) {
	// The original target fits within this tooth. Change the command while charging,
	// then replay the detached original release after the minimum dwell.
	for (int extra : {6, 15, 25}) {
		SCOPED_TRACE(extra);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		setTimeNowUs(100000);
		prepareSix(1000, 25, 3);
		engine->rpmCalculator.oneDegreeUs = 1e6f / 6000;
		OutputRecorder pins;
		auto& event = engine->ignitionEvents.elements[4];
		auto& log = engine->torqueReductionController;
		onTriggerEventSparkLogic(sparkTooth(432, 462));
		eth.moveTimeForwardAndInvokeEventsUs(1000);
		ASSERT_TRUE(enginePins.coils[1].getLogicValue());
		const auto deadline = event.primary.deadline;
		auto original = event.sparkEvent.scheduling.action;
		ASSERT_TRUE(original);
		engine->cylinders[1].setIgnitionTimingBtdc(25 - extra);
		eth.moveTimeForwardAndInvokeEventsUs(2833);
		EXPECT_EQ(deadline, event.primary.deadline);
		EXPECT_TRUE(enginePins.coils[1].getLogicValue());
		original.execute();
		ASSERT_TRUE(enginePins.coils[1].getLogicValue());
		ASSERT_TRUE(enginePins.coils[4].getLogicValue());
		eth.moveTimeForwardAndInvokeEventsUs(12000);
		checkPair(pins, 100833, extra == 6 ? 4000 : 4500);
		EXPECT_NE(0, log.sparkLimitFlags & 16);
		EXPECT_EQ(extra > 9, bool(log.sparkLimitFlags & 8));
		EXPECT_EQ(extra > 9, bool(log.sparkLimitFlags & 128));
		EXPECT_NE(0, log.sparkLimitCount);
	}
}

TEST(IgnitionOrder, LateDwellIncreaseDoesNotMoveSparkPastReachableTarget) {
	// Slot 4, 20 BTDC, prepared 2 ms at 1000 RPM. HIGH was 448, LOW 460.
	// The longer 5 ms request needs 4 ms minimum, the shorter one 1.6.
	for (int scenario : {0, 1, 2, 3}) {
		SCOPED_TRACE(scenario);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		setTimeNowUs(100000);
		prepareSix(1000, 20, 2);
		engine->rpmCalculator.oneDegreeUs = 1e6f / 6000;
		engine->ignitionState.sparkDwell = 5;
		engine->ignitionState.dwellAngle = 30;
		const bool infeasible = scenario == 3;
		if (infeasible) {
			engine->cylinders[1].setIgnitionTimingBtdc(31);
		}
		OutputRecorder recorder;
		// With 3.667 ms lead the shorter pulse must start later. A blind
		// start at the tooth and a 3 ms cutoff would still spark early.
		const int start = scenario == 0 ? 424 : infeasible ? 444 : 438;
		onTriggerEventSparkLogic(sparkTooth(start, 468));
		auto& slot = engine->ignitionEvents.elements[4];
		if (scenario == 2) {
			engine->scheduler.cancel(&slot.sparkEvent.scheduling);
		}
		eth.moveTimeForwardAndInvokeEventsUs(12000);
		const bool retained = scenario == 1 || scenario == 2;
		EXPECT_EQ(retained ? 2 : 5, slot.intendedDwell);
		EXPECT_EQ(5, slot.sparkDwell);
		EXPECT_EQ(scenario != 0, bool(engine->torqueReductionController.sparkLimitFlags & 2));
		for (int pin : {1, 4}) {
			auto pulses = recorder.pulses(OutputKind::Coil, pin);
			ASSERT_EQ(1u, pulses.size());
			EXPECT_FALSE(pulses.front().stillActive);
			EXPECT_NEAR(retained ? 101666 : infeasible ? 100000 : 101000, pulses.front().startUs, 1);
			EXPECT_NEAR(retained ? (scenario == 2 ? 104666 : 103666) : infeasible ? 104000 : 106000,
						pulses.front().endUs, infeasible ? 11 : 1);
		}
		EXPECT_EQ(0, engine->scheduler.size());
		EXPECT_EQ(0, engine->module<TriggerScheduler>()->getQueueSizeForUnitTest());
	}
}

TEST(IgnitionOrder, RetainedDwellLastsOnlyOnePassage) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setTimeNowUs(100000);
	prepareSix(7500, 20, 2);
	engine->rpmCalculator.oneDegreeUs = 1e6f / 45000;
	engine->ignitionState.sparkDwell = 5;
	engine->ignitionState.dwellAngle = 225;
	OutputRecorder recorder;
	// STEP 1303. At 366 deg only 2.089 ms remain. Without the fallback
	// 80% of 5 ms places LOW 86 degrees late. Follow the next two TDCs.
	for (int angle = 366; angle <= 1188; angle += 6) {
		eth.setTimeAndInvokeEventsUs(100000 + int(std::round((angle - 366) * 1000.0 / 45)));
		auto phase = sparkTooth(angle % 720, (angle + 6) % 720);
		engine->module<TriggerScheduler>()->onEnginePhase(7500, phase);
		onTriggerEventSparkLogic(phase);
	}
	eth.moveTimeForwardAndInvokeEventsUs(10000);
	for (int pin : {1, 4}) {
		auto pulses = recorder.pulses(OutputKind::Coil, pin);
		ASSERT_EQ(3u, pulses.size());
		for (int i = 0; i < 3; i++) {
			EXPECT_FALSE(pulses[i].stillActive);
			EXPECT_NEAR(100000 + (94 + i * 360) * 1000.0 / 45, pulses[i].endUs, 2);
			EXPECT_NEAR(i == 0 ? 2000 : 5000, pulses[i].endUs - pulses[i].startUs, 2);
		}
	}
	EXPECT_TRUE(engine->torqueReductionController.sparkLimitFlags & 2);
	EXPECT_EQ(0, engine->scheduler.size());
	EXPECT_EQ(0, engine->module<TriggerScheduler>()->getQueueSizeForUnitTest());
}
