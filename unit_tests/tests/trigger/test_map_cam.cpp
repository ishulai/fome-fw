

#include "pch.h"
#include "trigger_central.h"
#include "spark_logic.h"

TEST(trigger, map_cam_by_magic_point) {

	EngineTestHelper eth(engine_type_e::TEST_CRANK_ENGINE);
	engineConfiguration->isFasterEngineSpinUpEnabled = false;

	engineConfiguration->camInputs[0] = Gpio::A0;
	engineConfiguration->vvtMode[0] = VVT_MAP_V_TWIN;
	eth.engine.periodicFastCallback(); // trigger limp mode
	ASSERT_FALSE(getLimpManager()->allowIgnition());
	ASSERT_FALSE(getLimpManager()->allowInjection());
	ASSERT_EQ(ClearReason::EnginePhase, getLimpManager()->allowIgnition().reason);
	ASSERT_EQ(ClearReason::EnginePhase, getLimpManager()->allowInjection().reason);

	engine->outputChannels.instantMAPValue = 100;

	engineConfiguration->mapCamDetectionAnglePosition = 90;

	eth.smartFireTriggerEvents2(/*count*/ 10, /*delayMs*/ 200);
	ASSERT_EQ(150, Sensor::getOrZero(SensorType::Rpm)) << "RPM";

	ASSERT_EQ(0, engine->triggerCentral.triggerState.m_camResyncCounter);

	// A phase cut owns no coil and must not issue an unpaired release.
	ASSERT_EQ(0, engine->scheduler.size());
	EXPECT_EQ(0, engine->ignitionEvents.chargedMask);
	for (size_t i = 0; i < engine->engineState.cylinderCount; i++) {
		EXPECT_FALSE(enginePins.coils[i].getLogicValue());
	}

	engine->outputChannels.instantMAPValue = 120;
	eth.smartFireTriggerEvents2(/*count*/ 4, /*delayMs*/ 200);

	ASSERT_EQ(1, engine->triggerCentral.triggerState.m_camResyncCounter);

	ASSERT_EQ(ClearReason::None, getLimpManager()->allowIgnition().reason);
	ASSERT_EQ(ClearReason::None, getLimpManager()->allowInjection().reason);

	// We have "VVT" sync, things should be scheduled!
	ASSERT_EQ(2, engine->scheduler.size());
	eth.assertEvent5("spark down#0", 0, (void*)turnSparkPinHigh, 185333);
	eth.assertEvent5("spark down#1", 1, (void*)fireSparkAndPrepareNextSchedule, 188333);
}
