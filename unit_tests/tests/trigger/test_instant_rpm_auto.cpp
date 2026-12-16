/*
 * @file test_instant_rpm_auto.cpp
 *
 * Instant RPM is used automatically for triggers with 24 or more teeth per engine cycle,
 * see shouldUseInstantRpm() in rpm_calculator.cpp
 */

#include "pch.h"

static size_t getPrimaryTeethPerCycle(trigger_type_e type, bool skippedWheelOnCam = false) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);

	engineConfiguration->skippedWheelOnCam = skippedWheelOnCam;
	eth.setTriggerType(type);

	return engine->triggerCentral.triggerShape.primaryTeethPerCycle;
}

TEST(instantRpm, teethPerEngineCycle) {
	// One tooth on the crank means two teeth per engine cycle
	EXPECT_EQ(2u, getPrimaryTeethPerCycle(trigger_type_e::TT_ONE));

	// A 12 tooth crank wheel is exactly the cutoff for automatic instant RPM
	EXPECT_EQ(24u, getPrimaryTeethPerCycle(trigger_type_e::TT_12_TOOTH_CRANK));

	// Honda K has 12 evenly spaced teeth plus one extra
	EXPECT_EQ(26u, getPrimaryTeethPerCycle(trigger_type_e::TT_HONDA_K_CRANK_12_1));

	// 58 teeth on the crank, twice per engine cycle
	EXPECT_EQ(116u, getPrimaryTeethPerCycle(trigger_type_e::TT_TOOTHED_WHEEL_60_2));

	// The same wheel on the cam only turns once per engine cycle
	EXPECT_EQ(58u, getPrimaryTeethPerCycle(trigger_type_e::TT_TOOTHED_WHEEL_60_2, /*skippedWheelOnCam*/ true));

	// Only the primary wheel counts, the 4 teeth of this trigger's cam wheel don't help
	EXPECT_EQ(2u, getPrimaryTeethPerCycle(trigger_type_e::TT_MAZDA_MIATA_NA));
}

TEST(instantRpm, cylinderChannelsSaturateWithoutClippingHistory) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	eth.setTriggerType(trigger_type_e::TT_12_TOOTH_CRANK);
	engineConfiguration->instantRpmRange = 90;
	engineConfiguration->cylContributionWindow = 90;
	engineConfiguration->cylContributionPhase = 0;

	auto& tc = engine->triggerCentral;
	auto& details = tc.triggerFormDetails;
	const auto previous = tc.triggerShape.findAngleIndex(&details, 630);
	ASSERT_EQ(details.eventAngles[0], 0);
	ASSERT_EQ(details.eventAngles[previous], 630);

	EnginePhaseInfo phase{};
	phase.currentEngPhase = EngPhase{0};
	phase.nextEngPhase = EngPhase{1};
	auto sample = [&](int elapsedUs, int rpm, int delta) {
		phase.timestamp = phase.timestamp + US2NT(20000);
		tc.instantRpm.timeOfLastEvent[previous] = phase.timestamp - US2NT(elapsedUs);
		tc.instantRpm.updateInstantRpm(tc.triggerShape, &details, 0, phase);
		EXPECT_EQ(engine->outputChannels.cylinderRpm[0], rpm);
		EXPECT_EQ(engine->outputChannels.cylinderRpmDelta[0], delta);
	};

	// A quarter revolution in 200 us gives 75,000 RPM. Repeating it must produce zero delta.
	sample(200, UINT16_MAX, INT8_MAX);
	EXPECT_FLOAT_EQ(tc.instantRpm.getInstantRpm(), 75000.0f);
	sample(200, UINT16_MAX, 0);
	sample(15000, 1000, INT8_MIN);
	sample(16000, 937, -62);
	sample(15000, 1000, 62);
}
