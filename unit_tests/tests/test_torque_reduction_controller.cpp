#include "pch.h"

#include "limp_manager.h"
#include "torque_reduction_controller.h"

namespace {
// Retard table axis spans requests 0..0.7 and ramps to 14 deg. Beyond 0.7 the request runs
// off the end of the table, so retard holds at 14 deg and cut takes over, ramping to a full
// cut at a request of 1.
void setupCalibration() {
	copyArray(config->torqueReductionRetardReqBins, {0.0f, 0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f});
	copyArray(config->torqueReductionRetard, {0, 2, 4, 6, 8, 10, 12, 14});
}
} // namespace

TEST(TorqueReduction, RetardOnlyWithinTableAxis) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupCalibration();

	auto& dut = engine->torqueReductionController;

	// No reduction requested: no retard, no cut
	{
		auto out = dut.getReduction(0);
		EXPECT_NEAR(out.retardDeg, 0, 0.1);
		EXPECT_NEAR(out.cutFraction, 0, 0.001);
	}

	// Within the table axis: retard from the table, still no cut
	{
		auto out = dut.getReduction(0.4f);
		EXPECT_NEAR(out.retardDeg, 8, 0.1);
		EXPECT_NEAR(out.cutFraction, 0, 0.001);
	}

	// At the end of the table axis: retard pinned at max, cut still zero
	{
		auto out = dut.getReduction(0.7f);
		EXPECT_NEAR(out.retardDeg, 14, 0.1);
		EXPECT_NEAR(out.cutFraction, 0, 0.001);
	}
}

TEST(TorqueReduction, CutSupplementsBeyondTableAxis) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	config->torqueReductionAllowSparkCut = true;
	setupCalibration();

	auto& dut = engine->torqueReductionController;

	// Halfway past the end of the axis: retard held at max, cut remaps to 0.5
	{
		auto out = dut.getReduction(0.85f);
		EXPECT_NEAR(out.retardDeg, 14, 0.1);
		EXPECT_NEAR(out.cutFraction, 0.5f, 0.001);
	}

	// Full reduction: max retard plus full cut
	{
		auto out = dut.getReduction(1.0f);
		EXPECT_NEAR(out.retardDeg, 14, 0.1);
		EXPECT_NEAR(out.cutFraction, 1.0f, 0.001);
	}
}

TEST(TorqueReduction, ClampsOutOfRangeRequest) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	config->torqueReductionAllowSparkCut = true;
	setupCalibration();

	auto& dut = engine->torqueReductionController;

	auto below = dut.getReduction(-0.5f);
	EXPECT_NEAR(below.retardDeg, 0, 0.1);
	EXPECT_NEAR(below.cutFraction, 0, 0.001);

	auto above = dut.getReduction(2.0f);
	EXPECT_NEAR(above.retardDeg, 14, 0.1);
	EXPECT_NEAR(above.cutFraction, 1.0f, 0.001);
}

TEST(TorqueReduction, TableAxisToFullRequestNeverCuts) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	config->torqueReductionAllowSparkCut = true;

	// When the table axis already reaches a request of 1, there is no room left for cut, so
	// it is retard-only - not even a full reduction request produces a cut.
	copyArray(config->torqueReductionRetardReqBins, {0.0f, 0.15f, 0.3f, 0.45f, 0.6f, 0.75f, 0.9f, 1.0f});
	copyArray(config->torqueReductionRetard, {0, 2, 4, 6, 8, 10, 12, 14});

	auto& dut = engine->torqueReductionController;

	auto out = dut.getReduction(1.0f);
	EXPECT_NEAR(out.retardDeg, 14, 0.1);
	EXPECT_NEAR(out.cutFraction, 0, 0.001);
}

TEST(TorqueReduction, ZeroBypassesFirstCell) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& dut = engine->torqueReductionController;
	EXPECT_EQ(dut.update(), 0);
	EXPECT_EQ(dut.cutFraction, 0);
	setupCalibration();
	config->torqueReductionRetard[0] = 1;
	dut.setReductionRequest(0);
	EXPECT_EQ(dut.update(), 0);
	EXPECT_EQ(dut.cutFraction, 0);
	EXPECT_NEAR(dut.getReduction(0.05f).retardDeg, 1.5f, 0.01f);
}

TEST(TorqueReduction, DefaultHoldsRetardWithoutCut) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& dut = engine->torqueReductionController;
	for (float request : {0.6f, 0.9f, 1.0f, 2.0f}) {
		dut.setReductionRequest(request);
		EXPECT_EQ(dut.update(), 15);
		EXPECT_EQ(dut.cutFraction, 0);
		EXPECT_FALSE(engine->torqueReductionSparkLimiter.shouldSkip());
	}
	setupCalibration();
	EXPECT_EQ(dut.getReduction(0.85f).retardDeg, 14);
	EXPECT_EQ(dut.getReduction(0.85f).cutFraction, 0);
}

TEST(TorqueReduction, RevokingCutKeepsRetardAndIndependentLimiters) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& dut = engine->torqueReductionController;
	dut.setReductionRequest(1);
	for (int i = 0; i < 5; i++) {
		config->torqueReductionAllowSparkCut = true;
		EXPECT_EQ(dut.update(), 15);
		ASSERT_EQ(dut.cutFraction, 100);
		ASSERT_TRUE(engine->torqueReductionSparkLimiter.shouldSkip());

		engine->softSparkLimiter.setTargetSkipRatio(1);
		engine->ALSsoftSparkLimiter.setTargetSkipRatio(1);
		config->torqueReductionAllowSparkCut = false;
		EXPECT_EQ(dut.update(), 15);
		EXPECT_EQ(dut.cutFraction, 0);
		for (int j = 0; j < 8; j++) {
			EXPECT_FALSE(engine->torqueReductionSparkLimiter.shouldSkip());
		}
		EXPECT_TRUE(engine->softSparkLimiter.shouldSkip());
		EXPECT_TRUE(engine->ALSsoftSparkLimiter.shouldSkip());
		EXPECT_FALSE(engine->softSparkLimiter.shouldSkip());
		EXPECT_FALSE(engine->ALSsoftSparkLimiter.shouldSkip());
	}

	LimpManager limp;
	engine->engineState.lua.luaIgnCut = true;
	dut.update();
	limp.updateState(2000, 0);
	EXPECT_FALSE(limp.allowIgnition());
	engine->engineState.lua.luaIgnCut = false;
	limp.updateState(2000, 0);
	EXPECT_TRUE(limp.allowIgnition());
}

TEST(TorqueReduction, InvalidInputsReleaseActuator) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& dut = engine->torqueReductionController;
	config->torqueReductionAllowSparkCut = true;
	config->torqueReductionRetard[0] = 2;
	for (float request : {NAN, INFINITY, -INFINITY, -1.0f, 0.0f}) {
		dut.setReductionRequest(1);
		ASSERT_EQ(dut.update(), 15);
		ASSERT_EQ(dut.cutFraction, 100);
		EXPECT_EQ(dut.getReduction(request).retardDeg, 0);
		EXPECT_EQ(dut.getReduction(request).cutFraction, 0);
		dut.setReductionRequest(request);
		EXPECT_EQ(dut.update(), 0);
		EXPECT_EQ(dut.reductionRequest, 0);
		EXPECT_EQ(dut.cutFraction, 0);
		EXPECT_FALSE(engine->torqueReductionSparkLimiter.shouldSkip());
	}

	dut.setReductionRequest(1);
	for (float value : {-1.0f, 51.0f}) {
		config->torqueReductionRetard[7] = value;
		dut.setReductionRequest(1);
		EXPECT_FALSE(dut.isCalibrationValid());
		EXPECT_EQ(dut.update(), 0);
		EXPECT_EQ(dut.cutFraction, 0);
	}
	setupCalibration();
	for (float value : {0.6f, 0.4f, 1.1f}) {
		config->torqueReductionRetardReqBins[7] = value;
		dut.setReductionRequest(1);
		EXPECT_FALSE(dut.isCalibrationValid());
		EXPECT_EQ(dut.update(), 0);
		EXPECT_EQ(dut.cutFraction, 0);
	}
}

TEST(TorqueReduction, FullModelLimitWithoutTraction) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& tm = engine->module<TorqueModel>().unmock();
	auto& dut = engine->torqueReductionController;
	engineConfiguration->enableTorqueModel = true;
	config->tcOperatingMode = TcOperatingMode::Disabled;
	setCylinderCount(4);
	engine->fuelComputer.sdAirMassInOneCylinder = 1;
	engineConfiguration->torqueModel.engineMaximum = 36;
	for (auto& row : config->driverTorqueTable) {
		for (auto& cell : row) {
			cell = 360;
		}
	}
	for (auto& row : config->torqueLossTable) {
		for (auto& cell : row) {
			cell = 0;
		}
	}
	for (bool allow : {false, true, false}) {
		config->torqueReductionAllowSparkCut = allow;
		tm.onFastCallback();
		ASSERT_TRUE(tm.limitedByEngineMax);
		EXPECT_FALSE(tm.limitedByTraction);
		EXPECT_NEAR(tm.m_airmassTarget, 0.4f, 0.01f);
		EXPECT_NEAR(tm.m_sparkReductionRequest, 90, 0.1f);
		EXPECT_EQ(dut.update(), 15);
		EXPECT_EQ(dut.cutFraction > 0, allow);
	}
}

TEST(TorqueReduction, RejectsDecreasingRetardAndRecoversAfterEdit) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& dut = engine->torqueReductionController;
	config->torqueReductionAllowSparkCut = true;
	dut.setReductionRequest(1);
	ASSERT_EQ(dut.update(), 15);
	ASSERT_EQ(dut.cutFraction, 100);
	config->torqueReductionRetard[6] = 30;
	EXPECT_FALSE(dut.isCalibrationValid());
	EXPECT_EQ(dut.getReduction(config->torqueReductionRetardReqBins[7]).retardDeg, 0);
	EXPECT_EQ(dut.getReduction(config->torqueReductionRetardReqBins[6]).retardDeg, 0);
	EXPECT_EQ(dut.update(), 0);
	EXPECT_EQ(dut.cutFraction, 0);
	EXPECT_EQ(config->torqueReductionRetard[6], 30);
	EXPECT_EQ(dut.getReduction(0).retardDeg, 0);
	config->torqueReductionRetard[6] = 15;
	EXPECT_TRUE(dut.isCalibrationValid());
	EXPECT_EQ(dut.update(), 0); // Editing the curve cannot replay the rejected request.
	dut.setReductionRequest(1);
	EXPECT_EQ(dut.update(), 15);
	EXPECT_EQ(dut.cutFraction, 100);
}

TEST(TorqueReduction, RecoveryIsMonotoneIncludingPlateaus) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& dut = engine->torqueReductionController;
	copyArray(config->torqueReductionRetard, {1, 2, 2, 6, 8, 10, 15, 15});
	for (bool allow : {false, true}) {
		config->torqueReductionAllowSparkCut = allow;
		float last = 50;
		float lastCut = allow ? 1 : 0;
		for (int i = 1000; i >= 0; i--) {
			auto out = dut.getReduction(i / 1000.0f);
			EXPECT_LE(out.retardDeg, last + 0.0001f);
			EXPECT_LE(out.cutFraction, lastCut);
			last = out.retardDeg;
			lastCut = out.cutFraction;
		}
		EXPECT_EQ(last, 0);
		EXPECT_EQ(lastCut, 0);
	}
}

TEST(TorqueReduction, ReportsSubPercentSkipCommand) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& dut = engine->torqueReductionController;
	config->torqueReductionAllowSparkCut = true;
	for (float request : {0.5f, 0.5001f, 1.0f, 0.0f}) {
		dut.setReductionRequest(request);
		dut.update();
		EXPECT_EQ(dut.cutRequested, request > 0.5f);
		if (request == 1) {
			EXPECT_EQ(dut.cutFraction, 100);
			EXPECT_EQ(static_cast<unsigned char>(*dut.cutFraction.getFirstByteAddr()), 200);
		}
		if (request == 0.5001f) {
			EXPECT_GT(dut.getReduction(request).cutFraction, 0);
			EXPECT_EQ(dut.cutFraction, 0);
		}
	}
	dut.setReductionRequest(1);
	dut.update();
	EXPECT_TRUE(engine->torqueReductionSparkLimiter.shouldSkip());
	EXPECT_FALSE(engine->torqueReductionSparkLimiter.shouldSkip());
	EXPECT_EQ(dut.cutRequested, 1);
	config->torqueReductionAllowSparkCut = false;
	dut.update();
	EXPECT_EQ(dut.cutRequested, 0);
}

TEST(TorqueReduction, NonzeroCommandIsVisible) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& dut = engine->torqueReductionController;
	config->torqueReductionAllowSparkCut = true;
	dut.setReductionRequest(0.5025f);
	dut.update();
	ASSERT_GT(dut.getReduction(0.5025f).cutFraction, 0);
	EXPECT_GT(dut.cutFraction, 0);
}
