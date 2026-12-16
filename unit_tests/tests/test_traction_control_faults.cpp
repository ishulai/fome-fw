#include "pch.h"
#include "tc_session.h"

TEST(TcActive, TimingAndStackBounds) {
	uint8_t area[] = {0x55, 0x55, 0x55, 0, 0x55};
	EXPECT_EQ(countStackFill(area, 0, 0x55), 0);
	EXPECT_EQ(countStackFill(area, 2, 0x55), 2);
	EXPECT_EQ(countStackFill(area, sizeof(area), 0x55), 3);
	EXPECT_EQ(countStackFill(area + 3, 2, 0x55), 0);

	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& log = engine->tractionController;
	advanceTimeUs(1000);
	engine->periodicFastCallback();
	log.fastGapUs = 0;
	advanceTimeUs(4000);
	engine->periodicFastCallback();
	EXPECT_EQ(log.fastGapUs, 4000);
	advanceTimeUs(70000);
	engine->periodicFastCallback();
	EXPECT_EQ(log.fastGapUs, 65535);
	advanceTimeUs(4000);
	engine->periodicFastCallback();
	EXPECT_EQ(log.fastGapUs, 65535);
}
