/*
 * BMW E8x/E9x MK60e5 DSC frames, through the real CAN VSS and CAN IMU decoders:
 *   0x0CE wheel speeds, 0x19E brake status, 0x1A0 vehicle speed and dynamics, 0x1A3 / 0x2B3 longitudinal accel
 */

#include "pch.h"

#include "can_vss.h"
#include "can_imu.h"

namespace {

constexpr int E90_WSS = 0x0CE;
constexpr int E90_BRAKE = 0x19E;
constexpr int E90_SPEED = 0x1A0;
constexpr int E90_ACCEL_LON = 0x1A3;
constexpr int E90_ACCEL_LON_LORES = 0x2B3;

// How the MK60e5 flags a wheel it can't measure: outside the DBC's +-300 km/h
constexpr int16_t WHEEL_INVALID = static_cast<int16_t>(0x8000);

constexpr SensorType wheels[] = {
		SensorType::WheelSpeedLF,
		SensorType::WheelSpeedRF,
		SensorType::WheelSpeedLR,
		SensorType::WheelSpeedRR,
};

CANRxFrame stdFrame(int sid, int dlc = 8) {
	CANRxFrame frame = {};
	CAN_SID(frame) = sid;
	frame.IDE = CAN_IDE_STD;
	frame.RTR = CAN_RTR_DATA;
	frame.DLC = dlc;
	return frame;
}

int16_t rawKph(float kph) {
	return static_cast<int16_t>(lrintf(kph / 0.0625f));
}

// WheelSpeed{FL,FR,RL,RR}: bytes 0-1, 2-3, 4-5, 6-7, signed 16 bit little endian, 0.0625 km/h per bit
CANRxFrame wheelFrameRaw(int16_t lf, int16_t rf, int16_t lr, int16_t rr) {
	CANRxFrame frame = stdFrame(E90_WSS);
	int16_t raw[] = {lf, rf, lr, rr};
	for (int i = 0; i < 4; i++) {
		uint16_t bits = static_cast<uint16_t>(raw[i]);
		frame.data8[2 * i] = bits & 0xFF;
		frame.data8[2 * i + 1] = bits >> 8;
	}
	return frame;
}

CANRxFrame wheelFrame(float lf, float rf, float lr, float rr) {
	return wheelFrameRaw(rawKph(lf), rawKph(rf), rawKph(lr), rawKph(rr));
}

// A frame with the given wheels (bit 0..3 = LF, RF, LR, RR) flagged invalid and the others at kph
CANRxFrame wheelFrameMasked(int invalidMask, float kph) {
	int16_t raw[4];
	for (int i = 0; i < 4; i++) {
		raw[i] = (invalidMask & (1 << i)) ? WHEEL_INVALID : rawKph(kph);
	}
	return wheelFrameRaw(raw[0], raw[1], raw[2], raw[3]);
}

// BrakeApplied, bits 46-47
CANRxFrame brakeFrame(int state, int dlc = 8) {
	CANRxFrame frame = stdFrame(E90_BRAKE, dlc);
	frame.data8[5] = (state & 0x03) << 6;
	return frame;
}

// Write a little endian (Intel) value of up to 12 bits at the given start bit
void set12(CANRxFrame& frame, int startBit, int value) {
	for (int i = 0; i < 12; i++) {
		int bit = startBit + i;
		if (value & (1 << i)) {
			frame.data8[bit / 8] |= 1 << (bit % 8);
		} else {
			frame.data8[bit / 8] &= ~(1 << (bit % 8));
		}
	}
}

// VehicleSpeed bits 0-11 at 0.1 km/h, DriveDirection bits 12-14, AccelLat bit 28, YawRate bit 40
CANRxFrame speedFrame(int speedRaw, int direction = 0, int accLat = 0, int yaw = 0, int dlc = 8) {
	CANRxFrame frame = stdFrame(E90_SPEED, dlc);
	set12(frame, 0, speedRaw);
	frame.data8[1] |= (direction & 0x07) << 4;
	set12(frame, 28, accLat & 0xFFF);
	set12(frame, 40, yaw & 0xFFF);
	return frame;
}

CANRxFrame toExtended(CANRxFrame frame, uint32_t eid) {
	frame.IDE = CAN_IDE_EXT;
	CAN_EID(frame) = eid;
	return frame;
}

void rx(const CANRxFrame& frame) {
	processCanRxVss(frame, getTimeNowNt());
	processCanRxImu(frame);
}

void advanceMs(int ms) {
	advanceTimeUs(ms * 1000);
}

void configureCanVss(WssToVssMode mode = WssToVssMode::AverageRear) {
	engineConfiguration->enableCanVss = true;
	engineConfiguration->canVssNbcType = BMW_e90;
	engineConfiguration->wssToVssMode = mode;
	engineConfiguration->canVssScaling = 1;
	incrementGlobalConfigurationVersion();
}

float wheel(int i) {
	return Sensor::get(wheels[i]).value_or(-1000);
}

void expectWheels(float lf, float rf, float lr, float rr) {
	EXPECT_FLOAT_EQ(Sensor::get(SensorType::WheelSpeedLF).value_or(-1000), lf);
	EXPECT_FLOAT_EQ(Sensor::get(SensorType::WheelSpeedRF).value_or(-1000), rf);
	EXPECT_FLOAT_EQ(Sensor::get(SensorType::WheelSpeedLR).value_or(-1000), lr);
	EXPECT_FLOAT_EQ(Sensor::get(SensorType::WheelSpeedRR).value_or(-1000), rr);
}

void expectInvalid(SensorType type, UnexpectedCode code) {
	auto result = Sensor::get(type);
	EXPECT_FALSE(result.Valid);
	if (!result.Valid) {
		EXPECT_EQ(result.Code, code);
	}
}

} // namespace

/* ---------- 0x0CE wheel speeds: decoding ---------- */

TEST(CanMk60e5Wheels, NothingBeforeFirstFrame) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	for (auto type : wheels) {
		expectInvalid(type, UnexpectedCode::Unknown);
	}
	expectInvalid(SensorType::VehicleSpeed, UnexpectedCode::Unknown);
}

TEST(CanMk60e5Wheels, EachWheelFromItsOwnBytes) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	rx(wheelFrame(11, 22, 33, 44));
	expectWheels(11, 22, 33, 44);

	rx(wheelFrame(44, 33, 22, 11));
	expectWheels(44, 33, 22, 11);
}

TEST(CanMk60e5Wheels, SignedLittleEndianSixteenthsOfKph) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	CANRxFrame frame = stdFrame(E90_WSS);
	// LF 0x0010 = 16 -> 1 km/h
	// RF 0x0201 = 513 -> 32.0625 km/h: the low byte comes first
	// LR 0xFFFF = -1 -> -0.0625 km/h
	// RR 0xED40 = -4800 -> -300 km/h, the bottom of the range
	uint8_t bytes[8] = {0x10, 0x00, 0x01, 0x02, 0xFF, 0xFF, 0x40, 0xED};
	memcpy(frame.data8, bytes, sizeof(bytes));
	rx(frame);

	expectWheels(1, 32.0625f, -0.0625f, -300);
}

TEST(CanMk60e5Wheels, RangeIsPlusMinus300Kph) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	rx(wheelFrameRaw(4800, -4800, 4799, -4799));
	expectWheels(300, -300, 299.9375f, -299.9375f);

	rx(wheelFrameRaw(4801, -4801, 0x7FFF, WHEEL_INVALID));
	expectInvalid(SensorType::WheelSpeedLF, UnexpectedCode::High);
	expectInvalid(SensorType::WheelSpeedRF, UnexpectedCode::Low);
	expectInvalid(SensorType::WheelSpeedLR, UnexpectedCode::High);
	expectInvalid(SensorType::WheelSpeedRR, UnexpectedCode::Low);
}

TEST(CanMk60e5Wheels, StationaryWheelIsAValidZero) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	rx(wheelFrame(0, 0, 0, 0));
	expectWheels(0, 0, 0, 0);
	EXPECT_FLOAT_EQ(Sensor::get(SensorType::VehicleSpeed).value_or(-1), 0);

	// One wheel at zero while the others turn is still a reading, not a failure: the decoder can't tell a locked
	// or airborne wheel from a broken sensor, so plausibility is left to the consumer
	rx(wheelFrame(0, 50, 50, 50));
	expectWheels(0, 50, 50, 50);
}

TEST(CanMk60e5Wheels, ReverseIsNegative) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss(WssToVssMode::AverageAll);

	rx(wheelFrame(-5, -5.5f, -6, -6.5f));
	expectWheels(-5, -5.5f, -6, -6.5f);
	EXPECT_FLOAT_EQ(Sensor::get(SensorType::VehicleSpeed).value_or(0), -5.75f);
}

TEST(CanMk60e5Wheels, ScalingAppliesToEveryWheel) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();
	engineConfiguration->canVssScaling = 1.1f;

	rx(wheelFrame(10, 20, 30, 40));
	EXPECT_NEAR(wheel(0), 11, 1e-3);
	EXPECT_NEAR(wheel(1), 22, 1e-3);
	EXPECT_NEAR(wheel(2), 33, 1e-3);
	EXPECT_NEAR(wheel(3), 44, 1e-3);
}

/* ---------- 0x0CE wheel speeds: one invalid wheel doesn't take the others with it (D6) ---------- */

TEST(CanMk60e5Wheels, OneInvalidWheelInvalidatesOnlyThatWheel) {
	for (int bad = 0; bad < 4; bad++) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		configureCanVss();

		rx(wheelFrame(50, 50, 50, 50));
		advanceMs(20);
		rx(wheelFrameMasked(1 << bad, 60));

		for (int i = 0; i < 4; i++) {
			if (i == bad) {
				// Straight away, not 500 ms later: nothing should act on a speed the module says it doesn't have
				expectInvalid(wheels[i], UnexpectedCode::Low);
			} else {
				EXPECT_FLOAT_EQ(wheel(i), 60) << "wheel " << i << " with wheel " << bad << " invalid";
			}
		}
	}
}

TEST(CanMk60e5Wheels, EveryCombinationOfInvalidWheels) {
	for (int mask = 0; mask < 16; mask++) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		configureCanVss();

		rx(wheelFrame(50, 50, 50, 50));
		advanceMs(20);
		rx(wheelFrameMasked(mask, 60));

		for (int i = 0; i < 4; i++) {
			bool expectValid = !(mask & (1 << i));
			EXPECT_EQ(Sensor::get(wheels[i]).Valid, expectValid) << "mask " << mask << " wheel " << i;
			if (expectValid) {
				EXPECT_FLOAT_EQ(wheel(i), 60) << "mask " << mask << " wheel " << i;
			}
		}
	}
}

TEST(CanMk60e5Wheels, InvalidWheelFramesKeepTheOtherWheelsFresh) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	// A second of frames with LF invalid: the other three stay valid and current the whole time
	for (int t = 0; t < 1000; t += 20) {
		// One bit (0.0625 km/h) faster each frame
		float kph = 40 + (t / 20) * 0.0625f;
		rx(wheelFrameMasked(0b0001, kph));
		advanceMs(20);
		expectInvalid(SensorType::WheelSpeedLF, UnexpectedCode::Low);
		EXPECT_FLOAT_EQ(wheel(1), kph);
		EXPECT_TRUE(Sensor::get(SensorType::WheelSpeedRR).Valid);
	}
}

TEST(CanMk60e5Wheels, RecoversWhenTheWheelComesBack) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	for (int t = 0; t < 200; t += 20) {
		rx(wheelFrame(50, 50, 50, 50));
		advanceMs(20);
	}
	EXPECT_TRUE(Sensor::getRate(SensorType::WheelSpeedLF).Valid);

	rx(wheelFrameMasked(0b0001, 50));
	advanceMs(20);
	expectInvalid(SensorType::WheelSpeedLF, UnexpectedCode::Low);
	EXPECT_FALSE(Sensor::getRate(SensorType::WheelSpeedLF).Valid);

	// Back at a different speed: the speed is valid at once, but the rate starts over from this reading rather
	// than differencing across the gap
	rx(wheelFrame(70, 50, 50, 50));
	EXPECT_FLOAT_EQ(wheel(0), 70);
	EXPECT_FALSE(Sensor::getRate(SensorType::WheelSpeedLF).Valid);
	EXPECT_FLOAT_EQ(Sensor::getRate(SensorType::WheelSpeedRF).value_or(-1), 0);

	// 50 ms of +1 km/h per frame later the rate is real: 1 km/h per 20 ms = 50 km/h/s
	for (int i = 1; i <= 3; i++) {
		advanceMs(20);
		rx(wheelFrame(70 + i, 50, 50, 50));
	}
	EXPECT_NEAR(Sensor::getRate(SensorType::WheelSpeedLF).value_or(-1), 50, 0.5);
}

/* ---------- 0x0CE wheel speeds: vehicle speed from the wheels ---------- */

TEST(CanMk60e5Wheels, VehicleSpeedNeedsEveryWheelItAverages) {
	struct Mode {
		WssToVssMode mode;
		int usedMask;
	};
	const Mode modes[] = {
			{WssToVssMode::AverageFront, 0b0011},
			{WssToVssMode::AverageRear, 0b1100},
			{WssToVssMode::AverageAll, 0b1111},
	};

	for (const auto& m : modes) {
		for (int mask = 0; mask < 16; mask++) {
			EngineTestHelper eth(engine_type_e::TEST_ENGINE);
			configureCanVss(m.mode);

			rx(wheelFrame(40, 40, 40, 40));
			advanceMs(20);
			// Distinct speeds so the average shows which wheels went in
			int16_t raw[4] = {rawKph(10), rawKph(20), rawKph(30), rawKph(40)};
			for (int i = 0; i < 4; i++) {
				if (mask & (1 << i)) {
					raw[i] = WHEEL_INVALID;
				}
			}
			rx(wheelFrameRaw(raw[0], raw[1], raw[2], raw[3]));

			auto vss = Sensor::get(SensorType::VehicleSpeed);
			if (mask & m.usedMask) {
				// A single wheel isn't an axle's speed (corners, an open diff), so don't pretend it is
				EXPECT_FALSE(vss.Valid) << "mode " << (int)m.mode << " mask " << mask;
			} else {
				// Fronts 10 and 20, rears 30 and 40
				float expected = 25;
				if (m.mode == WssToVssMode::AverageFront) {
					expected = 15;
				} else if (m.mode == WssToVssMode::AverageRear) {
					expected = 35;
				}
				EXPECT_TRUE(vss.Valid) << "mode " << (int)m.mode << " mask " << mask;
				EXPECT_FLOAT_EQ(vss.value_or(-1), expected) << "mode " << (int)m.mode << " mask " << mask;
			}
		}
	}
}

TEST(CanMk60e5Wheels, VehicleSpeedFrom0x1A0WhenNotFromWheels) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss(WssToVssMode::None);

	rx(wheelFrame(10, 20, 30, 40));
	expectInvalid(SensorType::VehicleSpeed, UnexpectedCode::Unknown);

	rx(speedFrame(1234));
	EXPECT_NEAR(Sensor::get(SensorType::VehicleSpeed).value_or(-1), 123.4f, 1e-3);
}

/* ---------- 0x0CE wheel speeds: frame structure (D8) ---------- */

TEST(CanMk60e5Wheels, ShortFramesIgnored) {
	for (int dlc = 0; dlc < 8; dlc++) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		configureCanVss();

		// Before any good frame: nothing becomes valid
		CANRxFrame shortFrame = wheelFrame(60, 60, 60, 60);
		shortFrame.DLC = dlc;
		rx(shortFrame);
		for (auto type : wheels) {
			expectInvalid(type, UnexpectedCode::Unknown);
		}

		// After one: the values stay, and so does the timestamp, so they still time out on schedule
		rx(wheelFrame(50, 50, 50, 50));
		for (int t = 20; t <= 600; t += 20) {
			advanceMs(20);
			rx(shortFrame);
			if (t < 500) {
				EXPECT_FLOAT_EQ(wheel(3), 50) << "DLC " << dlc << " at " << t << " ms";
			}
		}
		for (auto type : wheels) {
			expectInvalid(type, UnexpectedCode::Timeout);
		}
	}
}

TEST(CanMk60e5Wheels, LengthsAbove8Ignored) {
	for (int dlc = 9; dlc < 16; dlc++) {
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		configureCanVss();

		CANRxFrame frame = wheelFrame(60, 60, 60, 60);
		frame.DLC = dlc;
		rx(frame);
		for (auto type : wheels) {
			expectInvalid(type, UnexpectedCode::Unknown);
		}
	}
}

TEST(CanMk60e5Wheels, RemoteFrameIgnored) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	CANRxFrame frame = wheelFrame(60, 60, 60, 60);
	frame.RTR = CAN_RTR_REMOTE;
	rx(frame);
	for (auto type : wheels) {
		expectInvalid(type, UnexpectedCode::Unknown);
	}
}

TEST(CanMk60e5Wheels, OtherIdsIgnored) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	for (int id : {0x0CD, 0x0CF, 0x1CE, 0x4CE, 0x7CE, 0x00E}) {
		CANRxFrame frame = wheelFrame(60, 60, 60, 60);
		CAN_SID(frame) = id;
		rx(frame);
	}
	for (auto type : wheels) {
		expectInvalid(type, UnexpectedCode::Unknown);
	}
}

TEST(CanMk60e5Wheels, ExtendedIdsIgnored) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	// Neither 0x0CE as an extended ID, nor an unrelated extended ID that shares its low 11 bits
	rx(toExtended(wheelFrame(60, 60, 60, 60), 0x0CE));
	rx(toExtended(wheelFrame(60, 60, 60, 60), (0x1234 << 11) | 0x0CE));
	for (auto type : wheels) {
		expectInvalid(type, UnexpectedCode::Unknown);
	}
}

/* ---------- 0x0CE wheel speeds: timestamps ---------- */

TEST(CanMk60e5Wheels, ValidForHalfASecondAfterTheLastFrame) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	for (int t = 0; t < 2000; t += 20) {
		rx(wheelFrame(30, 30, 30, 30));
		advanceMs(20);
		EXPECT_TRUE(Sensor::get(SensorType::WheelSpeedLR).Valid);
	}

	// The frames stop
	advanceMs(470);
	EXPECT_TRUE(Sensor::get(SensorType::WheelSpeedLR).Valid);
	EXPECT_TRUE(Sensor::get(SensorType::VehicleSpeed).Valid);
	advanceMs(20);
	for (auto type : wheels) {
		expectInvalid(type, UnexpectedCode::Timeout);
	}
	expectInvalid(SensorType::VehicleSpeed, UnexpectedCode::Timeout);

	// And come back
	rx(wheelFrame(31, 31, 31, 31));
	expectWheels(31, 31, 31, 31);
}

TEST(CanMk60e5Wheels, RestartForgetsOldValues) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	rx(wheelFrame(30, 30, 30, 30));
	rx(brakeFrame(1));

	engineConfiguration->enableCanVss = false;
	incrementGlobalConfigurationVersion();
	EXPECT_FALSE(getCanBrakePedalState().Valid);

	configureCanVss();
	for (auto type : wheels) {
		expectInvalid(type, UnexpectedCode::Unknown);
	}
	EXPECT_FALSE(getCanBrakePedalState().Valid);
}

/* ---------- 0x19E brake status ---------- */

TEST(CanMk60e5Brake, States) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	EXPECT_FALSE(getCanBrakePedalState().Valid);

	// 1 = BLS on, or a valid wheel pressure above 6 bar
	rx(brakeFrame(1));
	EXPECT_TRUE(getCanBrakePedalState().value_or(false));

	// 0 = BLS off and pressures valid
	rx(brakeFrame(0));
	EXPECT_FALSE(getCanBrakePedalState().value_or(true));
	EXPECT_TRUE(getCanBrakePedalState().Valid);

	// 3 = BLS off, but no wheel pressure valid: still a valid "off" from the switch
	rx(brakeFrame(1));
	rx(brakeFrame(3));
	EXPECT_FALSE(getCanBrakePedalState().value_or(true));
	EXPECT_TRUE(getCanBrakePedalState().Valid);
}

TEST(CanMk60e5Brake, OnlyBits46And47) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	CANRxFrame frame = brakeFrame(0);
	memset(frame.data8, 0xFF, sizeof(frame.data8));
	frame.data8[5] = 0x3F; // everything set except BrakeApplied
	rx(frame);
	EXPECT_FALSE(getCanBrakePedalState().value_or(true));

	frame.data8[5] = 0x7F; // BrakeApplied = 1
	rx(frame);
	EXPECT_TRUE(getCanBrakePedalState().value_or(false));
}

TEST(CanMk60e5Brake, InvalidStateDoesNotRefreshTheLastVerdict) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	rx(brakeFrame(1));

	// 2 = BLS invalid. The last valid verdict holds until 500 ms after the frame that carried it, then the CAN
	// brake state is unavailable (what a consumer does then is up to it, see engine.cpp)
	for (int t = 20; t <= 600; t += 20) {
		advanceMs(20);
		rx(brakeFrame(2));
		if (t < 500) {
			EXPECT_TRUE(getCanBrakePedalState().value_or(false)) << t;
		}
	}
	EXPECT_FALSE(getCanBrakePedalState().Valid);

	rx(brakeFrame(0));
	EXPECT_FALSE(getCanBrakePedalState().value_or(true));
	EXPECT_TRUE(getCanBrakePedalState().Valid);
}

TEST(CanMk60e5Brake, StaleAfterHalfASecond) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	rx(brakeFrame(1));
	advanceMs(490);
	EXPECT_TRUE(getCanBrakePedalState().value_or(false));
	advanceMs(20);
	EXPECT_FALSE(getCanBrakePedalState().Valid);
}

TEST(CanMk60e5Brake, MalformedFramesIgnored) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	// BrakeApplied is in byte 5, so six bytes is the shortest usable frame
	for (int dlc = 0; dlc < 6; dlc++) {
		rx(brakeFrame(1, dlc));
	}
	rx(toExtended(brakeFrame(1), E90_BRAKE));
	CANRxFrame remote = brakeFrame(1);
	remote.RTR = CAN_RTR_REMOTE;
	rx(remote);
	EXPECT_FALSE(getCanBrakePedalState().Valid);

	rx(brakeFrame(1, 6));
	EXPECT_TRUE(getCanBrakePedalState().value_or(false));
}

TEST(CanMk60e5Brake, OnlyWhileCanVssEnabled) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);

	rx(brakeFrame(1));
	EXPECT_FALSE(getCanBrakePedalState().Valid);
}

TEST(CanMk60e5Brake, EngineUsesItWithoutABrakeSwitchPin) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();
	engine->engineState.lua.brakePedalState = false;

	rx(brakeFrame(1));
	engine->updateSwitchInputs();
	EXPECT_TRUE(engine->engineState.brakePedalState);

	rx(brakeFrame(0));
	engine->updateSwitchInputs();
	EXPECT_FALSE(engine->engineState.brakePedalState);

	// No CAN brake information: back to whatever Lua says
	engine->engineState.lua.brakePedalState = true;
	advanceMs(600);
	engine->updateSwitchInputs();
	EXPECT_TRUE(engine->engineState.brakePedalState);
}

/* ---------- 0x1A0 vehicle speed and dynamics ---------- */

TEST(CanMk60e5Speed, VehicleSpeed) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss(WssToVssMode::None);

	rx(speedFrame(0));
	EXPECT_FLOAT_EQ(Sensor::get(SensorType::VehicleSpeed).value_or(-1), 0);

	rx(speedFrame(3000));
	EXPECT_NEAR(Sensor::get(SensorType::VehicleSpeed).value_or(-1), 300, 1e-3);

	// Above the module's 300 km/h clamp, or DriveDirection = 7: not a speed, so not used
	rx(speedFrame(3001));
	rx(speedFrame(0xFFF));
	rx(speedFrame(100, 7));
	EXPECT_NEAR(Sensor::get(SensorType::VehicleSpeed).value_or(-1), 300, 1e-3);
}

TEST(CanMk60e5Speed, MalformedFramesIgnored) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss(WssToVssMode::None);

	for (int dlc = 0; dlc < 2; dlc++) {
		rx(speedFrame(500, 0, 0, 0, dlc));
	}
	CANRxFrame tooLong = speedFrame(500);
	tooLong.DLC = 9;
	rx(tooLong);
	rx(toExtended(speedFrame(500), E90_SPEED));
	expectInvalid(SensorType::VehicleSpeed, UnexpectedCode::Unknown);
}

TEST(CanMk60e5Speed, Dynamics) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	// AccelLat 0.02501 m/s2 and YawRate 0.05 deg/s per bit, both 12 bit signed
	rx(speedFrame(0, 0, 400, -200));
	EXPECT_NEAR(Sensor::get(SensorType::AccelLat).value_or(0), 400 * 0.02501f, 1e-3);
	EXPECT_NEAR(Sensor::get(SensorType::YawRate).value_or(0), -10, 1e-3);

	// 0x800 (the most negative value) means invalid: ignored
	rx(speedFrame(0, 0, -2048, -2048));
	EXPECT_NEAR(Sensor::get(SensorType::AccelLat).value_or(0), 400 * 0.02501f, 1e-3);
	EXPECT_NEAR(Sensor::get(SensorType::YawRate).value_or(0), -10, 1e-3);
}

TEST(CanMk60e5Speed, DynamicsMalformedFramesIgnored) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	// YawRate ends in byte 6, so seven bytes is the shortest usable frame
	for (int dlc = 0; dlc < 7; dlc++) {
		rx(speedFrame(0, 0, 400, 400, dlc));
	}
	rx(toExtended(speedFrame(0, 0, 400, 400), E90_SPEED));
	rx(toExtended(speedFrame(0, 0, 400, 400), (0x55 << 11) | E90_SPEED));
	EXPECT_FALSE(Sensor::get(SensorType::AccelLat).Valid);
	EXPECT_FALSE(Sensor::get(SensorType::YawRate).Valid);

	rx(speedFrame(0, 0, 400, 400, 7));
	EXPECT_TRUE(Sensor::get(SensorType::AccelLat).Valid);
	EXPECT_TRUE(Sensor::get(SensorType::YawRate).Valid);
}

/* ---------- 0x1A3 / 0x2B3 longitudinal acceleration ---------- */

namespace {
// AccelLongRaw bit 0 and AccelLongOffset bit 12 (12 bit signed), status bits 24-25 and 26-27
CANRxFrame accelLonFrame(int raw, int offset, int rawStatus = 0, int offsetStatus = 0, int dlc = 8) {
	CANRxFrame frame = stdFrame(E90_ACCEL_LON, dlc);
	set12(frame, 0, raw & 0xFFF);
	set12(frame, 12, offset & 0xFFF);
	frame.data8[3] = (rawStatus & 0x03) | ((offsetStatus & 0x03) << 2);
	return frame;
}

// AccelLongRaw bit 12 and AccelLongOffset bit 24 (12 bit offset binary), status bits 36-37
CANRxFrame accelLonLoResFrame(int raw, int offset, int status = 0, int dlc = 8) {
	CANRxFrame frame = stdFrame(E90_ACCEL_LON_LORES, dlc);
	set12(frame, 12, raw + 2048);
	set12(frame, 24, offset + 2048);
	frame.data8[4] = (frame.data8[4] & 0x0F) | ((status & 0x03) << 4);
	return frame;
}
} // namespace

TEST(CanMk60e5AccelLon, HighResolution) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	// 0.01 m/s2 per bit, minus the learned offset
	rx(accelLonFrame(250, 10));
	EXPECT_NEAR(Sensor::get(SensorType::AccelLon).value_or(0), 2.4f, 1e-4);

	// Offset not learned yet (1) still counts, invalid offset (2) is taken as zero
	rx(accelLonFrame(250, 10, 0, 1));
	EXPECT_NEAR(Sensor::get(SensorType::AccelLon).value_or(0), 2.4f, 1e-4);
	rx(accelLonFrame(250, 10, 0, 2));
	EXPECT_NEAR(Sensor::get(SensorType::AccelLon).value_or(0), 2.5f, 1e-4);

	// Raw status not valid: ignored
	rx(accelLonFrame(-300, 0, 1));
	EXPECT_NEAR(Sensor::get(SensorType::AccelLon).value_or(0), 2.5f, 1e-4);
}

TEST(CanMk60e5AccelLon, LowResolutionOnlyWithoutHighResolution) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	// 0.025 m/s2 per bit
	rx(accelLonLoResFrame(100, 20));
	EXPECT_NEAR(Sensor::get(SensorType::AccelLon).value_or(0), 2.0f, 1e-4);

	// Status not valid: ignored
	rx(accelLonLoResFrame(-100, 0, 1));
	EXPECT_NEAR(Sensor::get(SensorType::AccelLon).value_or(0), 2.0f, 1e-4);

	// Once 0x1A3 shows up it wins, until it has been missing for 100 ms
	rx(accelLonFrame(100, 0));
	rx(accelLonLoResFrame(-100, 0));
	EXPECT_NEAR(Sensor::get(SensorType::AccelLon).value_or(0), 1.0f, 1e-4);
	advanceMs(120);
	rx(accelLonLoResFrame(-100, 0));
	EXPECT_NEAR(Sensor::get(SensorType::AccelLon).value_or(0), -2.5f, 1e-4);
}

TEST(CanMk60e5AccelLon, MalformedFramesIgnored) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	// 0x1A3 needs bytes 0-3, 0x2B3 bytes 1-4
	for (int dlc = 0; dlc < 4; dlc++) {
		rx(accelLonFrame(250, 0, 0, 0, dlc));
	}
	for (int dlc = 0; dlc < 5; dlc++) {
		rx(accelLonLoResFrame(100, 0, 0, dlc));
	}
	rx(toExtended(accelLonFrame(250, 0), E90_ACCEL_LON));
	rx(toExtended(accelLonLoResFrame(100, 0), E90_ACCEL_LON_LORES));
	EXPECT_FALSE(Sensor::get(SensorType::AccelLon).Valid);

	rx(accelLonLoResFrame(100, 0, 0, 5));
	EXPECT_NEAR(Sensor::get(SensorType::AccelLon).value_or(0), 2.5f, 1e-4);
	rx(accelLonFrame(300, 0, 0, 0, 4));
	EXPECT_NEAR(Sensor::get(SensorType::AccelLon).value_or(0), 3.0f, 1e-4);
}

/* ---------- What a consumer can tell apart ---------- */

TEST(CanMk60e5Brake, Status) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	EXPECT_EQ(getCanBrakeStatus(), CanBrakeStatus::NeverReceived);

	rx(brakeFrame(1));
	EXPECT_EQ(getCanBrakeStatus(), CanBrakeStatus::On);
	rx(brakeFrame(0));
	EXPECT_EQ(getCanBrakeStatus(), CanBrakeStatus::Off);
	rx(brakeFrame(3));
	EXPECT_EQ(getCanBrakeStatus(), CanBrakeStatus::OffWithoutPressure);
	EXPECT_FALSE(getCanBrakePedalState().value_or(true));

	// The module says it doesn't know: reported at once, even though the last verdict is still held
	rx(brakeFrame(1));
	advanceMs(20);
	rx(brakeFrame(2));
	EXPECT_EQ(getCanBrakeStatus(), CanBrakeStatus::Invalid);
	EXPECT_TRUE(getCanBrakePedalState().value_or(false));

	// Malformed frames don't count as brake status frames
	advanceMs(400);
	rx(brakeFrame(0, 5));
	advanceMs(110);
	EXPECT_EQ(getCanBrakeStatus(), CanBrakeStatus::Timeout);
	EXPECT_FALSE(getCanBrakePedalState().Valid);

	rx(brakeFrame(0));
	EXPECT_EQ(getCanBrakeStatus(), CanBrakeStatus::Off);
}

TEST(CanMk60e5Brake, StatusOnlyWhileCanVssEnabled) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();
	rx(brakeFrame(1));

	engineConfiguration->enableCanVss = false;
	incrementGlobalConfigurationVersion();
	EXPECT_EQ(getCanBrakeStatus(), CanBrakeStatus::NeverReceived);

	configureCanVss();
	EXPECT_EQ(getCanBrakeStatus(), CanBrakeStatus::NeverReceived);
}

TEST(CanMk60e5Wheels, MalformedFramesCounted) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureCanVss();

	auto before = getCanVssMalformedFrameCount();

	// Good frames, other IDs and extended IDs aren't malformed
	rx(wheelFrame(10, 10, 10, 10));
	rx(brakeFrame(0));
	rx(speedFrame(100));
	CANRxFrame other = wheelFrame(10, 10, 10, 10);
	CAN_SID(other) = 0x0CF;
	rx(other);
	rx(toExtended(wheelFrame(10, 10, 10, 10), 0x0CE));
	EXPECT_EQ(getCanVssMalformedFrameCount(), before);

	CANRxFrame shortWheels = wheelFrame(10, 10, 10, 10);
	shortWheels.DLC = 7;
	rx(shortWheels);
	CANRxFrame longWheels = wheelFrame(10, 10, 10, 10);
	longWheels.DLC = 12;
	rx(longWheels);
	CANRxFrame remote = wheelFrame(10, 10, 10, 10);
	remote.RTR = CAN_RTR_REMOTE;
	rx(remote);
	rx(brakeFrame(1, 5));
	rx(speedFrame(100, 0, 0, 0, 1));
	EXPECT_EQ(getCanVssMalformedFrameCount(), before + 5);

	// A partially valid frame isn't malformed: it's reported per wheel instead
	rx(wheelFrameMasked(0b0110, 10));
	EXPECT_EQ(getCanVssMalformedFrameCount(), before + 5);
	EXPECT_TRUE(Sensor::get(SensorType::WheelSpeedLF).Valid);
	expectInvalid(SensorType::WheelSpeedRF, UnexpectedCode::Low);
	expectInvalid(SensorType::WheelSpeedLR, UnexpectedCode::Low);
	EXPECT_TRUE(Sensor::get(SensorType::WheelSpeedRR).Valid);
}
