/**
 * @file	can_vss.cpp
 *
 * This file handles incoming vss values from can.
 *
 * @date Apr 19, 2020
 * @author Alex Miculescu, (c) 2020
 */

#include "pch.h"

#include "can_vss.h"
#include "rate_sensor.h"
#include "traction_control.h"

static bool isInit = false;

// Readers and publishers use the same critical section, including rejected events.
static CanWheelSnapshot snapshot = {};
static uint32_t malformedFrames = 0;

// Whether this is the frame a decoder wants: its standard ID, with at least the bytes the decoder reads. One with
// the ID but not the shape is malformed, and decoding it would read bytes that aren't in it.
static bool isFrame(const CANRxFrame& frame, uint32_t sid, uint8_t length, bool brake = false) {
	if (!isStandardFrame(frame, sid)) {
		return false;
	}

	if (!hasDataBytes(frame, length)) {
		chibios_rt::CriticalSectionLocker csl;
		malformedFrames++;
		snapshot.wheelSinceFault = snapshot.brakeSinceFault = false;
		if (brake) {
			// Interrupt TC qualification without publishing a new verdict to other brake consumers.
			snapshot.notOffBrakeFrames++;
		}
		return false;
	}

	return true;
}

static int getTwoBytesLsb(const CANRxFrame& frame, int index) {
	uint8_t low = frame.data8[index];
	uint8_t high = frame.data8[index + 1] & 0x0F;
	return low | (high << 8);
}

// Extract an unaligned 12-bit little-endian (Intel) unsigned value starting at the given bit offset.
static uint16_t get12Bit_intel(const CANRxFrame& frame, int startBit) {
	int byteIndex = startBit / 8;
	int bitShift = startBit % 8;
	return ((frame.data8[byteIndex] | (frame.data8[byteIndex + 1] << 8)) >> bitShift) & 0x0FFF;
}

/* Module specific processing functions */
/* source: http://z4evconversion.blogspot.com/2016/07/completely-forgot-but-it-does-live-on.html */
expected<float> processBMW_e46(const CANRxFrame& frame) {
	// BMW e46 ABS Message
	if (CAN_SID(frame) != 0x1F0) {
		return unexpected;
	}

	// average the rear wheels since those are the driven ones (more accurate gear detection!)
	uint16_t left = getTwoBytesLsb(frame, 4);
	uint16_t right = getTwoBytesLsb(frame, 6);

	return (left + right) / (16 * 2);
}

expected<float> processBMW_e90Vss(const CANRxFrame& frame) {
	// BMW E90 ABS speed frame (not wheel speeds, vehicle speed)
	if (!isFrame(frame, 0x1A0, 2)) {
		return unexpected;
	}

	// DriveDirection, bits 12-14: 7 means the speed signal is invalid
	if (((frame.data8[1] >> 4) & 0x07) == 0x07) {
		return unexpected;
	}

	// VehicleSpeed, bits 0-11, 0.1 kph per LSB. The module clamps it to 300kph, anything above
	// that (ie 0xFFF) isn't a real speed.
	uint16_t vVeh = get12Bit_intel(frame, 0);
	if (vVeh > 3000) {
		return unexpected;
	}

	return 0.1f * vVeh;
}

expected<float> processW202(const CANRxFrame& frame) {
	// W202 C180 ABS signal
	if (CAN_SID(frame) != 0x0200) {
		return unexpected;
	}

	uint16_t tmp = (frame.data8[2] << 8);
	tmp |= frame.data8[3];
	return tmp * 0.0625;
}

/* Continental/AUMOVIO MK 100 UHP ABS module */
#define UHP_01_CANID 0x340 // wheel speeds and vehicle speed
#define UHP_04_CANID 0x342 // brake pressures and pedal state

/* Speeds are 12 bit, 0.1 kph per LSB.  0xFFF is invalid for a wheel speed, and the vehicle
 * speed additionally reserves 0xFFD (undervoltage) and 0xFFE (initializing). */
#define UHP_SPEED_QUANT 0.1f

expected<float> processMk100UhpVss(const CANRxFrame& frame) {
	if (!isStandardFrame(frame, UHP_01_CANID) || !hasDataBytes(frame, 8)) {
		return unexpected;
	}

	// bit 63: UHP_v_ref_Qf, set means the vehicle speed isn't usable
	if (frame.data8[7] & 0x80) {
		return unexpected;
	}

	// UHP_v_ref, bits 48-59
	uint16_t vRef = get12Bit_intel(frame, 48);
	if (vRef >= 0xFFD) {
		return unexpected;
	}

	return vRef * UHP_SPEED_QUANT;
}

/* End of specific processing functions */

expected<float> tryDecodeVss(can_vss_nbc_e type, const CANRxFrame& frame) {
	switch (type) {
		case BMW_e46:
			return processBMW_e46(frame);
		case BMW_e90:
			return processBMW_e90Vss(frame);
		case W202:
			return processW202(frame);
		case MK100_UHP:
			return processMk100UhpVss(frame);
		default:
			return unexpected;
	}
}

// A wheel speed frame: each wheel is valid or not on its own
struct WssResult {
	SensorResult lf;
	SensorResult rf;
	SensorResult lr;
	SensorResult rr;
};

// WheelSpeed{FL,FR,RL,RR}, signed 16 bit little endian, 0.0625 kph per LSB
static SensorResult E90Wss(const CANRxFrame& frame, int index) {
	int16_t raw = static_cast<int16_t>(frame.data8[index] | (frame.data8[index + 1] << 8));

	// The DBC range is +-300kph, anything outside that (ie 0x8000) signals an invalid wheel. That says nothing
	// about the other wheels. Zero is a real speed: a stopped, locked or airborne wheel.
	if (raw > 4800) {
		return UnexpectedCode::High;
	}
	if (raw < -4800) {
		return UnexpectedCode::Low;
	}

	return raw * 0.0625f;
}

static expected<WssResult> processBMW_e90Wss(const CANRxFrame& frame) {
	// E90 Wheel speed frame
	if (!isFrame(frame, 0x0ce, 8)) {
		return unexpected;
	}

	return WssResult{E90Wss(frame, 0), E90Wss(frame, 2), E90Wss(frame, 4), E90Wss(frame, 6)};
}

static constexpr float NcWss(uint16_t data) {
	return 0.01f * SWAP_UINT16(data) - 100;
}

static expected<WssResult> processMx5NcWss(const CANRxFrame& frame) {
	// NC ABS wheel speed frame
	if (!isFrame(frame, 0x4b0, 8)) {
		return unexpected;
	}

	return WssResult{NcWss(frame.data16[0]), NcWss(frame.data16[1]), NcWss(frame.data16[2]), NcWss(frame.data16[3])};
}

static expected<WssResult> processMk100UhpWss(const CANRxFrame& frame) {
	if (!isFrame(frame, UHP_01_CANID, 6)) {
		return unexpected;
	}

	// UHP_WhlVel_{FL,FR,RL,RR}, 12 bits each packed back to back from bit 0
	uint16_t lf = get12Bit_intel(frame, 0);
	uint16_t rf = get12Bit_intel(frame, 12);
	uint16_t lr = get12Bit_intel(frame, 24);
	uint16_t rr = get12Bit_intel(frame, 36);

	// There's no quality flag for the individual wheels, each one signals invalid in-band instead
	if (lf == 0xFFF || rf == 0xFFF || lr == 0xFFF || rr == 0xFFF) {
		// Preserve the existing registry behavior, but retain the rejected observation for TC.
		chibios_rt::CriticalSectionLocker csl;
		snapshot.invalidWheelFrames++;
		return unexpected;
	}

	return WssResult{lf * UHP_SPEED_QUANT, rf * UHP_SPEED_QUANT, lr * UHP_SPEED_QUANT, rr * UHP_SPEED_QUANT};
}

static expected<WssResult> tryDecodeWss(can_vss_nbc_e type, const CANRxFrame& frame) {
	switch (type) {
		case BMW_e90:
			return processBMW_e90Wss(frame);
		case Mx5_NC:
			return processMx5NcWss(frame);
		case MK100_UHP:
			return processMk100UhpWss(frame);
		default:
			return unexpected;
	}
}

static expected<CanBrakeStatus> processBMW_e90Brake(const CANRxFrame& frame) {
	// E90 MK60e5 brake status frame
	if (!isFrame(frame, 0x19E, 6, true)) {
		return unexpected;
	}

	// BrakeApplied, bits 46-47: the module's combined brake light switch + wheel pressure verdict
	//   0 = BLS off, pressures valid and none > 6 bar
	//   1 = BLS on, or any valid wheel pressure > 6 bar
	//   2 = BLS invalid
	//   3 = BLS off, but no wheel pressure valid
	// The separate BrakeSwitch signal (bits 40-41) is the raw BLS, so it can't help when this one
	// says the BLS is invalid.
	switch ((frame.data8[5] >> 6) & 0x03) {
		case 1:
			return CanBrakeStatus::On;
		case 0:
			return CanBrakeStatus::Off;
		case 3:
			// The switch is valid and off, which is all a hardwired brake switch would tell us, but the module's
			// own pressure check is missing
			return CanBrakeStatus::OffWithoutPressure;
		default:
			return CanBrakeStatus::Invalid;
	}
}

static expected<CanBrakeStatus> processMk100UhpBrake(const CANRxFrame& frame) {
	// MK 100 UHP brake pressure/pedal frame
	if (!isFrame(frame, UHP_04_CANID, 1, true)) {
		return unexpected;
	}

	// bit 6: UHP_DrvBraking_Qf, set means the module can't tell whether the driver is braking
	if (frame.data8[0] & 0x40) {
		return CanBrakeStatus::Invalid;
	}

	// bit 0: UHP_DrvBraking
	return (frame.data8[0] & 0x01) ? CanBrakeStatus::On : CanBrakeStatus::Off;
}

static expected<CanBrakeStatus> tryDecodeBrake(can_vss_nbc_e type, const CANRxFrame& frame) {
	switch (type) {
		case BMW_e90:
			return processBMW_e90Brake(frame);
		case MK100_UHP:
			return processMk100UhpBrake(frame);
		default:
			return unexpected;
	}
}

static StoredValueSensor canSpeed(SensorType::VehicleSpeed, MS2NT(500));
// Wheel speeds track their rate of change for traction control
static constexpr efidur_t wheelRateInterval = MS2NT(50);
static RateSensor<StoredValueSensor> wssLf(wheelRateInterval, SensorType::WheelSpeedLF, MS2NT(500));
static RateSensor<StoredValueSensor> wssRf(wheelRateInterval, SensorType::WheelSpeedRF, MS2NT(500));
static RateSensor<StoredValueSensor> wssLr(wheelRateInterval, SensorType::WheelSpeedLR, MS2NT(500));
static RateSensor<StoredValueSensor> wssRr(wheelRateInterval, SensorType::WheelSpeedRR, MS2NT(500));

// Same timeout as the speed sensors above
static constexpr float brakeTimeoutMs = 500;

// The last valid verdict, and when it came
static bool brakeSwitchState = false;
static Timer brakeSwitchTimer;

static bool sameSource(const CanWheelSnapshot& s) {
	return s.source == engineConfiguration->canVssNbcType && s.wssToVss == engineConfiguration->wssToVssMode &&
		   s.scaling == engineConfiguration->canVssScaling;
}

// Nothing from before counts: a value from then would otherwise read as valid until it times out
static void resetSource() {
	engine->tcSession.revoke(TcSession::Stop::Source);
	canSpeed.invalidate();
	wssLf.invalidate();
	wssRf.invalidate();
	wssLr.invalidate();
	wssRr.invalidate();
	brakeSwitchTimer.init();

	chibios_rt::CriticalSectionLocker csl;
	uint32_t generation = snapshot.sourceGeneration + 1;
	snapshot = {};
	snapshot.sourceGeneration = generation;
	snapshot.source = engineConfiguration->canVssNbcType;
	snapshot.wssToVss = engineConfiguration->wssToVssMode;
	snapshot.scaling = engineConfiguration->canVssScaling;
	snapshot.brake = CanBrakeStatus::NeverReceived;
}

bool canVssOwnsWheelSensors() {
	return isInit;
}

bool getCanWheelSnapshot(CanWheelSnapshot& out) {
	if (!isInit) {
		return false;
	}

	switch (engineConfiguration->canVssNbcType) {
		case BMW_e90:
		case Mx5_NC:
		case MK100_UHP:
			break;
		default:
			// No wheel speed frame to decode: the wheel speeds, if any, come from elsewhere
			return false;
	}

	chibios_rt::CriticalSectionLocker csl;
	out = snapshot;
	out.malformedFrames = malformedFrames;
	return true;
}

expected<bool> getCanBrakePedalState() {
	if (!isInit || brakeSwitchTimer.hasElapsedMs(brakeTimeoutMs)) {
		return unexpected;
	}

	return brakeSwitchState;
}

bool canVssProvidesBrakeStatus() {
	if (!isInit) {
		return false;
	}

	switch (engineConfiguration->canVssNbcType) {
		case BMW_e90:
		case MK100_UHP:
			return true;
		default:
			return false;
	}
}

CanBrakeStatus getCanBrakeStatus() {
	CanWheelSnapshot s;
	if (!getCanWheelSnapshot(s) || !s.brakeFrames) {
		return CanBrakeStatus::NeverReceived;
	}

	if (getTimeNowNt() - s.brakeNt >= MS2NT(brakeTimeoutMs)) {
		return CanBrakeStatus::Timeout;
	}

	return s.brake;
}

uint32_t getCanVssMalformedFrameCount() {
	chibios_rt::CriticalSectionLocker csl;
	return malformedFrames;
}

static void setOrInvalidate(StoredValueSensor& sensor, SensorResult value, efitick_t nowNt) {
	if (value) {
		sensor.setValidValue(value.Value, nowNt);
	} else {
		// Straight away, rather than leaving the last value to time out
		sensor.invalidate(value.Code);
	}
}

static SensorResult scaled(SensorResult value) {
	if (!value) {
		return value;
	}

	return value.Value * engineConfiguration->canVssScaling;
}

// The mean of two wheels, invalid if either is: one wheel alone isn't an axle's speed in a corner or with an open
// diff, so vehicle speed (and gear detection with it) doesn't silently switch to it
static SensorResult average(SensorResult a, SensorResult b) {
	if (!a) {
		return a;
	}
	if (!b) {
		return b;
	}

	return (a.Value + b.Value) / 2;
}

// The bus the CAN VSS source is on: CAN1
static constexpr CanBusIndex canVssBus = CanBusIndex::Bus0;

// Whether a frame has one of the selected decoder's IDs
static bool isSourceFrame(const CANRxFrame& frame) {
	if (CAN_ISX(frame)) {
		return false;
	}
	switch (engineConfiguration->canVssNbcType) {
		case BMW_e90:
			return CAN_SID(frame) == 0x0CE || CAN_SID(frame) == 0x19E || CAN_SID(frame) == 0x1A0;
		case MK100_UHP:
			return CAN_SID(frame) == UHP_01_CANID || CAN_SID(frame) == UHP_04_CANID;
		case Mx5_NC:
			return CAN_SID(frame) == 0x4b0;
		case BMW_e46:
			return CAN_SID(frame) == 0x1F0;
		case W202:
			return CAN_SID(frame) == 0x200;
		default:
			return false;
	}
}

void processCanRxVss(const CANRxFrame& frame, efitick_t nowNt, CanBusIndex bus) {
	if (!engineConfiguration->enableCanVss || !isInit) {
		return;
	}

	if (bus != canVssBus) {
		if (isSourceFrame(frame)) {
			chibios_rt::CriticalSectionLocker csl;
			snapshot.otherBusFrames++;
		}
		return;
	}

	// A live edit of the source takes effect with the next frame: start over then, not with a mix of both
	if (!sameSource(snapshot)) {
		resetSource();
	}

	auto type = engineConfiguration->canVssNbcType;
	auto wssToVss = engineConfiguration->wssToVssMode;

	if (auto speed = tryDecodeVss(type, frame); speed && (wssToVss == WssToVssMode::None)) {
		canSpeed.setValidValue(speed.Value * engineConfiguration->canVssScaling, nowNt);
	}

	if (auto brake = tryDecodeBrake(type, frame)) {
		// A frame saying the module doesn't know leaves the last verdict to time out
		if (brake.Value != CanBrakeStatus::Invalid) {
			brakeSwitchState = brake.Value == CanBrakeStatus::On;
			brakeSwitchTimer.reset(nowNt);
		}

		chibios_rt::CriticalSectionLocker csl;
		snapshot.brakeFrames++;
		snapshot.brakeSinceFault = true;
		snapshot.brakeNt = nowNt;
		snapshot.brake = brake.Value;
		if (brake.Value != CanBrakeStatus::Off) {
			snapshot.notOffBrakeFrames++;
		}
	}

	if (auto wss = tryDecodeWss(type, frame)) {
		auto lf = scaled(wss.Value.lf);
		auto rf = scaled(wss.Value.rf);
		auto lr = scaled(wss.Value.lr);
		auto rr = scaled(wss.Value.rr);
		setOrInvalidate(wssLf, lf, nowNt);
		setOrInvalidate(wssRf, rf, nowNt);
		setOrInvalidate(wssLr, lr, nowNt);
		setOrInvalidate(wssRr, rr, nowNt);

		auto frontAvg = average(lf, rf);
		auto rearAvg = average(lr, rr);

		switch (wssToVss) {
			case WssToVssMode::AverageFront:
				setOrInvalidate(canSpeed, frontAvg, nowNt);
				break;
			case WssToVssMode::AverageRear:
				setOrInvalidate(canSpeed, rearAvg, nowNt);
				break;
			case WssToVssMode::AverageAll:
				setOrInvalidate(canSpeed, average(frontAvg, rearAvg), nowNt);
				break;
			default:
				break;
		}

		// Do the floating-point work outside the critical section. Only publish evidence here.
		using Reason = TractionController::Reason;
		auto condition = lf && rf && lr && rr
				? TractionController::wheelCondition(lf.Value, rf.Value, lr.Value, rr.Value)
				: Reason::WheelInvalid;

		// After every sensor above, so the snapshot never holds part of a frame
		chibios_rt::CriticalSectionLocker csl;
		snapshot.wheelFrames++;
		snapshot.wheelSinceFault = true;
		snapshot.wheelNt = nowNt;
		snapshot.wheels[0] = lf;
		snapshot.wheels[1] = rf;
		snapshot.wheels[2] = lr;
		snapshot.wheels[3] = rr;
		if (condition == Reason::WheelInvalid) {
			snapshot.invalidWheelFrames++;
		} else if (condition == Reason::Implausible) {
			snapshot.implausibleFrames++;
		} else if (condition == Reason::LowSpeed) {
			snapshot.lowSpeedFrames++;
		}
	}
}

// The DBC type is read for every frame, so changing it needs no restart
static bool isCanVssWanted() {
	return engineConfiguration->enableCanVss && engineConfiguration->canVssNbcType < CanVssLast;
}

void stopCanVss() {
	if (!isInit || isCanVssWanted()) {
		return;
	}

	canSpeed.unregister();
	wssLf.unregister();
	wssRf.unregister();
	wssLr.unregister();
	wssRr.unregister();

	engine->tcSession.revoke(TcSession::Stop::Source);
	isInit = false;
}

void startCanVss(bool /*isStartup*/) {
	if (!engineConfiguration->enableCanVss) {
		return;
	}

	if (!isCanVssWanted()) {
		firmwareError(
				ObdCode::OBD_Vehicle_Speed_SensorB, "Wrong Can DBC selected: %d", engineConfiguration->canVssNbcType);
		return;
	}

	if (isInit) {
		// Still running: a new decoder, scaling or vehicle speed mode starts over, anything else changes nothing
		if (!sameSource(snapshot)) {
			resetSource();
		}
		return;
	}

	resetSource();

	canSpeed.Register();
	wssLf.Register();
	wssRf.Register();
	wssLr.Register();
	wssRr.Register();
	isInit = true;
}

void setCanVss(int type) {
	engineConfiguration->canVssNbcType = (can_vss_nbc_e)type;
}
