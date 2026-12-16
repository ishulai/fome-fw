/**
 * @file	can.h
 *
 * @date Mar 19, 2020
 * @author Matthew Kennedy, (c) 2020
 */

#pragma once

#if EFI_UNIT_TEST || !EFI_CAN_SUPPORT
#include "can_mocks.h"
#endif // EFI_PROD_CODE

#if !EFI_UNIT_TEST
#include "hal.h"
#endif // EFI_UNIT_TEST

#include "periodic_thread_controller.h"

// can tx periodic task cycle time in frequency, 200hz -> 5ms period
#define CAN_CYCLE_FREQ (200.0f)
// can tx periodic task cycle time in ms
#define CAN_CYCLE_PERIOD (1000.0f / CAN_CYCLE_FREQ)

enum class CanInterval : uint16_t {
	None = 0,
	_5ms = 1 << 0,
	_10ms = 1 << 1,
	_20ms = 1 << 2,
	_50ms = 1 << 3,
	_100ms = 1 << 4,
	_200ms = 1 << 5,
	_250ms = 1 << 6,
	_500ms = 1 << 7,
	_1000ms = 1 << 8,
	_MAX_Cycle = _1000ms,
};

class CanListener;
class CanSensorBase;

enum class CanBusIndex : int {
	Bus0 = 0,
	Bus1 = 1,

	Any = -1,
};

#if EFI_CAN_SUPPORT
void processCanRxMessage(CanBusIndex busIndex, const CANRxFrame& msg, efitick_t nowNt);
#endif // EFI_CAN_SUPPORT

void registerCanListener(CanListener& listener);
void registerCanSensor(CanSensorBase& sensor);

class CanWrite final : public PeriodicController<512> {
public:
	CanWrite(CanBusIndex bus);
	void PeriodicTask(efitick_t nowNt) override;

private:
	const CanBusIndex m_bus;
	uint16_t m_cycleCount = 0;
};

// allow using shorthand CI
using CI = CanInterval;

// logical and/or operators so we can use our enum like an int
constexpr CI operator|(CI lhs, CI rhs) {
	using T = std::underlying_type_t<CI>;
	return static_cast<CI>(static_cast<T>(lhs) | static_cast<T>(rhs));
}

constexpr CI operator&(CI lhs, CI rhs) {
	using T = std::underlying_type_t<CI>;
	return static_cast<CI>(static_cast<T>(lhs) & static_cast<T>(rhs));
}

constexpr CI& operator|=(CI& lhs, CI rhs) {
	lhs = lhs | rhs;
	return lhs;
}

class CanCycle {
public:
	explicit CanCycle(uint32_t cycleCounter200hz)
		: m_cycleFlags(computeFlags(cycleCounter200hz)) {}

	bool isInterval(CanInterval interval) {
		return CanInterval::None != (m_cycleFlags & interval);
	}

private:
	static CanInterval computeFlags(uint32_t cycleCount);

	const CanInterval m_cycleFlags;
};

// We need these helpers because the frame layout is different on STM32H7
#ifdef STM32H7XX
#define CAN_SID(f) ((f).std.SID)
#define CAN_EID(f) ((f).ext.EID)
#define CAN_ID(f) ((f).common.XTD ? CAN_EID(f) : CAN_SID(f))
#define CAN_ISX(f) ((f).common.XTD)
#define CAN_ISRTR(f) ((f).common.RTR)
#else
#define CAN_SID(f) ((f).SID)
#define CAN_EID(f) ((f).EID)
#define CAN_ID(f) ((f).IDE ? CAN_EID(f) : CAN_SID(f))
#define CAN_ISX(f) ((f).IDE)
#define CAN_ISRTR(f) ((f).RTR)
#endif

// Whether a frame has this standard (11 bit) identifier. The standard and extended identifiers share storage, so
// CAN_SID() of an extended frame reads part of its EID: comparing CAN_SID() alone would match extended frames too.
inline bool isStandardFrame(const CANRxFrame& frame, uint32_t sid) {
	return !CAN_ISX(frame) && CAN_SID(frame) == sid;
}

// Whether a frame is a data frame carrying at least the given number of bytes: the buffer past its DLC isn't part
// of the frame. A DLC above 8 isn't a classic CAN frame, which is what a fixed layout of up to 8 bytes describes.
inline bool hasDataBytes(const CANRxFrame& frame, uint8_t length) {
	return !CAN_ISRTR(frame) && frame.DLC >= length && frame.DLC <= 8;
}
