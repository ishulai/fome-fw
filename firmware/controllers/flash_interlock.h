#pragma once

// Stall-prone flash operations and coil pulses exclude each other. Acquire
// under the same short system lock that guards ignition admission. Never
// keep the lock while waiting on flash, logging or sleeping.
class FlashInterlock final {
public:
	explicit FlashInterlock(bool required) {
		if (!required) {
			m_allowed = true;
			return;
		}

		chibios_rt::CriticalSectionLocker lock;
		if (!busy() && !benchPending && !benchPin && quiescent()) {
			writing = m_owns = m_allowed = true;
		}
	}

	~FlashInterlock() {
		if (m_owns) {
			chibios_rt::CriticalSectionLocker lock;
			writing = false;
		}
	}

	FlashInterlock(const FlashInterlock&) = delete;
	FlashInterlock& operator=(const FlashInterlock&) = delete;

	explicit operator bool() const {
		return m_allowed;
	}

	// Scheduler callers already hold the system lock. An idle pending burn
	// or a sleeping bench worker must never block ordinary ignition.
	static bool busy() {
		return writing || benchHigh;
	}

	// An external starter may move after admission. Recheck just before
	// each erase, especially before risking the still-valid backup.
	static bool readyToErase() {
		chibios_rt::CriticalSectionLocker lock;
		return writing && !benchPending && !benchPin && quiescent();
	}

#if EFI_ENGINE_CONTROL
	// Apply the existing TunerStudio limits at both entry points, before
	// converting console floats to integer counts or timer intervals.
	static bool validSparkTest(float index, float onMs, float offMs, float count) {
		return index >= 1 && index <= engine->engineState.cylinderCount && index == (int)index &&
			   onMs >= 0.1f && onMs <= 10 && offMs >= 0 && offMs <= 2000 &&
			   count >= 1 && count <= 50 && count == (int)count;
	}

	static bool drivingBenchCoil() {
		// A late or missing LOW must never suppress the idle watchdog.
		return benchHigh && getTimeNowNt() < benchDeadline;
	}

	static bool requestBench() {
		chibios_rt::CriticalSectionLocker lock;
		if (busy() || benchPending || benchPin || hasFirmwareError() || !quiescent()) {
			return false;
		}
		benchPending = true;
		return true;
	}

	// Cancellation stops further starts. An energized pulse owns its slot
	// through LOW, even if the worker stops before that callback runs.
	static void finishBench() {
		chibios_rt::CriticalSectionLocker lock;
		benchPending = false;
		if (!benchHigh) {
			benchPin = nullptr;
		}
	}

	// Called under the GPIO lock before a mapping changes. The worker
	// may still be asleep or waiting to schedule its first pulse. Cancel
	// all further starts, but preserve a different energized pin's LOW.
	static void retireBenchPin(OutputPin& pin) {
		benchPending = false;
		if (benchHigh && benchPin == &pin) {
			pin.setValue(false);
			benchHigh = false;
		}
		if (!benchHigh) {
			benchPin = nullptr;
		}
	}

	static bool pulse(OutputPin* pin, efitick_t start, efitick_t end) {
		chibios_rt::CriticalSectionLocker lock;
		if (!benchPending || busy() || benchPin || !pin || hasFirmwareError() || start >= end ||
			end <= getTimeNowNt() || end - start > US2NT(10000) || !quiescent()) {
			return false;
		}
		benchPin = pin;
		benchDeadline = end;
		const auto id = ++benchId;
		TimedAction pair[] = {{start, {benchCharge, id}}, {end, {benchRelease, id}}};
		if (!engine->scheduler.scheduleTogether("spark bench", pair, efi::size(pair))) {
			benchPin = nullptr;
			return false;
		}
		return true;
	}
#endif

private:
	bool m_owns = false;
	bool m_allowed = false;
	static inline bool writing = false;
	static inline bool benchPending = false;
	static inline bool benchHigh = false;
	static inline OutputPin* benchPin = nullptr;

	static bool quiescent() {
#if EFI_ENGINE_CONTROL && EFI_SHAFT_POSITION_INPUT
		const auto& tc = engine->triggerCentral;
		// isStopped() also accepts SPINNING_UP at zero RPM.
		if (engine->rpmCalculator.getState() != STOPPED || engine->rpmCalculator.getCachedRpm() != 0 ||
			tc.directSelfStimulation || tc.isSpinningJustForWatchdog ||
			(tc.triggerShape.getSize() && tc.engineMovedRecently())) {
			return false;
		}
#endif
#if EFI_ENGINE_CONTROL
		if (engine->isRunningPwmTest || !engine->ignitionEvents.isQuiescent()) {
			return false;
		}
		for (size_t i = 0; i < MAX_CYLINDER_COUNT; i++) {
			if (enginePins.coils[i].getLogicValue() || enginePins.trailingCoils[i].getLogicValue()) {
				return false;
			}
		}
#endif
		return true;
	}

#if EFI_ENGINE_CONTROL
	static inline uintptr_t benchId = 0;
	static inline efitick_t benchDeadline = 0;

	static void benchCharge(uintptr_t id) {
		chibios_rt::CriticalSectionLocker lock;
		if (id != benchId || !benchPin || benchHigh) {
			return;
		}
		if (!benchPending || writing || hasFirmwareError() || getTimeNowNt() >= benchDeadline || !quiescent()) {
			benchPin = nullptr;
			return;
		}
		benchHigh = true;
		benchPin->setValue(true);
	}

	static void benchRelease(uintptr_t id) {
		chibios_rt::CriticalSectionLocker lock;
		if (id == benchId && benchPin) {
			if (benchHigh) {
				benchPin->setValue(false);
			}
			benchHigh = false;
			benchPin = nullptr;
		}
	}
#endif
};
