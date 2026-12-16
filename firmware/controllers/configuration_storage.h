#pragma once

#include "crc_accelerator.h"
#include "persistent_configuration.h"

// Keep boot selection and redundant-copy verification identical across storage
// drivers. The caller holds the configuration and flash locks in that order.
namespace ConfigurationStorage {
using Record = persistent_config_container_s;

enum class FlashState { Ok, CrcFailed, IncompatibleVersion, BlankChip };

struct LoadResult {
	FlashState state;
	bool redundant;

	// Firmware metadata is part of the tune CRC. The preserving profile leaves
	// it as saved even when the engine recovered from just one valid copy.
	void applyFirmwareVersion(Record& record, int runningVersion, bool preserveLoadedVersion) const {
		if (!preserveLoadedVersion || state != FlashState::Ok) {
			record.persistentConfiguration.engineConfiguration.byFirmwareVersion = runningVersion;
		}
	}
};

enum class SaveResult { FailedFirst, FailedSecond, Single, Redundant };

inline uint32_t crc(const Record& record) {
	return singleCrc(&record.persistentConfiguration, sizeof(record.persistentConfiguration));
}

inline FlashState validate(const Record& record) {
	if (crc(record) != record.value) {
		return record.value == UINT32_MAX ? FlashState::BlankChip : FlashState::CrcFailed;
	}
	if (record.version != FLASH_DATA_VERSION || record.size != sizeof(record)) {
		return FlashState::IncompatibleVersion;
	}
	return FlashState::Ok;
}

struct Copies {
	uintptr_t first;
	uintptr_t second;

	bool separate() const {
		return first && second && (first > second ? first - second : second - first) >= sizeof(Record);
	}

	template <typename Storage>
	LoadResult load(Storage& storage, Record& record) const {
		auto read = [&](uintptr_t address) {
			if (!address) {
				return FlashState::BlankChip;
			}
			return storage.read(address, record) ? validate(record) : FlashState::CrcFailed;
		};

		auto result = read(first);
		if (result == FlashState::Ok) {
			// Exact equality with the validated primary proves version, size, CRC
			// and every payload byte without a second page-sized RAM buffer.
			return {result, separate() && storage.matches(second, record)};
		}

		// A valid backup still recovers all ordinary settings. It cannot prove
		// that a later deactivation wasn't interrupted while writing copy one.
		return {second ? read(second) : result, false};
	}

	template <typename Storage>
	SaveResult save(Storage& storage, Record& record) const {
		record.version = FLASH_DATA_VERSION;
		record.size = sizeof(record);
		record.value = crc(record);

		// Do not erase the fallback unless the new primary reads back intact
		// and the caller still owns this revision of the page.
		if (!first || (second && !separate()) || !storage.current() || !storage.write(first, record) ||
			!storage.matches(first, record) || validate(record) != FlashState::Ok || !storage.current()) {
			return SaveResult::FailedFirst;
		}
		if (!second) {
			return SaveResult::Single;
		}
		if (!storage.write(second, record) || !storage.matches(second, record) ||
			!storage.matches(first, record) || validate(record) != FlashState::Ok || !storage.current()) {
			return SaveResult::FailedSecond;
		}
		return SaveResult::Redundant;
	}
};
} // namespace ConfigurationStorage
