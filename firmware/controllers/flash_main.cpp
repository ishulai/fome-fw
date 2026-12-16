/**
 * @file    flash_main.cpp
 * @brief	Higher-level logic of saving data into internal flash memory
 *
 *
 * @date Sep 19, 2013
 * @author Andrey Belomutskiy, (c) 2012-2020
 */

#include "pch.h"

#if EFI_INTERNAL_FLASH

#include "mpu_util.h"
#include "flash_main.h"
#include "flash_interlock.h"
#include "config_steps.h"
#include "eficonsole.h"

#include "flash_int.h"
#include "configuration_storage.h"

#if EFI_TUNER_STUDIO
#include "tunerstudio.h"
#endif

#include "runtime_state.h"

static bool needToWriteConfiguration = false;
static uint32_t pendingRevision;
static void writePending();

#if EFI_FLASH_WRITE_THREAD
chibios_rt::BinarySemaphore flashWriteSemaphore(/*taken =*/true);

static THD_WORKING_AREA(flashWriteStack, UTILITY_THREAD_STACK_SIZE);

static void flashWriteThread(void*) {
	chRegSetThreadName("flash writer");

	while (true) {
		// Wait for a request to come in
		flashWriteSemaphore.wait();

		// Do the actual flash write operation
		writePending();
	}
}
#endif // EFI_FLASH_WRITE_THREAD

// Only writeToFlashLocked() changes it, under flashWriteMutex
static volatile uint32_t flashWriteSequence = 0;

uint32_t getFlashWriteSequence() {
	return flashWriteSequence;
}

void setNeedToWriteConfiguration(uint32_t revision) {
	ConfigChangeLock lock;
	if (revision != engine->tcSession.pageRevision()) {
		efiPrintf("Page changed during burn, burn again");
		return;
	}
	pendingRevision = revision;
	efiPrintf("Scheduling configuration write");
	needToWriteConfiguration = true;

#if EFI_FLASH_WRITE_THREAD
	if (allowFlashWhileRunning()) {
		// Signal the flash writer thread to wake up and write at its leisure
		flashWriteSemaphore.signal();
	}
#endif // EFI_FLASH_WRITE_THREAD
}

bool getNeedToWriteConfiguration() {
	return needToWriteConfiguration;
}

// A delayed burn must never save a later, unburned selection. Keep TS writes
// serialized with the actual copy, including on dual-bank targets.
static void writePending() {
	ConfigChangeLock lock;
	if (!needToWriteConfiguration) {
		return;
	}
	if (pendingRevision != engine->tcSession.pageRevision()) {
		needToWriteConfiguration = false;
		efiPrintf("Page changed before flash write, burn again");
		return;
	}
	writeToFlashLocked(pendingRevision, true);
}

void writeToFlashIfPending() {
	// with a flash write thread, the schedule happens directly from
	// setNeedToWriteConfiguration, so there's nothing to do here
	if (allowFlashWhileRunning() || !getNeedToWriteConfiguration()) {
		return;
	}

	writePending();
}

using ConfigurationStorage::FlashState;
using ConfigurationStorage::LoadResult;
using ConfigurationStorage::SaveResult;

#if EFI_STORAGE_INT_FLASH == TRUE
namespace {
using ConfigurationStorage::Copies;
using ConfigurationStorage::Record;

struct InternalFlash {
	uint32_t revision;
	int error = FLASH_RETURN_SUCCESS;

	bool current() const {
		return revision == engine->tcSession.pageRevision();
	}

	bool read(flashaddr_t address, Record& record) const {
		efiPrintf("readFromFlash %x", address);
		return intFlashRead(address, reinterpret_cast<char*>(&record), sizeof(record)) == FLASH_RETURN_SUCCESS;
	}

	bool matches(flashaddr_t address, const Record& record) const {
		return intFlashCompare(address, reinterpret_cast<const char*>(&record), sizeof(record));
	}

	bool write(flashaddr_t address, const Record& record) {
		if (!allowFlashWhileRunning() && !FlashInterlock::readyToErase()) {
			return false;
		}
		error = intFlashErase(address, sizeof(record));
		if (error == FLASH_RETURN_SUCCESS) {
			error = intFlashWrite(address, reinterpret_cast<const char*>(&record), sizeof(record));
		}
		return error == FLASH_RETURN_SUCCESS;
	}
};

Copies copies() {
	return {getFlashAddrFirstCopy(), getFlashAddrSecondCopy()};
}
} // namespace
#endif

bool burnWithoutFlash = false;

static chibios_rt::Mutex flashWriteMutex;

void writeToFlashNow() {
	// Direct writes must exclude TunerStudio edits just like deferred writes.
	ConfigChangeLock lock;
	writeToFlashLocked(engine->tcSession.pageRevision());
}

void rejectDirectFlashWrite(uint32_t revision) {
	// A failed explicit save cannot grant or retain intervention permission.
	engine->tcSession.persistenceComplete(revision, false);
	warning(ObdCode::CUSTOM_ERR_FLASH_WRITE_FAILED, "Flash refused, stop engine and bench tests first");
}

void writeToFlashLocked(uint32_t revision, bool deferred) {
	FlashInterlock admission(!allowFlashWhileRunning());
	if (!admission) {
		// Deferred burns remain pending. Recheck the revision on every retry.
		if (!deferred) {
			rejectDirectFlashWrite(revision);
		}
		return;
	}
	// Do not inhibit sensor timeouts while waiting for a stopped engine.
	const bool stall = deferred && !allowFlashWhileRunning();
	if (stall) {
		Sensor::inhibitTimeouts(true);
	}
	writeToFlashAdmitted(revision, admission);
	if (stall) {
		Sensor::inhibitTimeouts(false);
	}
}

void writeToFlashAdmitted(uint32_t revision, const FlashInterlock& admission) {
	if (!admission) {
		rejectDirectFlashWrite(revision);
		return;
	}
	chibios_rt::MutexLocker lock(flashWriteMutex);
	engine->configBurnTimer.reset();
	auto result = SaveResult::FailedFirst;
	engine->tcSession.persistenceStarted(revision);

	if (burnWithoutFlash) {
		engine->tcSession.persistenceComplete(revision, false);
		needToWriteConfiguration = false;
		return;
	}
	efiPrintf("Writing pending configuration...");

#if EFI_STORAGE_INT_FLASH == TRUE
	flashWriteSequence = flashWriteSequence + 1;
	InternalFlash flash{revision};
	result = copies().save(flash, persistentState);
	flashWriteSequence = flashWriteSequence + 1;

	if (result == SaveResult::FailedFirst || result == SaveResult::FailedSecond) {
		const int copy = result == SaveResult::FailedFirst ? 1 : 2;
		if (flash.error == FLASH_RETURN_SUCCESS) {
			warning(ObdCode::CUSTOM_ERR_FLASH_WRITE_FAILED, "Flash copy %d unverified, burn again", copy);
		} else {
			warning(ObdCode::CUSTOM_ERR_FLASH_WRITE_FAILED, "Flash copy %d failed (%d), burn again", copy, flash.error);
		}
	}
#endif

	engine->tcSession.persistenceComplete(revision, result == SaveResult::Redundant);
	if (result == SaveResult::Redundant || result == SaveResult::Single) {
		efiPrintf("FLASH_SUCCESS");
	} else {
		efiPrintf("Flashing failed");
	}
	resetMaxValues();
	needToWriteConfiguration = false;
}

static void doResetConfiguration() {
	{
		ConfigChangeLock lock;
		resetConfigurationExt(engineConfiguration->engineType);
	}
	incrementGlobalConfigurationVersion();
}

void readFromFlash() {
	chibios_rt::MutexLocker lock(flashWriteMutex);
	engine->tcSession.pageChanging();
	const auto revision = engine->tcSession.pageRevision();
	LoadResult result{FlashState::Ok, false};
#if EFI_STORAGE_INT_FLASH == TRUE
	InternalFlash flash{revision};
	result = copies().load(flash, persistentState);
#endif
	engine->tcSession.persistenceComplete(revision, result.redundant);

	switch (result.state) {
		case FlashState::CrcFailed:
			warning(ObdCode::CUSTOM_ERR_FLASH_CRC_FAILED, "flash CRC failed");
			efiPrintf("Need to reset flash to default due to CRC mismatch");
			[[fallthrough]];
		case FlashState::BlankChip:
			resetConfigurationExt(engine_type_e::DEFAULT_ENGINE_TYPE);
			break;
		case FlashState::IncompatibleVersion:
			// Preserve engine type from old config
			efiPrintf(
					"Resetting due to version mismatch but preserving engine type [%d]",
					(int)engineConfiguration->engineType);
			resetConfigurationExt(engineConfiguration->engineType);
			break;
		case FlashState::Ok:
			// At this point we know that CRC and version number is what we expect. Safe to assume it's a valid
			// configuration.
			efiPrintf("Read valid configuration from flash!");
			break;
	}

	// The live version channel reports the running firmware independently.
#if EFI_PRESERVE_RESIDENT_BOOT && EFI_STORAGE_INT_FLASH
	constexpr bool preserveLoadedVersion = true;
#else
	constexpr bool preserveLoadedVersion = false;
#endif
	result.applyFirmwareVersion(persistentState, getRusEfiVersion(), preserveLoadedVersion);
	validateConfiguration();
}

static void readConfigCommand() {
	{
		ConfigChangeLock lock;
		readFromFlash();
	}

	// Apply it, like a burn would
	incrementGlobalConfigurationVersion();
}

void initFlash() {
	addConsoleAction("readconfig", readConfigCommand);
	/**
	 * This would write NOW (you should not be doing this while connected to real engine)
	 */
	addConsoleAction(CMD_WRITECONFIG, writeToFlashNow);
#if EFI_TUNER_STUDIO
	/**
	 * This would schedule write to flash once the engine is stopped
	 */
	addConsoleAction(CMD_BURNCONFIG, requestBurn);
#endif
	addConsoleAction("resetconfig", doResetConfiguration);

#if EFI_FLASH_WRITE_THREAD
	if (allowFlashWhileRunning()) {
		chThdCreateStatic(flashWriteStack, sizeof(flashWriteStack), PRIO_FLASH_WRITE, flashWriteThread, nullptr);
	}
#endif
}

#endif /* EFI_INTERNAL_FLASH */
