#pragma once

inline uint16_t countStackFill(const uint8_t* base, uint16_t size, uint8_t pattern) {
	uint16_t untouched = 0;
	while (untouched < size && base[untouched] == pattern) {
		untouched++;
	}
	return untouched;
}

// Single writer for both halves of a fast pass. Only ownership changes take the
// system lock. An IRQ never spins, sleeps, or drains a queue of missed passes.
class FastOwner {
public:
	bool enter();
	void leave();
	bool interrupted() const;

private:
	bool m_busy = false;
	bool m_interrupted = false;
};

class TcSession {
public:
	enum class Stop : uint8_t { Reset, Operator, Config, Source, Profile, Latch, Sync, Overlap, Storage };
	void revoke(Stop why);
	uint32_t generation() const;
	bool check();
	void publish();

	static bool observing();
	void pageChanging();
	uint32_t pageRevision() const;
	void persistenceStarted(uint32_t revision);
	// True only for a verified pair of identical configuration records.
	void persistenceComplete(uint32_t revision, bool redundant);
	void configurationApplied(bool rebootRequired);
	// Called only by the serialized producer, never by the actuator.
	void updateMode();

private:
	uint32_t m_pageRevision = 0;
	bool m_savedActive = false;
	bool m_applied = false;
	bool m_valid = false;
	bool m_storageFault = false;
	uint32_t m_epoch = 1;
	uint32_t m_generation = 0;
	bool m_latched = false;
	Stop m_reason = Stop::Reset;
};
