#pragma once

class TcSession {
public:
	enum class Stop : uint8_t { Reset, Operator, Config, Source, Profile, Latch, Sync, Overlap };
	void revoke(Stop why);

private:
	bool m_applied = false;
	uint32_t m_epoch = 1;
	uint32_t m_generation = 0;
	bool m_latched = false;
	Stop m_reason = Stop::Reset;
};
