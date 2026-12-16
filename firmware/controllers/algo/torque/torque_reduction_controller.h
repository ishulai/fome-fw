/*
 * @file torque_reduction_controller.h
 *
 * Takes a torque-reduction request in [0, 1] (0 = deliver full torque, 1 =
 * eliminate torque) and turns it into ignition retard plus, once retard
 * saturates, optional spark cut. This is the reusable primitive that both spark-only
 * traction control and the full torque model layer on top of.
 */

#pragma once

#include "engine_configuration_generated_structures.h"
#include "torque_reduction_state_generated.h"

// What traction control's part of a request may still do when the request is used, which can be later than when it
// was worked out (a stalled or late callback). See TractionController::getAuthority().
struct TractionAuthority {
	// TC's part is zero from this time on: the end of its fault release, or of the release it would have if its
	// wheel speeds went stale now
	efitick_t expiresNt = 0;
	// From this time TC's part can only shrink, reaching zero at expiresNt
	efitick_t releaseNt = 0;
	// The wheel speed fault evidence it was worked out from (CanWheelSnapshot::faultEvidence()), and when. If that has
	// changed by the time the request is used, a fault came in after it, so no earlier than producedNt: TC's part can
	// only shrink, and is zero by producedNt + the release time, whichever deadline is earlier.
	uint32_t generation = 0;
	bool sparkOnly = false;
	uint32_t evidence = 0;
	efitick_t producedNt = 0;
	// The CAN source it came from (CanWheelSnapshot::sourceGeneration). Once that isn't the current one, TC's part is
	// zero at once.
	uint32_t source = 0;
	// The gross torque the request's fractions are of (set by the torque model), so TC's part as used can be told in
	// Nm
	float grossNm = 0;
};

struct TorqueReductionOutput {
	// Ignition retard to apply, degrees, >= 0.
	angle_t retardDeg = 0;
	// Cylinder cut fraction, [0, 1], for the spark limiter.
	float cutFraction = 0;
};

// Unrounded components of an already consumed request. The ignition IRQ
// can retire TC without running the controller or modifying its history.
struct TimingAuthority {
	float tractionRetard = 0;
	float sessionRetard = 0;
	uint32_t generation = 0;
	efitick_t expires = 0;
};

class TorqueReductionController : public torque_reduction_state_s {
public:
	// At the start of automatic qualification under exclusive ownership. Never borrow release credit.
	void retireTraction() {
		m_reductionRequest = m_independent = m_tc.sparkOnly ? 0 : m_independent;
		m_tc = {};
		m_tcConsumed = m_tcDeficitConsumed = m_tcRetardConsumed = m_tcCutConsumed = 0;
		m_consumedNt = 0;
		tcActualRetard = 0;
		tcActualReduction = 0;
	}

	// Producer entry point. request: 0 = deliver full torque, 1 = eliminate torque.
	void setReductionRequest(float request) {
		setReductionRequest(request, request, {});
	}
	// The same, with the part of it that comes from other limits than traction control (independent), and what TC's
	// part (request - independent) may do by the time it's used. Only TC's part is held to that: its retard never
	// grows and none of its spark cut starts once TC is releasing (a fault release, a fault since the request was
	// made, or a callback so late that the wheel speeds have gone stale), and it's zero by the release deadline.
	void setReductionRequest(float request, float independent, const TractionAuthority& tc);

	// TC's part of the request at the last update(), after those limits, and the torque that is (of grossNm)
	float getConsumedTractionRequest() const {
		return m_tcConsumed;
	}
	float getConsumedTractionDeficit() const {
		return m_tcDeficitConsumed;
	}

	// A conservative fraction, at most fraction, whose torque at grossNm (fraction * grossNm, as the actuator records it)
	// doesn't exceed deficitNm, exactly in float: what TC's part may be while releasing (D2)
	static float withinDeficit(float fraction, float deficitNm, float grossNm);

	// Also checked at startup for either producer.
	static bool isCalibrationValid();
	// The retard the current curve gives a request, for logging what traction control would do; changes nothing
	static float previewRetard(float request);

	// Pure mapping of a reduction request to retard + cut, driven by calibration.
	// Exposed (and side-effect free) for unit testing.
	TorqueReductionOutput getReduction(float request) const;

	// Called once per ignition pass: evaluates the current request, publishes logged
	// state, arms the cut limiter, and returns the spark retard to apply.
	angle_t update();

	// Called by the same fast pass immediately after update(). In spark-only
	// mode the session also owns any limits introduced by that mode alone.
	TimingAuthority timingAuthority(float totalRetard) const {
		return {m_tcRetardConsumed, m_tc.sparkOnly ? totalRetard : m_tcRetardConsumed,
				m_tc.generation, m_tc.expiresNt};
	}

private:
	struct Curve {
		decltype(persistent_config_s::torqueReductionRetardReqBins) bins{};
		decltype(persistent_config_s::torqueReductionRetard) retard{};

		bool matchesConfig() const;
		void readConfig();
		bool valid() const;
	};

	// The fast loop owns this snapshot. Live edits can precede a burn.
	mutable Curve m_curve;
	mutable bool m_valid = false;
	bool m_reportedInvalid = false;
	float m_reductionRequest = 0;
	float m_independent = 0;
	TractionAuthority m_tc;

	// TC's part as last used: request, retard and cut, and when
	float m_tcConsumed = 0;
	float m_tcDeficitConsumed = 0;
	float m_tcRetardConsumed = 0;
	float m_tcCutConsumed = 0;
	efitick_t m_consumedNt = 0;
};
