/*
 * @file torque_reduction_controller.cpp
 *
 * @see torque_reduction_controller.h
 */

#include "pch.h"

#include "torque_reduction_controller.h"
#include "torque_model.h"
#include "traction_control.h"

bool TorqueReductionController::Curve::matchesConfig() const {
	return memcmp(bins, config->torqueReductionRetardReqBins, sizeof(bins)) == 0 &&
		   memcmp(retard, config->torqueReductionRetard, sizeof(retard)) == 0;
}

void TorqueReductionController::Curve::readConfig() {
	memcpy(bins, config->torqueReductionRetardReqBins, sizeof(bins));
	memcpy(retard, config->torqueReductionRetard, sizeof(retard));
}

bool TorqueReductionController::Curve::valid() const {
	// The unsigned and signed scaled integer arrays cannot encode NaN or infinity.
	for (size_t i = 0; i < efi::size(bins); i++) {
		if (bins[i] > 1 || retard[i] < 0 || retard[i] > 50 ||
			(i && (bins[i] <= bins[i - 1] || retard[i] < retard[i - 1]))) {
			return false;
		}
	}
	return true;
}

/*static*/ float TorqueReductionController::previewRetard(float request) {
	Curve curve;
	curve.readConfig();
	if (!curve.valid() || !(request > 0)) {
		return 0;
	}
	return interpolate2d(std::min(request, 1.0f), curve.bins, curve.retard);
}

bool TorqueReductionController::isCalibrationValid() {
	Curve curve;
	curve.readConfig();
	return curve.valid();
}

/*static*/ float TorqueReductionController::withinDeficit(float fraction, float deficitNm, float grossNm) {
	if (!(grossNm > 0) || fraction * grossNm <= deficitNm) {
		return fraction;
	}

	// The quotient and the product each round, so step down to the first fraction that fits. Two steps at most in
	// practice; nothing if it somehow doesn't.
	float bounded = std::max(0.0f, deficitNm / grossNm);
	for (int i = 0; i < 4 && bounded * grossNm > deficitNm; i++) {
		bounded = std::nextafter(bounded, 0.0f);
	}
	return bounded * grossNm <= deficitNm ? std::min(fraction, bounded) : 0;
}

void TorqueReductionController::setReductionRequest(float request, float independent, const TractionAuthority& tc) {
	m_reductionRequest = std::isfinite(request) ? std::clamp(request, 0.0f, 1.0f) : 0;
	m_independent = std::isfinite(independent) ? std::clamp(independent, 0.0f, m_reductionRequest) : 0;
	m_tc = tc;
}

TorqueReductionOutput TorqueReductionController::getReduction(float request) const {
	TorqueReductionOutput result;

	// No demand must bypass the curve even if the first cell is nonzero.
	if (!std::isfinite(request) || request <= 0) {
		return {};
	}
	request = std::min(request, 1.0f);

	// Validate only changed bytes. Interpolate the validated snapshot, never a second live read.
	if (!m_curve.matchesConfig()) {
		m_curve.readConfig();
		m_valid = m_curve.valid();
	}
	if (!m_valid) {
		return {};
	}
	const auto& reqBins = m_curve.bins;

	// Spark retard comes straight from the calibrated table; interpolate2d holds it at the
	// last value once the request runs off the end of the table's axis.
	result.retardDeg = interpolate2d(request, reqBins, m_curve.retard);

	// Cut delivers whatever reduction spark retard can't: it begins where the request runs
	// off the end of the retard table's axis (retard now held at its maximum) and ramps to
	// a full cut at a request of 1. A table whose axis already reaches a request of 1 leaves
	// no room for cut, so it is retard-only.
	float cutStart = reqBins[efi::size(reqBins) - 1];
	if (!config->torqueReductionAllowSparkCut || request <= cutStart || cutStart >= 1) {
		result.cutFraction = 0;
	} else {
		result.cutFraction = std::clamp<float>((request - cutStart) / (1 - cutStart), 0, 1);
	}

	return result;
}

angle_t TorqueReductionController::update() {
	efitick_t nowNt = getTimeNowNt();
	float independent = m_independent;
	float tc = m_reductionRequest - independent;
	auto currentGeneration = [&] {
		return m_tc.generation && engine->tcSession.check() && m_tc.generation == engine->tcSession.generation();
	};
	if ((m_tc.sparkOnly || tc > 0) && !currentGeneration()) {
		if (m_tc.sparkOnly) {
			independent = m_independent = 0;
		}
		tc = 0;
		m_reductionRequest = independent;
	}

	// Traction control's part, bounded by what it may still do now (see setReductionRequest())
	// An edit to a curve in use (not the first one loaded, nor the repair of a rejected one)
	bool curveChanged = m_valid && !m_curve.matchesConfig();
	bool releasing = false;
	if (tc > 0) {
		bool allowed = engine->activeTraction.authorizeConsumption(m_tc, nowNt);
		releasing = nowNt >= m_tc.releaseNt;
		if (!allowed || !currentGeneration()) {
			// Repeated ignition passes cannot resurrect a vetoed request if the input clears before production.
			m_reductionRequest = independent;
			tc = 0;
		} else if (releasing) {
			// Never more than was last used, as a fraction or as torque: the pending request may be of more gross
			// torque than the last one used (the fault seen here first, before the torque model has run)
			tc = withinDeficit(std::min(tc, m_tcConsumed), m_tcDeficitConsumed, m_tc.grossNm);
			// Falling linearly to zero at the deadline, from where it was last used or from the start of the release
			// (the producer's own envelope), whenever this runs
			efitick_t fromNt = std::max(m_consumedNt, m_tc.releaseNt);
			if (fromNt < nowNt) {
				tc = std::min(tc, m_tcConsumed * (m_tc.expiresNt - nowNt) / (float)(m_tc.expiresNt - fromNt));
			}
		}
	}

	float request = independent + tc;
	auto base = getReduction(independent);
	auto out = getReduction(request);
	float tcRetard = std::max(0.0f, out.retardDeg - base.retardDeg);
	float tcCut = std::max(0.0f, out.cutFraction - base.cutFraction);
	if (releasing || curveChanged) {
		// Neither a release nor a calibration edit makes TC's retard grow, or its cut start
		tcRetard = std::min(tcRetard, m_tcRetardConsumed);
		tcCut = releasing ? 0 : std::min(tcCut, m_tcCutConsumed);
	}
	// Commit at the last permission observation. A revoked spark-only request
	// also loses other limits introduced exclusively by the spark-only path.
	if ((m_tc.sparkOnly || tc > 0) && !currentGeneration()) {
		if (m_tc.sparkOnly) {
			base = {};
			independent = m_independent = 0;
		}
		tc = tcCut = tcRetard = 0;
		request = m_reductionRequest = independent;
	}
	out.retardDeg = base.retardDeg + tcRetard;
	out.cutFraction = base.cutFraction + tcCut;

	m_tcConsumed = m_valid ? tc : 0;
	m_tcDeficitConsumed = m_tcConsumed > 0 ? m_tcConsumed * m_tc.grossNm : 0;
	m_tcRetardConsumed = tcRetard;
	m_tcCutConsumed = tcCut;
	m_consumedNt = nowNt;

	if (request > 0 && !m_valid) {
		m_reductionRequest = 0;
		m_independent = 0;
		if (!m_reportedInvalid) {
			warning(ObdCode::CUSTOM_ERR_AXIS_ORDER, "Invalid torque reduction curve");
			m_reportedInvalid = true;
		}
	} else if (m_valid) {
		m_reportedInvalid = false;
	}

	// Publish for logging: what was used, nothing when the curve is rejected
	reductionRequest = m_valid ? 100 * request : 0; // logs in percent
	retardApplied = out.retardDeg;
	cutFraction = 100 * out.cutFraction; // logs in percent
	cutRequested = out.cutFraction > 0;	 // Before packing, independent of individual skip decisions.
	tcActualReduction = 100 * m_tcConsumed;
	tcActualRetard = tcRetard;
	engine->tractionController.intervening = tcRetard > 0;

#if EFI_LAUNCH_CONTROL
	engine->torqueReductionSparkLimiter.setTargetSkipRatio(out.cutFraction);
#endif // EFI_LAUNCH_CONTROL

	return out.retardDeg;
}
