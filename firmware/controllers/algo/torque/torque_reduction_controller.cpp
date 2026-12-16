/*
 * @file torque_reduction_controller.cpp
 *
 * @see torque_reduction_controller.h
 */

#include "pch.h"

#include "torque_reduction_controller.h"
#include "torque_model.h"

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

void TorqueReductionController::setReductionRequest(float request) {
	m_reductionRequest = std::isfinite(request) ? std::clamp(request, 0.0f, 1.0f) : 0;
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
	if (request <= cutStart || cutStart >= 1) {
		result.cutFraction = 0;
	} else {
		result.cutFraction = std::clamp<float>((request - cutStart) / (1 - cutStart), 0, 1);
	}

	return result;
}

angle_t TorqueReductionController::update() {
	float request = m_reductionRequest;
	auto out = getReduction(request);
	if (!m_valid) {
		request = m_reductionRequest = 0;
	}

	// Publish for logging
	reductionRequest = 100 * request; // logs in percent
	retardApplied = out.retardDeg;
	cutFraction = 100 * out.cutFraction; // logs in percent

#if EFI_LAUNCH_CONTROL
	engine->torqueReductionSparkLimiter.setTargetSkipRatio(out.cutFraction);
#endif // EFI_LAUNCH_CONTROL

	return out.retardDeg;
}
