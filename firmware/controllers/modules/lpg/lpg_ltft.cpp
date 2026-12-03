/**
 * @file lpg_ltft.cpp
 */

#include "pch.h"

#include "lpg_ltft.h"
#include "storage.h"

static constexpr float LPG_LTFT_SCALE = 10000;
// +/-25% maximum, same as the petrol LTFT
static constexpr float LPG_LTFT_MAX_ADJ = 0.25f;
static constexpr uint32_t LPG_LTFT_SAVE_AFTER_HITS = 1000;
static constexpr float LPG_LTFT_DT = FAST_CALLBACK_PERIOD_MS * 0.001f;

void LpgLtft::init() {
#if EFI_PROD_CODE && EFI_CONFIGURATION_STORAGE
	m_loadPending = storageReqestReadID(EFI_LPG_LTFT_RECORD_ID);
#else
	m_loadPending = false;
	reset();
#endif
}

float LpgLtft::getMaxAdjustment() const {
	return clampF(0, PERCENT_DIV * engineConfiguration->ltft.maxAdd, LPG_LTFT_MAX_ADJ);
}

float LpgLtft::getMinAdjustment() const {
	return clampF(-LPG_LTFT_MAX_ADJ, -PERCENT_DIV * engineConfiguration->ltft.maxRemove, 0);
}

void LpgLtft::learn(const ClosedLoopFuelResult& stft, float rpm, float fuelLoad, bool allowed) {
	m_learning = false;

	if (!allowed || !config->lpgLtftEnabled || m_loadPending) {
		return;
	}

#if EFI_ENGINE_CONTROL
	if (engine->module<ShortTermFuelTrim>()->stftCorrectionState != stftEnabled) {
		return;
	}
#endif

#if EFI_LAUNCH_CONTROL
	if (engine->launchController.isLaunchOrPreLaunchCondition()) {
		return;
	}
#endif

	const auto& cfg = engineConfiguration->ltft;
	auto x = priv::getClosestBin(fuelLoad, config->veLoadBins);
	auto y = priv::getClosestBin(rpm, config->veRpmBins);
	if (std::abs(x.Frac) > 0.5f || std::abs(y.Frac) > 0.5f) {
		return;
	}

	const float weight = 1.0f - hypotf(x.Frac, y.Frac) / hypotf(0.5f, 0.5f);
	const float timeConstant = clampF(1, cfg.timeConstant[stft.region], 3000);
	const float k = LPG_LTFT_DT * weight / timeConstant;

	for (size_t bank = 0; bank < FT_BANK_COUNT; bank++) {
		const float lambdaCorrection = stft.banks[bank] - 1.0f;
		if (std::abs(lambdaCorrection) < PERCENT_DIV * cfg.deadband) {
			continue;
		}

		const float trim = m_trims[bank][x.Idx][y.Idx] / LPG_LTFT_SCALE;
		const float newTrim = clampF(getMinAdjustment(), trim + k * (lambdaCorrection - trim), getMaxAdjustment());
		m_trims[bank][x.Idx][y.Idx] = static_cast<int16_t>(newTrim * LPG_LTFT_SCALE);
		m_learning = true;
	}

	if (m_learning) {
		m_hits++;
		if (m_hits % LPG_LTFT_SAVE_AFTER_HITS == 0) {
			m_saveRequestNeeded = true;
		}
	}

	if (m_saveRequestNeeded) {
#if EFI_PROD_CODE && EFI_CONFIGURATION_STORAGE
		// the storage mailbox may be full, keep asking until the request is queued
		m_saveRequestNeeded = !storageRequestWriteID(EFI_LPG_LTFT_RECORD_ID, false);
#else
		m_saveRequestNeeded = false;
#endif
	}
}

float LpgLtft::getCorrection(size_t bank, float rpm, float fuelLoad) const {
	if (!config->lpgLtftEnabled || m_loadPending || bank >= FT_BANK_COUNT) {
		return 1.0f;
	}

	return 1.0f + interpolate3d(
		m_trims[bank],
		config->veLoadBins, fuelLoad,
		config->veRpmBins, rpm
	) / LPG_LTFT_SCALE;
}

void LpgLtft::reset() {
	memset(m_trims, 0, sizeof(m_trims));
	m_hits = 0;
}

void LpgLtft::applyToLpgVe() {
	for (size_t loadIndex = 0; loadIndex < VE_LOAD_COUNT; loadIndex++) {
		for (size_t rpmIndex = 0; rpmIndex < VE_RPM_COUNT; rpmIndex++) {
			float k = 0;
			for (size_t bank = 0; bank < FT_BANK_COUNT; bank++) {
				k += 1.0f + m_trims[bank][loadIndex][rpmIndex] / LPG_LTFT_SCALE;
			}
			k = k / FT_BANK_COUNT;
			config->lpgVeTable[loadIndex][rpmIndex] = config->lpgVeTable[loadIndex][rpmIndex] * k;
		}
	}
	reset();
}

void LpgLtft::load() {
#if EFI_PROD_CODE && EFI_CONFIGURATION_STORAGE
	if (storageRead(EFI_LPG_LTFT_RECORD_ID, (uint8_t*)m_trims, sizeof(m_trims)) != StorageStatus::Ok) {
		reset();
	}
#else
	reset();
#endif
	m_loadPending = false;
}

bool LpgLtft::store() {
#if EFI_PROD_CODE && EFI_CONFIGURATION_STORAGE
	StorageStatus status = storageWrite(EFI_LPG_LTFT_RECORD_ID, (const uint8_t*)m_trims, sizeof(m_trims));
	if (status != StorageStatus::Ok) {
		efiPrintf("LPG LTFT: save failed, storage status %d", (int)status);
		return false;
	}
#endif
	return true;
}

float LpgLtft::getTrim(size_t bank, size_t loadIndex, size_t rpmIndex) const {
	return m_trims[bank][loadIndex][rpmIndex] / LPG_LTFT_SCALE;
}

void LpgLtft::setTrimForUnitTest(size_t bank, size_t loadIndex, size_t rpmIndex, float trim) {
	m_trims[bank][loadIndex][rpmIndex] = static_cast<int16_t>(trim * LPG_LTFT_SCALE);
}
