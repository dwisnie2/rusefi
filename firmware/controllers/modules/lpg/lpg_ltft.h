/**
 * @file lpg_ltft.h
 * @brief Long term fuel trim bank dedicated to LPG, never mixed with the petrol LTFT.
 */

#pragma once

#include "closed_loop_fuel.h"

class LpgLtft {
public:
	void init();
	// caller decides whether the current operating point is pure, settled LPG
	void learn(const ClosedLoopFuelResult& stft, float rpm, float fuelLoad, bool allowed);
	float getCorrection(size_t bank, float rpm, float fuelLoad) const;
	void reset();
	// multiplies config->lpgVeTable by the learned trims (bank average) and resets them
	void applyToLpgVe();

	// storage manager callbacks
	void load();
	bool store();

	bool isLearning() const {
		return m_learning;
	}
	float getTrim(size_t bank, size_t loadIndex, size_t rpmIndex) const;
	void setTrimForUnitTest(size_t bank, size_t loadIndex, size_t rpmIndex, float trim);

private:
	float getMaxAdjustment() const;
	float getMinAdjustment() const;

	// trim * LPG_LTFT_SCALE, 0 is neutral
	int16_t m_trims[FT_BANK_COUNT][VE_LOAD_COUNT][VE_RPM_COUNT] = {};
	bool m_loadPending = false;
	bool m_learning = false;
	bool m_saveRequestNeeded = false;
	uint32_t m_hits = 0;
};
