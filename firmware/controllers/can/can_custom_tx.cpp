/**
 * @file can_custom_tx.cpp
 *
 * [tag:can_custom_tx] User defined CAN frames and CAN display text messages.
 * Values come from output channels by name, like Lua getOutput().
 */

#include "pch.h"

#include "can_custom_tx.h"

void setCanCustomTxDefaults() {
	config->canDashMessagesEnabled = false;
	config->canUserBroadcastEnabled = false;
	config->canDashMessageId = CAN_DASH_MESSAGE_DEFAULT_ID;
	config->canDashMessageRepeat = 1000;
	for (auto& frame : config->canUserFrame) {
		frame.dlc = 8;
	}
	for (auto& sig : config->canUserSignal) {
		sig.factor = 1;
		sig.length = 8;
	}
}

#if (EFI_CAN_SUPPORT || EFI_UNIT_TEST) && EFI_CAN_CUSTOM_TX
#include "can_msg_tx.h"
#include "value_lookup.h"
#if EFI_TUNER_STUDIO
#include "tunerstudio.h"
#endif

#include <cmath>
#include <cstring>

namespace {

struct DashMessageState {
	bool conditionLatched = false;
	bool conditionHeld = false;
	bool active = false;
	bool shown = false;
	bool sendNow = false;
	Timer conditionTimer;
	Timer shownTimer;
	Timer repeatTimer;
};

DashMessageState dashMessages[CAN_DASH_MESSAGE_COUNT];
Timer frameTimers[CAN_USER_FRAME_COUNT];
Timer outputRefreshTimer;
uint16_t lastShownMask = 0;
uint8_t statusCounter = 0;
size_t nextRepeatSlot = 0;

// half the CAN task period so a period equal to a multiple of 5 ms does not slip a cycle
constexpr float PERIOD_TOLERANCE_MS = 2.5f;

int signalBits(uint8_t length) {
	return length < 1 ? 1 : (length > 32 ? 32 : length);
}

// config strings are not always terminated, trailing spaces from TS do not count
size_t textLength(const char* text, size_t maxLength) {
	size_t length = 0;
	while (length < maxLength && text[length] != 0) {
		length++;
	}
	while (length > 0 && text[length - 1] == ' ') {
		length--;
	}
	return length;
}

} // namespace

void resetCanCustomTx() {
	for (auto& state : dashMessages) {
		state = DashMessageState{};
	}
	for (auto& timer : frameTimers) {
		timer = Timer{};
	}
	outputRefreshTimer = Timer{};
	lastShownMask = 0;
	statusCounter = 0;
	nextRepeatSlot = 0;
}

static void refreshOutputChannels(efitick_t nowNt) {
#if EFI_TUNER_STUDIO && (EFI_PROD_CODE || EFI_SIMULATOR)
	// output channels are only refreshed for consumers that ask for them
	if (outputRefreshTimer.getElapsedSeconds(nowNt) >= 0.01f) {
		outputRefreshTimer.reset(nowNt);
		updateTunerStudioState();
	}
#else
	UNUSED(nowNt);
#endif
}

static expected<float> readOutputChannel(const char* configName) {
	char name[CAN_VALUE_NAME_SIZE + 1];
	const size_t length = textLength(configName, CAN_VALUE_NAME_SIZE);
	memcpy(name, configName, length);
	name[length] = 0;
	if (length == 0) {
		return unexpected;
	}
	const float value = getOutputValueByName(name);
	if (!std::isfinite(value) || value == static_cast<float>(EFI_ERROR_CODE)) {
		return unexpected;
	}
	return value;
}

uint32_t canEncodeSignalRaw(float value, float factor, float offset, uint8_t length, can_signal_type_e type) {
	const int bits = signalBits(length);
	const bool isSigned = type == can_signal_type_e::Signed;
	const double maxRaw = isSigned ? std::ldexp(1.0, bits - 1) - 1 : std::ldexp(1.0, bits) - 1;
	const double minRaw = isSigned ? -std::ldexp(1.0, bits - 1) : 0;

	const double scale = (std::isfinite(factor) && factor != 0) ? factor : 1;
	double raw = (static_cast<double>(value) - offset) / scale;
	if (!std::isfinite(raw)) {
		raw = 0;
	}
	raw = std::round(raw);
	raw = raw < minRaw ? minRaw : (raw > maxRaw ? maxRaw : raw);

	const uint32_t mask = bits == 32 ? 0xFFFFFFFFu : ((1u << bits) - 1);
	// two's complement for signed values, truncated to the signal length
	return static_cast<uint32_t>(static_cast<int64_t>(raw)) & mask;
}

void canPackSignal(uint8_t (&data)[8], uint8_t startBit, uint8_t length, can_signal_byte_order_e order, uint32_t raw) {
	const int bits = signalBits(length);
	const bool motorola = order == can_signal_byte_order_e::Motorola;
	int position = startBit;
	for (int i = 0; i < bits; i++) {
		if (position < 0 || position >= 64) {
			return;
		}
		// Intel walks up from the LSB, Motorola down from the MSB in DBC sawtooth bit numbering
		const int valueBit = motorola ? bits - 1 - i : i;
		const uint8_t mask = static_cast<uint8_t>(1u << (position % 8));
		if ((raw >> valueBit) & 1u) {
			data[position / 8] |= mask;
		} else {
			data[position / 8] &= static_cast<uint8_t>(~mask);
		}
		if (!motorola) {
			position++;
		} else if (position % 8 == 0) {
			position += 15;
		} else {
			position--;
		}
	}
}

static void sendUserFrames(efitick_t nowNt) {
	for (size_t frameIndex = 0; frameIndex < CAN_USER_FRAME_COUNT; frameIndex++) {
		const auto& frame = config->canUserFrame[frameIndex];
		if (frame.period == 0) {
			continue;
		}
		auto& timer = frameTimers[frameIndex];
		if (timer.getElapsedSeconds(nowNt) * 1000 + PERIOD_TOLERANCE_MS < frame.period) {
			continue;
		}
		timer.reset(nowNt);

		const bool extended = frame.idType == can_id_type_e::Extended;
		if (extended ? frame.id > 0x1FFFFFFF : frame.id > 0x7FF) {
			continue;
		}

		refreshOutputChannels(nowNt);
		uint8_t data[8] = {};
		for (const auto& sig : config->canUserSignal) {
			if (sig.frame != frameIndex + 1) {
				continue;
			}
			// an unknown or invalid output channel is sent as physical 0
			const float value = readOutputChannel(sig.source).value_or(0);
			const uint32_t raw = canEncodeSignalRaw(value, sig.factor, sig.offset, sig.length, sig.valueType);
			canPackSignal(data, sig.startBit, sig.length, sig.byteOrder, raw);
		}

		const uint8_t dlc = frame.dlc > 8 ? 8 : frame.dlc;
		CanTxMessage msg(CanCategory::CUSTOM_TX, frame.id, dlc, static_cast<size_t>(frame.bus), extended);
		for (size_t i = 0; i < 8; i++) {
			msg[i] = data[i];
		}
	}
}

static bool isConditionTrue(const can_dash_message_s& message, DashMessageState& state) {
	const auto value = readOutputChannel(message.source);
	if (!value) {
		state.conditionLatched = false;
		return false;
	}
	const float v = value.Value;
	const float threshold = message.threshold;
	const float hysteresis = message.hysteresis > 0 ? message.hysteresis : 0;
	bool& latched = state.conditionLatched;
	switch (message.condition) {
	case can_message_condition_e::Above:
		latched = latched ? v > threshold - hysteresis : v > threshold;
		break;
	case can_message_condition_e::Below:
		latched = latched ? v < threshold + hysteresis : v < threshold;
		break;
	case can_message_condition_e::Equal:
		latched = std::lround(v) == std::lround(threshold);
		break;
	case can_message_condition_e::NotEqual:
		latched = std::lround(v) != std::lround(threshold);
		break;
	case can_message_condition_e::Disabled:
	default:
		latched = false;
		break;
	}
	return latched;
}

static uint8_t severityCode(const can_dash_message_s& message) {
	const auto severity = static_cast<uint8_t>(message.severity);
	return severity > static_cast<uint8_t>(can_message_severity_e::Critical)
		? static_cast<uint8_t>(can_message_severity_e::Critical) : severity;
}

static void sendDashText(size_t slot, const can_dash_message_s& message, size_t bus) {
	const size_t length = textLength(message.text, CAN_DASH_MESSAGE_TEXT_SIZE);
	const size_t chunks = length == 0 ? 1 : (length + CAN_DASH_CHARS_PER_FRAME - 1) / CAN_DASH_CHARS_PER_FRAME;
	for (size_t chunk = 0; chunk < chunks; chunk++) {
		CanTxMessage msg(CanCategory::CUSTOM_TX, config->canDashMessageId, 8, bus);
		msg[0] = static_cast<uint8_t>((slot & CAN_DASH_SLOT_MASK) | (severityCode(message) << CAN_DASH_SEVERITY_SHIFT) | CAN_DASH_SHOW_BIT);
		msg[1] = static_cast<uint8_t>(chunk | (chunks << 4));
		for (size_t i = 0; i < CAN_DASH_CHARS_PER_FRAME; i++) {
			const size_t charIndex = chunk * CAN_DASH_CHARS_PER_FRAME + i;
			msg[2 + i] = charIndex < length ? static_cast<uint8_t>(message.text[charIndex]) : 0;
		}
	}
}

static void sendDashClear(size_t slot, size_t bus) {
	CanTxMessage msg(CanCategory::CUSTOM_TX, config->canDashMessageId, 8, bus);
	msg[0] = static_cast<uint8_t>(slot & CAN_DASH_SLOT_MASK);
}

static void sendDashStatus(uint16_t shownMask, uint8_t highestSeverity, uint8_t shownCount, uint8_t newestSlot, size_t bus) {
	CanTxMessage msg(CanCategory::CUSTOM_TX, config->canDashMessageId + 1, 8, bus);
	msg[0] = static_cast<uint8_t>(shownMask & 0xFF);
	msg[1] = static_cast<uint8_t>(shownMask >> 8);
	msg[2] = highestSeverity;
	msg[3] = shownCount;
	msg[4] = newestSlot;
	msg[5] = statusCounter++;
}

static void updateDashMessages(efitick_t nowNt, bool statusDue) {
	if (config->canDashMessageId > 0x7FE) {
		return;
	}
	refreshOutputChannels(nowNt);
	const size_t bus = static_cast<size_t>(config->canDashMessageBus);
	const float repeatSec = (config->canDashMessageRepeat > 0 ? config->canDashMessageRepeat : 1000) * 0.001f;

	uint16_t shownMask = 0;
	// 0 = nothing shown, otherwise severity + 1
	uint8_t highestSeverity = 0;
	uint8_t shownCount = 0;
	uint8_t newestSlot = 0xFF;
	float newestAge = 0;

	for (size_t slot = 0; slot < CAN_DASH_MESSAGE_COUNT; slot++) {
		const auto& message = config->canDashMessage[slot];
		auto& state = dashMessages[slot];

		const bool condition = message.condition != can_message_condition_e::Disabled && isConditionTrue(message, state);
		if (condition && !state.conditionHeld) {
			state.conditionTimer.reset(nowNt);
		}
		state.conditionHeld = condition;
		const bool active = condition && state.conditionTimer.getElapsedSeconds(nowNt) >= message.activationDelay;
		if (active && !state.active) {
			state.shownTimer.reset(nowNt);
			state.sendNow = true;
		}
		state.active = active;

		const float shownFor = state.shownTimer.getElapsedSeconds(nowNt);
		const bool shown = active && (message.showTime <= 0 || shownFor < message.showTime);
		if (!shown && state.shown) {
			sendDashClear(slot, bus);
		}
		if (!shown) {
			state.sendNow = false;
		}
		state.shown = shown;

		if (shown) {
			shownMask = static_cast<uint16_t>(shownMask | (1u << slot));
			shownCount++;
			highestSeverity = std::max<uint8_t>(highestSeverity, static_cast<uint8_t>(severityCode(message) + 1));
			if (newestSlot == 0xFF || shownFor < newestAge) {
				newestSlot = static_cast<uint8_t>(slot);
				newestAge = shownFor;
			}
		}
	}

	// one message per call keeps the TX queue free for the other broadcasts
	int pick = -1;
	for (size_t i = 0; i < CAN_DASH_MESSAGE_COUNT && pick < 0; i++) {
		const size_t slot = (nextRepeatSlot + i) % CAN_DASH_MESSAGE_COUNT;
		if (dashMessages[slot].shown && dashMessages[slot].sendNow) {
			pick = static_cast<int>(slot);
		}
	}
	for (size_t i = 0; i < CAN_DASH_MESSAGE_COUNT && pick < 0; i++) {
		const size_t slot = (nextRepeatSlot + i) % CAN_DASH_MESSAGE_COUNT;
		if (dashMessages[slot].shown && dashMessages[slot].repeatTimer.getElapsedSeconds(nowNt) >= repeatSec) {
			pick = static_cast<int>(slot);
		}
	}
	if (pick >= 0) {
		auto& state = dashMessages[pick];
		sendDashText(static_cast<size_t>(pick), config->canDashMessage[pick], bus);
		state.sendNow = false;
		state.repeatTimer.reset(nowNt);
		nextRepeatSlot = (static_cast<size_t>(pick) + 1) % CAN_DASH_MESSAGE_COUNT;
	}

	if (statusDue || shownMask != lastShownMask) {
		sendDashStatus(shownMask, highestSeverity, shownCount, newestSlot, bus);
		lastShownMask = shownMask;
	}
}

void updateCanCustomTx(CanCycle cycle, efitick_t nowNt) {
	if (config->canUserBroadcastEnabled) {
		sendUserFrames(nowNt);
	}
	if (config->canDashMessagesEnabled) {
		if (cycle.isInterval(CI::_50ms)) {
			updateDashMessages(nowNt, cycle.isInterval(CI::_250ms));
		}
	} else if (lastShownMask != 0) {
		resetCanCustomTx();
	}
}

#endif // (EFI_CAN_SUPPORT || EFI_UNIT_TEST) && EFI_CAN_CUSTOM_TX
