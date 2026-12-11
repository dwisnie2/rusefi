#include "pch.h"
#include "can_msg_tx.h"
#include "can.h"
#include "can_custom_tx.h"

#include <cstring>

static constexpr uint16_t DASH_ID = 0x230;

static CANTxFrame takeFrame() {
	return txCanBuffer.get();
}

// 50 ms flag only, the 250 ms status refresh is not due
static void runDash(int ms = 50) {
	advanceTimeUs(ms * 1000);
	updateCanCustomTx(CanCycle(10), getTimeNowNt());
}

static void setText(can_message_text_t& text, const char* value) {
	memset(text, 0, sizeof(text));
	memcpy(text, value, std::min(strlen(value), sizeof(text)));
}

static void setSource(can_value_name_t& source, const char* value) {
	memset(source, 0, sizeof(source));
	memcpy(source, value, std::min(strlen(value), sizeof(source)));
}

static void configureDash() {
	resetCanCustomTx();
	config->canDashMessagesEnabled = true;
	config->canDashMessageId = DASH_ID;
	config->canDashMessageRepeat = 1000;
	config->canDashMessageBus = CAN_BUS_FIRST;
}

TEST(CanCustomTx, EncodeScalesOffsetsAndSaturates) {
	EXPECT_EQ(12345u, canEncodeSignalRaw(1234.5f, 0.1f, 0, 16, can_signal_type_e::Unsigned));
	EXPECT_EQ(60u, canEncodeSignalRaw(20, 1, -40, 8, can_signal_type_e::Unsigned));
	EXPECT_EQ(0xFFu, canEncodeSignalRaw(-1, 1, 0, 8, can_signal_type_e::Signed));
	EXPECT_EQ(0x80u, canEncodeSignalRaw(-200, 1, 0, 8, can_signal_type_e::Signed));
	EXPECT_EQ(0x7Fu, canEncodeSignalRaw(500, 1, 0, 8, can_signal_type_e::Signed));
	EXPECT_EQ(0u, canEncodeSignalRaw(-5, 1, 0, 8, can_signal_type_e::Unsigned));
	EXPECT_EQ(255u, canEncodeSignalRaw(300, 1, 0, 8, can_signal_type_e::Unsigned));
	EXPECT_EQ(4000000000u, canEncodeSignalRaw(4e9f, 1, 0, 32, can_signal_type_e::Unsigned));
	EXPECT_EQ(0xFFFFFFFFu, canEncodeSignalRaw(-1, 1, 0, 32, can_signal_type_e::Signed));
	// a zero factor is treated as 1
	EXPECT_EQ(7u, canEncodeSignalRaw(7, 0, 0, 8, can_signal_type_e::Unsigned));
}

TEST(CanCustomTx, PackIntelAndMotorola) {
	uint8_t data[8] = {};
	canPackSignal(data, 8, 16, can_signal_byte_order_e::Intel, 0x3039);
	EXPECT_EQ(0x00, data[0]);
	EXPECT_EQ(0x39, data[1]);
	EXPECT_EQ(0x30, data[2]);

	uint8_t nibble[8] = {};
	canPackSignal(nibble, 4, 4, can_signal_byte_order_e::Intel, 0xF);
	EXPECT_EQ(0xF0, nibble[0]);

	uint8_t motorola[8] = {};
	canPackSignal(motorola, 7, 16, can_signal_byte_order_e::Motorola, 0x1234);
	EXPECT_EQ(0x12, motorola[0]);
	EXPECT_EQ(0x34, motorola[1]);

	// 12 bits from bit 3 of byte 0: low nibble of byte 0, then all of byte 1
	uint8_t unaligned[8] = {};
	canPackSignal(unaligned, 3, 12, can_signal_byte_order_e::Motorola, 0xABC);
	EXPECT_EQ(0x0A, unaligned[0]);
	EXPECT_EQ(0xBC, unaligned[1]);

	// packing clears the bits it owns and keeps the others
	uint8_t mixed[8] = { 0xFF, 0xFF };
	canPackSignal(mixed, 4, 8, can_signal_byte_order_e::Intel, 0x00);
	EXPECT_EQ(0x0F, mixed[0]);
	EXPECT_EQ(0xF0, mixed[1]);

	// bits beyond the payload are dropped
	uint8_t tail[8] = {};
	canPackSignal(tail, 60, 8, can_signal_byte_order_e::Intel, 0xFF);
	EXPECT_EQ(0xF0, tail[7]);
}

TEST(CanCustomTx, UserFrameFromOutputChannels) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	resetCanCustomTx();
	config->canUserBroadcastEnabled = true;
	auto& frame = config->canUserFrame[0];
	frame.id = 0x400;
	frame.period = 100;
	frame.dlc = 8;
	frame.bus = CAN_BUS_FIRST;
	frame.idType = can_id_type_e::Standard;

	auto& rpm = config->canUserSignal[0];
	setSource(rpm.source, "RPMValue");
	rpm.frame = 1;
	rpm.startBit = 0;
	rpm.length = 16;
	rpm.factor = 1;
	rpm.offset = 0;
	rpm.byteOrder = can_signal_byte_order_e::Intel;
	rpm.valueType = can_signal_type_e::Unsigned;

	auto& clt = config->canUserSignal[5];
	setSource(clt.source, "coolant");
	clt.frame = 1;
	clt.startBit = 23;
	clt.length = 8;
	clt.factor = 1;
	clt.offset = -40;
	clt.byteOrder = can_signal_byte_order_e::Motorola;
	clt.valueType = can_signal_type_e::Unsigned;

	// unknown channels are sent as physical 0
	auto& unknown = config->canUserSignal[6];
	setSource(unknown.source, "noSuchChannel");
	unknown.frame = 1;
	unknown.startBit = 32;
	unknown.length = 8;
	unknown.factor = 1;
	unknown.offset = -10;

	engine->outputChannels.RPMValue = 3000;
	engine->outputChannels.coolant = 90;

	updateCanCustomTx(CanCycle(1), getTimeNowNt());
	ASSERT_EQ(1, txCanBuffer.getCount());
	CANTxFrame sent = takeFrame();
	EXPECT_EQ(0x400u, sent.SID);
	EXPECT_EQ(CAN_IDE_STD, sent.IDE);
	EXPECT_EQ(8, sent.DLC);
	EXPECT_EQ(0xB8, sent.data8[0]);
	EXPECT_EQ(0x0B, sent.data8[1]);
	EXPECT_EQ(130, sent.data8[2]);
	EXPECT_EQ(10, sent.data8[4]);

	// the period holds the next frame back
	advanceTimeUs(50 * 1000);
	updateCanCustomTx(CanCycle(1), getTimeNowNt());
	EXPECT_EQ(0, txCanBuffer.getCount());
	advanceTimeUs(50 * 1000);
	updateCanCustomTx(CanCycle(1), getTimeNowNt());
	EXPECT_EQ(1, txCanBuffer.getCount());
	txCanBuffer.clear();

	// 29 bit frame with a short payload
	frame.idType = can_id_type_e::Extended;
	frame.id = 0x18FF1234;
	frame.dlc = 4;
	advanceTimeUs(100 * 1000);
	updateCanCustomTx(CanCycle(1), getTimeNowNt());
	ASSERT_EQ(1, txCanBuffer.getCount());
	sent = takeFrame();
	EXPECT_EQ(CAN_IDE_EXT, sent.IDE);
	EXPECT_EQ(0x18FF1234u, sent.EID);
	EXPECT_EQ(4, sent.DLC);

	// an 11 bit frame cannot carry a 29 bit ID
	frame.idType = can_id_type_e::Standard;
	advanceTimeUs(100 * 1000);
	updateCanCustomTx(CanCycle(1), getTimeNowNt());
	EXPECT_EQ(0, txCanBuffer.getCount());

	config->canUserBroadcastEnabled = false;
	frame.id = 0x400;
	advanceTimeUs(100 * 1000);
	updateCanCustomTx(CanCycle(1), getTimeNowNt());
	EXPECT_EQ(0, txCanBuffer.getCount());
}

TEST(CanCustomTx, DashMessageWithHysteresis) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureDash();
	auto& message = config->canDashMessage[0];
	setSource(message.source, "coolant");
	setText(message.text, "ENGINE HOT");
	message.condition = can_message_condition_e::Above;
	message.threshold = 100;
	message.hysteresis = 5;
	message.severity = can_message_severity_e::Critical;
	message.activationDelay = 0;
	message.showTime = 0;

	engine->outputChannels.coolant = 90;
	updateCanCustomTx(CanCycle(0), getTimeNowNt());
	// only the periodic status frame, nothing shown
	ASSERT_EQ(1, txCanBuffer.getCount());
	CANTxFrame status = takeFrame();
	EXPECT_EQ(DASH_ID + 1u, status.SID);
	EXPECT_EQ(0, status.data8[0]);
	EXPECT_EQ(0, status.data8[2]);
	EXPECT_EQ(0xFF, status.data8[4]);

	engine->outputChannels.coolant = 105;
	runDash();
	ASSERT_EQ(3, txCanBuffer.getCount());
	CANTxFrame first = takeFrame();
	EXPECT_EQ(DASH_ID, first.SID);
	EXPECT_EQ(0x60, first.data8[0]);
	EXPECT_EQ(0x20, first.data8[1]);
	EXPECT_EQ(0, memcmp(&first.data8[2], "ENGINE", 6));
	CANTxFrame second = takeFrame();
	EXPECT_EQ(0x60, second.data8[0]);
	EXPECT_EQ(0x21, second.data8[1]);
	EXPECT_EQ(0, memcmp(&second.data8[2], " HOT\0\0", 6));
	status = takeFrame();
	EXPECT_EQ(DASH_ID + 1u, status.SID);
	EXPECT_EQ(0x01, status.data8[0]);
	EXPECT_EQ(0x00, status.data8[1]);
	EXPECT_EQ(3, status.data8[2]);
	EXPECT_EQ(1, status.data8[3]);
	EXPECT_EQ(0, status.data8[4]);

	// inside the hysteresis: still shown, nothing new to send
	engine->outputChannels.coolant = 97;
	runDash();
	EXPECT_EQ(0, txCanBuffer.getCount());

	// repeated while shown
	runDash(1000);
	EXPECT_EQ(2, txCanBuffer.getCount());
	txCanBuffer.clear();

	// back below threshold - hysteresis: clear frame and status
	engine->outputChannels.coolant = 94;
	runDash();
	ASSERT_EQ(2, txCanBuffer.getCount());
	CANTxFrame clear = takeFrame();
	EXPECT_EQ(DASH_ID, clear.SID);
	EXPECT_EQ(0x00, clear.data8[0]);
	status = takeFrame();
	EXPECT_EQ(0, status.data8[0]);
	EXPECT_EQ(0, status.data8[3]);
}

TEST(CanCustomTx, DashMessageDelayAndShowTime) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureDash();
	auto& message = config->canDashMessage[3];
	setSource(message.source, "checkEngine");
	setText(message.text, "CHECK ENGINE");
	message.condition = can_message_condition_e::Above;
	message.threshold = 0.5f;
	message.severity = can_message_severity_e::Warning;
	message.activationDelay = 1;
	message.showTime = 2;

	engine->outputChannels.checkEngine = true;
	runDash();
	EXPECT_EQ(0, txCanBuffer.getCount());
	runDash(900);
	EXPECT_EQ(0, txCanBuffer.getCount());
	runDash(150);
	// two text frames and the status frame
	ASSERT_EQ(3, txCanBuffer.getCount());
	CANTxFrame text = takeFrame();
	EXPECT_EQ(0x40 | (1 << 4) | 3, text.data8[0]);
	txCanBuffer.clear();

	// show time over: cleared although the lamp is still on, and not shown again
	runDash(2000);
	ASSERT_EQ(2, txCanBuffer.getCount());
	EXPECT_EQ(3, takeFrame().data8[0]);
	txCanBuffer.clear();
	runDash(3000);
	EXPECT_EQ(0, txCanBuffer.getCount());

	// a new occurrence is shown again after the delay
	engine->outputChannels.checkEngine = false;
	runDash();
	engine->outputChannels.checkEngine = true;
	runDash();
	EXPECT_EQ(0, txCanBuffer.getCount());
	runDash(1050);
	EXPECT_EQ(3, txCanBuffer.getCount());
}

TEST(CanCustomTx, DashMessagesTakeTurnsAndIgnoreUnknownChannels) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureDash();
	engine->outputChannels.RPMValue = 3000;
	for (size_t slot : { 1, 2 }) {
		auto& message = config->canDashMessage[slot];
		setSource(message.source, "RPMValue");
		setText(message.text, slot == 1 ? "A" : "B");
		message.condition = can_message_condition_e::Equal;
		message.threshold = 3000;
	}
	auto& unknown = config->canDashMessage[4];
	setSource(unknown.source, "noSuchChannel");
	setText(unknown.text, "NEVER");
	unknown.condition = can_message_condition_e::NotEqual;
	unknown.threshold = 1;

	runDash();
	// slot 1 text and the status frame
	ASSERT_EQ(2, txCanBuffer.getCount());
	EXPECT_EQ(0x41, takeFrame().data8[0]);
	CANTxFrame status = takeFrame();
	EXPECT_EQ(0x06, status.data8[0]);
	EXPECT_EQ(2, status.data8[3]);

	runDash();
	ASSERT_EQ(1, txCanBuffer.getCount());
	CANTxFrame text = takeFrame();
	EXPECT_EQ(0x42, text.data8[0]);
	EXPECT_EQ(0x10, text.data8[1]);
	EXPECT_EQ('B', text.data8[2]);

	runDash();
	EXPECT_EQ(0, txCanBuffer.getCount());

	config->canDashMessagesEnabled = false;
	engine->outputChannels.RPMValue = 0;
	runDash(1000);
	EXPECT_EQ(0, txCanBuffer.getCount());
}
