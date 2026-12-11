/**
 * @file can_custom_tx.h
 *
 * [tag:can_custom_tx] User defined CAN frames packed from output channels, and configurable
 * text messages for a CAN display. Frame layout: controllers/can/readme.md
 */

#pragma once

#include "can.h"
#include "rusefi_enums.h"

#include <cstdint>

// boards short on flash opt out, the config fields stay
#ifndef EFI_CAN_CUSTOM_TX
#define EFI_CAN_CUSTOM_TX TRUE
#endif

void updateCanCustomTx(CanCycle cycle, efitick_t nowNt);
void resetCanCustomTx();
void setCanCustomTxDefaults();

// raw signal value as a DBC tool would decode it: physical = raw * factor + offset, saturated to the length
uint32_t canEncodeSignalRaw(float value, float factor, float offset, uint8_t length, can_signal_type_e type);
// writes the low 'length' bits of raw at the DBC start bit
void canPackSignal(uint8_t (&data)[8], uint8_t startBit, uint8_t length, can_signal_byte_order_e order, uint32_t raw);

// text frame byte 0
#define CAN_DASH_SLOT_MASK 0x0F
#define CAN_DASH_SEVERITY_SHIFT 4
#define CAN_DASH_SHOW_BIT 0x40
#define CAN_DASH_CHARS_PER_FRAME 6
