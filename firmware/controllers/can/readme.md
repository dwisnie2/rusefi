For documentation best we have is [rusEFI_CAN_verbose.dbc](rusEFI_CAN_verbose.dbc). Edit or view that file with the free Kvaser Database Editor, or various other software.

See [can_sniffer.md](can_sniffer.md) for Lawicel/slcan protocol documentation.

https://wiki.rusefi.com/CAN

## Custom broadcast and display messages [tag:can_custom_tx]

`can_custom_tx.cpp`, config in `can_custom_tx_tables.txt`, TunerStudio menu CAN-bus. Values are
output channels by name, as Lua `getOutput()` (`RPMValue`, `coolant`, `checkEngine`, live data of
modules such as `lpgState`). An unknown name or a non finite value is invalid.

Custom broadcast: up to 4 frames (ID, 11/29 bit, DLC, period, bus) and 16 signals. A signal is
packed like in a DBC file: `raw = round((value - offset) / factor)`, saturated to its length,
two's complement when signed; Intel start bit = LSB, Motorola start bit = MSB in DBC sawtooth
numbering. Invalid values are sent as physical 0. Boards short on flash build without it
(`EFI_CAN_CUSTOM_TX=FALSE`, `ts_show_can_custom_tx false`), the config fields stay.

Display messages: 8 rules `output channel <condition> threshold` (Above / Below with hysteresis,
Equal / Not equal on rounded values), activation delay, show time (0 = while true), severity and a
text of up to 24 ASCII characters. [rusEFI_CAN_dash_messages.dbc](rusEFI_CAN_dash_messages.dbc)
describes the frames for the default ID 0x230.

Text frame, ID = `canDashMessageId`, DLC 8, one chunk of 6 characters per frame:

| byte | content |
|------|---------|
| 0 | bits 0-3 slot (0..7), bits 4-5 severity (0 info, 1 warning, 2 critical), bit 6: 1 = show, 0 = remove the slot |
| 1 | bits 0-3 chunk index, bits 4-7 chunk count (1..4) |
| 2-7 | ASCII characters, zero padded |

A new message is sent at once, active messages are repeated every `canDashMessageRepeat`. At most
one message (up to 4 frames) is sent per 50 ms so the other broadcasts keep their slots.

Status frame, ID = `canDashMessageId + 1`, DLC 8, every 250 ms and whenever the set changes:

| byte | content |
|------|---------|
| 0-1 | bit mask of the shown slots, little endian |
| 2 | highest shown severity + 1, 0 = nothing shown |
| 3 | number of shown messages |
| 4 | newest shown slot, 255 = none |
| 5 | rolling counter |

A display should remove a slot that is missing from the mask and everything when the status frame
stops for more than a second (messages disabled, ECU off).
