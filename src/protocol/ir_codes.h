// ===========================================================================
// ir_codes.h — An infrared remote button as it travels over the network:
// { protocol, code, bits }.
//
// Pure logic, without Arduino.h or ArduinoJson: it compiles in `pio test -e native`.
// The codes live on the SERVER; the node stores none. Each `light` command
// carries the ones it needs, and this module only checks that they have the
// shape of something IRsend::send() can transmit again, and formats a learned
// one when it is uploaded.
//
// The protocol list is CLOSED and mirrors the server's list (the server compares
// it with its own table in a test). UNKNOWN (raw) and air-conditioner protocols
// (state in bytes) are left out: they do not fit in a uint64_t or in the MQTT buffer.
// ===========================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace protocol {

constexpr size_t MAX_IR_PROTOCOL = 16;   // "PANASONIC" is 9 + null, with margin
constexpr size_t MAX_HEX_IR       = 17;   // 16 digits + null

struct IrCode {
  bool     present;                       // false = the command did not carry this button
  char     protocol[MAX_IR_PROTOCOL];     // name from typeToString(), in the list
  uint64_t code;
  uint16_t bits;
};

// Is `name` in the closed protocol list? Case-sensitive, like
// strToDecodeType(). If `maxBits` is not null, the protocol's maximum bit count is returned there.
bool irProtocolSupported(const char* name, uint16_t* maxBits = nullptr);

// Hexadecimal WITHOUT "0x", 1 to 16 digits, upper or lower case. Anything
// else (empty, "0x…", spaces, 17 digits) returns false.
bool parseIrHex(const char* text, uint64_t& output);

// Writes `code` as uppercase hexadecimal, without leading zeros
// (at least one digit). Returns the characters written, or 0 if it does not fit.
size_t formatIrHex(uint64_t code, char* destination, size_t capacity);

// Valid shape of a button: protocol from the list, 1 <= bits <= that protocol's
// maximum, and the code fits in those bits.
bool irCodeValid(const char* protocol, uint64_t code, uint16_t bits);

}  // namespace protocol
