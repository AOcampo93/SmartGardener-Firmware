// ===========================================================================
// ir_codes.cpp — See ir_codes.h.
// ===========================================================================
#include "protocol/ir_codes.h"

#include <string.h>

namespace protocol {
namespace {

struct ProtocolIr { const char* name; uint16_t maxBits; };

// Mirror of the server's list of supported IR protocols (IR_PROTOCOLS).
const ProtocolIr LIST[] = {
  { "NEC",       32 },
  { "NEC_LIKE",  32 },
  { "SAMSUNG",   32 },
  { "LG",        32 },
  { "WHYNTER",   32 },
  { "SONY",      20 },
  { "RC5",       13 },
  { "RC6",       36 },
  { "JVC",       16 },
  { "PANASONIC", 48 },
  { "SHARP",     15 },
  { "NIKAI",     24 },
  { "DISH",      16 },
};

}  // namespace

bool irProtocolSupported(const char* name, uint16_t* maxBits) {
  if (!name) return false;
  for (const ProtocolIr& p : LIST) {
    if (strcmp(name, p.name) == 0) {
      if (maxBits) *maxBits = p.maxBits;
      return true;
    }
  }
  return false;
}

bool parseIrHex(const char* text, uint64_t& output) {
  output = 0;
  if (!text) return false;
  const size_t n = strlen(text);
  if (n < 1 || n > 16) return false;
  uint64_t v = 0;
  for (size_t i = 0; i < n; i++) {
    const char c = text[i];
    uint8_t d;
    if (c >= '0' && c <= '9')      d = (uint8_t)(c - '0');
    else if (c >= 'a' && c <= 'f') d = (uint8_t)(c - 'a' + 10);
    else if (c >= 'A' && c <= 'F') d = (uint8_t)(c - 'A' + 10);
    else { output = 0; return false; }
    v = (v << 4) | d;
  }
  output = v;
  return true;
}

size_t formatIrHex(uint64_t code, char* destination, size_t capacity) {
  if (!destination || capacity == 0) return 0;
  // By hand, without printf("%llX"): it does not depend on how the
  // microcontroller's libc handles 64-bit integers.
  char inverse[MAX_HEX_IR];
  size_t n = 0;
  do {
    inverse[n++] = "0123456789ABCDEF"[code & 0xF];
    code >>= 4;
  } while (code != 0 && n < 16);
  if (n + 1 > capacity) { destination[0] = '\0'; return 0; }
  for (size_t i = 0; i < n; i++) destination[i] = inverse[n - 1 - i];
  destination[n] = '\0';
  return n;
}

bool irCodeValid(const char* protocol, uint64_t code, uint16_t bits) {
  uint16_t maxBits = 0;
  if (!irProtocolSupported(protocol, &maxBits)) return false;
  if (bits < 1 || bits > maxBits) return false;
  // The protocols in the list do not exceed 48 bits, so the shift
  // never reaches 64 (which would be undefined behavior in C++).
  if (bits < 64 && (code >> bits) != 0) return false;
  return true;
}

}  // namespace protocol
