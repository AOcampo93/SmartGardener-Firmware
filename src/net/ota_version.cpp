// ===========================================================================
// ota_version.cpp — See ota_version.h.
// ===========================================================================
#include "net/ota_version.h"

#include <stdio.h>

#include "config/config.h"

namespace ota {

int compareVersion(const char* a, const char* b) {
  int am = 0, an = 0, ap = 0;
  int bm = 0, bn = 0, bp = 0;
  // sscanf leaves at 0 what it cannot read (empty string, "1.2" without a
  // patch, garbage...): a component that could not be read is treated as the
  // lowest possible, never as a failure — comparing versions must never hang.
  sscanf(a ? a : "", "%d.%d.%d", &am, &an, &ap);
  sscanf(b ? b : "", "%d.%d.%d", &bm, &bn, &bp);

  if (am != bm) return am - bm;
  if (an != bn) return an - bn;
  return ap - bp;
}

OtaState confirmOta(uint32_t msSinceStartup, uint32_t msSinceLastReadableResponse) {
  // The absolute limit is checked FIRST and is never renewed: even if the
  // renewable one were still fresh, 900 s without a real confirmation means "this
  // is not going to happen", not "let's give it a bit longer".
  if (msSinceStartup >= OTA_CONFIRM_DEADLINE_MAX_MS) return OtaState::REVERT;
  if (msSinceLastReadableResponse >= OTA_CONFIRM_DEADLINE_MS) return OtaState::REVERT;
  return OtaState::KEEP_WAITING;
}

}  // namespace ota
