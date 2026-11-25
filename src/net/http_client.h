// ===========================================================================
// http_client.h — The device's HTTP POSTs to the backend (hello, capabilities,
// readings and the result endpoints).
//
// It includes Arduino.h on purpose (HTTPClient belongs to the framework): it
// is not built in `pio test -e native`.
//
// Golden rule ("the two-403 trap"): the caller must NEVER branch on `status`
// alone. A 403 can be BRAND_INVALID (terminal) or PAIRING_CODE_INVALID
// (non-terminal), and the only way to tell them apart is the `code` field of
// the body. That is why this layer extracts it itself and leaves it separate
// from the status in `Response::code`.
// ===========================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "config/config.h"
#include "protocol/protocol.h"

namespace net {

// Raw result of a call. `status` and `failure_network` are MUTUALLY EXCLUSIVE
// in practice: if `failure_network` is true (timeout, connection refused,
// DNS...) no response arrived and `status` is 0. `code` is empty on 2xx and on
// any error body that has no `code` key.
struct Response {
  int      status;
  bool     failure_network;
  char     code[protocol::MAX_CODE];
  uint32_t retry_after_s;              // from the Retry-After header; 0 if absent
  char     body[JSON_INPUT_BUFFER];
  size_t   length;
};

// POST /api/device/hello — no authentication header.
void postHello(const char* jsonBody, Response& output);

// POST /api/device/capabilities — X-Device-Token required.
void postCapabilities(const char* jsonBody, const char* deviceToken,
                      Response& output);

// POST /api/device/readings — X-Device-Token required.
void postReadings(const char* jsonBody, const char* deviceToken,
                  Response& output);

// POST /api/device/photometer/result and /api/device/photo/result — same
// pattern as the three above (X-Device-Token required). They live here because
// "the result comes back over HTTPS" has nowhere else to go without
// duplicating `run()`.
void postPhotometerResult(const char* jsonBody, const char* deviceToken,
                          Response& output);
void postPhotoResult(const char* jsonBody, const char* deviceToken,
                     Response& output);

// POST /api/device/ir/result: the button the node learned with the receiver, or
// the failure/timeout of the learning.
void postIrResult(const char* jsonBody, const char* deviceToken, Response& output);

// POST /api/device/ctl/result: the result of a `ctl_cmd` (selftest, config, reboot).
void postCtlResult(const char* jsonBody, const char* deviceToken, Response& output);

// GET /api/firmware/{version}.bin — streaming download for the OTA. Calls
// `write(block, n, context)` for each chunk read (up to 4096 B), until the body
// is exhausted, a `write` returns false, or the TOTAL DEADLINE `deadlineMs`
// passes. That deadline is its own wall clock, independent of HTTP_TIMEOUT_MS
// (which is per block, not for the whole download). Returns true only if the
// download completed in full within the deadline; `statusOutput` carries the
// HTTP status (or 0 if there was not even a response) so the caller can decide
// the `result` of the ota_ack. It reuses the same transport as the rest of this
// file (setCACert(ISRG_X1_ROOT), never setInsecure()) and the X-Device-Token
// header, like the POSTs above.
using BlockWriter = bool (*)(const uint8_t* data, size_t n, void* context);
bool streamDownload(const char* url, const char* deviceToken, uint32_t deadlineMs,
                        BlockWriter write, void* context, int& statusOutput);

}  // namespace net
