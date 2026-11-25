// ===========================================================================
// http_client.cpp — See http_client.h.
// ===========================================================================
#include "net/http_client.h"

#include <Arduino.h>
#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <Stream.h>
#include <WiFiClient.h>
#include <WiFiClientSecure.h>
#include <string.h>

#include "config/config.h"
#include "config/root_ca_isrg_x1.h"
#if __has_include("config/secrets.h")
  #include "config/secrets.h"
#endif

namespace net {
namespace {

// The only header the node needs to read from the response: the one that sets
// the exact backoff for a 429 and takes precedence over the node's own table.
const char* HEADERS_TO_READ[] = { "Retry-After" };

// The actual transport of the request. Both live for the whole program (static
// in this file), not one per call: building a new WiFiClientSecure on every
// POST would allocate and free its TLS context (sslclient_context, with
// new/delete inside the library) on every reading, and the node lives for
// months without rebooting -- exactly the pattern that fragments the heap over
// time. http.end() closes the socket between calls; the object itself is
// reused, like wifiClient in mqtt_client.cpp.
WiFiClient       plainClient;
WiFiClientSecure secureClient;
bool             rootLoaded = false;

// The scheme of API_BASE decides which transport to use. This is not a
// compile-time #if like the one net/mqtt_client.cpp uses on MQTT_PORT: there
// MQTT_PORT is an integer and the preprocessor can compare it; here API_BASE is
// a string, and the preprocessor does not compare substrings. It is resolved at
// runtime, once per call (a strncmp over 8 bytes, nothing heavy), with the same
// practical result as the MQTT pattern: the SAME image serves development
// (http://, no TLS) and production (https://) without touching this function;
// only secrets.h changes.
//
// It returns WiFiClient& and not Client&: this framework's HTTPClient::begin()
// only has an overload for WiFiClient& (see HTTPClient.h), not for the abstract
// Client further up the hierarchy. WiFiClientSecure inherits from WiFiClient
// (`class WiFiClientSecure : public WiFiClient`), so returning secureClient
// here goes through an implicit upcast without trouble; it would be Client&
// that HTTPClient::begin() rejected at compile time.
WiFiClient& transport(const char* url) {
  if (strncmp(url, "https://", 8) != 0) return plainClient;

  if (!rootLoaded) {
    // setCACert(), NEVER setInsecure(): without validating the certificate
    // against a trusted CA, anyone on the path (the very WiFi access point the
    // node connects to, or any hop of the network) could impersonate the
    // backend and capture the device_token on the first POST -- exactly what
    // TLS exists to prevent. The root (ISRG Root X1, where it comes from and
    // how it was verified) is in config/root_ca_isrg_x1.h.
    secureClient.setCACert(ISRG_X1_ROOT);
    rootLoaded = true;
  }
  return secureClient;
}

// Read-only stream over a buffer that is ALREADY in memory (the stack for
// /hello and /capabilities, PSRAM for /readings with a photo -- this class does
// not care, it only reads). It exists for a very specific reason: see run(),
// where it is used instead of http.POST(uint8_t*, size).
class BufferStream : public Stream {
 public:
  BufferStream(const uint8_t* data, size_t length)
      : data_(data), length_(length), pos_(0) {}

  int available() override { return (int)(length_ - pos_); }

  int read() override {
    if (pos_ >= length_) return -1;
    return data_[pos_++];
  }

  int peek() override {
    if (pos_ >= length_) return -1;
    return data_[pos_];
  }

  // HTTPClient::sendRequest(type, Stream*, size) calls this, not read() byte by
  // byte -- the default implementation of Stream::readBytes() WOULD be byte by
  // byte (with its own timedRead() and a timeout check on each one), too slow
  // for ~14 KB. A memcpy solves reading and performance in one place.
  size_t readBytes(char* buffer, size_t requestedLength) override {
    const size_t availableBytes = length_ - pos_;
    const size_t n = requestedLength < availableBytes ? requestedLength : availableBytes;
    memcpy(buffer, data_ + pos_, n);
    pos_ += n;
    return n;
  }

  // Print requires implementing it, but this Stream is READ-ONLY -- nobody ever
  // writes to it (HTTPClient reads from it, it does not write).
  size_t write(uint8_t) override { return 0; }

 private:
  const uint8_t* data_;
  size_t         length_;
  size_t         pos_;
};

void clear(Response& r) {
  r.status = 0;
  r.failure_network = false;
  r.code[0] = '\0';
  r.retry_after_s = 0;
  r.body[0] = '\0';
  r.length = 0;
}

// Extracts `code` from an {error, code} body. If the body is a success body
// and does not carry it, or is not valid JSON, `r.code` simply stays empty:
// this function never makes the request fail.
void extractCode(Response& r) {
  if (r.length == 0) return;
  JsonDocument doc;
  if (deserializeJson(doc, r.body, r.length) != DeserializationError::Ok) return;
  if (!doc["code"].is<const char*>()) return;
  const char* c = doc["code"];
  strncpy(r.code, c, protocol::MAX_CODE - 1);
  r.code[protocol::MAX_CODE - 1] = '\0';
}

// The only real entry point: builds the request, sends it and leaves the raw
// result in `output`. It never throws: any failure shows up in
// `output.failure_network` or in an error `status`, not in an exception.
void run(const char* url, const char* jsonBody, const char* deviceToken,
              Response& output) {
  clear(output);

  HTTPClient http;
  // Explicit client and not the begin(url) overload: it is the injection point
  // that decides WiFiClient vs. WiFiClientSecure by looking at the URL scheme
  // (see transport() above) -- so the same call works for /hello with no token
  // (http:// in development) and for /readings with an image against
  // production (https://), without branching in this function.
  if (!http.begin(transport(url), url)) {
    output.failure_network = true;
    return;
  }

  // HTTP_TIMEOUT_MS covers TCP connect + TLS handshake + reading the response
  // (config.h explains the value: 326 ms of measured latency and 1 in 4 packets
  // lost on this board, and the TLS handshake adds several more round trips
  // than a plain GET).
  http.setConnectTimeout(HTTP_TIMEOUT_MS);
  http.setTimeout(HTTP_TIMEOUT_MS);
  http.addHeader("Content-Type", "application/json");
  if (deviceToken && deviceToken[0] != '\0') {
    http.addHeader("X-Device-Token", deviceToken);
  }
  http.collectHeaders(HEADERS_TO_READ, 1);

  // NOT http.POST(uint8_t*, size): that overload sends the WHOLE body in a
  // single call to Client::write(), and against production that failed on the
  // real board with /readings carrying a photo (~14 KB of base64 + JSON): the
  // TLS session died mid-send ("Failed to send chunk!", error(-3) send payload
  // failed) and HTTPClient gave up after a single retry with barely 1 ms of
  // wait -- nothing for a link with up to 326 ms of latency that loses 1 in 4
  // packets. /hello and /capabilities never suffered from it because their
  // bodies are tiny: they fit in a single call.
  //
  // sendRequest(type, Stream*, size) is the other HTTPClient overload (same
  // library, nothing touched outside this file) and writes the body in chunks of
  // HTTP_TCP_BUFFER_SIZE (1460 B -- HTTPClient.h itself sets it that way, meant
  // for this) with a pause between each. Fewer unacknowledged bytes in flight at
  // once is exactly what is needed with packet loss: it sends less per attempt,
  // so a single stumble costs a ~1.4 KB chunk, not the whole ~14 KB at once, and
  // it gives the stack time to drain between chunks instead of piling up
  // unconfirmed retries. BufferStream (above) is the read-only wrapper this
  // overload needs to read `jsonBody` without copying it twice.
  BufferStream streamBody((const uint8_t*)jsonBody, strlen(jsonBody));
  const int status = http.sendRequest("POST", &streamBody, strlen(jsonBody));
  if (status <= 0) {
    // HTTPClient returns a negative code (HTTPC_ERROR_*) when there was not
    // even a response: timeout, connection refused, DNS... This is exactly the
    // "network failure" class, retryable with the same backoff as a 5xx.
    output.failure_network = true;
    http.end();
    return;
  }
  output.status = status;

  const String body = http.getString();
  const size_t n = body.length();
  const size_t capacity = sizeof(output.body) - 1;
  const size_t copy = n < capacity ? n : capacity;
  if (n > capacity) {
    // A cut-off JSON is lost entirely when parsed (on /hello, along with it the
    // device_token). With 2 KB it should not happen: responses are < 600 B. If
    // it does, let it be said.
    Serial.printf("[HTTP] %u B response truncated to %u B (JSON_INPUT_BUFFER); it will be treated as invalid JSON.\n",
                  (unsigned)n, (unsigned)capacity);
  }
  memcpy(output.body, body.c_str(), copy);
  output.body[copy] = '\0';
  output.length = copy;

  if (status == 429) {
    const String ra = http.header("Retry-After");
    if (ra.length() > 0) output.retry_after_s = (uint32_t)ra.toInt();
  }

  extractCode(output);
  http.end();
}

void buildUrl(char* destination, size_t capacity, const char* path) {
  snprintf(destination, capacity, "%s%s", API_BASE, path);
}

}  // namespace

void postHello(const char* jsonBody, Response& output) {
  char url[96];
  buildUrl(url, sizeof(url), "/api/device/hello");
  run(url, jsonBody, nullptr, output);
}

void postCapabilities(const char* jsonBody, const char* deviceToken,
                      Response& output) {
  char url[96];
  buildUrl(url, sizeof(url), "/api/device/capabilities");
  run(url, jsonBody, deviceToken, output);
}

void postReadings(const char* jsonBody, const char* deviceToken,
                  Response& output) {
  char url[96];
  buildUrl(url, sizeof(url), "/api/device/readings");
  run(url, jsonBody, deviceToken, output);
}

void postPhotometerResult(const char* jsonBody, const char* deviceToken,
                          Response& output) {
  char url[96];
  buildUrl(url, sizeof(url), "/api/device/photometer/result");
  run(url, jsonBody, deviceToken, output);
}

void postPhotoResult(const char* jsonBody, const char* deviceToken,
                     Response& output) {
  char url[96];
  buildUrl(url, sizeof(url), "/api/device/photo/result");
  run(url, jsonBody, deviceToken, output);
}

void postIrResult(const char* jsonBody, const char* deviceToken,
                  Response& output) {
  char url[96];
  buildUrl(url, sizeof(url), "/api/device/ir/result");
  run(url, jsonBody, deviceToken, output);
}

void postCtlResult(const char* jsonBody, const char* deviceToken,
                   Response& output) {
  char url[96];
  buildUrl(url, sizeof(url), "/api/device/ctl/result");
  run(url, jsonBody, deviceToken, output);
}

bool streamDownload(const char* url, const char* deviceToken, uint32_t deadlineMs,
                        BlockWriter blockWriter, void* context, int& statusOutput) {
  statusOutput = 0;
  if (!url || !blockWriter) return false;

  HTTPClient http;
  // Same transport as run(): setCACert(ISRG_X1_ROOT) if it is https://, NEVER
  // setInsecure() — a binary that is going to be flashed is not downloaded
  // without validating where it comes from.
  if (!http.begin(transport(url), url)) return false;

  http.setConnectTimeout(HTTP_TIMEOUT_MS);
  http.setTimeout(HTTP_TIMEOUT_MS);   // per block, not for the whole download
  if (deviceToken && deviceToken[0] != '\0') {
    http.addHeader("X-Device-Token", deviceToken);
  }

  const int status = http.GET();
  statusOutput = status;
  if (status != 200) {
    http.end();
    return false;
  }

  WiFiClient* stream = http.getStreamPtr();
  if (!stream) {
    http.end();
    return false;
  }

  const int expectedTotal = http.getSize();   // -1 if the server did not provide it
  const uint32_t deadlineEnd = millis() + deadlineMs;
  // Static, NOT on the loop() stack (12 KB): a 4 KB frame plus the TLS handshake
  // from above was the worst stack path (~10-11 KB). Safe because the download
  // is a singleton (only ota_client calls it, synchronously, from loop() or a
  // callback that runs inside loop(); nobody nests it or runs it concurrently)
  // and it shares no space with net::Response (another buffer).
  static uint8_t block[4096];
  int totalRead = 0;
  bool ok = true;

  while (http.connected() && (expectedTotal < 0 || totalRead < expectedTotal)) {
    if ((int32_t)(millis() - deadlineEnd) >= 0) {
      // TOTAL deadline exhausted: different from the per-block timeout above,
      // which only covers one individual read.
      ok = false;
      break;
    }

    const size_t availableBytes = stream->available();
    if (availableBytes == 0) {
      // Nothing to read right now: explicit yield so as not to trip the loop()
      // watchdog if the image is PENDING_VERIFY, and to let the network stack
      // drain on this lossy link.
      delay(1);
      if (!http.connected() && totalRead < expectedTotal) { ok = false; break; }
      continue;
    }

    const size_t toRead = availableBytes > sizeof(block) ? sizeof(block) : availableBytes;
    const size_t n = stream->readBytes(block, toRead);
    if (n == 0) continue;

    if (!blockWriter(block, n, context)) { ok = false; break; }
    totalRead += (int)n;
    yield();   // yield after each block written (Update.write() can take a while)
  }

  http.end();
  if (!ok) return false;
  return expectedTotal < 0 ? true : (totalRead >= expectedTotal);
}

}  // namespace net
