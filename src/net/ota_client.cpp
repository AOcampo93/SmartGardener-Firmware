// ===========================================================================
// net/ota_client.cpp — See ota_client.h.
// ===========================================================================
#include "net/ota_client.h"

#include <Arduino.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include <mbedtls/sha256.h>
#include <string.h>

#include "config/config.h"
#include "net/http_client.h"

namespace ota {
namespace {

mbedtls_sha256_context shaCtx_;

// Streaming context: the hash is computed while writing to flash, in a single
// pass over each block — the whole image is never stored anywhere to be hashed
// afterwards (it would not fit: up to 3.3 MB, the OTA partition ceiling, against
// ~300 KB of free internal RAM).
bool writeBlock(const uint8_t* data, size_t n, void* /*context*/) {
  mbedtls_sha256_update_ret(&shaCtx_, data, n);
  const size_t written = Update.write((uint8_t*)data, n);
  return written == n;
}

void hashHex(const uint8_t hash[32], char destination[65]) {
  for (int i = 0; i < 32; i++) snprintf(destination + i * 2, 3, "%02x", hash[i]);
  destination[64] = '\0';
}

}  // namespace

bool startOta(const char* url, const char* version, const char* sha256Hex,
                const char* deviceToken) {
  if (!url || !version || !sha256Hex) return false;

  // PROTECTION 2, defense in depth: main.cpp already checked this before
  // calling (otaAllowed()); repeating it here prevents a future call site from
  // skipping the protection without noticing.
  esp_ota_img_states_t state;
  if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK &&
      state == ESP_OTA_IMG_PENDING_VERIFY) {
    Serial.println("[OTA] rejected: the running image has not been confirmed yet.");
    return false;
  }

  Serial.printf("[OTA] downloading %s (%s)...\n", version, url);

  if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) {
    Serial.printf("[OTA] Update.begin() failed: %s\n", Update.errorString());
    return false;
  }

  mbedtls_sha256_init(&shaCtx_);
  mbedtls_sha256_starts_ret(&shaCtx_, /*is224=*/0);   // 0 = SHA-256, not SHA-224

  int status = 0;
  const bool downloadComplete = net::streamDownload(
      url, deviceToken, OTA_MAX_TIME_MS, writeBlock, nullptr, status);

  uint8_t hash[32];
  mbedtls_sha256_finish_ret(&shaCtx_, hash);
  mbedtls_sha256_free(&shaCtx_);

  if (!downloadComplete) {
    Serial.printf("[OTA] incomplete download (HTTP %d, %lu ms deadline, or network/"
                  "write failure). Discarded.\n", status, (unsigned long)OTA_MAX_TIME_MS);
    Update.abort();
    return false;
  }

  char computedHash[65];
  hashHex(hash, computedHash);
  if (strcasecmp(computedHash, sha256Hex) != 0) {
    // SHA-256 compared BEFORE Update.end(): if it does not match, the image is
    // NOT activated — it is aborted, and the running partition (already
    // confirmed) remains the one that boots on the next restart.
    Serial.println("[OTA] SHA-256 does not match the announced one: discarded.");
    Update.abort();
    return false;
  }

  if (!Update.end(true)) {
    Serial.printf("[OTA] Update.end() failed: %s\n", Update.errorString());
    return false;
  }

  Serial.printf("[OTA] %s verified. Restarting to boot it as PENDING_VERIFY...\n",
                version);
  delay(100);   // lets the Serial.println() above get out before cutting off
  ESP.restart();
  return true;   // unreachable: ESP.restart() does not return
}

}  // namespace ota
