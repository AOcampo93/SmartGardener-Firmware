#include "arms/registry.h"

#include <string.h>

namespace arms {

const char* name(Result r) {
  switch (r) {
    case Result::OK:            return "ok";
    case Result::TIMEOUT:       return "timeout";
    case Result::NOT_INSTALLED:  return "not_installed";
    case Result::ERROR:         return "error";
  }
  return "error";
}

static bool copyExact(char* destination, size_t capacity, const char* source) {
  if (!source) return false;
  const size_t n = strlen(source);
  if (n == 0 || n >= capacity) return false;
  memcpy(destination, source, n + 1);
  return true;
}

void Registry::clear() {
  memset(arms_, 0, sizeof(arms_));
  n_ = 0;
}

bool Registry::add(const char* type, const char* channel, bool installed, bool ok) {
  if (!type || !channel) return false;
  if (strlen(type) >= MAX_TYPE || strlen(channel) >= MAX_CHANNEL) return false;

  // Does it already exist? The self-test runs on every boot; updating instead
  // of duplicating keeps the registry from filling up with copies of the same
  // arm.
  for (size_t i = 0; i < n_; i++) {
    if (strcmp(arms_[i].type, type) == 0) {
      if (!copyExact(arms_[i].channel, MAX_CHANNEL, channel)) return false;
      arms_[i].installed = installed;
      arms_[i].ok        = ok;
      return true;
    }
  }

  if (n_ >= MAX_ARMS) return false;

  Arm& b = arms_[n_];
  if (!copyExact(b.type, MAX_TYPE, type))    return false;
  if (!copyExact(b.channel, MAX_CHANNEL, channel)) { b.type[0] = '\0'; return false; }
  b.installed = installed;
  b.ok        = ok;
  n_++;
  return true;
}

const Arm* Registry::find(const char* type) const {
  if (!type) return nullptr;
  for (size_t i = 0; i < n_; i++) {
    if (strcmp(arms_[i].type, type) == 0) return &arms_[i];
  }
  return nullptr;
}

bool Registry::isInstalled(const char* type) const {
  const Arm* b = find(type);
  return b && b->installed;
}

}  // namespace arms
