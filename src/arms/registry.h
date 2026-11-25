// ===========================================================================
// registry.h — The registry of installed arms.
//
// No Arduino.h: pure logic, testable on a computer.
//
// It is the piece that makes the product useful from the most basic node. The
// self-test fills this registry with what really exists; if the AI asks for an
// action on an arm that is not there, dispatching returns NOT_INSTALLED, the
// ACK tells the backend, and the backend escalates to the user by push
// notification instead of failing silently.
// ===========================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace arms {

enum class Result {
  OK,
  TIMEOUT,          // the arm started but did not finish in time
  NOT_INSTALLED,     // does not exist on this node -> the backend will escalate to the user
  ERROR,            // hardware failure
};

const char* name(Result r);

constexpr size_t MAX_TYPE   = 24;
constexpr size_t MAX_CHANNEL  = 24;   // e.g. "GPIO:12"
constexpr size_t MAX_ARMS = 8;    // room for up to 8 arms

struct Arm {
  char type[MAX_TYPE];
  char channel[MAX_CHANNEL];
  bool installed;
  bool ok;            // last self-test
};

class Registry {
 public:
  void clear();

  // Registers or updates an arm. Returns false if the type or the channel do
  // not fit, or if the registry is full. Registering the same type twice
  // UPDATES the existing entry instead of duplicating it: the self-test runs on
  // every boot and must not fill the registry with copies.
  bool add(const char* type, const char* channel, bool installed, bool ok);

  const Arm* find(const char* type) const;
  bool         isInstalled(const char* type) const;
  size_t       size() const { return n_; }
  const Arm& en(size_t i) const { return arms_[i]; }

 private:
  Arm  arms_[MAX_ARMS];
  size_t n_ = 0;
};

}  // namespace arms
