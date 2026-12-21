#pragma once

#include <stdint.h>

class DebouncedPress {
public:
  bool update(bool pressed, uint32_t now, uint32_t debounceMillis) {
    if (pressed != rawPressed_) {
      rawPressed_ = pressed;
      changedAt_ = now;
    }
    if (pressed != stablePressed_ && now - changedAt_ >= debounceMillis) {
      stablePressed_ = pressed;
      return pressed;
    }
    return false;
  }

private:
  bool rawPressed_ = false;
  bool stablePressed_ = false;
  uint32_t changedAt_ = 0;
};
