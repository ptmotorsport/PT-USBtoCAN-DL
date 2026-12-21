#include "debounced_press.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

int main() {
  DebouncedPress button;
  assert(!button.update(false, 0, 30));
  assert(!button.update(true, 1, 30));
  assert(!button.update(false, 10, 30));
  assert(!button.update(true, 15, 30));
  assert(!button.update(true, 44, 30));
  assert(button.update(true, 45, 30));
  assert(!button.update(true, 5000, 30));
  assert(!button.update(false, 5001, 30));
  assert(!button.update(false, 5031, 30));
  assert(!button.update(true, 5032, 30));
  assert(button.update(true, 5062, 30));

  DebouncedPress rollover;
  assert(!rollover.update(true, UINT32_MAX - 10, 30));
  assert(!rollover.update(true, 18, 30));
  assert(rollover.update(true, 19, 30));
  puts("PASS: debounced press, hold, release, repeat and timer rollover");
}
