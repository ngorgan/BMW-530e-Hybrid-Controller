#pragma once
#include <stdint.h>

// Arduino's .ino preprocessor emits function prototypes BEFORE enum definitions
// in the sketch. Keep this enum in a header included at the top of the .ino.
// Values are unchanged from Shadow 2.7.24.
enum RequestedMode : uint8_t {
  REQUEST_EV = 0,
  REQUEST_SPORT = 1
};
