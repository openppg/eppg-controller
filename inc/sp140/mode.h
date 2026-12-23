#ifndef INC_SP140_MODE_H_
#define INC_SP140_MODE_H_

#include <Arduino.h>
#include "structs.h"

// One byte shared by the BLE, display and throttle tasks. Keep the existing
// settings layout and take a single snapshot for each throttle tick.
inline uint8_t readPerformanceMode(const STR_DEVICE_DATA_140_V1& data) {
  return __atomic_load_n(&data.performance_mode, __ATOMIC_RELAXED);
}

inline void storePerformanceMode(STR_DEVICE_DATA_140_V1& data, uint8_t mode) {
  __atomic_store_n(&data.performance_mode, mode, __ATOMIC_RELAXED);
}

/**
 * Switches between performance modes (Chill/Sport)
*/
void perfModeSwitch();

#endif  // INC_SP140_MODE_H_
