#include "sp140/mode.h"
#include "sp140/buzzer.h"
#include "sp140/structs.h"
#include "sp140/device_state.h"

// Platform-specific hardware config
#include "sp140/esp32s3-config.h"

// External globals
extern STR_DEVICE_DATA_140_V1 deviceData;
extern volatile DeviceState currentState;

// Forward declaration for function in other files
void writeDeviceData();

/**
 * Switches between performance modes (Chill/Sport)
 *
 * @param update_display Whether to update the display after switching modes
 */
void perfModeSwitch() {
  storePerformanceMode(deviceData, readPerformanceMode(deviceData) == 0 ? 1 : 0);

  if (currentState == DISARMED) {
    writeDeviceData();
  }

  uint16_t notify_melody[] = { 1976 };
  playMelody(notify_melody, 1);
}
