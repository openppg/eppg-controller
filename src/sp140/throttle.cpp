// Throttle utilities and hardware interface
#include "sp140/throttle.h"
#include "sp140/shared-config.h"
#include "sp140/esp32s3-config.h"
#include "sp140/ring_buffer.h"

// Access board configuration from main unit
extern HardwareConfig board_config;

// Owned exclusively by the throttle task, including disarm and cruise exit.
static FixedRingBuffer<uint16_t, 8> leverBuffer;
static volatile uint16_t last_pot_raw = 0;
// True from a live Sport -> Chill switch until the output reaches the Chill
// level for the lever. Throttle task only.
static bool easingIntoChill = false;

/**
 * Throttle easing function based on threshold/performance mode
 * Limits how quickly throttle can increase or decrease.
 *
 * Behavior:
 * - Acceleration is limited to `threshold` counts per tick.
 * - Deceleration is limited to `threshold * DECEL_MULTIPLIER` counts per tick.
 *
 * @param current Current throttle value (e.g., averaged pot counts 0..4095)
 * @param last Previous throttle value from the prior tick
 * @param threshold Maximum allowed increase per tick (mode-dependent)
 * @return Limited throttle value to apply this tick
 */
int limitedThrottle(int current, int last, int threshold) {
  int delta = current - last;
  int maxDelta = (delta > 0) ? threshold : threshold * DECEL_MULTIPLIER;
  return last + constrain(delta, -maxDelta, maxDelta);
}

/**
 * Configure the throttle input pin and ADC resolution.
 * ESP32 uses 12-bit ADC resolution (0..4095) for throttle.
 */
void initThrottleInput() {
  pinMode(board_config.throttle_pin, INPUT);
  #if defined(ARDUINO_ARCH_ESP32)
    analogReadResolution(12);
  #endif
}

/**
 * Read the raw ADC value for the throttle potentiometer.
 * Range: 0..4095 (12-bit).
 */
uint16_t readThrottleRaw() {
  uint16_t raw = analogRead(board_config.throttle_pin);
  last_pot_raw = raw;
  return raw;
}

uint16_t getLastThrottleRaw() {
  return last_pot_raw;
}

/** Map raw ADC (0..4095) to PWM (ESC_MIN_PWM..ESC_MAX_PWM). */
int potRawToPwm(uint16_t raw) {
  // map() already constrains output, no need for explicit constrain()
  return map(raw, POT_MIN_VALUE, POT_MAX_VALUE, ESC_MIN_PWM, ESC_MAX_PWM);
}

/** Map raw ADC (0..4095) to mode-specific PWM range.
 *  Chill mode: full physical range -> ESC_MIN_PWM..CHILL_MODE_MAX_PWM
 *  Sport mode: full physical range -> ESC_MIN_PWM..ESC_MAX_PWM
 */
int potRawToModePwm(uint16_t raw, uint8_t performance_mode) {
  int maxPwm = (performance_mode == 0) ? CHILL_MODE_MAX_PWM : ESC_MAX_PWM;
  return map(raw, POT_MIN_VALUE, POT_MAX_VALUE, ESC_MIN_PWM, maxPwm);
}

/**
 * Apply mode-specific ramp limiting (in microseconds per tick) and clamp
 * the target to the current mode's max PWM. Updates prevPwm to the final value.
 */
int applyModeRampClamp(int pwmAvg, int& prevPwm, uint8_t performance_mode) {
  const int rampRateUs = (performance_mode == 0) ? CHILL_MODE_RAMP_RATE : SPORT_MODE_RAMP_RATE;
  const int maxPWM = (performance_mode == 0) ? CHILL_MODE_MAX_PWM : ESC_MAX_PWM;

  // On a live Sport -> Chill switch the previous output can exceed the new
  // ceiling. Ramp down to it rather than cutting up to 180 us in a single tick.
  const int target = constrain(pwmAvg, ESC_MIN_PWM, maxPWM);
  prevPwm = limitedThrottle(target, constrain(prevPwm, ESC_MIN_PWM, ESC_MAX_PWM), rampRateUs);
  return prevPwm;
}

static void throttleFilterClear() {
  leverBuffer.clear();
}

int getSmoothedThrottlePwm(uint8_t performance_mode, bool leavingCruise) {
  const uint16_t raw = readThrottleRaw();
  if (leavingCruise) {
    // No pre-cruise readings may influence the first manual command.
    leverBuffer.clear();
    while (!leverBuffer.isFull()) leverBuffer.push(raw);
  } else {
    leverBuffer.push(raw);
  }

  // Keep lever history, not targets from a mode that may no longer be active.
  // Map before averaging to preserve the normal per-sample rounding. The
  // output ramp handles live switches, including reversals partway through.
  int32_t sum = 0;
  for (uint8_t i = 0; i < leverBuffer.size(); ++i) {
    sum += potRawToModePwm(leverBuffer[i], performance_mode);
  }
  return sum / leverBuffer.size();
}

int armedOutputTick(int& prevPwm, uint8_t performance_mode, uint8_t previousMode,
                    bool leavingCruise) {
  const int target = getSmoothedThrottlePwm(performance_mode, leavingCruise);

  if (performance_mode != 0 || leavingCruise) {
    easingIntoChill = false;
  } else if (previousMode != 0) {
    easingIntoChill = true;
  }
  if (prevPwm <= target) easingIntoChill = false;

  // Letting go during the switch means "power off now", so don't make the
  // pilot wait out Chill's slower ramp from a Sport output.
  if (easingIntoChill && getLastThrottleRaw() < POT_ENGAGEMENT_LEVEL) {
    prevPwm = limitedThrottle(target, prevPwm, SPORT_MODE_RAMP_RATE);
    return prevPwm;
  }
  return applyModeRampClamp(target, prevPwm, performance_mode);
}

/**
 * Reset throttle state for clean startup/disarm.
 * Clears smoothing buffer and resets previous PWM tracking.
 */
void resetThrottleState(int& prevPwm) {
  prevPwm = ESC_MIN_PWM;
  easingIntoChill = false;
  throttleFilterClear();
}

/**
 * Check whether cruise may hold the given output. The cap is an output
 * level shared by both modes; activation above it is refused, not clamped.
 */
bool isCruiseOutputAllowed(uint16_t pwm) {
  return pwm <= CRUISE_MAX_PWM;
}

bool isCruiseSetpointAllowed(uint16_t pwm) {
  return pwm >= ESC_MIN_PWM && isCruiseOutputAllowed(pwm);
}

int cruiseOutputTick(bool entering, const uint16_t* requested, uint16_t& setpoint,
                     int& prevPwm, uint8_t performance_mode) {
  if (entering) {
    // Hold exactly the output already being flown. The button refused anything
    // above CRUISE_MAX_PWM; the cap only covers output that rose in the one
    // tick since that check.
    setpoint = (prevPwm < CRUISE_MAX_PWM) ? prevPwm : CRUISE_MAX_PWM;
  }
  if (requested != nullptr && isCruiseSetpointAllowed(*requested)) {
    setpoint = *requested;
  }
  return applyModeRampClamp(setpoint, prevPwm, performance_mode);
}

/**
 * Check if pot value should trigger cruise disengagement.
 * Returns true when current pot >= threshold percentage of activation value.
 */
bool shouldPotDisengageCruise(uint16_t currentPotVal, uint16_t activationPotVal, float thresholdPct) {
  uint16_t disengageThreshold = (uint16_t)(activationPotVal * thresholdPct);
  return currentPotVal >= disengageThreshold;
}
