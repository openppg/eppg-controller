#ifndef INC_SP140_THROTTLE_H_
#define INC_SP140_THROTTLE_H_

#include <Arduino.h>

/**
 * Throttle module (PWM-first pipeline)
 *
 * Responsibilities:
 * - Initialize throttle ADC input
 * - Read raw potentiometer value (0..4095)
 * - Convert raw value to PWM (ESC_MIN_PWM..ESC_MAX_PWM)
 * - Smooth PWM via an internal 8-sample ring buffer
 * - Apply mode-based ramp limiting and clamping in PWM domain
 */

// Constants related to throttle behavior
#define DECEL_MULTIPLIER 2.0     // How much faster deceleration is vs acceleration

// Throttle control (PWM-first) constants
// Output percentages are of the stock ESC throttle window (normal_pwm_start
// 1050us .. normal_pwm_end 1950us, "Linear Thrust" curve):
//   output % = (pwm - 1050) / 900
// Ramping in PWM microseconds per tick (~20ms per tick in throttle task)
#define CHILL_MODE_MAX_PWM 1770   // 80% ESC output max in chill mode
#define CHILL_MODE_RAMP_RATE 8   // us/tick in chill mode (~1.8s 1035->1770)
#define SPORT_MODE_RAMP_RATE 27   // us/tick in sport mode (~0.68s 1035->1950)
#define CRUISE_MAX_PWM 1680       // 70% ESC output, same cruise max in both modes

/**
 * Limits how quickly a value may change between ticks.
 * - Caps acceleration to `threshold` per tick.
 * - Caps deceleration to `threshold * DECEL_MULTIPLIER` per tick.
 *
 * @param current  Proposed value for this tick
 * @param last     Value applied in the previous tick
 * @param threshold Max allowed increase per tick (units depend on caller)
 * @return Value adjusted to respect ramp limits
 */
int limitedThrottle(int current, int last, int threshold);

/** Initialize throttle input pin and ADC (12-bit on ESP32). */
void initThrottleInput();

/** Read raw throttle value from ADC (0..4095). */
uint16_t readThrottleRaw();

/** Get the most recently sampled raw throttle value (0..4095). */
uint16_t getLastThrottleRaw();

/** Convert raw pot reading (0..4095) to PWM microseconds (full range). */
int potRawToPwm(uint16_t raw);

/**
 * Convert raw pot reading (0..4095) to PWM microseconds using the
 * mode-specific maximum.  In chill mode the full physical range maps to
 * ESC_MIN_PWM..CHILL_MODE_MAX_PWM; in sport mode it maps to the full
 * ESC_MIN_PWM..ESC_MAX_PWM range.  This gives chill mode full granular
 * control over its limited output range instead of a hard clamp.
 *
 * @param raw              Raw ADC value (0..4095)
 * @param performance_mode 0 = CHILL, 1 = SPORT
 * @return PWM microseconds in the mode's range
 */
int potRawToModePwm(uint16_t raw, uint8_t performance_mode);

/**
 * Limit the target to the selected mode, then apply its ramp (us/tick).
 * An output above the new Chill limit ramps down from its last Sport value.
 * Updates `prevPwm` with the final value.
 *
 * @param pwmAvg            Smoothed PWM input (microseconds)
 * @param prevPwm           Reference to previous PWM for ramping
 * @param performance_mode  0 = CHILL, 1 = SPORT
 * @return Final PWM to send to ESC (microseconds)
 */
int applyModeRampClamp(int pwmAvg, int& prevPwm, uint8_t performance_mode);

/**
 * Checks if throttle is in safe position (below threshold)
 *
 * @param threshold Threshold level to consider safe
 * @return true if throttle is below threshold, false otherwise
 */
bool throttleSafe(int threshold);

/**
 * Checks if throttle is engaged (above engagement threshold)
 *
 * @return true if throttle is engaged, false otherwise
 */
bool throttleEngaged();

/**
 * Read throttle input and return smoothed PWM value.
 * This is the core throttle processing pipeline without any state logic.
 * Uses mode-aware mapping so the full physical range covers the mode's
 * PWM output range.
 *
 * @param performance_mode 0 = CHILL, 1 = SPORT
 * @param leavingCruise Seed all eight samples from the current lever on manual takeover.
 * @return Smoothed PWM value from throttle input
 */
int getSmoothedThrottlePwm(uint8_t performance_mode, bool leavingCruise = false);

/**
 * One throttle-task tick while ARMED: read and smooth the lever, then ramp the
 * output toward it at the mode's rate.
 *
 * One exception to the mode's rate: if the lever is let go (below
 * POT_ENGAGEMENT_LEVEL) while the output is still easing down from a live
 * Sport -> Chill switch, it falls to idle at Sport's rate. Squeezing again
 * returns to Chill's rate.
 *
 * @param prevPwm          Previous output, updated to the new one
 * @param performance_mode Mode for this tick (0 = CHILL, 1 = SPORT)
 * @param previousMode     Mode used on the previous tick
 * @param leavingCruise    First manual tick after cruise
 * @return Final PWM to send to ESC (microseconds)
 */
int armedOutputTick(int& prevPwm, uint8_t performance_mode, uint8_t previousMode,
                    bool leavingCruise);

/**
 * Reset throttle state for clean startup/disarm.
 * Clears smoothing buffer and resets previous PWM tracking.
 *
 * @param prevPwm Reference to previous PWM variable to reset
 */
void resetThrottleState(int& prevPwm);

/**
 * Main throttle handling function - processes throttle input
 * and applies appropriate limits based on device state
 */
void handleThrottle();

/**
 * Check whether cruise may hold the given output.
 * Cruise holds the exact output being flown when it engages and never clamps
 * it, so an output above CRUISE_MAX_PWM refuses activation instead. The cap
 * is an output level, so it is the same in chill and sport.
 *
 * @param pwm Output being commanded to the ESC (microseconds)
 * @return true if cruise may hold this output
 */
bool isCruiseOutputAllowed(uint16_t pwm);

/**
 * Check a cruise setpoint written over BLE while cruising. Same output range
 * button-set cruise can hold: not below idle, not above CRUISE_MAX_PWM.
 */
bool isCruiseSetpointAllowed(uint16_t pwm);

/**
 * One throttle-task tick while ARMED_CRUISING.
 * On the first cruising tick (`entering`) the setpoint latches the output
 * already being flown. A setpoint received this tick (`requested`, or nullptr)
 * replaces it only if isCruiseSetpointAllowed(). The output then moves toward
 * the setpoint through applyModeRampClamp(), the same ramp and clamp as armed
 * throttle, so a new setpoint never steps the motor. Updates prevPwm.
 */
int cruiseOutputTick(bool entering, const uint16_t* requested, uint16_t& setpoint,
                     int& prevPwm, uint8_t performance_mode);

/**
 * Check if pot value should trigger cruise disengagement.
 * Disengages when current pot >= threshold percentage of activation value.
 *
 * @param currentPotVal       Current raw potentiometer value
 * @param activationPotVal    Pot value when cruise was activated
 * @param thresholdPct        Percentage of activation value to trigger disengage (e.g., 0.80)
 * @return true if cruise should disengage
 */
bool shouldPotDisengageCruise(uint16_t currentPotVal, uint16_t activationPotVal, float thresholdPct);

#endif  // INC_SP140_THROTTLE_H_
