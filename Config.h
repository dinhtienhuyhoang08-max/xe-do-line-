#pragma once
#include <stdint.h>

// Edit this tab, save, then upload the sketch again.
// GPIO numbers for a classic ESP32-WROOM-32U/32UE DevKit (38 pins).
namespace cfg {

// ------------------------ DRIVE SETTINGS -------------------------
constexpr float BASE_PERCENT   = 40.0f;  // neither trigger
constexpr float RT_MAX_PERCENT = 100.0f; // full right trigger
constexpr float LT_MIN_PERCENT = 10.0f;  // full left trigger
constexpr float RT_CURVE = 1.0f;         // 1 linear, >1 gentler first half
constexpr float LT_CURVE = 1.0f;
constexpr float TRIGGER_DEADZONE = 0.03f; // fraction of travel
constexpr float STICK_DEADZONE   = 0.08f;
constexpr float DRIVE_CURVE = 1.35f;     // 1 linear, >1 finer low-speed control
constexpr float TURN_CURVE  = 1.50f;
constexpr float TURN_GAIN   = 1.00f;     // smaller = less steering
constexpr bool REVERSE_STICK_X = false;   // swap manual left/right only, keep forward and automatic steering unchanged
constexpr bool FLIP_LEFT_MOTOR  = false; // correct motor wiring in BOTH modes
constexpr bool FLIP_RIGHT_MOTOR = false;
constexpr bool INVERT_TURN_TOO = true;   // D-pad left also reverses pivot direction
constexpr uint32_t REVERSE_PAUSE_MS = 35; // zero PWM before changing direction
// Retain a steady stick only on a radio link with a verified short loss timeout.
// If negotiation fails, request real input and keep the report watchdog.
constexpr bool SUPERVISED_HOLD = true;
constexpr uint32_t RADIO_LOSS_MS = 350;
constexpr uint32_t PAD_TIMEOUT_MS = 500; // fallback when supervision is unconfirmed
// Xbox HID input refresh during quiet periods. Requests never feed the watchdog.
constexpr bool XBOX_REFRESH = true;
constexpr uint32_t PAD_REFRESH_MS = 125; // up to 3 attempts before the 500 ms cutoff
constexpr uint32_t MOTOR_HZ = 2000;

// ------------------------ SERVO SETTINGS -------------------------
// All four are positional 0..180 degree servos. Keep linkages clear at boot.
constexpr bool SINGLE_ON_R3 = false;     // false = LB, true = right stick click
constexpr bool PAIR_TOGGLE = true;       // tap RB to move, tap again to return
constexpr bool SINGLE_TOGGLE = true;     // tap LB (or R3) to move, tap again to return
constexpr float PAIR_HOME = 45, PAIR_ACTIVE = 0; // B always mirrors A (180 - A)
constexpr float SINGLE_HOME = 45, SINGLE_ACTIVE = 100;
constexpr float SMALL_DEG_PER_SEC = 900; // MG90S movement rate
constexpr float ARM_MIN = 0, ARM_START = 90, ARM_MAX = 180;
constexpr float ARM_DEG_PER_SEC = 150;    // MG996R at full left stick
constexpr bool ARM_REVERSED = false;
// User-supplied pulse endpoints in microseconds, in order A, B, single, arm.
// Measure actual travel unloaded before expanding these for a particular servo.
// Order: { Pair A, Pair B, single, arm }
constexpr int PULSE_0_US[4]   = { 400,  400, 1000,  700};
constexpr int PULSE_180_US[4] = {2600, 2600, 2000, 2300};

// ------------------------ LINE FOLLOWING -------------------------
// Forward toward gripper. Rear sensor trails behind BOTH axles.
// Starting estimates only. Measure at normal load on the actual surface.
constexpr float AUTO_MAX_PERCENT = 24;  // PWM cap for either wheel in AUTO
constexpr float REAR_OFFSET_MM = 105;   // midpoint between axles to rear sensor row
constexpr float TRACK_MM = 165;         // left/right wheel center distance
constexpr float BAR_SPAN_MM = 70;       // center of first eye to center of last
constexpr float CRUISE_MM_S = 180;      // straight-line speed at AUTO_MAX_PERCENT
constexpr float TURN_EFFICIENCY = 0.66f; // fraction of ideal differential yaw
constexpr float POSITION_GAIN = 0.73f;
constexpr float HEADING_GAIN = 2.20f;
constexpr float OBSERVER_GAIN = 0.44f;
constexpr float BIAS_GAIN = 0.15f;      // slow correction for unequal motors, 0 disables
constexpr float MAX_AUTO_TURN = 0.32f;  // limit (L-R)/(L+R), below 1 for forward only
constexpr float AUTO_TRIM = 0.0f;       // if car pulls right, try -0.01, left +0.01
constexpr bool REVERSE_AUTO_STEERING = false; // swap correction if wheel sides are crossed
constexpr bool ALLOW_START_T = true;    // false = start on centered stripe only
constexpr uint32_t ACQUIRE_MS = 2000;
constexpr uint32_t GAP_HOLD_MS = 25;    // short straight coast command on dropout
constexpr uint32_t WIDE_MS = 80;        // 5-7 adjacent sensors during approach to T
constexpr float WIDE_PERCENT = 18;
constexpr float GAP_PERCENT = 15;
constexpr float EXIT_PERCENT = 22;      // straight across starting bar
constexpr uint32_t SCAN_MS = 5;
constexpr int CAL_SAMPLES = 200;      // 1 s at 5 ms per scan for each fixed surface
constexpr int SWEEP_WINDOW = 20;      // samples per independent sweep window
constexpr int SWEEP_WINDOWS = 80;     // 8 s nominal total at 5 ms per scan
constexpr int MIN_NOISE_RATIO = 4;    // contrast >= 4 x max P90-P10 spread
constexpr float SENSOR_TAU_MS = 6;    // smoothing for steering, 0 disables
constexpr float STRIPE_CUTOFF = 0.14f; // suppress residual floor response
constexpr float BAR_LEVEL = 0.60f;    // all 8 must pass this in the SAME scan
constexpr int MIN_ADC_SPAN = 300;     // minimum contrast per channel (0..4095)
constexpr float ON_LEVEL = 0.60f, OFF_LEVEL = 0.40f;
constexpr float PAIR_MIN = 0.40f; // paired half-strength sensors with clear background
constexpr float PAIR_BACKGROUND_MAX = 0.22f;
constexpr uint32_t START_CONFIRM_MS = 80;
constexpr uint32_t CLEAR_MS = 80;     // stable narrow line before finish is armed
constexpr int FINISH_SCANS = 8;       // consecutive 8/8 scans to stop
constexpr uint32_t EXIT_TIMEOUT_MS = 1600;
constexpr uint32_t LOST_MS = 450;     // latch fault after sustained loss
constexpr uint32_t RUN_TIMEOUT_MS = 120000; // maximum autonomous time per run
constexpr uint32_t MAX_SCAN_GAP_MS = 60; // stop auto if control loop stalls

// ------------------------- WIRING --------------------------------
// View from the back toward the gripper, as in the supplied photo.
// Leave this GPIO list in calibration order. Use serial o for a physical
// left-to-right sweep. Saved order takes precedence over the fallback.
constexpr bool FIRST_PIN_ON_RIGHT = false; // default only, before learning
constexpr uint32_t ORDER_TIMEOUT_MS = 15000;
// 36 = VP, 39 = VN.
// The first two use ADC2. Do not start Wi-Fi with this pin assignment.
constexpr uint8_t SENSOR_PIN[8] = {25, 26, 33, 32, 35, 34, 39, 36};
constexpr uint8_t SERVO_PIN[4]  = {14, 13, 5, 27}; // pair A, pair B, single, arm
constexpr uint8_t ENA_PIN = 18, IN1_PIN = 21, IN2_PIN = 19; // left
constexpr uint8_t ENB_PIN = 22, IN3_PIN = 23, IN4_PIN = 4;  // right

static_assert(RADIO_LOSS_MS >= 100 && RADIO_LOSS_MS <= PAD_TIMEOUT_MS && RADIO_LOSS_MS%10==0,
              "Choose a radio timeout in 10 ms units, within the report timeout");
static_assert(PAD_REFRESH_MS >= 50 && PAD_REFRESH_MS < PAD_TIMEOUT_MS / 2,
              "Leave time for an Xbox report and retry before the timeout");
static_assert(REAR_OFFSET_MM>0 && TRACK_MM>0 && BAR_SPAN_MM>0 && CRUISE_MM_S>0 &&
              TURN_EFFICIENCY>0 && TURN_EFFICIENCY<=1, "Check rear sensor geometry");
static_assert(POSITION_GAIN>0 && HEADING_GAIN>POSITION_GAIN && OBSERVER_GAIN>0 &&
              BIAS_GAIN>=0 && BIAS_GAIN<POSITION_GAIN &&
              MAX_AUTO_TURN>0 && MAX_AUTO_TURN<1 && AUTO_TRIM>-MAX_AUTO_TURN &&
              AUTO_TRIM<MAX_AUTO_TURN, "Check rear steering settings");
static_assert(WIDE_MS>=GAP_HOLD_MS && WIDE_MS<LOST_MS && WIDE_PERCENT>0 &&
              WIDE_PERCENT<=100 && ORDER_TIMEOUT_MS>1000, "Check timing and width settings");
static_assert(START_CONFIRM_MS > 0 && START_CONFIRM_MS < ACQUIRE_MS &&
              GAP_HOLD_MS < LOST_MS &&
              GAP_PERCENT >= 0 && GAP_PERCENT <= 100, "Check auto timing");
static_assert(PAIR_BACKGROUND_MAX >= 0 && PAIR_BACKGROUND_MAX < PAIR_MIN &&
              PAIR_MIN <= ON_LEVEL, "Check weak stripe thresholds");
static_assert(0 < LT_MIN_PERCENT && LT_MIN_PERCENT <= BASE_PERCENT &&
              BASE_PERCENT <= RT_MAX_PERCENT && RT_MAX_PERCENT <= 100, "Check LT / base / RT order");
static_assert(TRIGGER_DEADZONE >= 0 && TRIGGER_DEADZONE < 1 && STICK_DEADZONE >= 0 &&
              STICK_DEADZONE < 1 && RT_CURVE > 0 && LT_CURVE > 0 && DRIVE_CURVE > 0 &&
              TURN_CURVE > 0 && TURN_GAIN > 0, "Check deadzones and curves");
static_assert(0 <= ARM_MIN && ARM_MIN <= ARM_START && ARM_START <= ARM_MAX && ARM_MAX <= 180 &&
              ARM_DEG_PER_SEC > 0 && SMALL_DEG_PER_SEC > 0, "Check arm limits and servo speeds");
static_assert(PAIR_HOME >= 0 && PAIR_HOME <= 180 && PAIR_ACTIVE >= 0 && PAIR_ACTIVE <= 180 &&
              SINGLE_HOME >= 0 && SINGLE_HOME <= 180 && SINGLE_ACTIVE >= 0 && SINGLE_ACTIVE <= 180,
              "MG90S angles must be 0..180");
static_assert(OFF_LEVEL > 0 && OFF_LEVEL < ON_LEVEL && ON_LEVEL <= 1 && MIN_ADC_SPAN > 0 &&
              CAL_SAMPLES >= 20 && CAL_SAMPLES <= 500 && SWEEP_WINDOW >= 10 && SWEEP_WINDOW <= CAL_SAMPLES &&
              SWEEP_WINDOWS >= 8 && SWEEP_WINDOWS <= 200 && MIN_NOISE_RATIO >= 2 &&
              STRIPE_CUTOFF >= 0 && STRIPE_CUTOFF < OFF_LEVEL && SENSOR_TAU_MS >= 0 &&
              BAR_LEVEL >= ON_LEVEL && BAR_LEVEL <= 1, "Check sensor calibration settings");
static_assert(SCAN_MS > 0 && MAX_SCAN_GAP_MS > SCAN_MS && FINISH_SCANS >= 2 &&
              CLEAR_MS > 0 && EXIT_TIMEOUT_MS > CLEAR_MS && LOST_MS > 0 && PAD_TIMEOUT_MS > 0 &&
              RUN_TIMEOUT_MS > EXIT_TIMEOUT_MS, "Check timing");
static_assert(AUTO_MAX_PERCENT > 0 && AUTO_MAX_PERCENT <= 100 &&
              EXIT_PERCENT > 0 && EXIT_PERCENT <= 100, "Check line speeds");
}  // namespace cfg
