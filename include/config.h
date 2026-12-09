#pragma once

/**
 * @file config.h
 * @brief Centralized configuration for all pin definitions, constants, and tuning parameters
 */

// ==============================================================
// MODE SELECTION -- edit this panel, then build/upload M7
// ==============================================================
// Startup mode after power-on/reset. The physical enable switch (A2) starts
// the pending mode only when it is HIGH; keep it LOW while preparing a run.
// MODE_FINAL_PARKING_PRACTICE: entry-only parking.
// MODE_OBSTACLE_CHALLENGE: full Obstacle Challenge (current selection).
// MODE_OPEN_CHALLENGE: Open Challenge. Obstacle switches below do not apply.
// Diagnostic startup choices include MODE_TURN_RADIUS_CAL,
// MODE_SERVO_CENTER_CAL, MODE_PID_AUTOTUNE and MODE_MOTOR_MIN_CAL.
// Serial O / O3 can temporarily choose Obstacle; l chooses Open. Serial mode
// selection lasts only until reset. No laptop is needed when the desired
// STARTUP_ROBOT_MODE is compiled into the firmware.
// With MODE_OBSTACLE_CHALLENGE selected: switch LOW, power on, wait for BLUE,
// then switch HIGH for parking exit, three laps and final parking.
// Normal full runs restored after successful isolated parking practice.
// Serial park cw/park ccw still selects entry-only practice until reset.
#define STARTUP_ROBOT_MODE MODE_OBSTACLE_CHALLENGE

// --- OBSTACLE CHALLENGE: section layout ---
// false: official 2026 layout; true: inspect each of the three stations in
// every section (surprise/practice layout). Serial O / O3 override this for
// the current power cycle. This choice changes only empty-station inference.
constexpr bool OBSTACLE_STARTUP_CHECK_ALL_STATIONS = false;

// --- OBSTACLE CHALLENGE: parked start and exit ---
// true: begin in the parking bay and perform the exit. false: start from the
// middle zone; OBSTACLE_DEFAULT_TURN_SIGN then sets the travel direction.
constexpr bool OBSTACLE_PARKING_EXIT_ENABLED = true;
constexpr int8_t OBSTACLE_DEFAULT_TURN_SIGN = 1; // +1 CCW, -1 CW; only without exit
// Rear ToF positioning before the five exit segments. The TEST_ONLY variant
// stops after positioning; the combined variant stops after positioning+exit.
constexpr bool OBSTACLE_PARKING_REAR_TOF_POSITIONING_ENABLED = true;
constexpr bool OBSTACLE_PARKING_REAR_TOF_POSITIONING_TEST_ONLY = false;
constexpr bool OBSTACLE_PARKING_REAR_TOF_EXIT_TEST_ONLY = false;
// Maximum exit segment for a staged test (1..5). With 5, all five run.
constexpr auto OBSTACLE_PARKING_EXIT_TEST_SEGMENT_LIMIT = 5;
// The exit-only hold applies when entry discovery below is disabled. With
// entry discovery enabled, this flag still clears verbose startup logs but
// the run CONTINUES after the exit. See completeParkingExit() in obstacle.cpp.
constexpr bool OBSTACLE_PARKING_EXIT_TEST_ONLY = true;
// Localize on the parking boundary after the exit. Its TEST_ONLY variant
// stops after this reverse straight before camera entry discovery.
constexpr bool OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_ENABLED = true;
constexpr bool OBSTACLE_PARKING_EXIT_REVERSE_STRAIGHT_TEST_ONLY = false;
// Camera scan and connector from the parking bay to the first lap.
// Its TEST_ONLY variant stops after discovery, before joining the lap.
constexpr bool OBSTACLE_PARKING_ENTRY_DISCOVERY_ENABLED = true;
constexpr bool OBSTACLE_PARKING_ENTRY_DISCOVERY_TEST_ONLY = false;

// --- OBSTACLE CHALLENGE: laps and final parking ---
// true: stop and save after lap 1. This takes precedence over the three-lap
// test below. Set it true again for isolated start/first-round validation.
constexpr bool OBSTACLE_FIRST_LAP_TEST_ENABLED = false;
// true: stop/save after three laps. false with FIRST_LAP_TEST=false: continue
// automatically into final parking. Set true to repeat isolated lap tests.
constexpr bool OBSTACLE_THREE_LAP_TEST_ENABLED = false;
constexpr unsigned long OBSTACLE_LAP_FINISH_BRAKE_MS = 300UL;
// Legacy seam fallback if the whole-vehicle last-corner handover was missed.
// Normal three-lap parking now starts at the full-vehicle corner-clear gate.
constexpr auto OBSTACLE_LAP_FINISH_RUNOUT_MM = 90.0f;
// Last-lap parking handover: buffer longitudinal odometry error accumulated
// over three laps before declaring the complete vehicle clear of the corner.
constexpr auto OBSTACLE_FINAL_CORNER_POSITION_RESERVE_MM = 250.0f;
// Final parking is reached only when both lap-test flags are false.
constexpr bool OBSTACLE_FINAL_PARKING_ENABLED = true;
// Legacy full-approach practice inside O (normally false). The separate
// MODE_FINAL_PARKING_PRACTICE starts at capture, without exit/laps/scan.
constexpr bool OBSTACLE_FINAL_PARKING_PRACTICE_ENABLED = false;
constexpr int8_t OBSTACLE_FINAL_PARKING_PRACTICE_TURN_SIGN = -1; // +1 CCW, -1 CW

// --- CAMERA DEVELOPMENT (all modes use the same camera implementation) ---
// Stationary camera calibration auto-starts while the drive remains disabled.
// The two capture flags select the current async/continuous image pipeline;
// they are not challenge-mode selectors. Leave them at validated values for
// an ordinary Open or Obstacle run.
#define CAMERA_ASYNC_STATIONARY_AUTOSTART true
#define CAMERA_ASYNC_CAPTURE_ENABLED true
#define CAMERA_CONTINUOUS_CAPTURE_ENABLED true
// USB parking-exit logging has its own compile-time switch in
// parking_exit_diagnostics_config.h: PARKING_EXIT_DIAGNOSTICS_ENABLED.

// ==========================================
// SERIAL CONFIGURATION
// ==========================================
constexpr auto SERIAL_BAUD = 115200;
constexpr auto BUFFER_SIZE = 64;

// ==========================================
// MOTOR & STEERING PINS
// ==========================================
constexpr auto SERVO_PIN = 4;
constexpr auto MOTOR_IN1_PIN = 5; // Direction control 1
constexpr auto MOTOR_IN2_PIN = 6; // Direction control 2
constexpr auto MOTOR_PWM_PIN = 7; // PWM speed control

// ==========================================
// ENCODER PINS
// ==========================================
constexpr auto ENCODER_PIN_A = 3; // Phase A
constexpr auto ENCODER_PIN_B = 2; // Phase B

// ==========================================
// BNO085 IMU (GYRO) - SPI CONFIGURATION
// ==========================================
constexpr auto BNO085_CS = 10;
constexpr auto BNO085_INT = A0;
constexpr auto BNO085_RST = A1;
// The game rotation vector is requested at 100 Hz. Missing 20 consecutive
// samples indicates a sensor-side stall, but a main-loop pause must not be
// mistaken for one: the host was not polling the BNO085 during that pause.
constexpr uint32_t GYRO_REPORT_INTERVAL_US = 10000UL;
#ifndef GYRO_DEDICATED_SERVICE
#define GYRO_DEDICATED_SERVICE 1
#endif
constexpr uint32_t GYRO_REPORT_TIMEOUT_MS = 200UL;
// Allow a hardware-reset request time to boot and announce its reset before
// retrying. Repeated 200 ms resets could otherwise keep a slow boot in a loop.
constexpr uint32_t GYRO_RESET_RECOVERY_TIMEOUT_MS = 1000UL;

// ==========================================
// ENABLE SWITCH
// ==========================================
constexpr auto ENABLE_SWITCH_PIN = A2; // Enable switch - HIGH to enable, LOW to disable

// ==========================================
// MOTOR CONTROL CONSTANTS
// ==========================================
constexpr auto GEAR_RATIO = 30; // Motor gear ratio
constexpr auto ENCODER_COUNTS_PER_REV = (GEAR_RATIO * 7 * 4); // CPR of the motor
constexpr auto ENCODER_COUNTS_PER_WHEEL_REV = (28.0 / 20.0 * ENCODER_COUNTS_PER_REV); // CPR of the wheel
constexpr auto DRIVE_WHEEL_DIAMETER_MM = 43.2f;
constexpr auto COUNTER_TO_MM = (PI * DRIVE_WHEEL_DIAMETER_MM / ENCODER_COUNTS_PER_WHEEL_REV); // mm per encoder count

constexpr auto MOTOR_MAX_DC = 200; // Max duty cycle (0-255)
constexpr auto MOTOR_MIN_DC = 80; // Min duty cycle to overcome static friction
constexpr auto MOTOR_MAX_ACC_DC = 255; // Max acceleration duty cycle (DC/s)

// A hard minimum-PWM cutoff makes the low-speed PI loop alternate between long
// powered and unpowered intervals. At low commanded speeds, represent average
// effort below this carrier with 5 ms error-diffused slots. Log 197 rejected a
// noisy 130-PWM/10 ms carrier, while logs 202/203 showed that 100 PWM was below
// reliable loaded breakaway despite being ample with the wheels lifted. Use a
// 120-PWM carrier at the quieter 200 Hz slot rate as the intermediate point.
constexpr float LOW_SPEED_PULSE_DENSITY_MAX_TARGET_MMS = 120.0f;
constexpr float LOW_SPEED_PULSE_DENSITY_CARRIER_DC = 120.0f;
constexpr uint32_t LOW_SPEED_PULSE_DENSITY_SLOT_US = 5000UL;
static_assert(
    MOTOR_MIN_DC > 0 && MOTOR_MIN_DC <= MOTOR_MAX_DC &&
        LOW_SPEED_PULSE_DENSITY_MAX_TARGET_MMS > 0.0f &&
        LOW_SPEED_PULSE_DENSITY_CARRIER_DC >= MOTOR_MIN_DC &&
        LOW_SPEED_PULSE_DENSITY_CARRIER_DC <= MOTOR_MAX_DC &&
        LOW_SPEED_PULSE_DENSITY_SLOT_US > 0,
    "Low-speed pulse-density drive requires a valid minimum PWM and speed range");

// ==========================================
// STEERING CONFIGURATION
// ==========================================
constexpr auto SERVO_CENTER = 80; // Center neutral position
constexpr auto MAX_STEERING = 50;
constexpr auto SERVO_MAX_ANGLE = (SERVO_CENTER + MAX_STEERING); // Max right turn
constexpr auto SERVO_MIN_ANGLE = (SERVO_CENTER - MAX_STEERING); // Max left turn

// ==========================================
// PID CONTROLLER TUNING
// ==========================================
constexpr float CRUISE_KP = 0.12f;
constexpr float CRUISE_KI = 0.04f;
constexpr float LOW_SPEED_CRUISE_KP = 0.150f;
// Log 204 showed stable 120-PWM pulse delivery but only 59.4 mm/s mean for an
// 80 mm/s floor target: requested average effort rose too slowly during the
// sustained deficit. Increase only integral adaptation; retain proportional
// gain and carrier amplitude to avoid restoring fast torque oscillation.
constexpr float LOW_SPEED_CRUISE_KI = 0.250f;
constexpr float MID_SPEED_CRUISE_KP = 0.08f;
constexpr float MID_SPEED_CRUISE_KI = 0.03f;
constexpr float CRUISE_ENTRY_INTEGRAL_MIN = -2.0f;
constexpr float CRUISE_ENTRY_INTEGRAL_MAX = 2.0f;
constexpr float LOW_SPEED_GAIN_END_MMS = 120.0f;
constexpr float MID_SPEED_GAIN_END_MMS = 220.0f;
constexpr float HIGH_SPEED_GAIN_START_MMS = 250.0f;
constexpr float ACCEL_KP = 0.050f;
constexpr float ACCEL_KI = 0.080f;
constexpr float SPEED_INTEGRAL_PWM_MAX = 45.0f;
constexpr float ACCEL_INTEGRAL_PWM_MAX = 35.0f;
constexpr float ACCEL_SPEED_TRACKING_KP = 4.0f;
constexpr float MIN_PROFILE_ACCELERATION_MMSS = 120.0f;
constexpr float PROFILE_ACCEL_PER_TARGET_SPEED = 1.3f;
constexpr float MOTOR_STATIC_FF_DC = 86.0f;
constexpr float MOTOR_SPEED_FF_DC_PER_MMS = 0.113f;
constexpr float MOTOR_ACCEL_FF_DC_PER_MMSS = 0.015f;
// Pulse-density drive overcomes static friction with each carrier pulse, so it
// does not need the continuous-drive static offset. Log 197 showed that the
// former 86-PWM offset drove a 60 mm/s target at roughly twice the requested
// speed on an 8.11 V pack. PI feedback and load compensation add effort for
// lower battery voltage and the tire scrub produced by curves.
constexpr float LOW_SPEED_PULSE_STATIC_FF_DC = 65.0f;
// Full-lock tire scrub required about 11 PWM more average effort than straight
// driving in log 207. Apply a small symmetric steering feedforward so curve
// torque is available immediately; PI feedback still corrects the remainder.
constexpr float LOW_SPEED_STEERING_FF_MAX_DC = 10.0f;
static_assert(
    LOW_SPEED_STEERING_FF_MAX_DC >= 0.0f &&
        LOW_SPEED_STEERING_FF_MAX_DC <= MOTOR_MAX_DC -
            LOW_SPEED_PULSE_DENSITY_CARRIER_DC,
    "Low-speed steering feedforward must leave motor-output headroom");
constexpr float DRIVE_JERK_LIMIT_MMSSS = 2000.0f;
constexpr float DRIVE_ACCEL_RELEASE_JERK_MMSSS = 500.0f;
constexpr float CRUISE_ACCEL_THRESHOLD_MMSS = 20.0f;
constexpr float CRUISE_SPEED_ERROR_MMS = 30.0f;
constexpr unsigned long CRUISE_ENTRY_DWELL_US = 300000;
// When a settled low-speed profile remains far ahead of measured speed, add
// bounded proportional load compensation. This covers full-steering tire
// scrub and other sustained loads without changing normal low-error tracking.
constexpr float LOW_SPEED_LOAD_COMP_MAX_PROFILE_MMS = 120.0f;
constexpr float LOW_SPEED_LOAD_COMP_ACTIVATION_ERROR_MMS = 20.0f;
constexpr float LOW_SPEED_LOAD_COMP_KP_DC_PER_MMS = 0.50f;
constexpr float LOW_SPEED_LOAD_COMP_MAX_DC = 30.0f;
static_assert(
    LOW_SPEED_LOAD_COMP_MAX_PROFILE_MMS > 0.0f &&
        LOW_SPEED_LOAD_COMP_ACTIVATION_ERROR_MMS >= 0.0f &&
        LOW_SPEED_LOAD_COMP_KP_DC_PER_MMS >= 0.0f &&
        LOW_SPEED_LOAD_COMP_MAX_DC >= 0.0f &&
        LOW_SPEED_LOAD_COMP_MAX_DC <= MOTOR_MAX_DC - MOTOR_STATIC_FF_DC,
    "Low-speed load compensation must remain within the motor PWM budget");
constexpr unsigned long SPEED_MEASUREMENT_WINDOW_US = 50000;
constexpr float SPEED_FILTER_ALPHA = 0.60f;
constexpr float LOW_SPEED_FILTER_ALPHA = 0.60f;
constexpr float ACCELERATION_FILTER_ALPHA = 0.30f;
constexpr float SOFT_STOP_SPEED_THRESHOLD_MMS = 5.0f;
constexpr float SOFT_STOP_DECELERATION_MMSS = 200.0f;
constexpr float HOLD_POSITION_KP = 0.8f;
constexpr float HOLD_POSITION_KI = 0.2f;
constexpr float HOLD_POSITION_KD = 0.1f;

// ==========================================
// ACCELERATION SETTINGS
// ==========================================
constexpr auto DEFAULT_ACCELERATION = 500; // mm/s^2

// ==========================================
// PID AUTOTUNE PARAMETERS
// ==========================================
constexpr auto PID_AT_RELAY_AMPLITUDE = 20;
constexpr auto PID_AT_TARGET_SPEED = 250;
constexpr float PID_AT_INITIAL_BASELINE_DC = 116.0f;
constexpr auto PID_AT_MIN_CYCLES = 6;
constexpr auto PID_AT_MAX_DISTANCE_MM = 4000;
constexpr auto PID_AT_MAX_TIME_US = 30000000;
constexpr float PID_AT_HYSTERESIS_MMS = 8.0f;
constexpr int PID_AT_WARMUP_CROSSINGS = 4;
constexpr float PID_AT_MAX_PERIOD_VARIATION = 0.25f;
constexpr float PID_AT_MIN_SPEED_AMPLITUDE = 12.0f;
constexpr float PID_AT_MAX_CENTER_ERROR_MMS = 12.0f;
constexpr float PID_AT_MAX_AMPLITUDE_ASYMMETRY = 0.35f;
// Abort after this time if a symmetric, unsaturated relay test cannot start.
constexpr unsigned long PID_AT_ACCEL_TIMEOUT_US = 8000000;
constexpr unsigned long PID_AT_BASELINE_SETTLE_US = 3000000;
constexpr unsigned long PID_AT_BASELINE_SAMPLE_START_US = 1500000;
constexpr float PID_AT_MAX_BASELINE_SPEED_VARIATION = 0.15f;
// Safety net: abort if a forced relay start happens at a near-zero speed,
// because tuning a stalled robot would produce meaningless gains.
constexpr float PID_AT_MIN_RELAY_SPEED_MMS = 40.0f;

// ==========================================
// SENSOR UPDATE RATES
// ==========================================
constexpr auto STATUS_PRINT_INTERVAL_US = 200000; // Print status every 200ms

// ==========================================
// STALL DETECTION
// ==========================================
constexpr auto STALL_SPEED_THRESHOLD_MMS = 1.0f; // Trigger stall if speed < 1.0 mm/s while demanding high torque
constexpr auto STALL_DC_THRESHOLD = 0.99; // Trigger at 99% of max DC
constexpr unsigned long STALL_DETECTION_WINDOW_US = 100000;
// The fast detector above catches a hard stall only after the controller has
// reached virtually maximum duty. Also stop when a real motion command makes
// less than 5 mm of encoder progress in one second, regardless of duty. Log552
// was still moving (8.3 mm, measured 13.5 mm/s) when the former 10 mm gate
// stopped it. Five millimetres is over 40 encoder counts; stationary/wrong-way
// motion still stops after the same second, without increasing motor force. Both
// target and ramped profile must be active, so acceleration startup, planned
// braking, perception holds, and position holding do not arm this watchdog.
constexpr float STALL_COMMAND_MIN_SPEED_MMS = 80.0f;
constexpr float STALL_NO_PROGRESS_MIN_DISTANCE_MM = 5.0f;
constexpr unsigned long STALL_NO_PROGRESS_WINDOW_US = 1000000UL;
constexpr float HOLD_MAX_DC = 110.0f;
constexpr float HOLD_OVERLOAD_THRESHOLD = 0.95f;
constexpr unsigned long HOLD_OVERLOAD_WINDOW_US = 2000000;

// ==========================================
// ENABLE INTERRUPT DEBOUNCE
// ==========================================
constexpr auto ENABLE_SWITCH_POLL_INTERVAL_US = 50000; // 50ms polling interval
constexpr auto ENABLE_DEBOUNCE_TIME_US = 100000; // 100ms debounce

// ==========================================
// SENSOR READING MODES
// ==========================================
#define TOF_DISTANCE_MODE VL53L4CX_DISTANCEMODE_MEDIUM
constexpr auto TOF_I2C_CLOCK = 400000; // 400kHz I2C clock (standard for VL53L4CX)
constexpr auto TOF_TIMING_BUDGET_US = 30000UL; // Normal 30ms budget; explicitly applied during sensor initialization
// GetMeasurementDataReady() itself is an I2C transaction. Polling both 30 ms
// sensors on every sub-millisecond control iteration wastes bus and CPU time;
// 1 ms polling retains at most 1 ms of fresh-sample service latency.
constexpr auto TOF_READY_POLL_INTERVAL_US = 1000UL;
constexpr auto TOF_MAX_RELIABLE_DISTANCE_MM = 600.0f; // Max distance for reliable wall detection (mm)
// The rear position deliberately reuses the previously damaged Adafruit
// module. Physical black-wall testing found it accurate only through about
// 370 mm, so M4 must reject longer control distances even if hardware status
// and signal-quality checks pass.
constexpr auto REAR_TOF_MAX_RELIABLE_DISTANCE_MM = 370.0f;
constexpr auto TOF_MAX_LONG_DISTANCE_MM = 4000.0f; // Max distance for long-range discovery (mm)
constexpr auto TOF_OUT_OF_RANGE_MM = 9999.0f; // Value returned when no object is detected or beyond reliable range (mm)
constexpr auto TOF_MAX_DELTA_MM = 100.0f; // Max change allowed between consecutive readings (mm)

// ==========================================
// CALIBRATION AND POSITION ESTIMATION
// ==========================================

// Physical axle-to-axle wheelbase (mm).
// Used for the measured parking footprint and documentation. The kinematic model
// uses WHEELBASE_MM = 127 mm (Ackermann::WHEELBASE_MM in ackermann_kinematics.h)
// because the pin-slot joint geometry shifts the effective turning centre.
constexpr float PHYSICAL_WHEELBASE_MM = 98.0f;

constexpr auto CAL_SPEED_MMS = 250.0f;
constexpr unsigned long CAL_TURN_SERVO_SETTLE_MS = 600;
constexpr unsigned long CAL_TURN_STOP_SETTLE_MS = 1000;
constexpr unsigned long CAL_TURN_TIMEOUT_MS = 30000;
constexpr int CAL_TURN_MAX_RETRIES = 2;
constexpr float CAL_TURN_MIN_DISTANCE_MM = 50.0f;
constexpr float CAL_TURN_MIN_RADIUS_MM = 50.0f;
constexpr float CAL_TURN_MAX_RADIUS_MM = 5000.0f;
constexpr auto CAL_CENTER_DISTANCE_MM = 2000.0f;
constexpr auto CAL_CENTER_MAX_TIME_MS = 15000;
constexpr auto CAL_CENTER_DEBUG_INTERVAL_MS = 500;

// ==========================================
// MOTOR MIN DC CALIBRATION
// ==========================================
// Three-phase drive-verified calibration for the minimum PWM duty cycle.
// Phase 1 locates the stall threshold (encoder twitch). Phase 2 finds a
// DC that actually drives the robot (coarse steps of 5). Phase 3 fine-tunes
// the drive-verified DC (steps of 1). The final result is Phase 3's value.

// Phase 1 (stall locator): fast ramp from a base value
constexpr auto MC_P1_BASE_DC = 50;              // Starting DC (skips the definitely-stalled range)
constexpr auto MC_P1_STEP_DC = 2;               // DC increment per ramp step
constexpr auto MC_P1_STEP_MS = 50;              // Time per ramp step (ms)
constexpr auto MC_P1_TIMEOUT_MS = 2000;         // Max stall time per phase (ms)

// Phase 2 (coarse drive-find): starts at P1 threshold, steps by 5 until the
// robot actually drives (>= MC_DRIVE_MIN_MM in one window).
constexpr auto MC_P2_OFFSET_DC = 0;             // Start at P1 threshold
constexpr auto MC_P2_STEP_DC = 5;               // Coarse step per failed window
constexpr auto MC_P2_DRIVE_WINDOW_MS = 1000;    // Window to measure drive distance (ms)
constexpr auto MC_P2_TIMEOUT_MS = 10000;        // Total phase 2 time (ms)

// Phase 3 (fine drive-verify): starts a few DC below P2 result, steps by 1
// to find the exact drive-verified DC.
constexpr auto MC_P3_OFFSET_DC = 5;             // Start this many DC below P2 result
constexpr auto MC_P3_STEP_DC = 1;               // Fine step per failed window
constexpr auto MC_P3_DRIVE_WINDOW_MS = 1500;    // Window to measure drive distance (ms)
constexpr auto MC_P3_TIMEOUT_MS = 15000;        // Total phase 3 time (ms)

// Shared drive criteria and safety limits
constexpr auto MC_DRIVE_MIN_MM = 50.0f;         // Min distance per window = "really driving" (mm)
constexpr auto MC_MAX_DC = 150;                 // Hard cap on DC during calibration (below MOTOR_MAX_DC)
constexpr auto MC_MOVEMENT_THRESHOLD_MM = 1.0f; // Encoder distance that confirms movement (mm)
constexpr auto MC_SETTLE_MS = 1000;             // Settle/cooling time between phases (ms)
constexpr auto MC_MAX_PHASE_DISTANCE_MM = 100.0f;  // Per-phase distance limit (mm)
constexpr auto MC_MAX_TOTAL_DISTANCE_MM = 2000.0f; // Total distance limit across all phases (mm)

// Turn-radius polynomial: R(delta) = a0 + a1|delta| + a2|delta|^2 + a3|delta|^3
constexpr auto CAL_LEFT_A0 = 1481.4659f;
constexpr auto CAL_LEFT_A1 = -100.413338f;
constexpr auto CAL_LEFT_A2 = 2.75952291f;
constexpr auto CAL_LEFT_A3 = -0.02698299f;
constexpr auto CAL_RIGHT_A0 = 1422.9576f;
constexpr auto CAL_RIGHT_A1 = -100.615837f;
constexpr auto CAL_RIGHT_A2 = 2.91633201f;
constexpr auto CAL_RIGHT_A3 = -0.02982690f;
constexpr auto CAL_LEFT_K = 1.3101f;
constexpr auto CAL_RIGHT_K = 1.2688f;

constexpr auto POSITION_PRINT_INTERVAL_US = 500000;

// ==========================================
// ENABLE/DISABLE FLAGS MESSAGES
// ==========================================
constexpr auto EN_STATE_TRUE_MSG = "enable start";
constexpr auto EN_STATE_FALSE_MSG = "enable stop";

// ==========================================
// OBSTACLE AVOIDANCE
// ==========================================

// Confirmed competition projection. The chassis remains unchanged: 125 mm in
// front of the rear axle and 40 mm behind it, for 165 mm overall.
constexpr auto OBSTACLE_FINAL_ROBOT_LENGTH_MM = 165.0f;
constexpr auto OBSTACLE_PARKING_LENGTH_FACTOR = 1.5f;
constexpr auto OBSTACLE_PARKING_WIDTH_MM = 200.0f;
static_assert(
    OBSTACLE_FINAL_ROBOT_LENGTH_MM > 0.0f,
    "Robot length must be positive");
static_assert(
    OBSTACLE_PARKING_LENGTH_FACTOR > 1.0f,
    "Parking length factor must leave space beyond the robot length");

// Prototype-only multi-point exit. The former forward-first two-arc exit hit
// the front parking marker in the proportional gap and must not be restored.
// These values come from the current 165 mm footprint model and must be
// revalidated after any chassis, wheel-envelope, or steering change.
constexpr auto OBSTACLE_PARKING_EXIT_STEERING = 50;
// Logs 253/254 showed that the full-lock final arc can leave little clearance
// at a pink limit. Use the same larger-radius logical steering magnitude in
// both directions. This remains an offset from SERVO_CENTER, so recalibrating
// the servo zero preserves the mirrored +/- geometry.
constexpr auto OBSTACLE_PARKING_EXIT_FINAL_STEERING = 45;
constexpr auto OBSTACLE_PARKING_EXIT_SPEED = 106;
constexpr auto OBSTACLE_PARKING_EXIT_LONG_ARC_SPEED = 138;
constexpr auto OBSTACLE_PARKING_EXIT_SHORT_END_SPEED = 80;
constexpr auto OBSTACLE_PARKING_EXIT_LONG_END_SPEED = 100;
constexpr auto OBSTACLE_PARKING_EXIT_STEER_SETTLE_MS = 200;
constexpr auto OBSTACLE_PARKING_EXIT_HOLD_BRAKE_MS = 150;
constexpr auto OBSTACLE_PARKING_EXIT_SEGMENT_COUNT = 5;

// The staged-exit limit is selected in the mode panel above.
static_assert(
    OBSTACLE_PARKING_EXIT_TEST_SEGMENT_LIMIT >= 1 &&
        OBSTACLE_PARKING_EXIT_TEST_SEGMENT_LIMIT <=
            OBSTACLE_PARKING_EXIT_SEGMENT_COUNT,
    "Parking exit segment limit must select one or more valid segments");
static_assert(
    OBSTACLE_PARKING_EXIT_FINAL_STEERING > 0 &&
        OBSTACLE_PARKING_EXIT_FINAL_STEERING <
            OBSTACLE_PARKING_EXIT_STEERING,
    "Final parking arcs must be symmetric and wider than full lock");

constexpr auto OBSTACLE_PARKING_EXIT_PROTOTYPE_LENGTH_MM = 165.0f;
constexpr auto OBSTACLE_PARKING_EXIT_PROTOTYPE_FRONT_MM = 125.0f;
constexpr auto OBSTACLE_PARKING_EXIT_PROTOTYPE_REAR_MM = 40.0f;
constexpr auto OBSTACLE_PARKING_EXIT_PROTOTYPE_WIDTH_MM = 135.0f;
constexpr auto OBSTACLE_PARKING_EXIT_PROTOTYPE_GAP_MM = 247.5f;
constexpr auto OBSTACLE_PARKING_EXIT_START_REAR_CLEARANCE_MM = 50.0f;

// Rear-ToF geometry for the parked pose. The enable/test switches are in the
// mode-selection panel above; sensor position is measured from the rear axle.
constexpr auto OBSTACLE_REAR_TOF_BEHIND_AXLE_MM = 25.0f;
constexpr auto OBSTACLE_PARKING_REAR_TOF_TARGET_CLEARANCE_MM = 50.0f;
constexpr auto OBSTACLE_PARKING_REAR_TOF_TOLERANCE_MM = 2.0f;
constexpr auto OBSTACLE_PARKING_REAR_TOF_FINAL_TOLERANCE_MM = 5.0f;
// After one bounded correction, a confirmed stationary range in this window
// is a precise usable pose even if drivetrain take-up missed the ideal target.
// Continue from that measured coordinate instead of wasting time chasing it.
constexpr auto OBSTACLE_PARKING_REAR_TOF_USABLE_MIN_RANGE_MM = 60.0f;
constexpr auto OBSTACLE_PARKING_REAR_TOF_USABLE_MAX_RANGE_MM = 70.0f;
// Preserve the canonical 65 mm verification target, but stop a one-shot
// correction 3 mm toward the rear marker. Log 221 overshot to 70.7 mm; a
// reverse retry would restore the unsafe bidirectional chasing rejected by
// logs 142/143. The 47 mm nominal rear-clearance result passes all 16 swept-
// envelope tolerance cases and remains inside the existing final gate.
constexpr auto OBSTACLE_PARKING_REAR_TOF_APPROACH_BIAS_MM = 0.0f;
constexpr auto OBSTACLE_PARKING_REAR_TOF_SAMPLE_SPAN_MM = 4.0f;
constexpr auto OBSTACLE_PARKING_REAR_TOF_MOTION_AGREEMENT_MM = 8.0f;
// 60 mm/s is well above the ~45 mm/s stall region at 7V and low enough to
// stop within 1-2 mm of target at this voltage. The micro-correction inherits
// the same speed for consistency.
constexpr auto OBSTACLE_PARKING_REAR_TOF_SPEED_MM_S = 60;
constexpr auto OBSTACLE_PARKING_REAR_TOF_MAX_TRAVEL_MM = 55.0f;
constexpr auto OBSTACLE_PARKING_REAR_TOF_MAX_MICRO_CORRECTION_MM = 15.0f;
// Do not add encoder allowance to the planned correction. Logs 274-275 showed
// that the former 20 mm allowance directly produced unsafe overshoot.
constexpr auto OBSTACLE_PARKING_REAR_TOF_DRIVE_ALLOWANCE_MM = 0.0f;
// 200 ms initial settle lets the rear ToF reacquire the magenta piece cleanly.
constexpr auto OBSTACLE_PARKING_REAR_TOF_SETTLE_MS = 200UL;
// 500 ms post-move settle + 2 discard frames. Log db37588 was the last proven
// reliable config; these match that value. 200 ms was too short at 7V.
constexpr auto OBSTACLE_PARKING_REAR_TOF_POST_MOVE_SETTLE_MS = 500UL;
constexpr auto OBSTACLE_PARKING_REAR_TOF_CONFIRM_FRAMES = 3;
constexpr auto OBSTACLE_PARKING_REAR_TOF_POST_MOVE_DISCARD_FRAMES = 2;
// The robot remains stopped throughout acquisition. One second was rejected by
// log 182 after a transient run of out-of-range frames terminated an otherwise
// valid parked start. Allow the rear sensor time to reacquire the magenta piece.
constexpr auto OBSTACLE_PARKING_REAR_TOF_TIMEOUT_MS = 3000UL;
constexpr auto OBSTACLE_PARKING_REAR_TOF_SENSOR_TO_BODY_MM =
    OBSTACLE_PARKING_EXIT_PROTOTYPE_REAR_MM -
    OBSTACLE_REAR_TOF_BEHIND_AXLE_MM;
constexpr auto OBSTACLE_PARKING_REAR_TOF_TARGET_RANGE_MM =
    OBSTACLE_PARKING_REAR_TOF_TARGET_CLEARANCE_MM +
    OBSTACLE_PARKING_REAR_TOF_SENSOR_TO_BODY_MM;
constexpr auto OBSTACLE_PARKING_REAR_TOF_FORWARD_APPROACH_RANGE_MM =
    OBSTACLE_PARKING_REAR_TOF_TARGET_RANGE_MM -
    OBSTACLE_PARKING_REAR_TOF_APPROACH_BIAS_MM;
constexpr auto OBSTACLE_PARKING_REAR_TOF_REVERSE_APPROACH_RANGE_MM =
    OBSTACLE_PARKING_REAR_TOF_TARGET_RANGE_MM +
    OBSTACLE_PARKING_REAR_TOF_APPROACH_BIAS_MM;
static_assert(
    OBSTACLE_REAR_TOF_BEHIND_AXLE_MM >= 0.0f &&
        OBSTACLE_REAR_TOF_BEHIND_AXLE_MM <=
            OBSTACLE_PARKING_EXIT_PROTOTYPE_REAR_MM,
    "Rear ToF must be between the rear axle and current rearmost body point");
static_assert(
    OBSTACLE_PARKING_REAR_TOF_APPROACH_BIAS_MM >= 0.0f &&
        OBSTACLE_PARKING_REAR_TOF_APPROACH_BIAS_MM <=
            OBSTACLE_PARKING_REAR_TOF_FINAL_TOLERANCE_MM &&
        OBSTACLE_PARKING_REAR_TOF_FORWARD_APPROACH_RANGE_MM > 0.0f,
    "Rear-ToF approach bias must remain inside the verified final range");
static_assert(
    OBSTACLE_PARKING_REAR_TOF_TARGET_CLEARANCE_MM > 0.0f &&
        OBSTACLE_PARKING_REAR_TOF_TARGET_CLEARANCE_MM <
            OBSTACLE_PARKING_EXIT_PROTOTYPE_GAP_MM -
                OBSTACLE_PARKING_EXIT_PROTOTYPE_LENGTH_MM,
    "Rear-ToF target must leave positive clearance at both parking limits");
constexpr auto OBSTACLE_PARKING_EXIT_FINAL_ALIGN_MIN_MM = 120.0f;
// Five extra millimetres in the preceding away arc require about five more
// millimetres in this gyro-terminated return arc. Together they move the
// aligned exit pose about 10 mm farther past the pink parking-piece ends.
constexpr auto OBSTACLE_PARKING_EXIT_FINAL_ALIGN_MODEL_MM = 175.0f;
// The extra away reserve must still permit alignment with the tested 0.8
// return-curvature factor. Normal exits end on the existing gyro gate;
// the per-step swept footprint guard remains authoritative throughout.
constexpr auto OBSTACLE_PARKING_EXIT_FINAL_ALIGN_MAX_MM = 240.0f;
constexpr auto OBSTACLE_PARKING_EXIT_FINAL_HEADING_TOLERANCE_DEG = 2.0f;
// The side ToF must see the outer wall after rear positioning. A much shorter
// return can be the nearby pink limit; accepting it as the wall corrupts the
// initial field Y even though the rear ToF has positioned X correctly. This
// interval covers approximately +/-20 mm lateral placement about the nominal
// 102.5 mm wall-to-sensor range, plus measurement allowance.
constexpr auto OBSTACLE_PARKING_START_WALL_RANGE_MIN_MM = 80.0f;
constexpr auto OBSTACLE_PARKING_START_WALL_RANGE_MAX_MM = 130.0f;
constexpr unsigned long OBSTACLE_PARKING_START_WALL_MAX_AGE_MS = 250UL;
// A short side-ToF return after alignment is expected to be the exact 200 mm
// open end of the adjacent magenta parking piece, not the more distant outer
// field wall. Both mirrored exits have validated this geometry. Apply it only
// when the estimated sensor beam lies over the expected magenta piece;
// the tolerance matches the measured parking-piece placement accuracy.
constexpr auto OBSTACLE_PARKING_EXIT_TOF_REFERENCE_MAX_MM = 180.0f;
static_assert(
    OBSTACLE_PARKING_START_WALL_RANGE_MIN_MM > 0.0f &&
        OBSTACLE_PARKING_START_WALL_RANGE_MAX_MM <
            OBSTACLE_PARKING_EXIT_TOF_REFERENCE_MAX_MM,
    "Parking start wall range must be plausible and within side-ToF limit");
constexpr auto OBSTACLE_PARKING_EXIT_BEAM_X_TOLERANCE_MM = 5.0f;
// ST documents an approximately 22-degree detection volume at a 100 mm
// target (18 degrees at 1000 mm). Parking-end references are only 40-70 mm
// away, so use the documented near-target value for the horizontal footprint.
constexpr auto OBSTACLE_PARKING_EXIT_TOF_DETECTION_FOV_DEG = 22.0f;
static_assert(
    OBSTACLE_PARKING_EXIT_TOF_DETECTION_FOV_DEG > 0.0f &&
        OBSTACLE_PARKING_EXIT_TOF_DETECTION_FOV_DEG < 90.0f,
    "Parking-exit ToF detection FoV must be a plausible full angle");
// After the five manoeuvre segments, reverse under gyro heading control even
// if the side ToF initially sees only the distant outer wall. Pass the first
// magenta limit, cross the parking gap quickly, then slow while passing the
// second limit. Its far edge is the stable longitudinal field reference.
constexpr auto OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_APPROACH_SPEED = 100;
constexpr auto OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_SPEED = 60;
constexpr unsigned long OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_SETTLE_MS = 100UL;
constexpr int8_t OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_DIRECTION = -1;
// Log 307 acquired the second marker but reached the old bound before three
// far-edge wall frames arrived. Allow one additional short sensing interval.
constexpr auto OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_MAX_MM = 430.0f;
constexpr auto OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_HEADING_KP = 5.0f;
constexpr auto OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_HEADING_KI = 2.5f;
constexpr auto OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_INTEGRAL_LIMIT_DEG_S =
    5.0f;
constexpr auto OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_MAX_STEERING_DEG = 30.0f;
constexpr auto OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_HEADING_ABORT_DEG = 8.0f;
constexpr auto OBSTACLE_PARKING_EXIT_FIRST_MARKER_SKIP_CONFIRM_MM = 100.0f;
constexpr auto OBSTACLE_PARKING_EXIT_WALL_REFERENCE_MIN_MM = 190.0f;
constexpr auto OBSTACLE_PARKING_EXIT_WALL_REFERENCE_MAX_MM = 400.0f;
constexpr auto OBSTACLE_PARKING_EXIT_WALL_CONFIRM_FRAMES = 3;
constexpr auto OBSTACLE_PARKING_EXIT_MARKER_CONFIRM_FRAMES = 2;
constexpr auto OBSTACLE_PARKING_EXIT_MARKER_RANGE_MARGIN_MM = 50.0f;
constexpr auto OBSTACLE_PARKING_EXIT_WALL_RANGE_RESIDUAL_MM = 25.0f;
// CCW exits at 7V exit with ~40 mm x-error (logs 289/291/292); accept up to 50 mm.
constexpr auto OBSTACLE_PARKING_EXIT_MAX_X_CORRECTION_MM = 50.0f;
constexpr auto OBSTACLE_PARKING_EXIT_MAX_Y_CORRECTION_MM = 25.0f;
static_assert(
    OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_DIRECTION == -1 ||
        OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_DIRECTION == 1,
    "Parking-edge localization direction must be reverse or forward");
static_assert(
    OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_APPROACH_SPEED >=
            OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_SPEED &&
        OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_APPROACH_SPEED <= 100 &&
        OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_MAX_MM >
        OBSTACLE_PARKING_EXIT_PROTOTYPE_GAP_MM &&
        OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_HEADING_KP > 0.0f &&
        OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_HEADING_KI >= 0.0f &&
        OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_INTEGRAL_LIMIT_DEG_S > 0.0f &&
        OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_MAX_STEERING_DEG > 0.0f &&
        OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_MAX_STEERING_DEG <
            OBSTACLE_PARKING_EXIT_STEERING &&
        OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_HEADING_ABORT_DEG > 0.0f &&
        OBSTACLE_PARKING_EXIT_FIRST_MARKER_SKIP_CONFIRM_MM > 0.0f &&
        OBSTACLE_PARKING_EXIT_FIRST_MARKER_SKIP_CONFIRM_MM <
            OBSTACLE_PARKING_EXIT_PROTOTYPE_GAP_MM &&
        OBSTACLE_PARKING_EXIT_MARKER_CONFIRM_FRAMES >= 2,
    "Second-marker localization must remain fast, bounded, and confirmed");

// Pure-Pursuit discovery movement after the reverse edge reference.
// The parking section's outer-row seats are known empty by rule; this path
// rotates the forward camera toward the first upcoming inner-row seat. The
// fixed parking position is asymmetric along the straight, so the two travel
// directions use different field-x positions before the mirrored scan arc.
constexpr auto OBSTACLE_PARKING_ENTRY_CCW_ARC_START_X_MM = 60.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_CW_ARC_START_X_MM = 520.0f;
// Legacy O3 / CHECK_ALL: continue the CCW gyro-held localization reverse to
// the old scan-arc start. Official O uses the shorter reference below.
constexpr auto OBSTACLE_PARKING_ENTRY_CCW_LOCALIZE_CONTINUE_MM = 70.0f;
// A 40 mm arc left the official green inner pillar clipped near image x=11
// in repeated CCW runs; acquisition is calibrated only from x=30. The extra
// 15 mm at the measured radius rotates the camera about 7.9 degrees farther
// while retaining the same settled full-lock controller.
constexpr auto OBSTACLE_PARKING_ENTRY_SCAN_ARC_MM = 55.0f;
// OFFICIAL O, CW start only: observe the middle from the measured exit pose,
// then look back at the right inner place without crossing its x=500 line.
// O3 / CHECK_ALL retains its established localization and scan.
constexpr bool OBSTACLE_PARKING_CW_SHORT_START_ENABLED = true;
// Measured-pose short start: allow small brake settling after the 2-degree
// alignment target. Swept scan/connector checks still use the actual pose.
// This does NOT relax the separate 2-degree ToF reference correction gate.
constexpr float OBSTACLE_PARKING_CW_SHORT_START_HEADING_TOLERANCE_DEG = 5.0f;
// OFFICIAL O, CCW: only the right/front place is ahead after unparking.
// Stop at the second-edge reference without the legacy extra 70 mm reverse;
// observe that front place with the existing 55 mm arc. The middle and left
// places stay behind the complete body and are checked on the later approach.
constexpr bool OBSTACLE_PARKING_CCW_SHORT_START_ENABLED = true;
// Official CCW: reference the FIRST pink piece's exit edge, then reverse only
// far enough to observe/pass the front start place. Missing/ambiguous first
// edge retains the established second-edge fallback. O3 retains that fallback.
constexpr bool OBSTACLE_PARKING_CCW_FIRST_EDGE_REFERENCE_ENABLED = true;
// Permit up to80mm more straight reverse before the observation arc. Select
// the deepest swept-safe target for the measured Y/heading; low poses near
// the movable pink piece retain the established350mm fallback.
// The 84 mm observation arc is shortened only when a complete swept preflight
// requires it (including the measured 509 localized pose and braking reserve).
constexpr float OBSTACLE_PARKING_CCW_FIRST_EDGE_ENTRY_X_MM = 350.0f;
constexpr float OBSTACLE_PARKING_CCW_FIRST_EDGE_MIN_ENTRY_X_MM = 270.0f;
constexpr float OBSTACLE_PARKING_CCW_FIRST_EDGE_SCAN_ARC_MM = 84.0f;
constexpr auto OBSTACLE_PARKING_CCW_LOCALIZE_CONTINUE_MM = 0.0f;
constexpr auto OBSTACLE_PARKING_CW_SCAN_ARC_MM = 65.0f;
constexpr auto OBSTACLE_PARKING_CW_SCOUT_ARC_MM = 130.0f;
// The following CW-named connector parameters are intentionally shared by
// BOTH official short starts. Names are retained; scan/scout lengths above
// still select their own direction. Every connector shape keeps swept checks.
constexpr auto OBSTACLE_PARKING_CW_CONNECTOR_MIN_FORWARD_MM = 100.0f;
// The short scan can join 50 mm before the middle pillar. Acceptance still
// requires the complete body/steering rollout; this is only a search bound.
constexpr auto OBSTACLE_PARKING_CW_CONNECTOR_MIN_BEFORE_PILLAR_MM = 50.0f;
// Short connector Hermite tangents: gentler initial turn than the long-start
// 1.25/1.5 shape. The outgoing tangent follows the displaced live route.
constexpr auto OBSTACLE_PARKING_CW_CONNECTOR_START_TANGENT_SCALE = 0.65f;
constexpr auto OBSTACLE_PARKING_CW_CONNECTOR_END_TANGENT_SCALE = 1.25f;
// Activate the stored right-place bypass only on the later normal approach.
constexpr auto OBSTACLE_PARKING_CW_STORED_SEAT_APPROACH_MM = 800.0f;
// Same normal-route release distance for BOTH CCW behind places; recording
// their colours never moves the initial connector toward those passed places.
constexpr auto OBSTACLE_PARKING_CCW_STORED_SEAT_APPROACH_MM = 800.0f;
static_assert(OBSTACLE_PARKING_CCW_LOCALIZE_CONTINUE_MM >= 0 &&
              OBSTACLE_PARKING_CCW_LOCALIZE_CONTINUE_MM <
                  OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_MAX_MM,
              "Official CCW localization continuation must remain bounded");
static_assert(OBSTACLE_PARKING_CW_SCAN_ARC_MM > 0 &&
              OBSTACLE_PARKING_CW_SCOUT_ARC_MM > 0 &&
              OBSTACLE_PARKING_CW_SCAN_ARC_MM +
                  OBSTACLE_PARKING_CW_SCOUT_ARC_MM <= 200,
              "CW short start scan/scout must stay in the checked envelope");
// This is the measured full-lock rear-axle radius. The entry controller stops
// at the arc start, settles the steering at full lock, and then traverses the
// modeled arc so servo lag cannot erase this short heading change.
constexpr auto OBSTACLE_PARKING_ENTRY_SCAN_RADIUS_MM = 109.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_SPEED_MM_S = 60.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_STRAIGHT_SPEED_MM_S = 80.0f;
// Hold the localized heading on the long reverse approach beside the parking
// barrier. Reverse steering has the opposite yaw response from forward.
constexpr auto OBSTACLE_PARKING_ENTRY_STRAIGHT_HEADING_KP = 3.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_STRAIGHT_HEADING_FILTER_ALPHA = 0.20f;
constexpr auto OBSTACLE_PARKING_ENTRY_STRAIGHT_FEEDFORWARD_DEG = 8.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_STRAIGHT_FEEDFORWARD_FADE_MM = 40.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_STRAIGHT_CORRECTION_START_DEG = 0.4f;
constexpr auto OBSTACLE_PARKING_ENTRY_STRAIGHT_MAX_STEERING_DEG = 12.0f;
constexpr unsigned long OBSTACLE_PARKING_ENTRY_STRAIGHT_STEER_SETTLE_MS = 100UL;
constexpr auto OBSTACLE_PARKING_ENTRY_STRAIGHT_HEADING_ABORT_DEG = 2.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_FINISH_TOLERANCE_MM = 18.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_FINISH_HEADING_DEG = 5.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_MAX_OVERRUN_MM = 20.0f;
// Log 310 reached the scan pose but timed out unresolved. Allow several more
// stationary camera frames without changing the scan geometry.
constexpr unsigned long OBSTACLE_PARKING_ENTRY_OBSERVE_MS = 1600UL;
// Extend the settled reverse scan arc to aim at the preceding station, use
// normal lap-1 seat voting there, and retrace the arc before joining the route.
// Offline replay of logs 364/365/369 left a 75 mm CCW scout at 27.7--29.6
// degrees, still outside the validated 26.4-degree clear-evidence window.
// At 85 mm those same poses are 19.0--20.9 degrees with positive swept wall
// and legal-pillar clearance; CW log poses also remain inside the window.
constexpr auto OBSTACLE_PARKING_ENTRY_SCOUT_ARC_MM = 85.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_SCOUT_SPEED_MM_S = 60.0f;
constexpr float OBSTACLE_PARKING_START_ARC_CRUISE_MM_S = 115.0f;
constexpr float OBSTACLE_PARKING_CW_SCOUT_CRUISE_MM_S = 145.0f;
constexpr float OBSTACLE_CORNER_VIEW_ARC_CRUISE_MM_S = 145.0f;
constexpr unsigned long OBSTACLE_PARKING_ENTRY_SCOUT_MIN_OBSERVE_MS = 400UL;
constexpr unsigned long OBSTACLE_PARKING_ENTRY_SCOUT_OBSERVE_MS = 1600UL;
constexpr unsigned long OBSTACLE_PARKING_ENTRY_SCOUT_BRAKE_MS = 150UL;
// After the stationary scan, approach the already-built lap path at lap-1
// speed. The path's curvature profile may still command less. Keep parking-
// piece ToF returns out of wall correction until the robot joins the baseline.
constexpr auto OBSTACLE_PARKING_ENTRY_JOIN_SPEED_MM_S = 175.0f;
// Green seat 5 was contacted while joining in log 302. Preserve the proven red
// join speed, but track the green avoidance bend without cutting its corner.
constexpr auto OBSTACLE_PARKING_ENTRY_GREEN_JOIN_SPEED_MM_S = 100.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_GREEN_JOIN_LOOKAHEAD_SCALE = 0.55f;
constexpr auto OBSTACLE_PARKING_ENTRY_JOIN_CROSS_TRACK_MM = 60.0f;
// Log 314 reached 34 mm cross-track and 12.3 degrees while safely following
// the obstacle-aware path. Hand normal Pure Pursuit control over at 15 degrees;
// it will continue converging without an unnecessary recovery-limit stop.
constexpr auto OBSTACLE_PARKING_ENTRY_JOIN_HEADING_DEG = 15.0f;
// Logs 298-300 completed joins within 250-387 mm. In log 301 the join remained
// active for 716.9 mm and the user reported contact with the green block.
// Reject gross starts and stop abnormal joins before they can continue that far.
constexpr auto OBSTACLE_PARKING_ENTRY_JOIN_MAX_START_ERROR_MM = 350.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_JOIN_MAX_TRAVEL_MM = 450.0f;
// Once lateral capture is achieved, continue on the obstacle-aware Pure
// Pursuit curve at low speed. Direct gyro steering ignored that curve and hit
// the red pillar in log 311.
constexpr auto OBSTACLE_PARKING_ENTRY_RECOVERY_SPEED_MM_S = 80.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_RECOVERY_MAX_TRAVEL_MM = 500.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_CONNECTOR_MAX_WAYPOINTS = 64;
constexpr auto OBSTACLE_PARKING_ENTRY_CONNECTOR_SAMPLE_MM = 25.0f;
// Select a route point by its spatial relationship to the measured parking
// pose. With a pillar, retain enough of its displaced approach; without one,
// approximate the intersection of the current heading ray and sampled route.
constexpr auto OBSTACLE_PARKING_ENTRY_CONNECTOR_MIN_FORWARD_MM = 350.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_CONNECTOR_MAX_FORWARD_MM = 800.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_CONNECTOR_MIN_BEFORE_PILLAR_MM = 150.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_CONNECTOR_MAX_BEFORE_PILLAR_MM = 500.0f;
// The merge is an S-transition: preserve the departure tangent and give the
// route-end tangent enough length to finish the lateral shift gradually.
constexpr auto OBSTACLE_PARKING_ENTRY_CONNECTOR_START_TANGENT_SCALE = 1.25f;
constexpr auto OBSTACLE_PARKING_ENTRY_CONNECTOR_END_TANGENT_SCALE = 1.50f;
constexpr auto OBSTACLE_PARKING_ENTRY_CONNECTOR_START_TANGENT_MAX_MM = 800.0f;
constexpr auto OBSTACLE_PARKING_ENTRY_CONNECTOR_END_TANGENT_MAX_MM = 1000.0f;
static_assert(
    OBSTACLE_PARKING_ENTRY_JOIN_SPEED_MM_S > 0.0f &&
        OBSTACLE_PARKING_ENTRY_JOIN_SPEED_MM_S <= 175.0f,
    "Parking-entry join speed must not exceed lap-1 speed");
static_assert(
    OBSTACLE_PARKING_ENTRY_GREEN_JOIN_SPEED_MM_S > 0.0f &&
        OBSTACLE_PARKING_ENTRY_GREEN_JOIN_SPEED_MM_S <=
            OBSTACLE_PARKING_ENTRY_JOIN_SPEED_MM_S &&
        OBSTACLE_PARKING_ENTRY_GREEN_JOIN_LOOKAHEAD_SCALE > 0.0f &&
        OBSTACLE_PARKING_ENTRY_GREEN_JOIN_LOOKAHEAD_SCALE < 1.0f,
    "Green parking-entry join must be slower with shorter lookahead");
static_assert(
    OBSTACLE_PARKING_ENTRY_JOIN_CROSS_TRACK_MM > 0.0f &&
        OBSTACLE_PARKING_ENTRY_JOIN_HEADING_DEG > 0.0f &&
        OBSTACLE_PARKING_ENTRY_JOIN_HEADING_DEG < 90.0f &&
        OBSTACLE_PARKING_ENTRY_JOIN_MAX_START_ERROR_MM >
            OBSTACLE_PARKING_ENTRY_JOIN_CROSS_TRACK_MM &&
        OBSTACLE_PARKING_ENTRY_JOIN_MAX_TRAVEL_MM >
            OBSTACLE_PARKING_ENTRY_JOIN_MAX_START_ERROR_MM,
    "Parking-entry join gates must permit convergence before travel abort");
static_assert(
    OBSTACLE_PARKING_ENTRY_RECOVERY_SPEED_MM_S > 0.0f &&
        OBSTACLE_PARKING_ENTRY_RECOVERY_SPEED_MM_S <=
            OBSTACLE_PARKING_ENTRY_GREEN_JOIN_SPEED_MM_S &&
        OBSTACLE_PARKING_ENTRY_RECOVERY_MAX_TRAVEL_MM > 0.0f,
    "Parking-entry recovery must remain slow and bounded");
static_assert(
    OBSTACLE_PARKING_ENTRY_SCOUT_ARC_MM > 0.0f &&
        OBSTACLE_PARKING_ENTRY_SCOUT_ARC_MM <= 100.0f &&
        OBSTACLE_PARKING_ENTRY_SCOUT_SPEED_MM_S > 0.0f &&
        OBSTACLE_PARKING_ENTRY_SCOUT_SPEED_MM_S <=
            OBSTACLE_PARKING_ENTRY_SPEED_MM_S &&
        OBSTACLE_PARKING_ENTRY_SCOUT_MIN_OBSERVE_MS > 0UL &&
        OBSTACLE_PARKING_ENTRY_SCOUT_MIN_OBSERVE_MS <
            OBSTACLE_PARKING_ENTRY_SCOUT_OBSERVE_MS &&
        OBSTACLE_PARKING_ENTRY_SCOUT_OBSERVE_MS > 0UL &&
        OBSTACLE_PARKING_ENTRY_SCOUT_BRAKE_MS > 0UL,
    "Parking-entry scout must remain short, slow, and bounded");
static_assert(
    OBSTACLE_PARKING_ENTRY_CONNECTOR_MAX_WAYPOINTS >= 8 &&
        OBSTACLE_PARKING_ENTRY_CONNECTOR_SAMPLE_MM > 0.0f &&
        OBSTACLE_PARKING_ENTRY_CONNECTOR_MIN_FORWARD_MM > 0.0f &&
        OBSTACLE_PARKING_ENTRY_CONNECTOR_MAX_FORWARD_MM >
            OBSTACLE_PARKING_ENTRY_CONNECTOR_MIN_FORWARD_MM &&
        OBSTACLE_PARKING_ENTRY_CONNECTOR_MIN_BEFORE_PILLAR_MM > 0.0f &&
        OBSTACLE_PARKING_ENTRY_CONNECTOR_MAX_BEFORE_PILLAR_MM >
            OBSTACLE_PARKING_ENTRY_CONNECTOR_MIN_BEFORE_PILLAR_MM &&
        OBSTACLE_PARKING_ENTRY_CONNECTOR_START_TANGENT_SCALE > 0.0f &&
        OBSTACLE_PARKING_ENTRY_CONNECTOR_START_TANGENT_SCALE <= 1.5f &&
        OBSTACLE_PARKING_ENTRY_CONNECTOR_END_TANGENT_SCALE > 0.0f &&
        OBSTACLE_PARKING_ENTRY_CONNECTOR_END_TANGENT_SCALE <= 2.0f &&
        OBSTACLE_PARKING_ENTRY_CONNECTOR_START_TANGENT_MAX_MM >
            OBSTACLE_PARKING_ENTRY_CONNECTOR_MIN_FORWARD_MM &&
        OBSTACLE_PARKING_ENTRY_CONNECTOR_END_TANGENT_MAX_MM >=
            OBSTACLE_PARKING_ENTRY_CONNECTOR_START_TANGENT_MAX_MM,
    "Measured-pose connector geometry must be bounded");
constexpr auto OBSTACLE_PARKING_ENTRY_MAX_WAYPOINTS = 32;
static_assert(
    OBSTACLE_PARKING_ENTRY_STRAIGHT_HEADING_KP > 0.0f &&
        OBSTACLE_PARKING_ENTRY_STRAIGHT_SPEED_MM_S >=
            OBSTACLE_PARKING_ENTRY_SPEED_MM_S &&
        OBSTACLE_PARKING_ENTRY_STRAIGHT_SPEED_MM_S <= 80.0f &&
        OBSTACLE_PARKING_ENTRY_STRAIGHT_HEADING_FILTER_ALPHA > 0.0f &&
        OBSTACLE_PARKING_ENTRY_STRAIGHT_HEADING_FILTER_ALPHA <= 1.0f &&
        OBSTACLE_PARKING_ENTRY_STRAIGHT_FEEDFORWARD_DEG > 0.0f &&
        OBSTACLE_PARKING_ENTRY_STRAIGHT_FEEDFORWARD_DEG <
            OBSTACLE_PARKING_ENTRY_STRAIGHT_MAX_STEERING_DEG &&
        OBSTACLE_PARKING_ENTRY_STRAIGHT_FEEDFORWARD_FADE_MM > 0.0f &&
        OBSTACLE_PARKING_ENTRY_STRAIGHT_CORRECTION_START_DEG > 0.0f &&
        OBSTACLE_PARKING_ENTRY_STRAIGHT_MAX_STEERING_DEG > 0.0f &&
        OBSTACLE_PARKING_ENTRY_STRAIGHT_MAX_STEERING_DEG <
            OBSTACLE_PARKING_EXIT_STEERING &&
        OBSTACLE_PARKING_ENTRY_STRAIGHT_HEADING_ABORT_DEG > 0.0f,
    "Parking-entry heading hold must remain bounded below full lock");
static_assert(
    OBSTACLE_PARKING_ENTRY_CCW_LOCALIZE_CONTINUE_MM > 0.0f &&
        OBSTACLE_PARKING_ENTRY_CCW_LOCALIZE_CONTINUE_MM <
            OBSTACLE_PARKING_EXIT_EDGE_LOCALIZATION_MAX_MM,
    "CCW localization continuation must remain positive and bounded");
static_assert(
    OBSTACLE_PARKING_EXIT_FINAL_ALIGN_MIN_MM <
            OBSTACLE_PARKING_EXIT_FINAL_ALIGN_MODEL_MM &&
        OBSTACLE_PARKING_EXIT_FINAL_ALIGN_MODEL_MM <
            OBSTACLE_PARKING_EXIT_FINAL_ALIGN_MAX_MM,
    "Final parking alignment bounds must surround the modeled distance");
constexpr auto OBSTACLE_PARKING_EXIT_MIN_WALL_DIFFERENCE_MM = 80.0f;

// Calibrated route phase after the parking manoeuvre: distance from the rear
// axle at the aligned exit pose to the first centreline corner. The parking
// bay is not centred on its straight, so clockwise and counter-clockwise runs
// deliberately have separate values. Measure these on the assembled field;
// 500 mm preserves the former midpoint assumption until then.
constexpr auto OBSTACLE_PARKING_TO_FIRST_CORNER_CCW_MM = 500.0f;
constexpr auto OBSTACLE_PARKING_TO_FIRST_CORNER_CW_MM = 500.0f;

static_assert(
    OBSTACLE_FINAL_PARKING_PRACTICE_TURN_SIGN == 1 ||
        OBSTACLE_FINAL_PARKING_PRACTICE_TURN_SIGN == -1,
    "Parking-practice turn sign must be +1 (CCW) or -1 (CW)");

// Measured 2026-11-05; kinematic CAD turn radii remain separately calibrated.
constexpr auto OBSTACLE_FINAL_PARKING_REAR_OVERHANG_MM = 35.0f;
constexpr auto OBSTACLE_FINAL_PARKING_FRONT_OVERHANG_MM = PHYSICAL_WHEELBASE_MM+25.0f;
constexpr auto OBSTACLE_FINAL_PARKING_STEERED_FRONT_MM = PHYSICAL_WHEELBASE_MM+37.0f;
// User measured outside-to-outside wheels, straight ahead (2026-10-31).
constexpr auto OBSTACLE_FINAL_PARKING_STRAIGHT_WIDTH_MM = 123.0f;
constexpr auto OBSTACLE_FINAL_PARKING_STEER_FRONT_RESERVE_MM = 4.0f;
constexpr auto OBSTACLE_FINAL_PARKING_GAP_MM =
    OBSTACLE_FINAL_ROBOT_LENGTH_MM * OBSTACLE_PARKING_LENGTH_FACTOR;
constexpr auto OBSTACLE_FINAL_PARKING_LONGITUDINAL_CLEARANCE_MM =
    (OBSTACLE_FINAL_PARKING_GAP_MM -
     OBSTACLE_FINAL_ROBOT_LENGTH_MM) * 0.5f;
// Shift capture and final parked pose together toward the vehicle's rear.
// Local +X follows the parked heading, so subtraction mirrors for CW/CCW.
constexpr auto OBSTACLE_FINAL_PARKING_REARWARD_SHIFT_MM = 10.0f;
constexpr auto OBSTACLE_FINAL_PARKING_TARGET_LOCAL_X_MM =
    60.0f - OBSTACLE_FINAL_PARKING_REARWARD_SHIFT_MM;
constexpr auto OBSTACLE_FINAL_PARKING_TARGET_LOCAL_Y_MM =
    OBSTACLE_PARKING_WIDTH_MM - OBSTACLE_FINAL_PARKING_STRAIGHT_WIDTH_MM*0.5f - 10.0f;

// Capture beside the marker tips; measured wheel edge has10mm clearance.
// The adaptive planner checks the full steered contour and measured gap.
constexpr auto OBSTACLE_FINAL_PARKING_CAPTURE_LOCAL_X_MM =
    270.26f - OBSTACLE_FINAL_PARKING_REARWARD_SHIFT_MM;
// Keep 20mm straight-wheel clearance from the marker tips during alignment.
// log2: the former10mm lane left too little physical tracking reserve.
constexpr auto OBSTACLE_FINAL_PARKING_CAPTURE_LOCAL_Y_MM =
    OBSTACLE_PARKING_WIDTH_MM+OBSTACLE_FINAL_PARKING_STRAIGHT_WIDTH_MM*0.5f+20.0f;
constexpr auto OBSTACLE_FINAL_PARKING_CAPTURE_HEADING_DEG = 0.0f;
constexpr auto OBSTACLE_FINAL_PARKING_PRACTICE_START_X_MM = -500.0f;
constexpr auto OBSTACLE_FINAL_PARKING_PRACTICE_START_Y_MM = -1000.0f;

// The normal post-lap approach follows the learned start bypass (+X; CW in
// reverse) then chooses an outward shift at x500/550/600/650 by complete
// swept clearance against the known map. The last
// candidate includes the west-facing CW front overhang beyond the marker.
// APPROACH_LANE_Y remains the isolated-practice line, without learned signs.
constexpr auto OBSTACLE_FINAL_PARKING_APPROACH_LANE_Y_MM = -1120.0f;
constexpr auto OBSTACLE_FINAL_PARKING_OUTER_SHIFT_X_MM = 650.0f;
constexpr auto OBSTACLE_FINAL_PARKING_SCAN_Y_MM =
    -1500.0f+OBSTACLE_FINAL_PARKING_CAPTURE_LOCAL_Y_MM;
constexpr auto OBSTACLE_FINAL_PARKING_SCAN_START_X_MM = 650.0f;
// Historical scan gate retained for configuration compatibility; normal
// parking now scans immediately after establishing the wall baseline.
constexpr auto OBSTACLE_FINAL_PARKING_SCAN_ARM_X_MM = 560.0f;
constexpr auto OBSTACLE_FINAL_PARKING_SCAN_END_X_MM = 120.0f;
constexpr auto OBSTACLE_FINAL_PARKING_APPROACH_MAX_MM = 2400.0f;
// Approach is bounded at x1100, preserving room before the next outer wall.
// This scan distance includes the longitudinal allowance beyond nominal x120.
constexpr auto OBSTACLE_FINAL_PARKING_SCAN_MAX_MM = 1250.0f;
constexpr auto OBSTACLE_FINAL_PARKING_CAPTURE_MAX_MM = 450.0f;
constexpr uint32_t OBSTACLE_FINAL_PARKING_APPROACH_TIMEOUT_MS = 35000;
constexpr uint32_t OBSTACLE_FINAL_PARKING_SCAN_TIMEOUT_MS = 25000;
constexpr uint32_t OBSTACLE_FINAL_PARKING_CAPTURE_TIMEOUT_MS = 25000;
constexpr uint32_t OBSTACLE_FINAL_PARKING_SEGMENT_TIMEOUT_MS = 10000;

constexpr auto OBSTACLE_FINAL_PARKING_APPROACH_SPEED = 150;
constexpr auto OBSTACLE_FINAL_PARKING_SCAN_SPEED = 60;
// Alignment is outside the marker sampling phase; do not raise scan speed
// and lose a narrow marker with a slower ToF cadence.
constexpr auto OBSTACLE_FINAL_PARKING_ALIGN_SPEED = 130;
constexpr auto OBSTACLE_FINAL_PARKING_CAPTURE_SPEED = 100;
constexpr auto OBSTACLE_FINAL_PARKING_ENTRY_SPEED = 60;
constexpr auto OBSTACLE_FINAL_PARKING_STEER_SETTLE_MS = 400;
constexpr auto OBSTACLE_FINAL_PARKING_HOLD_BRAKE_MS = 300;
// Additional bounded wait when measured motion persists after the brake dwell.
constexpr uint32_t OBSTACLE_FINAL_PARKING_BRAKE_SETTLE_TIMEOUT_MS = 2500UL;
constexpr auto OBSTACLE_FINAL_PARKING_LINE_LOOKAHEAD_MM = 80.0f;
constexpr auto OBSTACLE_FINAL_PARKING_LINE_HEADING_KP = 3.0f;
constexpr auto OBSTACLE_FINAL_PARKING_LINE_MAX_STEERING = 42;
constexpr auto OBSTACLE_FINAL_PARKING_LINE_MAX_ANGLE_DEG = 35.0f;
constexpr auto OBSTACLE_FINAL_PARKING_LINE_Y_TOLERANCE_MM = 5.0f;
constexpr auto OBSTACLE_FINAL_PARKING_CAPTURE_X_TOLERANCE_MM = 5.0f;
constexpr auto OBSTACLE_FINAL_PARKING_CAPTURE_HEADING_TOLERANCE_DEG = 1.0f;
constexpr auto OBSTACLE_FINAL_PARKING_FINAL_HEADING_TOLERANCE_DEG = 2.0f;
constexpr auto OBSTACLE_FINAL_PARKING_GAP_TOLERANCE_MM = 15.0f;
constexpr auto OBSTACLE_FINAL_PARKING_MAX_POSE_CORRECTION_MM = 25.0f;
// Final dual-marker scan registers accumulated three-lap longitudinal drift.
// Both pieces, nominal gap and fresh wall reference must agree before applying.
constexpr auto OBSTACLE_FINAL_PARKING_MAX_X_POSE_CORRECTION_MM = 250.0f;
constexpr auto OBSTACLE_FINAL_PARKING_FINAL_BOUNDARY_MARGIN_MM = 5.0f;
constexpr auto OBSTACLE_FINAL_PARKING_MARKER_MAX_MM = 180.0f;
constexpr auto OBSTACLE_FINAL_PARKING_WALL_MIN_MM = 190.0f;
constexpr auto OBSTACLE_FINAL_PARKING_WALL_MAX_MM = 400.0f;
constexpr auto OBSTACLE_FINAL_PARKING_WALL_RESIDUAL_MM = 25.0f;
constexpr auto OBSTACLE_FINAL_PARKING_CLASS_CONFIRM_FRAMES = 2;

// Camera processing
constexpr auto OBSTACLE_CAMERA_INTERVAL_MS = 50;

// HSV color classification. The dark-red limits include the measured
// log_16 samples (H=346..354, S=130..183, V=41..57). Keeping the low red hue
// at 0..8 leaves the orange range beginning at 9 degrees unambiguous.
constexpr auto VISION_RED_HUE_LOW_MAX = 8;
constexpr auto VISION_RED_HUE_HIGH_MIN = 340;
constexpr auto VISION_RED_MIN_SATURATION = 120;
constexpr auto VISION_RED_MIN_VALUE = 35;
constexpr auto VISION_ORANGE_HUE_MIN = 9;
constexpr auto VISION_ORANGE_HUE_MAX = 35;

// Detection validation
#ifndef OBSTACLE_SURPRISE_RULE_ENABLED
#define OBSTACLE_SURPRISE_RULE_ENABLED 1
#endif
// Select participation before uploading/starting. Never changes during a run.
constexpr bool OBSTACLE_SURPRISE_ENABLED = OBSTACLE_SURPRISE_RULE_ENABLED != 0;
constexpr uint8_t OBSTACLE_SURPRISE_HEIGHT_CONFIRM_FRAMES = 3;
constexpr auto OBSTACLE_RED_MIN_AREA = 300;
constexpr auto OBSTACLE_RED_MIN_HEIGHT = 21;
constexpr auto OBSTACLE_GREEN_MIN_AREA = 400;
constexpr auto OBSTACLE_GREEN_MIN_HEIGHT = 21;
constexpr auto OBSTACLE_CONFIRM_FRAMES = 2;
constexpr auto OBSTACLE_LOST_FRAMES = 3;

// Additional mapped-seat green check for the green-wall room. The original
// full-frame classifier and camera field of view remain unchanged. A shallow
// wall strip cannot supply the lower colour pixels or upright dark silhouette.
// Three fresh candidate frames are required before this fallback may confirm
// a seat; the existing blob path retains its own two-vote rule.
// +/-18 px tolerates modest pose error while the two legal side seats remain
// much farther apart (about 80 px even at the 600 mm discovery limit).
constexpr auto OBSTACLE_GREEN_SEAT_SEARCH_HALF_WIDTH_PX = 18;
// Close start-seat projections must have a plausible ground foot. This
// rejects tall pink-boundary projections such as the false RED in log471.
constexpr auto OBSTACLE_PARKING_SEAT_FOOT_TOLERANCE_PX = 18;
// Returned CW587/589 repeatedly saw the real end-station GREEN with a
// 22--28 px foot residual while the independently mapped sighting still landed
// on that legal end seat. Keep RED and the middle station on the proven 18 px
// gate (including the false close RED471 and false middle GREEN576).
constexpr auto OBSTACLE_PARKING_END_GREEN_FOOT_TOLERANCE_PX = 30;
constexpr auto OBSTACLE_GREEN_SEAT_MIN_COLOR_SAMPLES = 15;
// Local, silhouette-validated fallback only: accommodate brighter exposure.
// Full-frame green thresholds stay independent of this mapped-seat check.
constexpr auto OBSTACLE_GREEN_SEAT_MAX_COLOR_VALUE = 200;
// An upright object at this projected foot blocks empty evidence even when
// its colour is unresolved; it does NOT become a GREEN map entry.
constexpr auto OBSTACLE_SEAT_SILHOUETTE_FOOT_TOLERANCE_PX = 12;
constexpr auto OBSTACLE_GREEN_SEAT_MIN_BAND_CONTRAST = 40;
constexpr auto OBSTACLE_GREEN_SEAT_MIN_DARK_CONTRAST = 60;
// Require one continuous upright silhouette. A distant green region and a
// separate dark floor marking must not combine into a nearby green pillar.
constexpr auto OBSTACLE_GREEN_SEAT_MAX_DARK_ROW_GAP_PX = 12;
constexpr auto OBSTACLE_GREEN_SEAT_CONFIRM_FRAMES = 3;
constexpr auto OBSTACLE_GREEN_SEAT_RANGE_TOLERANCE_MM = 140.0f;
constexpr uint32_t OBSTACLE_GREEN_SEAT_VOTE_WINDOW_MS = 350;
// One geometrically matched upright candidate must outlive the five-frame
// parking-entry clear sequence. Log589 otherwise changed OCCUPIED evidence to
// CLEAR 192 ms later after a single camera dropout and drove the unprotected
// connector. This hold blocks CLEAR only; it never confirms a colour or seat.
constexpr uint32_t OBSTACLE_GREEN_SEAT_OCCUPANCY_HOLD_MS = 600;
constexpr uint8_t OPEN_CORNER_CONFIRM_SAMPLES = 3;
// Open-only pace. Short approaches and their turns keep the sprint target.
constexpr float OPEN_STRAIGHT_SPEED_MM_S = 800.0f;
constexpr float OPEN_SCAN_SPEED_MM_S = 360.0f;
constexpr float OPEN_CAUTION_SPEED_MM_S = 300.0f;
constexpr int OPEN_ACCELERATION_MM_SS = 1200;
constexpr float OPEN_ACCEL_RELEASE_JERK_MM_SSS = 2400.0f;
// Measured from start / the end of each completed 90-degree turn.
constexpr float OPEN_STRAIGHT_CAUTION_DISTANCE_MM = 1500.0f;
// No straight/corner speed reduction before this measured approach distance.
constexpr float OPEN_MIN_BRAKE_APPROACH_MM = 1500.0f;
// Encoder travel from completed turn to confirmed next corner, per section.
constexpr float OPEN_LEARNED_STRAIGHT_RESERVE_MM = 60.0f;
constexpr float OPEN_LEARN_MIN_STRAIGHT_MM = 650.0f;
constexpr float OPEN_LEARN_MAX_STRAIGHT_MM = 3000.0f;
// Cover encoder-speed filtering and the next control tick before braking.
constexpr float OPEN_BRAKE_REACTION_S = 0.080f;
constexpr float OPEN_BRAKE_RESERVE_MM = 25.0f;

// Desired obstacle positions inside the 320 px image
// Red must stay on the LEFT -> robot passes on the right
constexpr auto OBSTACLE_RED_TARGET_X = 120;

// Green must stay on the RIGHT -> robot passes on the left
constexpr auto OBSTACLE_GREEN_TARGET_X = 200;

// Camera steering
constexpr auto OBSTACLE_CAMERA_KP = 0.10f;
constexpr auto OBSTACLE_HEADING_KP = 0.30f;
constexpr auto OBSTACLE_MAX_STEERING = 20.0f;

// Start slowly while tuning
constexpr auto OBSTACLE_AVOID_SPEED = 160;
constexpr auto OBSTACLE_CRUISE_SPEED = 220;

// Continue around obstacle after camera loses it
constexpr auto OBSTACLE_PASS_STEERING = 8.0f;
constexpr auto OBSTACLE_PASS_DISTANCE_MM = 60.0f;

// Return to original course heading
constexpr auto OBSTACLE_RECOVER_KP = 1.0f;
constexpr auto OBSTACLE_RECOVER_MAX_STEERING = 18.0f;
constexpr auto OBSTACLE_RECOVER_SPEED = 160;
constexpr auto OBSTACLE_RECOVER_TOLERANCE_DEG = 3.0f;

// Prevent detecting the same obstacle immediately again
constexpr auto OBSTACLE_REARM_DISTANCE_MM = 150.0f;

// Side-barrier protection while camera avoidance owns the steering.
constexpr auto OBSTACLE_WALL_GUARD_DISTANCE_MM = 170.0f;
constexpr auto OBSTACLE_WALL_GUARD_KP = 0.12f;
constexpr auto OBSTACLE_WALL_GUARD_MAX_STEERING = 18.0f;

// A block must extend this far down in the logical 320x240 image.
constexpr auto OBSTACLE_MIN_BOTTOM_Y = 100;
// A real 100 mm pillar intersects the obstacle ROI's upper boundary throughout
// the acquisition range. Floor-line fragments begin substantially lower in
// the image; requiring the blob to reach near the ROI top rejects them even
// when lighting shifts orange pixels into the red hue range.
constexpr auto OBSTACLE_MAX_TOP_Y = 100;

// Upright WRO obstacle blocks are taller than they are wide. This rejects
// broad greenish background regions and blobs merged with the horizon.
constexpr auto OBSTACLE_MAX_WIDTH_HEIGHT_RATIO = 1.25f;

// A new manoeuvre may only start from a reasonably complete pillar. Once a
// pillar is confirmed, the separate tracking rules remain tolerant at edges.
constexpr auto OBSTACLE_START_MIN_X = 30;
constexpr auto OBSTACLE_START_MAX_X = 290;
constexpr auto OBSTACLE_MAX_START_WIDTH = 80;
constexpr auto OBSTACLE_MAX_START_HEIGHT = 120;

// After every 90 degree corner, let the normal gyro controller remove turn
// overshoot before camera avoidance can take steering priority.
constexpr auto OBSTACLE_CORNER_SETTLE_MIN_DISTANCE_MM = 100.0f;
constexpr auto OBSTACLE_CORNER_SETTLE_MAX_DISTANCE_MM = 300.0f;
constexpr auto OBSTACLE_CORNER_SETTLE_HEADING_DEG = 4.0f;
constexpr auto OBSTACLE_CORNER_EARLY_TAKEOVER_HEADING_DEG = 6.0f;

// Measured Ackermann geometry:
// servo -40 -> R ~= 154.6 mm -> 90 degree arc ~= 242.8 mm
// servo +40 -> R ~= 158.8 mm -> 90 degree arc ~= 249.4 mm
constexpr auto OBSTACLE_CORNER_STEERING = 40.0f;
constexpr auto OBSTACLE_FIRST_LAP_CORNER_SPEED = 140.0f;
constexpr auto OBSTACLE_LATER_LAP_CORNER_SPEED = 180.0f;
constexpr auto OBSTACLE_FIRST_LAP_REVERSE_SPEED = 80.0f;
constexpr auto OBSTACLE_FIRST_LAP_REVERSE_STEERING = 40.0f;
constexpr auto OBSTACLE_FIRST_LAP_REVERSE_MIN_MM = 25.0f;
constexpr auto OBSTACLE_FIRST_LAP_REVERSE_MAX_MM = 55.0f;
constexpr auto OBSTACLE_FIRST_LAP_REVERSE_TOLERANCE_DEG = 2.0f;
constexpr auto OBSTACLE_FIRST_LAP_ALIGN_SPEED = 120.0f;
constexpr auto OBSTACLE_FIRST_LAP_ALIGN_MIN_MM = 120.0f;
constexpr auto OBSTACLE_FIRST_LAP_ALIGN_MAX_MM = 260.0f;
constexpr auto OBSTACLE_FIRST_LAP_ALIGN_TOLERANCE_DEG = 3.0f;

// Learned-lap lane planner. Official signs sit roughly 400 mm from a wall;
// a 190 mm vehicle-centre offset leaves useful clearance on both sides.
constexpr auto OBSTACLE_PLANNED_LANE_WALL_MM = 190.0f;
constexpr auto OBSTACLE_PLANNED_SWITCH_AFTER_MM = 200.0f;
constexpr auto OBSTACLE_PLANNED_NEXT_SECTION_MM = 180.0f;
constexpr auto OBSTACLE_START_SECTION_SWITCH_MM = 500.0f;
constexpr auto OBSTACLE_START_SECTION_NEXT_PLAN_MM = 750.0f;

// Known-geometry Pure Pursuit planner. The official obstacle field has a
// 3000 mm inner track square, 1000 mm corridors, 1000 mm straight sections,
// and 500 mm-radius centreline corners. Candidate seats lie at the three
// section stations and 100 mm to either side of the corridor centreline.
constexpr auto OBSTACLE_PATH_SAMPLE_MM = 50.0f;
constexpr auto OBSTACLE_STRAIGHT_LENGTH_MM = 1000.0f;
constexpr auto OBSTACLE_CORNER_RADIUS_MM = 500.0f;
constexpr auto OBSTACLE_SEAT_LATERAL_MM = 100.0f;
constexpr auto OBSTACLE_CORRIDOR_HALF_WIDTH_MM = 500.0f;
constexpr auto OBSTACLE_WHEELBASE_MM = 100.0f;
constexpr auto OBSTACLE_MAX_PATH_WAYPOINTS = 192;
constexpr auto OBSTACLE_SEAT_COUNT = 24;

// Canonical field frame used by production obstacle navigation. The origin is
// the geometric centre of the rounded-square centreline, +X points along the
// south straight toward its CCW corner, and +Y points toward the north side.
// With the known geometry the centreline tangencies and outer arc extrema fit
// inside +/-1000 mm on both axes.
constexpr auto OBSTACLE_FIELD_ORIGIN_X_MM = 0.0f;
constexpr auto OBSTACLE_FIELD_ORIGIN_Y_MM = 0.0f;
constexpr auto OBSTACLE_CENTERLINE_HALF_EXTENT_MM =
    OBSTACLE_STRAIGHT_LENGTH_MM * 0.5f +
    OBSTACLE_CORNER_RADIUS_MM;

// Rules Figure 4: within the selected starting section, the right magenta
// parking limitation is fixed immediately to the left of the right-hand
// dotted section boundary. Only the left limitation moves to create the
// 1.5*robot-length gap. The canonical frame treats the randomly selected
// starting section as the south section, so that dotted boundary is x=+500.
constexpr auto OBSTACLE_PARKING_FIXED_DOTTED_LINE_X_MM =
    OBSTACLE_STRAIGHT_LENGTH_MM * 0.5f;
constexpr auto OBSTACLE_PARKING_LIMIT_THICKNESS_MM = 32.0f;
constexpr auto OBSTACLE_PARKING_FIXED_INNER_FACE_X_MM =
    OBSTACLE_PARKING_FIXED_DOTTED_LINE_X_MM -
    OBSTACLE_PARKING_LIMIT_THICKNESS_MM;
constexpr auto OBSTACLE_PARKING_OPEN_END_FIELD_Y_MM =
    -OBSTACLE_CENTERLINE_HALF_EXTENT_MM -
    OBSTACLE_CORRIDOR_HALF_WIDTH_MM +
    OBSTACLE_PARKING_WIDTH_MM;
constexpr auto OBSTACLE_SOUTH_OUTER_WALL_Y_MM =
    -OBSTACLE_CENTERLINE_HALF_EXTENT_MM -
    OBSTACLE_CORRIDOR_HALF_WIDTH_MM;
constexpr auto OBSTACLE_PARKING_RAIL_CENTER_Y_MM =
    OBSTACLE_SOUTH_OUTER_WALL_Y_MM + OBSTACLE_PARKING_WIDTH_MM * 0.5f;
constexpr auto OBSTACLE_PARKING_FIXED_RAIL_CENTER_X_MM =
    OBSTACLE_PARKING_FIXED_DOTTED_LINE_X_MM - OBSTACLE_PARKING_LIMIT_THICKNESS_MM * 0.5f;
constexpr auto OBSTACLE_PARKING_NOMINAL_MOVING_INNER_FACE_X_MM =
    OBSTACLE_PARKING_FIXED_INNER_FACE_X_MM - OBSTACLE_FINAL_PARKING_GAP_MM;
constexpr auto OBSTACLE_PARKING_MOVING_RAIL_POSITION_RESERVE_MM = 5.0f;

// If the parking exit is disabled, the code cannot infer which way around
// the field the car was placed. Set +1 for left/CCW corners or -1 for
// right/CW corners before that test. A parking-lot start infers this from the
// measured outer-wall side and does not use the fallback.

constexpr auto OBSTACLE_LOOKAHEAD_MIN_MM = 150.0f;
constexpr auto OBSTACLE_LOOKAHEAD_MAX_MM = 330.0f;
// Lap 1 must retain the obstacle bypass through corners at full discovery
// speed. A 330 mm horizon cuts it too closely in the calibrated CAD replay.
constexpr auto OBSTACLE_LAP1_LOOKAHEAD_MAX_MM = 280.0f;
constexpr auto OBSTACLE_LOOKAHEAD_CORNER_SCALE = 0.65f;
constexpr auto OBSTACLE_PATH_PROGRESS_WINDOW = 12;
constexpr auto OBSTACLE_MAX_PURSUIT_STEERING_DEG = 42.0f;
// CCW connector planning reserves2deg for actual pose/steering deviations.
// Runtime still rejects requests beyond the physical42deg envelope.
constexpr auto OBSTACLE_PARKING_CONNECTOR_PLAN_STEERING_DEG = 40.0f;
// CCW front GREEN requires a longer, validated connector (~528mm in logs479-481).
// Shared by simulated acceptance and the actual encoder travel guard.
constexpr auto OBSTACLE_PARKING_CCW_CONNECTOR_MAX_TRAVEL_MM = 650.0f;

constexpr auto OBSTACLE_PATH_MIN_SPEED = 135.0f;
constexpr auto OBSTACLE_PATH_MAX_SPEED = 260.0f;
// Recorded-map laps 2/3 only: multiply the existing curvature speed profile.
// 2.00 -> maximum target 520 mm/s, further limited by the physical profile.
// Exit, discovery and final runout retain
// their original speeds. Runtime test caps still have priority.
constexpr auto OBSTACLE_LATER_LAP_SPEED_FACTOR = 2.00f;
constexpr float OBSTACLE_LATER_LAP_STRAIGHT_SPEED_MM_S = 600.0f;
constexpr float OBSTACLE_LATER_LAP_STRAIGHT_CURVATURE_PER_MM = 1.0f/2500.0f;
constexpr float OBSTACLE_LATER_LAP_STRAIGHT_PILLAR_DISTANCE_MM = 250.0f;
// Engineering budgets, not measured tyre friction/CG limits. mm, s units.
// Combined 800 lateral / 500 motor longitudinal acceleration is < 0.10 g.
constexpr float OBSTACLE_LATER_LAP_LATERAL_ACCEL_MMSS = 800.0f;
constexpr float OBSTACLE_LATER_LAP_SPEED_TOLERANCE = 1.10f;
constexpr float OBSTACLE_LATER_LAP_CURVATURE_TOLERANCE = 1.15f;
// Estimate the smooth track followed by 182-280 mm pursuit, rather than the
// instantaneous vertex angle of a 50 mm waypoint polyline.
constexpr float OBSTACLE_LATER_LAP_CURVATURE_WINDOW_MM = 150.0f;
constexpr float OBSTACLE_LATER_LAP_PLAN_DECEL_MMSS = 180.0f;
constexpr float OBSTACLE_LATER_LAP_PLAN_ACCEL_MMSS = 180.0f;
// Allow motor-profile/servo response before counting useful braking distance.
constexpr float OBSTACLE_LATER_LAP_RESPONSE_S = 0.40f;
static_assert(OBSTACLE_LATER_LAP_LATERAL_ACCEL_MMSS > 0 &&
    OBSTACLE_LATER_LAP_SPEED_TOLERANCE >= 1 &&
    OBSTACLE_LATER_LAP_CURVATURE_TOLERANCE >= 1 &&
    OBSTACLE_LATER_LAP_CURVATURE_WINDOW_MM > 0 &&
    OBSTACLE_LATER_LAP_PLAN_DECEL_MMSS > 0 &&
    OBSTACLE_LATER_LAP_PLAN_ACCEL_MMSS > 0 &&
    OBSTACLE_LATER_LAP_RESPONSE_S >= 0, "Invalid later-lap dynamics budget");
constexpr auto OBSTACLE_CURVATURE_SPEED_GAIN = 950.0f;

// Radius-1 smoothing reduces the requested displacement. 260 mm adds about
// 20 mm in the approach where the green-left rear wheel touched in log_54 and
// about 27 mm at the peak, while retaining estimated body-to-wall margin.
constexpr auto OBSTACLE_LAP1_CLEARANCE_MM = 260.0f;
constexpr float OBSTACLE_LAP1_MODERATE_CLEARANCE_MM = 210.0f;
// CW parking-start section, every official GREEN on an inner seat:
// the centre line already passes 100 mm outside that seat. A 200 mm
// centre-to-pillar aim needs just 100 mm lateral route displacement, versus
// 160 mm with the general 260 mm clearance. After radius-1 smoothing the
// planned pillar-point gap is about 192 mm, leaving about 79 mm beyond the
// 70 mm wheel envelope and 42.5 mm pillar movement radius. This is specific
// to inner seats0/2/4; log54's contact was at outer seat5.
constexpr auto OBSTACLE_PARKING_CW_INNER_GREEN_CLEARANCE_MM = 200.0f;
// Safe lap-1 outer-extreme route while the following station is unresolved,
// preserving the option of a rare opposing adjacent pillar. Logs 101-104
// validated its 230 mm short plateau.
constexpr auto OBSTACLE_OUTER_SAFE_CLEARANCE_MM = 230.0f;
// Log_99 still approached the CCW red pillar within about 10 mm physically
// (19 mm by side ToF) even though confirmation occurred before the avoidance
// taper. Reach peak displacement one 50 mm waypoint earlier so the front
// envelope is protected before the rear-axle centre reaches the pillar.
constexpr auto OBSTACLE_OUTER_SAFE_APPROACH_LEAD_WAYPOINTS = 1;
// Log_92 still measured only 11 mm of rear-wheel clearance: the closest point
// occurred just after the rear axle passed the pillar. Keep the provisional
// route at its peak for one more 50 mm waypoint before beginning the exit
// taper. Together these form a short plateau around the complete vehicle pass.
// Confirmed adjacent-pair and moderate 260 mm paths retain their old shapes.
constexpr auto OBSTACLE_OUTER_SAFE_EXIT_HOLD_WAYPOINTS = 1;
// Log 238 left effectively zero physical wheel margin on the CCW lap-1 green
// seat-5 pass, while its unchanged 210 mm laps 2-3 were clear. Keep the 260 mm
// peak displacement but hold it for one waypoint on each side of that pillar
// so both the front- and rear-wheel phases receive the full avoidance.
constexpr auto OBSTACLE_PARKING_CCW_GREEN_LAP1_PLATEAU_WAYPOINTS = 1;
// Log_106 proved that reusing the 230 mm plateau on optimized laps prevented
// contact but left only about 10 mm physical front-wheel clearance to the
// outer wall, while retaining 108-138 mm ToF-estimated pillar clearance.
// Move only isolated optimized outer routes 20 mm inward. This value happens
// to equal the adjacent second clearance, so route construction must pass an
// explicit plateau flag rather than infer the shape from clearance alone.
constexpr auto OBSTACLE_OPTIMIZED_OUTER_CLEARANCE_MM = 210.0f;
// Official normal-section solitary middles only: less lateral excursion.
constexpr auto OBSTACLE_OPTIMIZED_MODERATE_CLEARANCE_MM = 210.0f;
// Known official CW GREEN end signs with a moderate outward bypass retain
// the established swept wheel/pillar reserve.
constexpr auto OBSTACLE_OPTIMIZED_END_CLEARANCE_MM = 230.0f;
// Normal-section solitary middles permit a shorter extreme displacement.
constexpr auto OBSTACLE_OPTIMIZED_MIDDLE_CLEARANCE_MM = 210.0f;
// Preserve the learned lap-1 route around the start/lap seam. This prevents
// a new avoidance shape from jumping sideways under a middle starting sign
// during the 1 -> 2 handoff. Fade into the later-lap route farther away.
constexpr auto OBSTACLE_LATER_LAP_SEAM_KEEP_MM = 200.0f;
constexpr auto OBSTACLE_LATER_LAP_SEAM_BLEND_MM = 200.0f;
// Smooth discovery -> recorded-map pursuit/speed over measured forward travel.
constexpr auto OBSTACLE_LATER_LAP_HANDOFF_MM = 400.0f;
// Known routes use a stable pursuit distance even when a test speed cap is
// active. Scaling it down with speed created tight, saturated turns in the
// model. The existing corner multiplier still applies; lap 1 is unchanged.
// Shorter pursuit horizon preserves known bypass clearance in both directions.
constexpr auto OBSTACLE_LATER_LAP_LOOKAHEAD_MM = 280.0f;
// Official outer bypasses hold for 150 mm on each side so long pursuit does
// not cut the pass. End pairs are 1000 mm apart; middle signs are solitary.
// Check-all/adjacent surprise layouts retain their separate shorter policy.
constexpr auto OBSTACLE_LATER_LAP_OUTER_PLATEAU_WAYPOINTS = 3;
// Model reserve for a sampled later-lap route; physical acceptance still
// requires driving logs. Existing pursuit steering limit remains unchanged.
constexpr auto OBSTACLE_LATER_LAP_ROUTE_RESERVE_MM = 5.0f;
// Extra passing-side room before/after a solitary start-middle sign. The
// smooth correction is zero at the lap seam and400mm away; lap1 is unchanged.
constexpr float OBSTACLE_LATER_LAP_START_MIDDLE_EXTRA_MM = 20.0f;
// Try progressively smaller shortening/smoothing candidates; protect passing
// plateaus and seam, and keep modeled geometric reserves within 1 mm of before.
constexpr auto OBSTACLE_LATER_LAP_SMOOTH_MAX_SHIFT_MM = 40.0f;
constexpr auto OBSTACLE_LATER_LAP_SMOOTH_RESERVE_MM = 30.0f;
constexpr auto OBSTACLE_LATER_LAP_SMOOTH_RESERVE_LOSS_MM = 1.0f;
// Optional recorded-map inner-line search must yield within one short control
// interval. Keep the checked prior route if no better candidate finishes.
constexpr uint32_t OBSTACLE_LATER_LAP_INNER_PLAN_BUDGET_US = 30000UL;
// The first member of the worst adjacent outer-seat reversal needs more than
// the former 160 mm reduced value. Log_84 measured -6 mm ToF wheel clearance
// at 160 mm while about 242 mm remained to the opposite wall. Request 200 mm to
// add roughly 40 mm of physical placement tolerance. Ordinary first-lap
// routes retain their proven 260 mm clearance.
constexpr auto OBSTACLE_EXTREME_ADJACENT_CLEARANCE_MM = 200.0f;
// The second member needs extra rear-wheel margin. Log_82 measured a -16 mm
// green wheel-envelope estimate while about 207 mm remained to the outer wall.
constexpr auto OBSTACLE_EXTREME_ADJACENT_SECOND_CLEARANCE_MM = 210.0f;
// Do not aim at the following station while Pure Pursuit is still completing
// the extreme adjacent transition. At release, that station remains about
// 400 mm ahead and inside the existing perception/hold window.
constexpr auto OBSTACLE_EXTREME_ADJACENT_RELEASE_MM = 100.0f;
// Once an avoidance is injected, follow its clearance geometry without a
// camera-target rotation until the rear of the vehicle has passed the pillar.
// At reduced discovery speed the slew-limited nudge otherwise has more time to
// grow and can pull Pure Pursuit away from the validated avoidance curve.
constexpr auto OBSTACLE_DISCOVERY_NUDGE_RESUME_PAST_PILLAR_MM = 150.0f;
// A newly confirmed second obstacle must not reshape the route while the rear
// of the robot is still clearing the first obstacle.  At 100 mm past the first
// seat, the conservative robot envelope is clear and 400 mm of approach to the
// adjacent station remains.
constexpr auto OBSTACLE_EXTREME_ADJACENT_INJECTION_DELAY_MM = 100.0f;
// Begin obstacle displacement 100 mm earlier than the former 6-point taper so
// Pure Pursuit tracks outward before the closest approach instead of cutting
// inside the green-left path as observed in log_55.
constexpr auto OBSTACLE_PATH_TAPER_WAYPOINTS = 8;
constexpr auto OBSTACLE_PATH_SMOOTH_RADIUS = 1;
constexpr auto OBSTACLE_SEAT_SNAP_RADIUS_MM = 140.0f;
constexpr auto OBSTACLE_SEAT_CONFIRM_VOTES = 2;
constexpr uint32_t OBSTACLE_SEAT_VOTE_WINDOW_MS = 400;

// First-lap discovery must resolve a station before the car reaches it. Empty
// stations require several camera frames in which both legal seats were well
// inside the calibrated field of view. If a station is still unknown near the
// decision point, slow down and finally hold rather than risk a wrong pass.
constexpr auto OBSTACLE_DISCOVERY_VIEW_MIN_MM = 230.0f;
constexpr auto OBSTACLE_DISCOVERY_VIEW_MAX_MM = 600.0f;
constexpr auto OBSTACLE_DISCOVERY_CLEAR_MAX_MM = 450.0f;
// Clear evidence is evaluated for each seat independently. Include the
// calibrated bearing uncertainty around the detected blob, and accept an
// overlapping blob as evidence of a clear nearer seat only when it is well
// behind that seat. Consecutive stations are 500 mm apart, so 180 mm remains
// conservative while separating the log_46 seat-3/seat-5 sight line.
constexpr auto OBSTACLE_DISCOVERY_BLOB_BEARING_MARGIN_DEG = 2.0f;
constexpr auto OBSTACLE_DISCOVERY_BEHIND_SEAT_MARGIN_MM = 180.0f;
// A complete official pillar remained visible and stable at +/-26.6 degrees
// in the full-sensor mode, with about 20 px clearance to the image edge. This
// remains the acquisition window. Empty-seat evidence uses a separate inward
// margin so NO_BLOB is never trusted at the acquisition edge. Log_89 showed
// that 3 degrees left no two-frame overlap. Log_100 then left the second empty
// seat within the 2-degree gate for only about one frame. A 1-degree margin
// still stays inside the validated +/-26.6-degree complete-pillar view and
// excludes the failed -28.8-degree acquisition case.
constexpr auto OBSTACLE_DISCOVERY_FOV_FRACTION = 0.42f;
constexpr auto OBSTACLE_DISCOVERY_CLEAR_FOV_MARGIN_DEG = 1.0f;
// Normal asynchronous full-FOV completion takes about 80 ms, so two
// consecutive usable views require at least about 160 ms while still rejecting
// a single-frame dropout. Pillars use their separate two-vote geometry and
// colour confirmation and can override an earlier clear observation.
constexpr auto OBSTACLE_DISCOVERY_CLEAR_FRAMES = 2;
// Parking-entry observation is already stationary and has a 1200 ms timeout.
// Log 190 saw only floor-shaped green fragments, then declared the occupied
// target clear after two pillar-dropout frames. Give the official pillar more
// frames to appear without weakening its separate two-vote confirmation.
constexpr auto OBSTACLE_PARKING_ENTRY_CLEAR_FRAMES = 5;
// Begin slowing before the calibrated 230-600 mm observation window so the
// first usable view is not consumed at full lap speed (log 315).
constexpr auto OBSTACLE_DISCOVERY_SLOW_DISTANCE_MM = 750.0f;
// Stop early enough that an unresolved near-side pillar cannot overlap the
// chassis before the camera has produced a usable edge-of-view observation.
constexpr auto OBSTACLE_DISCOVERY_HOLD_DISTANCE_MM = 340.0f;
// Keep processing frames while stopped at the hold line. Log_93 obtained its
// first valid red vote in the same cycle that the former immediate abort ran;
// 400 ms covers several normal ~80 ms camera frames without allowing motion
// toward an unresolved station. The normal two-frame confirmation is retained.
// Log 315 exhausted 400 ms at S2 station 0. Preserve the hard stop and all
// evidence gates, but allow roughly ten normal asynchronous camera frames.
constexpr unsigned long OBSTACLE_DISCOVERY_HOLD_GRACE_MS = 800UL;
// Slow before an unresolved station enters its short trusted camera window,
// giving the asynchronous camera time for two independent frames. This remains
// above the drivetrain's observed sub-90 mm/s oscillation region.
// Moderate lap1 increase: preserve all observation/hold gates and recovery speeds.
constexpr auto OBSTACLE_DISCOVERY_SPEED_MM_S = 120.0f;
constexpr float OBSTACLE_LAP1_CONFIRMED_PASS_SPEED_MM_S = 320.0f;
// Corner-view scan reverse only: 70 mm/s is a modest step above the
// previously driven 60 mm/s. Keep the 60 mm/s return and all travel/pose
// limits unchanged until the faster reverse is measured on the field.
constexpr auto OBSTACLE_CORNER_VIEW_REVERSE_SPEED_MM_S = 70;

// BO462 calibration values. Camera coordinates use the same robot frame as the
// ToF mounts: +X forward, +Y left, with the rear-axle midpoint as the origin.
// Horizontal pinhole calibration from symmetric +/-200 mm offsets at 400 mm
// forward depth. The full-sensor centroids were x=39.9 and x=288.8 at
// +/-26.565 degrees. The GC2145 subsamples the full view directly to 320x240.
constexpr auto OBSTACLE_CAMERA_HORIZONTAL_FOV_DEG = 65.3f;
constexpr auto OBSTACLE_CAMERA_PRINCIPAL_X_PX = 164.4f;
constexpr auto OBSTACLE_CAMERA_FOCAL_X_PX = 248.9f;
// Measure both values along the robot centreline whenever the camera or body
// changes. ROBOT_FRONT_FROM_REAR_AXLE_MM is the plane touched by the near face
// of the pillar at the start of a camdrive calibration.
constexpr auto ROBOT_FRONT_FROM_REAR_AXLE_MM = 130.0f;
constexpr auto OBSTACLE_CAMERA_FROM_REAR_AXLE_MM = 125.0f;
constexpr auto OBSTACLE_CAMERA_LOCAL_X_MM =
    OBSTACLE_CAMERA_FROM_REAR_AXLE_MM;
constexpr auto OBSTACLE_CAMERA_LOCAL_Y_MM = 0.0f;

// The official pillar distances are measured horizontally from the camera to
// the foot of the block. Its top is clipped by the obstacle ROI at longer
// ranges, so height is not a reliable range input. Ground-plane calibration
// 2026-10-26 stationary paired RED/GREEN at400/600mm, plus a second400mm
// robot view: measured feet134/132/142 at400mm and108 at600mm. Fit footY
// versus1/depth across those conditions; do not over-weight repeated frames.
// Reference/evidence:simulation/RETURNED_RUNS_518_520_CAMERA_REVIEW.md.
// distance = scale / (maxY - horizonY). Camera mount/lighting acceptance is
// limited to the recorded setups; no universal range-accuracy claim.
// Current fixed mount: approved 2026-11-19 centred50/100/150mm references,
// lens-to-near-face350/500/700mm; sampled feet158/140/126px. The older
// October mount (horizon52/scale33600) is not interchangeable with this one.
constexpr auto OBSTACLE_CAMERA_GROUND_HORIZON_Y = 94.0f;
// Joint vertical projection fit, not an assumed normal100mm sign height.
constexpr auto OBSTACLE_CAMERA_FOCAL_Y_PX = 259.0f;
constexpr auto OBSTACLE_CAMERA_PRINCIPAL_Y_PX = 119.5f;
constexpr auto OBSTACLE_CAMERA_GROUND_RANGE_SCALE_MM_PX = 22400.0f;
// The former centred-crop mode needed a V-shaped off-axis correction. In the
// full-sensor mode, equal 400 mm forward-depth samples had maxY=136 (left) and
// maxY=138 (right), so the old 0.11 slope badly overcorrected their range.
constexpr auto OBSTACLE_CAMERA_FOOT_EDGE_SLOPE = 0.0f;

// Automated camera ground-plane calibration (serial: camdrive [reverse_mm]).
// The pillar starts touching ROBOT_FRONT_FROM_REAR_AXLE_MM; encoder travel and
// the camera offset above provide camera-to-pillar ground truth.
constexpr auto CAMERA_DRIVE_CAL_SPEED_MMS = 80;
constexpr auto CAMERA_DRIVE_CAL_DEFAULT_TRAVEL_MM = 1000.0f;
constexpr auto CAMERA_DRIVE_CAL_MAX_TRAVEL_MM = 1800.0f;
constexpr auto CAMERA_DRIVE_CAL_TIMEOUT_MS = 45000UL;
constexpr auto CAMERA_DRIVE_CAL_PRINT_INTERVAL_MS = 250UL;
constexpr auto CAMERA_DRIVE_CAL_MAX_HEADING_ERROR_DEG = 6.0f;
constexpr auto CAMERA_DRIVE_CAL_MAX_STEERING_DEG = 15.0f;
constexpr auto CAMERA_DRIVE_CAL_COLOR_DELAY_MM = 180.0f;
constexpr auto CAMERA_DRIVE_CAL_COLOR_CONFIRM_FRAMES = 3U;
constexpr auto CAMERA_DRIVE_CAL_GEOMETRY_CONFIRM_FRAMES = 5U;
// Stop periodically so each regression point is an average without motion
// blur, steering vibration, or unequal weighting from camera frame timing.
constexpr auto CAMERA_DRIVE_CAL_FIRST_CHECKPOINT_MM = 300.0f;
constexpr auto CAMERA_DRIVE_CAL_CHECKPOINT_INTERVAL_MM = 100.0f;
constexpr auto CAMERA_DRIVE_CAL_CHECKPOINT_SETTLE_MS = 700UL;
constexpr auto CAMERA_DRIVE_CAL_CHECKPOINT_SAMPLE_TIMEOUT_MS = 2500UL;
constexpr auto CAMERA_DRIVE_CAL_CHECKPOINT_SAMPLES = 10U;
constexpr auto CAMERA_DRIVE_CAL_CHECKPOINT_MIN_SAMPLES = 6U;
constexpr auto CAMERA_DRIVE_CAL_MIN_RANGE_MM = 120.0f;
constexpr auto CAMERA_DRIVE_CAL_MAX_RANGE_MM = 1600.0f;
constexpr auto CAMERA_DRIVE_CAL_MIN_SAMPLES = 5U;
// Acquire the close pillar low in the image, then require its foot to move
// upward as distance increases. This rejects unrelated colored components.
constexpr auto CAMERA_DRIVE_CAL_ACQUIRE_MIN_FOOT_Y = 160;
constexpr auto CAMERA_DRIVE_CAL_FOOT_Y_TOLERANCE_PX = 6;
constexpr auto CAMERA_DRIVE_CAL_MAX_CENTER_ERROR_PX = 90;
constexpr auto CAMERA_DRIVE_CAL_MIN_FIT_SCALE_MM_PX = 15000.0f;
constexpr auto CAMERA_DRIVE_CAL_MAX_FIT_SCALE_MM_PX = 60000.0f;
constexpr auto CAMERA_DRIVE_CAL_MIN_FIT_HORIZON_Y = -20.0f;
constexpr auto CAMERA_DRIVE_CAL_MAX_FIT_HORIZON_Y = 150.0f;
constexpr auto CAMERA_DRIVE_CAL_MAX_FIT_RMSE_PX = 5.0f;

// Retained as a diagnostic/fallback for a blob whose foot is above the
// calibrated horizon. Normal obstacle range uses the ground-plane model.
constexpr auto OBSTACLE_CAMERA_FOCAL_LENGTH_PX = 277.0f;
constexpr auto OBSTACLE_PILLAR_HEIGHT_MM = 100.0f;
constexpr auto OBSTACLE_EDGE_CLIPPED_RANGE_MM = 170.0f;
// A corner-exit inside seat is about 54 degrees off the nominal camera axis.
// Begin rotating the Pure-Pursuit target before the station enters the
// calibrated 600 mm camera range, and reach full response near that boundary,
// so the chassis/camera is already oriented when usable frames arrive.
constexpr auto OBSTACLE_LOOK_START_MM = 850.0f;
constexpr auto OBSTACLE_LOOK_FULL_NUDGE_MM = 650.0f;
constexpr auto OBSTACLE_LOOK_END_MM = 80.0f;
constexpr auto OBSTACLE_LOOK_TARGET_GAIN = 1.0f;
// Keep a complete pillar a few degrees inside the measured comfortable view.
// Discovery should use the wide camera view, not steer every seat to the old
// cropped-camera +/-8 degree target.
constexpr auto OBSTACLE_LOOK_FOV_MARGIN_DEG = 3.0f;
// Once one side has been cleared, bias the Pure-Pursuit target beyond the only
// unresolved seat's bearing. A 1.35 gain drives the logged 29.9-degree seat-6
// edge miss toward the target-nudge cap without widening camera acceptance.
// Both seats retain the gentler simultaneous wide-FOV rule while unresolved.
constexpr auto OBSTACLE_LOOK_SINGLE_SEAT_BEARING_DEG = 0.0f;
constexpr auto OBSTACLE_LOOK_SINGLE_SEAT_TARGET_GAIN = 1.35f;
// The green-right CCW detour left the next inside seat about 1.2 degrees beyond
// the validated view at 248 mm. Allow a short additional target rotation while
// retaining the existing slew limit and Pure Pursuit steering calculation.
// Log_87 reached a 38.9 degree target nudge but left the remaining seat at
// -28.8 degrees, outside the reliable complete-pillar region. Five additional
// degrees bring it inside the clear-evidence gate while Pure Pursuit remains
// the sole steering controller.
constexpr auto OBSTACLE_LOOK_MAX_TARGET_NUDGE_DEG = 45.0f;
constexpr auto OBSTACLE_LOOK_NUDGE_SLEW_DEG_S = 60.0f;

// ToF locations in the robot frame: +X forward, +Y left. The documented
// coordinates are the side-facing sensor aperture/measurement origins.
constexpr auto OBSTACLE_TOF_LEFT_LOCAL_X_MM = 40.0f;
constexpr auto OBSTACLE_TOF_LEFT_LOCAL_Y_MM = 35.0f;
constexpr auto OBSTACLE_TOF_RIGHT_LOCAL_X_MM = 40.0f;
constexpr auto OBSTACLE_TOF_RIGHT_LOCAL_Y_MM = -35.0f;
// Clearance diagnostic geometry. The 125 mm value is measured outside wheel
// to outside wheel. Steering can widen the wheel envelope by approximately
// 7.5 mm per side, so its conservative half-width is 125/2 + 7.5 = 70 mm.
// Each aperture is 35 mm from the centre, leaving a 70 - 35 = 35 mm inset.
// A side-facing ToF range minus this inset is a conservative geometry-based
// outer-wheel clearance estimate, not an exact swept-body minimum.
constexpr auto OBSTACLE_WHEEL_OUTSIDE_WIDTH_MM = 125.0f;
constexpr auto OBSTACLE_STEERING_ENVELOPE_PER_SIDE_MM = 7.5f;
constexpr auto OBSTACLE_MAX_WHEEL_HALF_WIDTH_MM =
    OBSTACLE_WHEEL_OUTSIDE_WIDTH_MM * 0.5f +
    OBSTACLE_STEERING_ENVELOPE_PER_SIDE_MM;
// Clearance logs model the complete safety envelope as a capsule.  Its radius
// is the maximum steered-wheel half-width.  The centre segment starts at the
// rear axle and ends 60 mm forward, so the capsule reaches the measured
// 130 mm front plane and conservatively reaches 70 mm behind the rear axle.
constexpr auto OBSTACLE_ROBOT_ENVELOPE_AXIS_FRONT_MM =
    ROBOT_FRONT_FROM_REAR_AXLE_MM - OBSTACLE_MAX_WHEEL_HALF_WIDTH_MM;
// Official 85 mm obstacle movement circle, expressed as a radius.
constexpr auto OBSTACLE_PILLAR_MOVEMENT_RADIUS_MM = 42.5f;
constexpr auto OBSTACLE_TOF_LEFT_TO_WHEEL_ENVELOPE_MM =
    OBSTACLE_MAX_WHEEL_HALF_WIDTH_MM - OBSTACLE_TOF_LEFT_LOCAL_Y_MM;
constexpr auto OBSTACLE_TOF_RIGHT_TO_WHEEL_ENVELOPE_MM =
    OBSTACLE_MAX_WHEEL_HALF_WIDTH_MM + OBSTACLE_TOF_RIGHT_LOCAL_Y_MM;
// Capture every fresh facing-side sample for 300 mm before and after the
// confirmed seat. Adjacent 500 mm stations intentionally overlap by 100 mm;
// their per-seat accumulators remain independent.
constexpr auto OBSTACLE_TOF_PASSAGE_BEFORE_MM = 300.0f;
constexpr auto OBSTACLE_TOF_PASSAGE_AFTER_MM = 300.0f;
constexpr auto OBSTACLE_TOF_CORRECTION_MAX_RANGE_MM = 500.0f;
// Reject a side return whose implied wall-position error is too large to be a
// credible localization error. This keeps the validated +/-100 mm correction
// cases but prevents a nearby pillar from being treated as the field wall.
constexpr auto OBSTACLE_TOF_CORRECTION_MAX_RESIDUAL_MM = 150.0f;
constexpr auto OBSTACLE_TOF_CORRECTION_GAIN = 0.18f;
constexpr auto OBSTACLE_TOF_CORRECTION_MAX_STEP_MM = 12.0f;
constexpr auto OBSTACLE_CORNER_GATE_BEFORE_MM = 120.0f;
constexpr auto OBSTACLE_CORNER_GATE_AFTER_MM = 280.0f;

// Empty-track Pure Pursuit test mode (serial: X1 left/CCW, X-1 right/CW).
// Vision steering and ToF pose correction are disabled during this test so
// it measures only path anchoring, direction, odometry and path tracking.
constexpr auto OBSTACLE_PATH_TEST_MAX_SPEED_MM_S = 175.0f;
constexpr auto OBSTACLE_PATH_TEST_TIMEOUT_MS = 75000UL;
// Valid only for the empty-track X test. The live Y test cannot distinguish a
// legal pillar from a wall using one raw side-ToF range.
constexpr auto OBSTACLE_PATH_TEST_WALL_STOP_MM = 120.0f;
constexpr auto OBSTACLE_PATH_TEST_ABORT_CROSS_TRACK_MM = 300.0f;
constexpr auto OBSTACLE_PATH_TEST_PASS_CROSS_TRACK_MM = 180.0f;
constexpr auto OBSTACLE_PATH_TEST_PASS_POSITION_MM = 200.0f;
constexpr auto OBSTACLE_PATH_TEST_PASS_HEADING_DEG = 12.0f;
constexpr auto OBSTACLE_PATH_TEST_TELEMETRY_MS = 500UL;
constexpr auto OBSTACLE_LIVE_TEST_TIMEOUT_MS = 120000UL;
constexpr auto OBSTACLE_LIVE_TEST_TELEMETRY_MS = 200UL;
// Three-lap diagnostics must fit in the 128 KiB USB log buffer. Clearance
// events remain unthrottled; only the repetitive live status line is slower.
constexpr auto OBSTACLE_LIVE_TEST_THREE_LAP_TELEMETRY_MS = 600UL;
// ==========================================
// CAMERA TIMING (capture switches are in the mode panel above)
// ==========================================
// GC2145 timing profile. At 24 MHz XCLK the sensor's input divide-by-two bit
// preserves the proven 12 MHz internal timing. CAMERA_GC2145_PLL_DIVX4 can
// then be raised independently in controlled tests to increase frame rate.
#define CAMERA_SENSOR_XCLK_HZ 24000000UL
#define CAMERA_GC2145_PLL_MODE1 0x1F
#define CAMERA_GC2145_PLL_DIVX4 0x05
// Preserve the complete 1616 x 1208 readout and its horizontal timing. The
// stock profile adds 50 vertical blanking lines even though the measured 1080
// line exposure fits inside the active window; remove only those idle lines.
#define CAMERA_GC2145_HBLANK 0x011C
#define CAMERA_GC2145_VBLANK 0x0000
