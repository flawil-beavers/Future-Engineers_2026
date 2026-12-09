/**
 * @file serial_handler.cpp
 * @brief Serial communication and command parsing implementation
 * 
 * Supported Commands:
 *   d<val> : Set drive speed (mm/s)
 *   s<val> : Set steering angle (degrees)
 *   p      : Emergency system disable
 *   h      : Hold position (stop)
 *   r      : Resume with previous speed
 *   m      : Master system enable
 *   n      : Print encoder distance
 *   g      : Print gyro heading
 *   v      : Print ToF sensor readings
 *   q<val> : Set motor Kp (val/10)
 *   w<val> : Set motor Ki (val/100)
 *   Q/W    : Set acceleration-phase Kp / Ki
 *   E      : Set acceleration feedforward Ka
 *   a<val> : Set default acceleration
 *   x      : Debug steering timing
 *   m      : MANUAL mode
 *   l      : OPEN CHALLENGE mode
 *   O      : OBSTACLE CHALLENGE, official 2026 section layout
 *   O3     : OBSTACLE CHALLENGE, inspect all three stations per section
 *   X1/-1  : EMPTY-TRACK PATH TEST left/right
 *   b1/b0  : OBSTACLE BENCH mode on/off
 *   c      : CAMERA CALIBRATION mode
 *   C      : TURN RADIUS CALIBRATION mode
 *   B      : SERVO CENTER CALIBRATION mode
 *   y      : PID AUTOTUNE mode
 *   reversegyro : Reverse gyro speed sweep (40/60/80 mm/s)
 *   M      : MOTOR MIN DC CALIBRATION mode
 *   z      : STOP active mode
 *   u<val> : Set wall distance (mm)
 *   i      : Print serial command information
 *   f/o    : Navigation debug ON/OFF
 */

#include "serial_handler.h"
#include "runtime_safety.h"
#include "config.h"
#include "motor_control.h"
#include "sensors.h"
#include "navigation_controller.h"
#include "obstacle.h"
#include "obstacle_path.h"
#include "obstacle_path_test.h"
#include "obstacle_live_test.h"
#include "obstacle_seat_test.h"
#include "course_map.h"
#include "calibration.h"
#include "position_estimator.h"
#include "pid_autotune.h"
#include "mode_manager.h"
#include "logger.h"
#include "tof_diagnostic_test.h"
#include "tof_pose_diagnostic.h"
#include "camera_distance_calibration.h"
#include "reverse_gyro_test.h"
#include "camera_snapshot.h"
#define Serial robot_logger

// ==========================================
// SERIAL BUFFER
// ==========================================

static char ringBuffer[BUFFER_SIZE];
static int head = 0;
static int tail = 0;
static bool discarding_message = false;

/**
 * Select a mode for the current power cycle only. A reset always returns to
 * STARTUP_ROBOT_MODE from config.h; nothing is written to persistent memory.
 */
static void select_temporary_mode(RobotMode mode)
{
  mode_switch(mode);
  if (current_mode == mode || pending_mode == mode) {
    Serial.print("Temporary mode until restart: ");
    Serial.println(mode_name(mode));
  } else {
    Serial.print("Temporary mode selection failed: ");
    Serial.println(mode_name(mode));
  }

  // Every selected mode must keep running if the laptop cable is unplugged.
  if (current_mode == mode || pending_mode == mode) {
    Serial.println("Safe USB handoff active; terminal remains available.");
    robot_logger.protect_from_terminal_disconnect();
  }
}

static void print_pid_help()
{
  Serial.println("\n===== PID SETUP =====");
  Serial.println("pid show                         : show every active motor value");
  Serial.println("pid test <mm/s>                  : drive at a test speed; 'z' stops");
  Serial.println("pid tune <mm/s> <PWM> <step>     : relay autotune for LOW/MID/HIGH band");
  Serial.println("pid set low|mid|high kp|ki <v>   : set cruise PI for one speed band");
  Serial.println("pid set bound low|mid|high <mm/s>: set interpolation boundaries");
  Serial.println("pid set accel kp|ki <v>          : acceleration PI");
  Serial.println("pid set ff static|kv|ka <v>      : static/speed/acceleration feedforward");
  Serial.println("pid export                       : print config.h lines to save values");
  Serial.println("LOW is used through the low boundary. Values blend smoothly LOW->MID");
  Serial.println("and MID->HIGH between the three boundaries.");
  Serial.println("Kp reacts immediately to speed error; too high causes oscillation.");
  Serial.println("Ki removes lasting load error; too high causes slow pulsing/windup.");
  Serial.println("FF static overcomes motor friction. Kv supplies PWM per mm/s.");
  Serial.println("Ka supplies extra PWM while accelerating. Accel Kp/Ki correct Ka errors.");
  Serial.println("Autotune: mm/s chooses the band, PWM is steady motor power, step is +/-PWM.");
  Serial.println("Tune one band at a time with enough straight driving space.");
  Serial.println("Settings are RAM-only until copied from 'pid export' into config.h.");
  Serial.println("=====================\n");
}

static void print_pid_settings(bool export_format)
{
  if (export_format) {
    Serial.println("// Copy these tested values into include/config.h:");
    Serial.print("constexpr float LOW_SPEED_CRUISE_KP = "); Serial.print(low_speed_cruise_kp, 5); Serial.println("f;");
    Serial.print("constexpr float LOW_SPEED_CRUISE_KI = "); Serial.print(low_speed_cruise_ki, 5); Serial.println("f;");
    Serial.print("constexpr float MID_SPEED_CRUISE_KP = "); Serial.print(mid_speed_cruise_kp, 5); Serial.println("f;");
    Serial.print("constexpr float MID_SPEED_CRUISE_KI = "); Serial.print(mid_speed_cruise_ki, 5); Serial.println("f;");
    Serial.print("constexpr float CRUISE_KP = "); Serial.print(Kp, 5); Serial.println("f;");
    Serial.print("constexpr float CRUISE_KI = "); Serial.print(Ki, 5); Serial.println("f;");
    Serial.print("constexpr float LOW_SPEED_GAIN_END_MMS = "); Serial.print(low_speed_gain_end, 1); Serial.println("f;");
    Serial.print("constexpr float MID_SPEED_GAIN_END_MMS = "); Serial.print(mid_speed_gain_end, 1); Serial.println("f;");
    Serial.print("constexpr float HIGH_SPEED_GAIN_START_MMS = "); Serial.print(high_speed_gain_start, 1); Serial.println("f;");
    Serial.print("constexpr float ACCEL_KP = "); Serial.print(accel_Kp, 5); Serial.println("f;");
    Serial.print("constexpr float ACCEL_KI = "); Serial.print(accel_Ki, 5); Serial.println("f;");
    Serial.print("constexpr float MOTOR_STATIC_FF_DC = "); Serial.print(motor_static_ff, 3); Serial.println("f;");
    Serial.print("constexpr float MOTOR_SPEED_FF_DC_PER_MMS = "); Serial.print(motor_speed_ff, 6); Serial.println("f;");
    Serial.print("constexpr float MOTOR_ACCEL_FF_DC_PER_MMSS = "); Serial.print(motor_accel_ff, 6); Serial.println("f;");
    return;
  }
  Serial.println("\n=== ACTIVE PID SETTINGS (RAM) ===");
  Serial.print("LOW  Kp/Ki: "); Serial.print(low_speed_cruise_kp, 5); Serial.print(" / "); Serial.println(low_speed_cruise_ki, 5);
  Serial.print("MID  Kp/Ki: "); Serial.print(mid_speed_cruise_kp, 5); Serial.print(" / "); Serial.println(mid_speed_cruise_ki, 5);
  Serial.print("HIGH Kp/Ki: "); Serial.print(Kp, 5); Serial.print(" / "); Serial.println(Ki, 5);
  Serial.print("Boundaries LOW/MID/HIGH: "); Serial.print(low_speed_gain_end, 1); Serial.print(" / "); Serial.print(mid_speed_gain_end, 1); Serial.print(" / "); Serial.println(high_speed_gain_start, 1);
  Serial.print("Acceleration Kp/Ki: "); Serial.print(accel_Kp, 5); Serial.print(" / "); Serial.println(accel_Ki, 5);
  Serial.print("Feedforward static/Kv/Ka: "); Serial.print(motor_static_ff, 3); Serial.print(" / "); Serial.print(motor_speed_ff, 6); Serial.print(" / "); Serial.println(motor_accel_ff, 6);
  pid_autotune_print_config();
  Serial.println("=================================\n");
}

static bool handle_pid_command(const char *message)
{
  if (strncmp(message, "pid", 3) != 0 ||
      (message[3] != '\0' && message[3] != ' '))
    return false;

  char action[12] = {};
  char group[12] = {};
  char parameter[12] = {};
  float value = 0.0f;
  char extra = '\0';
  const int fields = sscanf(message, "pid %11s %11s %11s %f %c", action, group, parameter, &value, &extra);
  if (fields < 1 || strcmp(action, "help") == 0) {
    print_pid_help();
    return true;
  }
  if (strcmp(action, "show") == 0) {
    print_pid_settings(false);
    return true;
  }
  if (strcmp(action, "export") == 0) {
    print_pid_settings(true);
    return true;
  }
  if (strcmp(action, "test") == 0) {
    float speed = 0.0f;
    if (sscanf(message, "pid test %f %c", &speed, &extra) != 1 ||
        !isfinite(speed) || fabsf(speed) > 1000.0f) {
      Serial.println("Usage: pid test <speed_mm_s>");
      return true;
    }
    mode_switch(MODE_MANUAL);
    mode_manual_set_speed((int)roundf(speed));
    Serial.print("PID test running at "); Serial.print(speed, 1);
    Serial.println(" mm/s. Send 'z' to stop.");
    return true;
  }
  if (strcmp(action, "tune") == 0) {
    float speed = 0.0f, baseline = 0.0f, relay = 0.0f;
    if (sscanf(message, "pid tune %f %f %f %c", &speed, &baseline, &relay, &extra) != 3 ||
        !isfinite(speed) || !isfinite(baseline) || !isfinite(relay) ||
        !pid_autotune_configure(speed, baseline, relay)) {
      Serial.println("Invalid tune values. Use: pid tune <speed> <baseline_PWM> <relay_step>");
      Serial.println("Requirements: speed >= 40, PWM within motor range, step >= 2.");
      return true;
    }
    pid_autotune_print_config();
    mode_switch(MODE_PID_AUTOTUNE);
    return true;
  }
  if (strcmp(action, "set") != 0 || fields != 4 || !isfinite(value)) {
    Serial.println("Invalid PID command. Send 'pid help'.");
    return true;
  }

  float *destination = nullptr;
  if (strcmp(group, "low") == 0)
    destination = strcmp(parameter, "kp") == 0 ? &low_speed_cruise_kp : strcmp(parameter, "ki") == 0 ? &low_speed_cruise_ki : nullptr;
  else if (strcmp(group, "mid") == 0)
    destination = strcmp(parameter, "kp") == 0 ? &mid_speed_cruise_kp : strcmp(parameter, "ki") == 0 ? &mid_speed_cruise_ki : nullptr;
  else if (strcmp(group, "high") == 0)
    destination = strcmp(parameter, "kp") == 0 ? &Kp : strcmp(parameter, "ki") == 0 ? &Ki : nullptr;
  else if (strcmp(group, "accel") == 0)
    destination = strcmp(parameter, "kp") == 0 ? &accel_Kp : strcmp(parameter, "ki") == 0 ? &accel_Ki : nullptr;
  else if (strcmp(group, "ff") == 0)
    destination = strcmp(parameter, "static") == 0 ? &motor_static_ff : strcmp(parameter, "kv") == 0 ? &motor_speed_ff : strcmp(parameter, "ka") == 0 ? &motor_accel_ff : nullptr;
  else if (strcmp(group, "bound") == 0)
    destination = strcmp(parameter, "low") == 0 ? &low_speed_gain_end : strcmp(parameter, "mid") == 0 ? &mid_speed_gain_end : strcmp(parameter, "high") == 0 ? &high_speed_gain_start : nullptr;

  if (!destination || value < 0.0f || value > 1000.0f) {
    Serial.println("Unknown setting or unsafe value. Send 'pid help'.");
    return true;
  }
  const float old_value = *destination;
  *destination = value;
  if (!(low_speed_gain_end < mid_speed_gain_end &&
        mid_speed_gain_end < high_speed_gain_start)) {
    *destination = old_value;
    Serial.println("Rejected: boundaries must satisfy LOW < MID < HIGH.");
    return true;
  }
  pid_integral = 0.0f;
  accel_pid_integral = 0.0f;
  Serial.print("Set "); Serial.print(group); Serial.print(" ");
  Serial.print(parameter); Serial.print(" = "); Serial.println(value, 6);
  return true;
}

static bool handle_seat_command(const char *message)
{
  if (strncmp(message, "seat", 4) != 0 ||
      (message[4] != '\0' && message[4] != ' '))
    return false;

  if (strcmp(message, "seat show") == 0) {
    if (current_mode != MODE_OBSTACLE_SEAT_TEST)
      Serial.println("Start the stationary seat test with S1 or S-1 first.");
    else
      obstacle_seat_test_show();
    return true;
  }
  if (strcmp(message, "seat clear") == 0) {
    if (current_mode != MODE_OBSTACLE_SEAT_TEST)
      Serial.println("No stationary seat test is active.");
    else
      obstacle_seat_test_clear();
    return true;
  }

  int section = -1;
  int station = -1;
  char side = '?';
  int range = -1;
  const char *argument = message;
  int fields = 0;
  if (strncmp(message, "seat expect", 11) == 0 &&
      isspace(static_cast<unsigned char>(message[11]))) {
    argument = message + 11;
    if (RuntimeSafety::integerToken(argument, section) &&
        RuntimeSafety::integerToken(argument, station)) {
      while (isspace(static_cast<unsigned char>(*argument))) ++argument;
      if (*argument) side = *argument++;
      if (RuntimeSafety::integerToken(argument, range) && RuntimeSafety::argumentEnd(argument))
        fields = 4;
    }
  }
  bool accepted = false;
  if (fields == 4 && section >= 0 && section <= 3 &&
      station >= 0 && station <= 2 && range >= 150 && range <= 1000 &&
      current_mode == MODE_OBSTACLE_SEAT_TEST) {
    accepted = obstacle_seat_test_expect(
        static_cast<uint8_t>(section),
        static_cast<uint8_t>(station),
        side,
        static_cast<float>(range));
  }
  if (!accepted) {
    Serial.print("[SEAT CMD] rejected fields="); Serial.print(fields);
    Serial.print(" mode="); Serial.print(mode_name(current_mode));
    Serial.print(" section="); Serial.print(section);
    Serial.print(" station="); Serial.print(station);
    Serial.print(" side="); Serial.print(side);
    Serial.print(" range="); Serial.println(range);
    Serial.println("Usage while S1/S-1 is active: seat expect <section 0-3> <station 0-2> <L|R> <range 150-1000 mm>");
  }
  return true;
}

static bool handle_camera_drive_command(const char *message)
{
  if (strncmp(message, "camdrive", 8) != 0 ||
      (message[8] != '\0' && message[8] != ' '))
    return false;

  float travel_mm = CAMERA_DRIVE_CAL_DEFAULT_TRAVEL_MM;
  char extra = '\0';
  if (strcmp(message, "camdrive") != 0 &&
      sscanf(message, "camdrive %f %c", &travel_mm, &extra) != 1)
  {
    Serial.println("Usage: camdrive [reverse-distance-mm]");
    Serial.println("Place the pillar touching the robot front before starting.");
    return true;
  }

  if (!camera_distance_cal_configure(travel_mm))
  {
    Serial.println("Reverse distance must be 250..1800 mm.");
    return true;
  }
  select_temporary_mode(MODE_CAMERA_DISTANCE_CAL);
  return true;
}

static void print_serial_command_info()
{
  Serial.println("\n===== SERIAL COMMANDS =====");
  Serial.println("Mode selection is temporary until reset; reset uses config.h STARTUP_ROBOT_MODE.");
  Serial.println("park cw / park ccw : Entry-only parking practice; drive OFF, surveyed axle pose required");
  Serial.println("park cw fixed : CW corner approach and fixed parking sequence; select with drive OFF");
  Serial.println("park stop  : Stop parking practice; reposition before a new start");
  Serial.println("i          : Show this command list");
  Serial.println("m          : Select MANUAL mode");
  Serial.println("l          : Start OPEN CHALLENGE mode");
  Serial.println("O          : OBSTACLE CHALLENGE, official 2026 layout");
  Serial.println("O3         : OBSTACLE CHALLENGE, check every station");
  Serial.println("X1 / X-1   : One-lap EMPTY-TRACK path test (left/right)");
  Serial.println("X0         : Stop EMPTY-TRACK path test");
  Serial.println("Y1 / Y-1   : LIVE path test; PARKING EXIT IS BYPASSED");
  Serial.println("               Never use Y while the robot is in the parking lot");
  Serial.println("Y0         : Stop LIVE obstacle path test");
  Serial.println("S1 / S-1   : Stationary seat-snap test (left/right geometry)");
  Serial.println("S0         : Stop and clear stationary seat-snap test");
  Serial.println("seat expect <section> <station> <L|R> <range_mm>");
  Serial.println("seat clear / seat show : Reset or inspect seat-test state");
  Serial.println("b1 / b0    : Start / stop OBSTACLE BENCH mode");
  Serial.println("c<mm>      : CAMERA CALIBRATION at measured pillar distance");
  Serial.println("camshot    : Export one RGB565 image, c0 mode / drive OFF only");
  Serial.println("camseat <x> <foot_y> : Ten stopped green-seat frames, c0 / drive OFF");
  Serial.println("camdrive [reverse-mm] : Pillar-touch reverse camera calibration");
  Serial.println("C          : Start TURN RADIUS CALIBRATION mode");
  Serial.println("B          : Start SERVO CENTER CALIBRATION mode");
  Serial.println("y          : Start PID AUTOTUNE mode");
  Serial.println("M          : Start MOTOR MIN DC CALIBRATION mode");
  Serial.println("p / r      : Pause / resume current mode");
  Serial.println("z          : Stop active and pending mode");
  Serial.println("d<speed>   : Manual drive speed in mm/s");
  Serial.println("s<angle>   : Manual steering angle in degrees");
  Serial.println("a<value>   : Set acceleration in mm/s^2");
  Serial.println("u<distance>: Set navigation wall distance in mm");
  Serial.println("f / o      : General debug ON / OFF");
  Serial.println("n / g / v  : Print encoder / gyro / ToF data");
  Serial.println("gyrobench  : Compare gyro timing under stationary CPU load; enable LOW");
  Serial.println("gyrobench sweep / gyrobench legacy : Stationary poll-spacing comparison");
  Serial.println("tof help   : Stationary black/white ToF diagnostic test");
  Serial.println("tofpose help : Motor-locked production pose-correction test");
  Serial.println("t          : Print estimated position");
  Serial.println("j          : Print learned obstacle course map");
  Serial.println("k          : Print calibration data");
  Serial.println("q/w<val>   : Set cruise Kp / Ki");
  Serial.println("Q/W<val>   : Set acceleration Kp / Ki");
  Serial.println("E<val>     : Set acceleration feedforward Ka (val/1000)");
  Serial.println("P          : Print motor-controller status");
  Serial.println("pid help   : Guided PID setup, test and autotune commands");
  Serial.println("x          : Print steering timing");
  Serial.println("h          : Hold position");
  Serial.println("===========================\n");
}

// Time tracking
extern unsigned long current_time;
extern unsigned long last_pid_status_time;

// ==========================================
// SERIAL COMMUNICATION
// ==========================================

void check_serial_available()
{
  while (Serial.available() > 0) {
    const char c = Serial.read();
    if (discarding_message) {
      if (c == '\n') {
        discarding_message = false;
        Serial.println("Serial command too long; discarded.");
      }
      continue;
    }
    const int next = (head + 1) % BUFFER_SIZE;
    if (next == tail) {
      // Discard the entire line, never execute its truncated tail as a command.
      head = tail = 0;
      discarding_message = c != '\n';
      if (!discarding_message) Serial.println("Serial command too long; discarded.");
      continue;
    }
    ringBuffer[head] = c;
    head = next;
    if (c == '\n') processMessage();
  }
}

void processMessage()
{
  // Extract message from ring buffer
  char message[BUFFER_SIZE];
  int index = 0;

  while (tail != head)
  {
    char currentChar = ringBuffer[tail];
    tail = (tail + 1) % BUFFER_SIZE;

    if (currentChar == '\n')
    {
      break; // End of message
    }

    message[index++] = currentChar;
  }

  // Terminals commonly send CRLF. The ring-buffer framing consumes LF but
  // leaves CR in the message, which makes strict multi-word parsers see an
  // unexpected extra argument. Remove trailing line/field whitespace before
  // dispatch while preserving whitespace inside commands.
  while (index > 0 &&
         (message[index - 1] == '\r' ||
          message[index - 1] == ' ' ||
          message[index - 1] == '\t'))
  {
    --index;
  }
  message[index] = '\0'; // Null-terminate
  if (index == 0) return;

  // A complete command proves that a laptop terminal is connected. Allow its
  // response to be printed in full, then restore safe unplugging for any mode.
  robot_logger.allow_blocking_terminal_output();
  parseMessage(message);
  if (current_mode != MODE_NONE || pending_mode != MODE_NONE ||
      tof_pose_diagnostic_active())
    robot_logger.protect_from_terminal_disconnect();
}

static bool gyro_bench_drive_inhibited()
{
  return digitalRead(ENABLE_SWITCH_PIN) == LOW && !system_enabled &&
         current_mode == MODE_NONE && dc_state == DC_DISABLED;
}

static bool gyro_bench_window(const char *name, uint32_t duration_ms, uint32_t poll_interval_ms)
{
  gyro_begin_run_metrics();
  const uint32_t started_ms = millis();
  uint32_t last_poll_ms = started_ms;
  volatile uint32_t workload = 1;
  while (uint32_t(millis() - started_ms) < duration_ms) {
    if (!gyro_bench_drive_inhibited()) {
      Serial.println("[GYRO BENCH] aborted=enable_or_drive_state");
      return false;
    }
    for (unsigned i = 0; i < 128; ++i)
      workload = workload * 1664525U + 1013904223U;
    const uint32_t now_ms = millis();
    if (poll_interval_ms && uint32_t(now_ms - last_poll_ms) >= poll_interval_ms) {
      last_poll_ms = now_ms;
      update_gyro();
    }
  }
  const uint32_t age_ms = gyro_service_report_age_ms();
  char line[128];
  snprintf(line, sizeof(line), "[GYRO BENCH] phase=%s elapsed_ms=%lu last_report_age_ms=%lu",
           name, (unsigned long)(millis() - started_ms), (unsigned long)age_ms);
  Serial.println(line);
  gyro_log_run_metrics();
  return true;
}

static void run_gyro_bench(bool sweep, bool legacy_wait)
{
  if (!gyro_bench_drive_inhibited()) {
    Serial.println("[GYRO BENCH] refused; disable drive and stop the active mode first.");
    return;
  }
  // Clear any startup/manual/save-resume request before blocking the loop.
  mode_stop_all();
  if (!gyro_set_bench_legacy_spi_wait(legacy_wait)) {
    Serial.println("[GYRO BENCH] refused; legacy wait needs the main-loop build.");
    return;
  }
  Serial.println(legacy_wait ? "[GYRO BENCH] transport=legacy" : "[GYRO BENCH] transport=bounded");
  bool complete;
  if (sweep) {
    complete = gyro_bench_window("poll_7ms", 1000, 7) &&
        gyro_bench_window("poll_13ms", 1000, 13) &&
        gyro_bench_window("poll_26ms", 1000, 26) &&
        gyro_bench_window("poll_73ms", 1000, 73) &&
        gyro_bench_window("poll_180ms", 1600, 180) &&
        gyro_bench_window("after_sweep", 500, 1);
  } else {
    complete = gyro_bench_window("frequent_poll", 380, 1) &&
      gyro_bench_window("blocked", 380, 0) &&
      gyro_bench_window("after_block", 380, 1) &&
      gyro_bench_window("repeated_load", 500, 25);
  }
  gyro_set_bench_legacy_spi_wait(false);
  if (complete) {
    Serial.println("[GYRO BENCH] complete; drive remains disabled.");
  }
}

void parseMessage(char *msg)
{
  if (!msg) return;
  while (isspace(static_cast<unsigned char>(*msg))) ++msg;
  if (!*msg) return;
  const bool gyro_sweep = strcmp(msg, "gyrobench sweep") == 0;
  const bool gyro_legacy = strcmp(msg, "gyrobench legacy") == 0;
  if (gyro_sweep || gyro_legacy || strcmp(msg, "gyrobench") == 0) {
    run_gyro_bench(gyro_sweep || gyro_legacy, gyro_legacy);
    return;
  }
  if (strcmp(msg, "camshot") == 0) {
    camera_snapshot_export();
    return;
  }
  if (strncmp(msg, "camseat", 7) == 0 &&
      (msg[7] == '\0' || msg[7] == ' ')) {
    int image_x = 0;
    int foot_y = 0;
    const char *argument = msg + 7;
    if (!RuntimeSafety::integerToken(argument, image_x) ||
        !RuntimeSafety::integerToken(argument, foot_y) ||
        !RuntimeSafety::argumentEnd(argument)) {
      Serial.println("Usage: camseat <image_x 30..290> <foot_y 105..205>");
      return;
    }
    camera_green_seat_diagnostic(image_x, foot_y);
    return;
  }
  if (strcmp(msg, "reversegyro") == 0) {
    select_temporary_mode(MODE_REVERSE_GYRO_TEST);
    return;
  }
  if (handle_pid_command(msg))
    return;
  if (handle_seat_command(msg))
    return;
  if (handle_camera_drive_command(msg))
    return;
  if (tof_diagnostic_handle_command(msg))
    return;
  if (tof_pose_diagnostic_handle_command(msg))
    return;

  if (strncmp(msg,"park",4)==0) {
    if (strcmp(msg,"park stop")==0) {
      if (current_mode==MODE_FINAL_PARKING_PRACTICE || pending_mode==MODE_FINAL_PARKING_PRACTICE)
        mode_stop_all();
      return;
    }
    const bool fixed_sequence=strcmp(msg,"park cw fixed")==0;
    if (!fixed_sequence && strcmp(msg,"park cw")!=0 && strcmp(msg,"park ccw")!=0) {
      Serial.println("Usage: park cw / park ccw / park cw fixed / park stop");
      return;
    }
    if (system_enabled) {
      Serial.println("Switch drive OFF and place the car at the practice start first.");
      return;
    }
    mode_stop_all();
    mode_parking_practice_set_turn_sign(strcmp(msg,"park ccw")==0 ? 1:-1, fixed_sequence);
    select_temporary_mode(MODE_FINAL_PARKING_PRACTICE);
    return;
  }

  char command = '\0';
  int value = 0;
  char *beg = nullptr;
  if (!RuntimeSafety::legacyCommand(msg, command, value, beg)) {
    Serial.println("Invalid command argument; no action taken.");
    return;
  }
  bool safe_value = true;
  switch (command) {
    case 'd': safe_value = value >= -1000 && value <= 1000; break;
    case 's': safe_value = value >= -MAX_STEERING && value <= MAX_STEERING; break;
    case 'q': case 'Q': safe_value = value >= 0 && value <= 10000; break;
    case 'w': case 'W': safe_value = value >= 0 && value <= 100000; break;
    case 'E': safe_value = value >= 0 && value <= 1000000; break;
    case 'a': safe_value = value >= 0 && value <= 10000; break;
    case 'u': safe_value = value > 0 && value <= TOF_MAX_LONG_DISTANCE_MM; break;
    default: break;
  }
  if (!safe_value) {
    Serial.println("Command value outside supported range; no action taken.");
    return;
  }

  // Execute command
  switch (command)
  {
  case 'd':
    // Direct drive commands consistently select manual mode.
    mode_switch(MODE_MANUAL);
    mode_manual_set_speed(value);
    break;

  case 's':
    mode_switch(MODE_MANUAL);
    set_steering(value);
    break;

  case 'n':
    // Print distance
    Serial.println(get_distance());
    break;

  case 'p':
    // Pause active mode and remember it for resume.
    mode_pause();
    break;

  case 'h':
    mode_switch(MODE_HOLD);
    break;

  case 'q':
    // Tune Kp
    Kp = value / 10.0;
    Serial.print("Kp: ");
    Serial.println(Kp);
    break;

  case 'w':
    // Tune Ki
    Ki = value / 100.0;
    Serial.print("Ki: ");
    Serial.println(Ki);
    break;

  case 'e':
    Serial.println("Motor D term is disabled; use q/w for cruise PI.");
    break;

  case 'Q':
    accel_Kp = value / 10.0f;
    Serial.print("Acceleration Kp: ");
    Serial.println(accel_Kp);
    break;

  case 'W':
    accel_Ki = value / 100.0f;
    Serial.print("Acceleration Ki: ");
    Serial.println(accel_Ki);
    break;

  case 'E':
    motor_accel_ff = value / 1000.0f;
    Serial.print("Acceleration feedforward Ka: ");
    Serial.println(motor_accel_ff, 4);
    break;

  case 'P':
    pid_config_print();
    break;

  case 'g':
    // Print gyro heading
    Serial.println(get_angle());
    break;

  case 'v':
    // Print ToF distances
    Serial.print("LEFT: ");
    Serial.print(get_tof_distance(TOF_LEFT), 1);
    Serial.print(" RIGHT: ");
    Serial.print(get_tof_distance(TOF_RIGHT), 1);
    Serial.print(" REAR: ");
    Serial.println(get_tof_distance(TOF_REAR), 1);
    break;

  case 'a':
    // Set acceleration
    set_acceleration(value);
    break;

  case 'r':
    mode_resume();
    break;

  case 'x':
    // Print steering timing
    Serial.print("Steering diff: ");
    Serial.print(steering_diff);
    Serial.println(" us");
    break;

  case 'm':
    // Enter direct manual control.
    select_temporary_mode(MODE_MANUAL);
    break;

  case 'l':
    // Start Open Challenge.
    select_temporary_mode(MODE_OPEN_CHALLENGE);
    break;

  case 'z':
    mode_stop_all();
    break;

  case 'u':
    // Set wall target distance
    navigation_set_target_distance(value);
    break;

  case 'i':
    print_serial_command_info();
    break;

  case 'f':
    // Enable general debug output
    general_debug_set(true);
    break;

  case 'o':
    // Disable general debug output
    general_debug_set(false);
    break;

  case 'b':
    // Stationary obstacle test: b1 = mode on, b0 = stop.
    if (value != 0)
      select_temporary_mode(MODE_OBSTACLE_BENCH);
    else if (current_mode == MODE_OBSTACLE_BENCH)
      mode_stop_all();
    break;

  case 'c':
    // Stationary live camera calibration. Supplying the measured
    // camera-to-pillar distance enables focal-length samples and averages.
    if (value < 0 || value > 2000)
    {
      Serial.println("Usage: c<distance_mm>, for example c250 (c0 = diagnostics only)");
    }
    else
    {
      camera_calibration_set_reference_distance(static_cast<float>(value));
      select_temporary_mode(MODE_CAMERA_CALIBRATION);
    }
    break;

  case 'O':
    // The same challenge implementation serves both layouts. Select before
    // enabling motion, so a running or paused drive cannot change its rule.
    if (*beg != '\0' && strcmp(beg, "3") != 0)
    {
      Serial.println("Usage: O (official layout) or O3 (check every station)");
      break;
    }
    if (system_enabled || current_mode == MODE_OBSTACLE_CHALLENGE)
    {
      Serial.println("Disable the robot and stop the active run with z before changing obstacle layout.");
      break;
    }
    obstacle_path_set_section_layout_mode(
        *beg == '3' ? OBSTACLE_SECTION_LAYOUT_CHECK_ALL
                    : OBSTACLE_SECTION_LAYOUT_OFFICIAL);
    Serial.print("Obstacle section layout: ");
    Serial.println(obstacle_path_section_layout_mode() ==
                       OBSTACLE_SECTION_LAYOUT_CHECK_ALL
        ? "CHECK_ALL_STATIONS" : "OFFICIAL_2026");
    select_temporary_mode(MODE_OBSTACLE_CHALLENGE);
    break;

  case 'X':
    // Isolated one-lap Pure Pursuit test. Camera steering and ToF pose
    // correction are disabled; ToF remains active only as a safety stop.
    if (value == 0)
    {
      if (current_mode == MODE_OBSTACLE_PATH_TEST ||
          pending_mode == MODE_OBSTACLE_PATH_TEST)
        mode_stop_all();
      else
        Serial.println("No empty-track path test is active.");
    }
    else if (value == 1 || value == -1)
    {
      obstacle_path_test_set_turn_sign(value);
      select_temporary_mode(MODE_OBSTACLE_PATH_TEST);
    }
    else
    {
      Serial.println("Usage: X1 (left/CCW), X-1 (right/CW), X0 (stop)");
    }
    break;

  case 'Y':
    if (value == 0)
    {
      if (current_mode == MODE_OBSTACLE_LIVE_TEST ||
          pending_mode == MODE_OBSTACLE_LIVE_TEST)
        mode_stop_all();
      else
        Serial.println("No live obstacle path test is active.");
    }
    else if (value == 1 || value == -1 || value == 3 || value == -3)
    {
      Serial.println(
          "WARNING: LIVE path test bypasses parking exit. Robot must already "
          "be at the validated field-path start pose.");
      if (current_mode == MODE_OBSTACLE_LIVE_TEST ||
          pending_mode == MODE_OBSTACLE_LIVE_TEST)
        mode_stop_all();
      obstacle_live_test_set_turn_sign(value);
      obstacle_live_test_set_lap_target(abs(value) == 3 ? 3 : 1);
      select_temporary_mode(MODE_OBSTACLE_LIVE_TEST);
    }
    else
    {
      Serial.println(
          "Usage: Y1/Y-1 (one lap), Y3/Y-3 (three laps), Y0 (stop)");
    }
    break;

  case 'S':
    if (value == 0)
    {
      if (current_mode == MODE_OBSTACLE_SEAT_TEST ||
          pending_mode == MODE_OBSTACLE_SEAT_TEST)
        mode_stop_all();
      else
        Serial.println("No stationary seat test is active.");
    }
    else if (value == 1 || value == -1)
    {
      // Restart even when switching directly between S1 and S-1; mode_switch
      // intentionally treats selecting the current enum as a no-op.
      if (current_mode == MODE_OBSTACLE_SEAT_TEST ||
          pending_mode == MODE_OBSTACLE_SEAT_TEST)
        mode_stop_all();
      obstacle_seat_test_set_turn_sign(value);
      select_temporary_mode(MODE_OBSTACLE_SEAT_TEST);
    }
    else
    {
      Serial.println("Usage: S1 (left/CCW), S-1 (right/CW), S0 (stop)");
    }
    break;

  case 'j':
    // Print the currently learned four-section obstacle map.
    course_map_print();
    break;

  case 'C':
    // Start turn-radius calibration (uppercase avoids the camera command).
    select_temporary_mode(MODE_TURN_RADIUS_CAL);
    break;

  case 'B':
    // Start straight servo-center calibration (uppercase avoids bench test).
    select_temporary_mode(MODE_SERVO_CENTER_CAL);
    break;

  case 'y':
    // Start PID autotune.
    select_temporary_mode(MODE_PID_AUTOTUNE);
    break;

  case 'M':
    // Start motor minimum DC calibration (uppercase avoids manual mode).
    select_temporary_mode(MODE_MOTOR_MIN_CAL);
    break;

  case 't':
    // Print current dead-reckoning position.
    position_print();
    break;

  case 'k':
    // Print turn-radius calibration data.
    if (calibration_has_data()) {
      calibration_print_results();
    } else {
      Serial.println("No calibration data available. Run 'C' first.");
    }
    break;

  default:
    Serial.println("Unknown command");
    break;
  }
}

void pid_config_print()
{
  if (current_time - last_pid_status_time > STATUS_PRINT_INTERVAL_US)
  {
    last_pid_status_time = current_time;

    Serial.print("target_speed: ");
    Serial.print(target_speed);
    Serial.print(" current_speed: ");
    Serial.print(current_speed);
    Serial.print(" measured_speed: ");
    Serial.print(measured_speed);
    Serial.print(" dc_current_dc: ");
    Serial.print(dc_current_dc);
    Serial.print(" phase: ");
    Serial.print((int)drive_control_phase);
    Serial.print(" accel: ");
    Serial.print(current_acceleration);
    Serial.print(" measured_accel: ");
    Serial.print(measured_acceleration);
    Serial.print(" accel_command: ");
    Serial.print(commanded_acceleration);
    Serial.print(" accel_limit: ");
    Serial.print(active_acceleration_limit);
    Serial.print(" cruise_Kp: ");
    Serial.print(Kp);
    Serial.print(" cruise_Ki: ");
    Serial.print(Ki);
    Serial.print(" active_cruise_Kp: ");
    Serial.print(active_cruise_kp);
    Serial.print(" active_cruise_Ki: ");
    Serial.print(active_cruise_ki);
    Serial.print(" accel_Kp: ");
    Serial.print(accel_Kp);
    Serial.print(" accel_Ki: ");
    Serial.print(accel_Ki);
    Serial.print(" ff_Kv: ");
    Serial.print(motor_speed_ff);
    Serial.print(" speed_error: ");
    Serial.print(current_speed - measured_speed);
    Serial.print(" pid_integral: ");
    Serial.print(pid_integral);
    Serial.print(" accel_integral: ");
    Serial.print(accel_pid_integral);
    Serial.print(" dc_out: ");
    Serial.print(dc_out);
    Serial.print(" low_speed_pulse_density: ");
    Serial.print(low_speed_pulse_density_active ? "active" : "off");
    Serial.print(" pulse_slots/on: ");
    Serial.print(low_speed_pulse_density_slots);
    Serial.print("/");
    Serial.print(low_speed_pulse_density_powered_slots);
    Serial.print(" pid_before_checking: ");
    Serial.print(pid_before_checking);
    Serial.print("\r\n");
  }
}

// ==========================================
// INITIALIZATION
// ==========================================

void serial_setup()
{
  Serial.begin(SERIAL_BAUD);
  
  // Do not block autonomous startup waiting for a USB terminal. The RAM logger
  // captures boot diagnostics, and the Obstacle Challenge blue-ready light can
  // only become meaningful after the rest of setup (including the camera) runs.

  Serial.println("===== SERIAL INITIALIZED =====");
}
