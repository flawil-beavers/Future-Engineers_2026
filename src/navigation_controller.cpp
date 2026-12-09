/**
 * @file navigation_controller.cpp
 * @brief Gyro-Stabilized Wall Following Control Implementation
 * 
 * This module implements a hybrid navigation strategy:
 * 1. Primary Control: Gyroscope-based PD loop maintains a global grid heading (0, 90, 180, 270).
 * 2. Secondary Control: ToF-based PD loop maintains a lateral offset from the wall.
 * 3. Geometric Correction: Wall distance is corrected using the gyro angle to ensure
 *    accuracy even when the robot is not perfectly parallel to the wall.
 * 
 * State Machine:
 * - NAV_IDLE: Waiting for activation.
 * - NAV_FOLLOWING: Moving straight using Gyro + ToF.
 * - NAV_TURNING: Executing a 90-degree pivot turn based on gyro feedback.
 * - NAV_STOPPED: Mission complete (3 rounds finished).
 */

#include "navigation_controller.h"
#include "mode_manager.h"
#include "position_estimator.h"
#include "config.h"
#include "motor_control.h"
#include "drive_profile.h"
#include "sensors.h"
#include "runtime_safety.h"
#include "logger.h"
#define Serial robot_logger


// Encoder access is provided by motor_control.h.
extern float current_distance;
extern void sensors_set_tof_timing_budget(uint32_t budget_us);
extern uint32_t sensors_initial_tof_timing_budget;
extern float get_tof_raw_distance(TofSensor sensor);
extern float get_tof_signal_rate(TofSensor sensor);
extern float get_tof_sigma(TofSensor sensor);

// ==========================================
// STATE VARIABLES
// ==========================================

NavigationState nav_state = NAV_IDLE;
NavigationState nav_last_state = NAV_IDLE;

// Wall following parameters
float nav_target_distance = 300.0;     // 300mm target distance from wall
float nav_wall_margin = TOF_MAX_RELIABLE_DISTANCE_MM; // Threshold to detect gap/open space (mm)
int nav_turn_angle = 0;                // +90 or -90 degrees
WallSide nav_following_wall = SIDE_UNKNOWN; // Which wall are we following

// Gyro following parameters
float nav_gyro_target = 0;             // Target gyro angle
float nav_gyro_kp = 2.5;               // Proportional gain
float nav_gyro_kd = 0.05;              // Derivative gain
float nav_last_gyro_error = 0;
float nav_steering_filter = 0.0f;

// Timing and control
float nav_turn_start_angle = 0;
float nav_corner_phase_start_distance = 0;

// Round counting
int nav_turn_count = 0;
float nav_start_angle = 0;
float nav_start_distance = 0;
int nav_completed_rounds = 0;

// Speed parameters
float nav_normal_speed = 300.0;        // Default normal speed (mm/s) 400 is the maximal speed without stalling on the 50:1 motor

// Internal logic flags
bool nav_searching_for_wall = false;   // True when waiting to "re-acquire" a wall after a turn
bool nav_long_range_active = false;    // Tracks if ToF is in discovery (slow) mode
bool nav_obstacle_mode = false;
bool nav_soft_stop_started = false;
bool nav_soft_stop_complete = false;
static bool nav_open_caution = false;
static float nav_open_turn_speed = OPEN_CAUTION_SPEED_MM_S;
static bool nav_open_acceleration_active = false;
static int nav_saved_acceleration = DEFAULT_ACCELERATION;
static float nav_open_straight_lengths[4] = {};
uint8_t nav_corner_gap_samples = 0;
RuntimeSafety::FreshSampleCounter nav_gap_confirm[TOF_SIDE_COUNT];
float nav_wall_correction_resume_distance = 0;

// PD Controller
float nav_pd_kp = 0.5;                 // Proportional gain
float nav_pd_kd = 0.01;                // Derivative gain
float nav_last_distance_error = 0;

// Telemetry and Debug
bool nav_debug_enabled = false;

// Time tracking
extern unsigned long current_time;
extern float last_loop_time;

// ==========================================
// HELPER FUNCTIONS
// ==========================================

// Predict the existing jerk-limited motor profile, rather than treating a
// lower speed command as instantaneous braking. This is Open-only; no motor
// tuning or Obstacle profile is changed. Physical tracking still needs a run.
static float open_braking_distance(float terminal_speed)
{
  float speed = fmaxf(0.0f, fmaxf(current_speed, measured_speed));
  if (speed <= terminal_speed && current_acceleration <= 0.0f)
    return OPEN_BRAKE_RESERVE_MM;
  float acceleration = fmaxf(0.0f, current_acceleration);
  float distance = speed * OPEN_BRAKE_REACTION_S +
      0.5f * acceleration * OPEN_BRAKE_REACTION_S * OPEN_BRAKE_REACTION_S;
  speed += acceleration * OPEN_BRAKE_REACTION_S;
  float limit = 0.0f;
  for (int step = 0; step < 1000; ++step) {
    distance += DriveProfile::advance(speed, acceleration, limit,
        static_cast<int>(terminal_speed), 0.010f, acc,
        OPEN_ACCEL_RELEASE_JERK_MM_SSS);
    if (speed <= terminal_speed && acceleration <= 0.0f)
      return distance + OPEN_BRAKE_RESERVE_MM;
  }
  // A disabled/invalid acceleration limit must never authorize more sprint.
  return INFINITY;
}

static void open_record_straight()
{
  // The initial start can be halfway down a straight; never learn that
  // partial length. Section zero first becomes measurable after turn four.
  if (nav_obstacle_mode || nav_turn_count <= 0)
    return;
  const float length = get_distance() - nav_start_distance;
  if (!isfinite(length) || length < OPEN_LEARN_MIN_STRAIGHT_MM ||
      length > OPEN_LEARN_MAX_STRAIGHT_MM)
    return;
  const int section = nav_turn_count % 4;
  float &stored = nav_open_straight_lengths[section];
  // A later/slower sensor confirmation must not lengthen the next sprint.
  stored = stored > 0.0f ? fminf(stored, length) : length;
  Serial.print("[OPEN] Learned section="); Serial.print(section);
  Serial.print(" straight_mm="); Serial.println(stored, 0);
}

static float open_straight_limit()
{
  // Learning only changes speed on laps two/three; turn detection and steering
  // still use the same fresh ToF confirmations and gyro targets.
  if (nav_turn_count >= 4 && nav_turn_count < 12) {
    const float learned = nav_open_straight_lengths[nav_turn_count % 4];
    if (learned > 0.0f)
      return learned - OPEN_LEARNED_STRAIGHT_RESERVE_MM;
  }
  return OPEN_STRAIGHT_CAUTION_DISTANCE_MM;
}

static float open_following_speed()
{
  const float caution_speed = fminf(nav_normal_speed, OPEN_SCAN_SPEED_MM_S);
  const float straight_limit = open_straight_limit();
  const float traveled = get_distance() - nav_start_distance;
  const float remaining = straight_limit - traveled;
  // The operator permits braking only after 1.5 m. This takes priority over
  // predictive braking, including a previously learned short section.
  if (!nav_open_caution && traveled >= OPEN_MIN_BRAKE_APPROACH_MM &&
      remaining <= open_braking_distance(caution_speed)) {
    nav_open_caution = true;
    Serial.print("[OPEN] Straight guard: limit_mm=");
    Serial.print(straight_limit, 0);
    Serial.print(" brake_at_mm=");
    Serial.println(get_distance() - nav_start_distance, 0);
  }
  // Discovery uses 300 ms ToF frames. Do not sprint before the first side is
  // known, or on the short final runout after turn twelve.
  if (nav_completed_rounds >= 3)
    return fminf(nav_normal_speed, OPEN_CAUTION_SPEED_MM_S);
  if (nav_open_caution || nav_following_wall == SIDE_UNKNOWN)
    return caution_speed;
  return fminf(nav_normal_speed, OPEN_STRAIGHT_SPEED_MM_S);
}

static void restore_open_acceleration()
{
  if (nav_open_acceleration_active) {
    set_acceleration(nav_saved_acceleration);
    nav_open_acceleration_active = false;
  }
}

/**
 * @brief Calculates the perpendicular distance to a wall.
 * 
 * Uses the current gyro heading relative to the target to calculate the 
 * incidence angle. Applies cosine correction to the raw ToF reading to 
 * find the true lateral distance, preventing "phantom" distance increases 
 * when the robot is tilted.
 */
float get_followed_wall_distance(WallSide side)
{
  TofSensor sensor = (side == SIDE_LEFT) ? TOF_LEFT : TOF_RIGHT;
  float raw_dist = get_tof_distance(sensor);

  if (nav_obstacle_mode &&
      (raw_dist <= 0 || raw_dist >= TOF_OUT_OF_RANGE_MM))
  {
    float fallback = get_tof_raw_distance(sensor);
    float signal = get_tof_signal_rate(sensor);
    float sigma = get_tof_sigma(sensor);
    if (fallback > 0 && fallback <= TOF_MAX_RELIABLE_DISTANCE_MM &&
        signal >= 0.15f && sigma <= 35.0f)
      raw_dist = fallback;
  }

  if (raw_dist <= 0 || raw_dist >= TOF_OUT_OF_RANGE_MM) {
    return raw_dist;
  }

  float angle_error_deg = get_angle() - nav_gyro_target;
  float incidence_angle_rad = angle_error_deg * PI / 180.0f;
  return raw_dist * cos(incidence_angle_rad);
}

float get_followed_wall_distance()
{
  if (nav_following_wall == SIDE_UNKNOWN)
  {
    float dist_l = get_tof_distance(TOF_LEFT);
    float dist_r = get_tof_distance(TOF_RIGHT);
    return (dist_l > dist_r) ? dist_l : dist_r;
  }
  return get_followed_wall_distance(nav_following_wall);
}

/**
 * @brief Logs detailed ToF sensor data and robot state to Serial.
 * 
 * @param reason A string describing the trigger for the log (e.g., state change)
 */
void log_tof_diagnostics(const char* reason)
{
  float dist_l = get_tof_distance(TOF_LEFT);
  float dist_r = get_tof_distance(TOF_RIGHT);
  float raw_l = get_tof_raw_distance(TOF_LEFT);
  float raw_r = get_tof_raw_distance(TOF_RIGHT);
  float sig_l = get_tof_signal_rate(TOF_LEFT);
  float sig_r = get_tof_signal_rate(TOF_RIGHT);
  float sigma_l = get_tof_sigma(TOF_LEFT);
  float sigma_r = get_tof_sigma(TOF_RIGHT);
  float current_deg = get_angle()-nav_start_angle;
  float distance_since_last_state = current_distance - nav_start_distance;

  Serial.print("[STATE CHANGE] "); Serial.println(reason);
  Serial.print("  LEFT:  Dist: "); Serial.print(dist_l, 0); Serial.print(" mm (Raw: "); Serial.print(raw_l, 0); 
  Serial.print(") | Sig: "); Serial.print(sig_l, 2); Serial.print(" | Sigma: "); Serial.println(sigma_l, 2);
  Serial.print("  RIGHT: Dist: "); Serial.print(dist_r, 0); Serial.print(" mm (Raw: "); Serial.print(raw_r, 0); 
  Serial.print(") | Sig: "); Serial.print(sig_r, 2); Serial.print(" | Sigma: "); Serial.println(sigma_r, 2);
  Serial.print("  Current angle: "); Serial.print(current_deg, 1); Serial.println("°");
  Serial.print("  Distance since last state: "); Serial.print(distance_since_last_state, 0); Serial.println(" mm");
}

// ==========================================
// STATE FUNCTIONS
// ==========================================

void state_stopped();

/**
 * @brief Idle state. Robot is stationary and waiting for activation.
 */
void state_idle()
{
  // Do nothing
}

/**
 * @brief Straight-line navigation logic.
 * 
 * Combined Control Law:
 * Steering = (Gyro_Error * Kp_g) + (Wall_Distance_Error * Kp_d)
 * 
 * This ensures the robot stays straight relative to the room while 
 * gently nudging away or toward the wall to maintain the gap.
 */
void state_following()
{
  // Finish takes priority over wall/gap acquisition and a possible 13th turn.
  if (!nav_obstacle_mode && nav_completed_rounds >= 3 &&
      get_distance() - nav_start_distance >= 500.0f) {
    nav_state = NAV_STOPPED;
    state_stopped();
    return;
  }
  // 0. Dynamic sensor configuration: increase range/sensitivity when side is unknown
  if (nav_following_wall == SIDE_UNKNOWN && !nav_long_range_active) {
    sensors_set_tof_timing_budget(300000); // 300ms for long-range discovery
    nav_long_range_active = true;
  } else if (nav_following_wall != SIDE_UNKNOWN && nav_long_range_active) {
    sensors_set_tof_timing_budget(sensors_initial_tof_timing_budget); // Restore initial value
    nav_long_range_active = false;
  }

  // 1. Primary: Gyro Heading Control
  float gyro_error = get_angle() - nav_gyro_target;
  float safe_loop_time = (last_loop_time > 0.001f) ? last_loop_time : 0.001f;
  float gyro_derivative = (gyro_error - nav_last_gyro_error) / safe_loop_time;
  float gyro_pd = navigation_compute_steering(
      gyro_error, nav_last_gyro_error, safe_loop_time);
  if (nav_obstacle_mode) {
    gyro_pd = 0.85f * gyro_error + 0.012f * gyro_derivative;
    if (gyro_pd > 24.0f) gyro_pd = 24.0f;
    if (gyro_pd < -24.0f) gyro_pd = -24.0f;
  }
  nav_last_gyro_error = gyro_error;

  // 2. Secondary: Wall Distance Correction
  float current_wall_distance = get_followed_wall_distance();
  float dist_pd = 0;

  /**
   * DETECTION LOGIC: Trigger Turn
   * 
   * If the wall disappears (reading exceeds margin), it indicates a corner.
   * The robot will increment its turn count and transition to NAV_TURNING.
   */
  // The initial position can be part-way along the start section, so its
  // first corner needs only a short lockout. After a known corner a new
  // straight is about one metre long; accepting another corner after only
  // 300 mm caused false turns after obstacle manoeuvres.
  float blind_dist =
      (nav_obstacle_mode && nav_turn_count > 0) ? 650.0f :
      ((nav_turn_count == 1) ? 600.0f : 300.0f);
  float wall_margin = nav_long_range_active ? 1500 : nav_wall_margin;
  bool beyond_blind_distance = nav_start_distance + blind_dist < get_distance();
  bool heading_plausible = fabs(gyro_error) < (nav_obstacle_mode ? 12.0f : 180.0f);
  // Counter slots share the ToF IDs (0 left, 1 right). WallSide separately
  // records the current tracking choice, including the initial search state.
  // Count each fresh sensor sequence once on its own side.
  for (uint8_t side=0; side<TOF_SIDE_COUNT; ++side) {
    TofDiagnosticSnapshot sample;
    const TofSensor sensor=static_cast<TofSensor>(side);
    const bool relevant=nav_following_wall==SIDE_UNKNOWN ||
        (nav_following_wall==SIDE_LEFT ? sensor==TOF_LEFT : sensor==TOF_RIGHT);
    const bool available=get_tof_diagnostic_snapshot(sensor,sample);
    const bool valid=available && get_tof_distance(sensor)>0;
    const float sideDistance=get_followed_wall_distance(
        sensor==TOF_LEFT ? SIDE_LEFT : SIDE_RIGHT);
    nav_gap_confirm[side].update(available ? sample.sequence : nav_gap_confirm[side].sequence,
        valid && relevant && beyond_blind_distance && heading_plausible &&
        sideDistance>wall_margin && sideDistance>0);
  }
  // Use the higher side count. A corner needs independent evidence on one side.
  nav_corner_gap_samples=nav_gap_confirm[0].count>nav_gap_confirm[1].count
      ? nav_gap_confirm[0].count : nav_gap_confirm[1].count;

  uint8_t required_gap_samples =
      nav_obstacle_mode ? 4 : OPEN_CORNER_CONFIRM_SAMPLES;
  if (nav_corner_gap_samples >= required_gap_samples)
  {
    const bool leftConfirmed=nav_gap_confirm[TOF_LEFT].count>=required_gap_samples;
    const bool rightConfirmed=nav_gap_confirm[TOF_RIGHT].count>=required_gap_samples;
    nav_corner_gap_samples = 0;
    for(auto &confirmation:nav_gap_confirm)confirmation.clearCount();
    if (nav_following_wall == SIDE_UNKNOWN)
    {
      // Searching for initial direction
      float dist_left = get_tof_distance(TOF_LEFT);
      float dist_right = get_tof_distance(TOF_RIGHT);
      if (leftConfirmed && dist_left > wall_margin && dist_left > 0)
      {
        nav_following_wall = SIDE_LEFT;
        nav_turn_angle = 90;
        Serial.print("Dist Left: ");
        Serial.println(dist_left);
      }
      else if (rightConfirmed && dist_right > wall_margin && dist_right > 0)
      {
        nav_following_wall = SIDE_RIGHT;
        nav_turn_angle = -90;
        Serial.print("Dist Right: ");
        Serial.println(dist_right);
      }
      else
        return;

      // Side determined. Restore budget immediately.
      sensors_set_tof_timing_budget(sensors_initial_tof_timing_budget);
      nav_long_range_active = false;
    }
    else
    {
      nav_turn_angle = (nav_following_wall == SIDE_LEFT) ? 90 : -90;
    }

    open_record_straight();
    nav_turn_count++;
    nav_completed_rounds = (int)(nav_turn_count / 4);

    log_tof_diagnostics("Corner detected -> TURNING");
    nav_state = NAV_TURNING;
    nav_turn_start_angle = get_angle();
    if (!nav_obstacle_mode) {
      // Freeze the approach classification at detection; arc travel must
      // not change a short fast turn into a slow turn halfway through.
      nav_open_turn_speed = get_distance() - nav_start_distance <
              OPEN_MIN_BRAKE_APPROACH_MM
          ? OPEN_STRAIGHT_SPEED_MM_S : OPEN_CAUTION_SPEED_MM_S;
      set_speed(fminf(nav_normal_speed, nav_open_turn_speed));
    }
    return;
  }

  /**
   * DISTANCE PD CONTROL
   * 
   * If a wall is within range, calculate the error from target (300mm).
   * This term is added to the gyro steering to gently nudge the robot 
   * away from or toward the wall while maintaining heading.
   */
  if (current_wall_distance > 0 && current_wall_distance < nav_wall_margin)
  {
    if (nav_searching_for_wall) {
      if (current_wall_distance < (nav_target_distance + 100.0)) nav_searching_for_wall = false;
    }

    const bool post_turn_gyro_only =
        nav_obstacle_mode &&
        get_distance() < nav_wall_correction_resume_distance;

    if (!nav_searching_for_wall && !post_turn_gyro_only) {
      float dist_error = current_wall_distance - nav_target_distance;
      float dist_derivative = (dist_error - nav_last_distance_error) / safe_loop_time;
      dist_pd = nav_pd_kp * dist_error + nav_pd_kd * dist_derivative;
      if (nav_obstacle_mode) {
        dist_pd = 0.18f * dist_error + 0.003f * dist_derivative;
        if (dist_pd > 14.0f) dist_pd = 14.0f;
        if (dist_pd < -14.0f) dist_pd = -14.0f;
      }
      nav_last_distance_error = dist_error;
    }
    if (nav_completed_rounds >= 3 && nav_start_distance + 500 < get_distance())
    {
      log_tof_diagnostics("Rounds finished -> STOPPED");
      nav_state = NAV_STOPPED;
    }

  }

  // Combine Steering: Gyro + Distance Correction
  float total_steering = gyro_pd;
  if (nav_following_wall == SIDE_LEFT) total_steering -= dist_pd;
  else if (nav_following_wall == SIDE_RIGHT) total_steering += dist_pd;

  // Clamp to physical servo limits
  if (total_steering > 60) total_steering = 60;
  if (total_steering < -60) total_steering = -60;

  servo_disabled = false;
  set_steering(total_steering);

  // An Ackermann-steered car needs a calm corner exit.  Keep the first part
  // of the new straight slow while gyro-only steering makes it parallel;
  // using the close return from the old wall here pulled the car across the
  // corridor in clockwise runs.
  const bool post_turn_gyro_only =
      nav_obstacle_mode &&
      get_distance() < nav_wall_correction_resume_distance;
  set_speed(nav_obstacle_mode
      ? (post_turn_gyro_only ? 160.0f : nav_normal_speed)
      : open_following_speed());
}

/**
 * @brief 90-degree Pivot Turn Logic.
 * 
 * Executes a high-angle turn while maintaining forward speed. 
 * The turn is concluded only once the gyroscope confirms the 
 * delta heading is >= 90 degrees.
 */
void state_turning()
{
  servo_disabled = false;
  const float cornerSteering =
      nav_obstacle_mode ? OBSTACLE_CORNER_STEERING : 25.0f;
  set_steering(
      nav_turn_angle > 0
          ? -cornerSteering
          : cornerSteering);
  if (nav_obstacle_mode)
  {
    set_speed(
        nav_turn_count <= 4
            ? OBSTACLE_FIRST_LAP_CORNER_SPEED
            : OBSTACLE_LATER_LAP_CORNER_SPEED);
  }
  else
  {
    set_speed(fminf(nav_normal_speed, nav_open_turn_speed));
  }

  if ((get_angle() - nav_turn_start_angle - nav_turn_angle) * nav_turn_angle/fabs(nav_turn_angle) > 0)
  {
    nav_gyro_target += nav_turn_angle;
    nav_last_gyro_error = 0;
    nav_searching_for_wall = true;
    nav_start_distance = get_distance();
    nav_open_caution = false;
    nav_wall_correction_resume_distance =
        nav_start_distance + (nav_obstacle_mode ? 300.0f : 0.0f);
    if (nav_obstacle_mode && nav_turn_count <= 4)
    {
      nav_corner_phase_start_distance = get_distance();
      log_tof_diagnostics("Turn arc finished -> FIRST-LAP REVERSING");
      nav_state = NAV_CORNER_REVERSING;
    }
    else
    {
      log_tof_diagnostics("Turn finished -> FOLLOWING");
      nav_state = NAV_FOLLOWING;
    }
    set_steering(0);
  }
}

void state_corner_reversing()
{
  servo_disabled = false;
  const float direction = (nav_turn_angle > 0) ? 1.0f : -1.0f;
  const float signed_overshoot =
      (get_angle() - nav_gyro_target) * direction;
  const float reverse_distance =
      fabsf(get_distance() - nav_corner_phase_start_distance);

  set_steering(
      nav_turn_angle > 0
          ? -OBSTACLE_FIRST_LAP_REVERSE_STEERING
          : OBSTACLE_FIRST_LAP_REVERSE_STEERING);
  set_speed(-OBSTACLE_FIRST_LAP_REVERSE_SPEED);

  if ((reverse_distance >=
           OBSTACLE_FIRST_LAP_REVERSE_MIN_MM &&
       signed_overshoot <=
           OBSTACLE_FIRST_LAP_REVERSE_TOLERANCE_DEG) ||
      reverse_distance >=
          OBSTACLE_FIRST_LAP_REVERSE_MAX_MM)
  {
    nav_corner_phase_start_distance = get_distance();
    nav_last_gyro_error = 0;
    nav_state = NAV_CORNER_ALIGNING;
    set_steering(0);
    Serial.print("[NAV] Reverse alignment complete distance=");
    Serial.print(reverse_distance, 0);
    Serial.print(" heading_error=");
    Serial.println(get_angle() - nav_gyro_target, 1);
  }
}

void state_corner_aligning()
{
  servo_disabled = false;
  const float heading_error = get_angle() - nav_gyro_target;
  const float align_distance =
      fabsf(get_distance() - nav_corner_phase_start_distance);

  float steering = 0.85f * heading_error;
  if (steering > 18.0f) steering = 18.0f;
  if (steering < -18.0f) steering = -18.0f;

  set_steering(static_cast<int>(steering));
  set_speed(OBSTACLE_FIRST_LAP_ALIGN_SPEED);

  const bool aligned =
      align_distance >= OBSTACLE_FIRST_LAP_ALIGN_MIN_MM &&
      fabsf(heading_error) <=
          OBSTACLE_FIRST_LAP_ALIGN_TOLERANCE_DEG;
  const bool distance_limit =
      align_distance >= OBSTACLE_FIRST_LAP_ALIGN_MAX_MM;

  if (aligned || distance_limit)
  {
    nav_start_distance = get_distance();
    nav_wall_correction_resume_distance = nav_start_distance + 200.0f;
    nav_searching_for_wall = true;
    nav_last_gyro_error = 0;
    nav_last_distance_error = 0;
    nav_state = NAV_FOLLOWING;
    set_steering(0);
    log_tof_diagnostics(
        aligned
            ? "First-lap corner aligned -> FOLLOWING"
            : "First-lap alignment distance limit -> FOLLOWING");
  }
}

/**
 * @brief Shutdown Logic.
 * 
 * Reached after 12 corners (3 laps). Stops motors and centers steering.
 */
void state_stopped()
{
  set_steering(0);
  if (!nav_soft_stop_started)
  {
    nav_soft_stop_started = true;
    set_speed(0);
    Serial.println("Mission complete: controlled deceleration started.");
  }

  if (fabsf(current_speed) > SOFT_STOP_SPEED_THRESHOLD_MMS ||
      fabsf(measured_speed) > SOFT_STOP_SPEED_THRESHOLD_MMS)
    return;

  if (!nav_soft_stop_complete)
  {
    stop(false);
    nav_soft_stop_complete = true;
    restore_open_acceleration();
    Serial.println("===== GYRO TASK COMPLETE =====");
    Serial.print("Total turns: "); Serial.print(nav_turn_count);
    Serial.print(" | Complete rounds: "); Serial.println(nav_completed_rounds);
    log_tof_diagnostics("Mission complete");
    robot_logger.write_to_usb();
  }
}


// ==========================================
// PUBLIC INTERFACE
// ==========================================

void navigation_setup()
{
  nav_state = NAV_IDLE;
  Serial.println("===== GYRO FOLLOWER INITIALIZED =====");
}

void navigation_update(bool enabled)
{
  if (enabled)
  {
    if (nav_state != nav_last_state) {
      nav_last_state = nav_state;
      Serial.print("State: "); Serial.println(navigation_state_string(nav_state));
    }

    switch (nav_state)
    {
    case NAV_IDLE: state_idle(); break;
    case NAV_FOLLOWING: state_following(); break;
    case NAV_TURNING: state_turning(); break;
    case NAV_CORNER_REVERSING: state_corner_reversing(); break;
    case NAV_CORNER_ALIGNING: state_corner_aligning(); break;
    case NAV_STOPPED: state_stopped(); break;
    }
  }


}

void navigation_enable()
{
  if (!nav_obstacle_mode && !nav_open_acceleration_active) {
    nav_saved_acceleration = static_cast<int>(acc);
    nav_open_acceleration_active = true;
    set_acceleration(OPEN_ACCELERATION_MM_SS);
  }
  static bool grid_captured = false;
  if (!grid_captured) {
    grid_captured = true;
  }

  nav_start_angle = get_angle();
  nav_start_distance = current_distance;
  nav_gyro_target = nav_start_angle;
  nav_wall_correction_resume_distance = nav_start_distance;
  
  log_tof_diagnostics("Manual enable -> FOLLOWING");
  nav_state = NAV_FOLLOWING;
  nav_soft_stop_started = false;
  nav_soft_stop_complete = false;
  nav_open_caution = false;
  nav_open_turn_speed = OPEN_CAUTION_SPEED_MM_S;
  for (float &length : nav_open_straight_lengths) length = 0.0f;
  nav_following_wall = SIDE_UNKNOWN;
  nav_turn_count = 0;
  nav_completed_rounds = 0;
  nav_last_distance_error = 0;
  nav_last_gyro_error = 0;
  navigation_reset_filter();
  for(auto &confirmation:nav_gap_confirm)confirmation=RuntimeSafety::FreshSampleCounter{};
  nav_searching_for_wall = false;
  nav_long_range_active = false;

  dc_state = DC_ENABLED;
  servo_disabled = false;
  set_speed(nav_obstacle_mode ? nav_normal_speed : open_following_speed());
  
  Serial.print("Initial Task Grid Locked: "); Serial.println(nav_start_angle);
  Serial.println("Following GYRO heading primary, looking for walls...");
  Serial.println("\n===== GYRO FOLLOWING STARTED =====");
}

void navigation_disable()
{
  restore_open_acceleration();
  if (nav_long_range_active)
    sensors_set_tof_timing_budget(sensors_initial_tof_timing_budget);
  nav_long_range_active = false;
  log_tof_diagnostics("Manual disable -> IDLE");
  nav_state = NAV_IDLE;
  navigation_reset_filter();
  stop();
  set_steering(0);
  Serial.println("Navigation controller disabled");
}

NavigationState navigation_get_state()
{
  return nav_state;
}

const char* navigation_state_string(NavigationState _state)
{
  switch (_state)
  {
    case NAV_IDLE: return "IDLE";
    case NAV_FOLLOWING: return "FOLLOWING";
    case NAV_TURNING: return "TURNING";
    case NAV_CORNER_REVERSING: return "CORNER_REVERSING";
    case NAV_CORNER_ALIGNING: return "CORNER_ALIGNING";
    case NAV_STOPPED: return "STOPPED";
    default: return "UNKNOWN";
  }
}



bool navigation_is_complete()
{
  return nav_state == NAV_STOPPED && nav_soft_stop_complete;
}

void navigation_reset_filter()
{
  nav_steering_filter = 0.0f;
  nav_last_gyro_error = 0.0f;
}

float navigation_compute_steering(
    float heading_error_deg,
    float last_error_deg,
    float dt_s)
{
  if (dt_s < 1e-4f)
    dt_s = 1e-4f;

  float gyro_derivative =
      (heading_error_deg - last_error_deg) / dt_s;
  float raw_output =
      nav_gyro_kp * heading_error_deg +
      nav_gyro_kd * gyro_derivative;

  if (fabsf(raw_output) < 0.25f)
    raw_output = 0.0f;

  float alpha = constrain(dt_s / 0.06f, 0.1f, 0.6f);
  float filtered_output =
      nav_steering_filter +
      alpha * (raw_output - nav_steering_filter);

  float max_step = 90.0f * dt_s;
  if (filtered_output - nav_steering_filter > max_step)
    filtered_output = nav_steering_filter + max_step;
  else if (filtered_output - nav_steering_filter < -max_step)
    filtered_output = nav_steering_filter - max_step;

  nav_steering_filter = filtered_output;
  return nav_steering_filter;
}

float navigation_get_gyro_kp()
{
  return nav_gyro_kp;
}

float navigation_get_gyro_kd()
{
  return nav_gyro_kd;
}

void general_debug_set(bool enable)
{
  nav_debug_enabled = enable;
  Serial.println(enable ? "General debug ON" : "General debug OFF");
}

void navigation_print_debug()
{
  Serial.print(" | NavState: ");
  Serial.print(navigation_state_string(nav_state));
  Serial.print(" | Wall: ");
  Serial.print(nav_following_wall == SIDE_LEFT ? "LEFT" : (nav_following_wall == SIDE_RIGHT ? "RIGHT" : "SEARCH"));
  Serial.print(" | Target: ");
  Serial.print(nav_gyro_target, 1);
  if (nav_following_wall != SIDE_UNKNOWN)
  {
    Serial.print(" | WallDist: ");
    Serial.print(get_followed_wall_distance(), 0);
  }
  Serial.print(" | Round: ");
  Serial.print(nav_completed_rounds);
}



void navigation_set_target_distance(float distance_mm)
{
  nav_target_distance = distance_mm;
  Serial.print("Wall target distance set to: "); Serial.print(distance_mm); Serial.println(" mm");
}

void navigation_set_wall_margin(float distance_m)
{
  nav_wall_margin = distance_m * 1000.0;
  Serial.print("Wall margin set to: "); Serial.print(distance_m); Serial.println(" m");
}

void navigation_set_pd_gains(float kp, float kd)
{
  nav_pd_kp = kp;
  nav_pd_kd = kd;
  Serial.print("Distance PD gains: Kp="); Serial.print(kp); Serial.print(", Kd="); Serial.println(kd);
}

void navigation_rearm_after_obstacle()
{
    // Wait until the normal wall has been found again
    // before applying wall-distance correction.
    nav_searching_for_wall = true;

    // Prevent old controller errors from affecting
    // the first control cycle after avoidance.
    nav_last_distance_error = 0;
    nav_last_gyro_error = 0;
}

float navigation_get_target_heading()
{
    return nav_gyro_target;
}

int navigation_get_turn_count()
{
    return nav_turn_count;
}

int navigation_get_turn_angle()
{
    return nav_turn_angle;
}

WallSide navigation_get_following_wall()
{
  return nav_following_wall;
}

void navigation_set_speed(float speed_mm_s)
{
  if (speed_mm_s < 0)
    speed_mm_s = 0;

  nav_normal_speed = speed_mm_s;
  Serial.print("Navigation controller speed set to: ");
  Serial.print(nav_normal_speed, 0);
  Serial.println(" mm/s");
}

void navigation_set_obstacle_mode(bool enable)
{
  nav_obstacle_mode = enable;
  nav_corner_gap_samples = 0;
}

void navigation_select_wall(
    WallSide side,
    float target_distance_mm)
{
  if (side == SIDE_UNKNOWN)
    return;

  if (target_distance_mm < 120.0f)
    target_distance_mm = 120.0f;
  if (target_distance_mm > 350.0f)
    target_distance_mm = 350.0f;

  if (nav_following_wall != side ||
      fabsf(nav_target_distance - target_distance_mm) > 1.0f)
  {
    nav_following_wall = side;
    nav_target_distance = target_distance_mm;
    nav_searching_for_wall = true;
    nav_last_distance_error = 0;

    Serial.print("[NAV] Planned lane ");
    Serial.print(side == SIDE_LEFT ? "LEFT" : "RIGHT");
    Serial.print(" wall_mm=");
    Serial.println(target_distance_mm, 0);
  }
}
