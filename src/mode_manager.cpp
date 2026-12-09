/**
 * @file mode_manager.cpp
 * @brief Central dispatcher for every robot operating mode.
 */

#include "mode_manager.h"
#include "config.h"
#include "motor_control.h"
#include "turn_radius_calibration.h"
#include "servo_center_calibration.h"
#include "pid_autotune.h"
#include "motor_min_calibration.h"
#include "navigation_controller.h"
#include "obstacle.h"
#include "obstacle_path.h"
#include "final_parking.h"
#include "obstacle_path_test.h"
#include "obstacle_live_test.h"
#include "obstacle_seat_test.h"
#include "sensors.h"
#include "position_estimator.h"
#include "camera_distance_calibration.h"
#include "logger.h"
#include "run_telemetry.h"
#include "reverse_gyro_test.h"
#define Serial robot_logger

extern bool nav_debug_enabled;
extern float last_loop_time;
extern unsigned long current_time;
static unsigned long debug_loop_count = 0;
static float debug_loop_time_sum_us = 0.0f;
static float debug_loop_time_max_us = 0.0f;
static unsigned long debug_last_print_time = 0;
static int pending_manual_speed_mm_s = 0;
static bool obstacle_ready_led_on = false;
static bool resume_after_save = false;
static int8_t parking_practice_turn_sign=OBSTACLE_FINAL_PARKING_PRACTICE_TURN_SIGN;
static bool parking_practice_fixed_sequence=false;

void mode_parking_practice_set_turn_sign(int8_t turn_sign, bool fixed_sequence)
{
    parking_practice_turn_sign=fixed_sequence || turn_sign<0 ? -1:1;
    parking_practice_fixed_sequence=fixed_sequence;
}

RobotMode current_mode = MODE_NONE;
RobotMode pending_mode = MODE_NONE;

static void set_obstacle_ready_led(bool ready)
{
    pinMode(LEDB, OUTPUT);
    // The onboard RGB LED channels are active-low.
    digitalWrite(LEDB, ready ? LOW : HIGH);
    obstacle_ready_led_on = ready;
}

static bool obstacle_camera_setup()
{
    static bool initialized = false;
    if (initialized)
        return true;

    if (!camera.begin()) {
        Serial.println("Camera initialization failed; mode not started.");
        return false;
    }

    vision.begin();
    initialized = true;
    Serial.println("Camera and vision initialized.");
    return true;
}

static void stop_mode(RobotMode mode)
{
    switch (mode) {
    case MODE_FINAL_PARKING_PRACTICE:
        run_telemetry_finish("stopped","parking_practice_stop");
        stop(false);
        final_parking_reset();
        break;
    case MODE_MANUAL:
        pending_manual_speed_mm_s = 0;
        stop(false);
        set_steering(0);
        break;

    case MODE_HOLD:
        stop(false);
        break;

    case MODE_OPEN_CHALLENGE:
        navigation_disable();
        break;

    case MODE_OBSTACLE_CHALLENGE:
        run_telemetry_finish("stopped","mode_exit");
        obstacle_challenge_update(false, false);
        navigation_disable();
        navigation_set_obstacle_mode(false);
        break;

    case MODE_OBSTACLE_PATH_TEST:
        obstacle_path_test_stop();
        break;

    case MODE_OBSTACLE_LIVE_TEST:
        obstacle_live_test_stop();
        break;

    case MODE_OBSTACLE_SEAT_TEST:
        obstacle_seat_test_stop();
        break;

    case MODE_OBSTACLE_BENCH:
        obstacle_bench_test_set(false);
        navigation_set_obstacle_mode(false);
        break;

    case MODE_CAMERA_CALIBRATION:
        stop(false);
        set_steering(0);
        break;

    case MODE_CAMERA_DISTANCE_CAL:
        camera_distance_cal_stop();
        break;

    case MODE_TURN_RADIUS_CAL:
        stop(false);
        turn_radius_cal_stop();
        break;

    case MODE_SERVO_CENTER_CAL:
        stop(false);
        servo_center_cal_stop();
        break;

    case MODE_PID_AUTOTUNE:
        stop(false);
        pid_autotune_stop();
        break;

    case MODE_MOTOR_MIN_CAL:
        stop(false);
        motor_min_cal_stop();
        break;

    case MODE_REVERSE_GYRO_TEST:
        reverse_gyro_test_stop();
        break;

    case MODE_NONE:
        break;
    }
}

static bool start_mode(RobotMode mode)
{
    switch (mode) {
    case MODE_FINAL_PARKING_PRACTICE:
        stop(false);
        obstacle_path_reset();
        run_telemetry_start();
        if (parking_practice_fixed_sequence)
            final_parking_start_cw_sequence_practice();
        else
            final_parking_start_entry_practice(parking_practice_turn_sign);
        break;
    case MODE_MANUAL:
        stop(false);
        // stop(false) de-energizes both actuators. Manual mode must restore
        // the steering servo so subsequent `s<angle>` commands reach the
        // hardware while direct-drive testing is active.
        servo_disabled = false;
        set_steering(0);
        if (pending_manual_speed_mm_s != 0)
        {
            const int armed_speed = pending_manual_speed_mm_s;
            pending_manual_speed_mm_s = 0;
            set_speed(armed_speed);
            Serial.print("Armed manual speed applied: ");
            Serial.print(armed_speed);
            Serial.println(" mm/s");
        }
        break;

    case MODE_HOLD:
        stop(true);
        servo_disabled = false;
        break;

    case MODE_OPEN_CHALLENGE:
        navigation_set_obstacle_mode(false);
        navigation_set_speed(OPEN_STRAIGHT_SPEED_MM_S);
        navigation_enable();
        break;

    case MODE_OBSTACLE_CHALLENGE:
        if (!obstacle_camera_setup())
            return false;
        obstacle_bench_test_set(false);
        obstacle_challenge_setup();
        navigation_enable();
        break;

    case MODE_OBSTACLE_PATH_TEST:
        obstacle_path_test_start();
        break;

    case MODE_OBSTACLE_LIVE_TEST:
        if (!obstacle_camera_setup())
            return false;
        obstacle_live_test_start();
        break;

    case MODE_OBSTACLE_SEAT_TEST:
        if (!obstacle_camera_setup())
            return false;
        obstacle_seat_test_start();
        if (!obstacle_seat_test_preflight_passed())
            return false;
        break;

    case MODE_OBSTACLE_BENCH:
        if (!obstacle_camera_setup())
            return false;
        navigation_set_obstacle_mode(true);
        obstacle_bench_test_set(true);
        break;

    case MODE_CAMERA_CALIBRATION:
        if (!obstacle_camera_setup())
            return false;
        stop(false);
        set_steering(0);
        break;

    case MODE_CAMERA_DISTANCE_CAL:
        if (!obstacle_camera_setup())
            return false;
        camera_distance_cal_start();
        if (camera_distance_cal_state == CAMERA_DISTANCE_CAL_FAILED)
            return false;
        break;

    case MODE_TURN_RADIUS_CAL:
        turn_radius_cal_start();
        break;

    case MODE_SERVO_CENTER_CAL:
        servo_center_cal_start();
        break;

    case MODE_PID_AUTOTUNE:
        pid_autotune_start();
        break;

    case MODE_MOTOR_MIN_CAL:
        motor_min_cal_start();
        break;

    case MODE_REVERSE_GYRO_TEST:
        reverse_gyro_test_start();
        break;

    case MODE_NONE:
        break;
    }

    return true;
}

void mode_switch(RobotMode new_mode)
{
    if (new_mode == MODE_NONE) {
        resume_after_save = false;
        pending_mode = MODE_NONE;
    }
    if (new_mode != MODE_OBSTACLE_CHALLENGE && new_mode != MODE_FINAL_PARKING_PRACTICE && obstacle_ready_led_on)
        set_obstacle_ready_led(false);

    if (new_mode != MODE_MANUAL)
        pending_manual_speed_mm_s = 0;

    if (new_mode == current_mode) {
        Serial.print("Already in mode: ");
        Serial.println(mode_name(new_mode));
        return;
    }

    stop_mode(current_mode);
    current_mode = MODE_NONE;

    if (new_mode == MODE_NONE) {
        pending_mode = MODE_NONE;
        Serial.println("Mode switched to: NONE");
        return;
    }

#if CAMERA_ASYNC_STATIONARY_AUTOSTART
    // Development-only exception: run camera calibration while leaving the
    // motor system disabled. This does not bypass the switch for any mode that
    // can request motion.
    if (new_mode == MODE_CAMERA_CALIBRATION)
    {
        resume_after_save = false;
        pending_mode = MODE_NONE;
        stop(false);
        if (!start_mode(new_mode))
        {
            Serial.println("Could not start stationary camera mode.");
            return;
        }
        current_mode = new_mode;
        Serial.println("Stationary camera mode auto-started; motors remain disabled.");
        return;
    }
#endif

    if (!system_enabled) {
        if (new_mode==MODE_FINAL_PARKING_PRACTICE) set_obstacle_ready_led(true);
        if (new_mode == MODE_OBSTACLE_CHALLENGE)
        {
            // Finish the expensive camera initialization while motion is
            // disabled. Blue means the switch can now safely start the run.
            if (!obstacle_camera_setup())
            {
                pending_mode = MODE_NONE;
                set_obstacle_ready_led(false);
                Serial.println(
                    "Obstacle Challenge initialization failed; blue ready light remains off.");
                return;
            }
            set_obstacle_ready_led(true);
            Serial.println(
                "Obstacle Challenge initialized; BLUE ready light ON.");
        }
        pending_mode = new_mode;
        Serial.print("System disabled. Pending mode: ");
        Serial.println(mode_name(new_mode));
        return;
    }

    pending_mode = MODE_NONE;
    set_obstacle_ready_led(false);
    if (robot_logger.is_busy()) {
        pending_mode = new_mode;
        resume_after_save = true;
        stop(false);
        Serial.println("[MODE] Start queued until USB save finishes.");
        return;
    }
    resume_after_save = false;
    // Hardware enable is mode-agnostic; the selected mode owns controller setup.
    system_enable();
    if (!start_mode(new_mode)) {
        stop(false);
        Serial.print("Could not start mode: ");
        Serial.println(mode_name(new_mode));
        return;
    }

    current_mode = new_mode;
    Serial.print("Mode switched to: ");
    Serial.println(mode_name(new_mode));
}

/**
 * Dispatch the selected controller and service the drive loop where needed.
 * The returned result tells mode_update() whether it must handle completion.
 */
static ModeResult update_active_mode()
{
    switch (current_mode) {
    case MODE_FINAL_PARKING_PRACTICE:
        final_parking_update(parking_practice_turn_sign);
        drive_loop();
        if (final_parking_complete()) return MODE_RESULT_COMPLETED;
        return final_parking_aborted() ? MODE_RESULT_FAILED:MODE_RESULT_RUNNING;
    case MODE_MANUAL:
        drive_loop();
        return MODE_RESULT_RUNNING;

    case MODE_HOLD:
        drive_loop();
        return MODE_RESULT_RUNNING;

    case MODE_OPEN_CHALLENGE:
        navigation_update(system_enabled);
        drive_loop();
        return navigation_is_complete()
            ? MODE_RESULT_COMPLETED
            : MODE_RESULT_RUNNING;

    case MODE_OBSTACLE_CHALLENGE: {
        // A control tick can use the current pose without a new camera frame.
        // Pass freshness separately so the mapper counts each frame once.
        const bool new_camera_frame = updateCameraVision();
        obstacle_challenge_update(system_enabled, new_camera_frame);
        if (RUN_TELEMETRY_DETAILED || run_telemetry_pose_capture_active()) {
        if(final_parking_active()) {
            run_telemetry_phase(final_parking_trace_phase(),3);
            run_telemetry_route("final_parking_control",nullptr,0,3*sizeof(float),false);
        }
        else if(obstacle_parking_exit_active())
            run_telemetry_phase(obstacle_parking_exit_trace_phase());
        else obstacle_path_log_run_telemetry();
        }
        if (!obstacle_parking_exit_active())
            printVisionDebug();
        drive_loop();
        if (final_parking_aborted())
            return MODE_RESULT_FAILED;
        return obstacle_challenge_complete()
            ? MODE_RESULT_COMPLETED
            : MODE_RESULT_RUNNING;
    }

    case MODE_OBSTACLE_PATH_TEST:
        obstacle_path_test_update();
        drive_loop();
        if (!obstacle_path_test_finished())
            return MODE_RESULT_RUNNING;
        return obstacle_path_test_passed()
            ? MODE_RESULT_COMPLETED
            : MODE_RESULT_FAILED;

    case MODE_OBSTACLE_LIVE_TEST:
        obstacle_live_test_update(updateCameraVision());
        drive_loop();
        if (!obstacle_live_test_finished())
            return MODE_RESULT_RUNNING;
        return obstacle_live_test_passed()
            ? MODE_RESULT_COMPLETED
            : MODE_RESULT_FAILED;

    case MODE_OBSTACLE_SEAT_TEST:
        obstacle_seat_test_update(updateCameraVision());
        drive_loop();
        return MODE_RESULT_RUNNING;

    case MODE_OBSTACLE_BENCH:
        obstacle_challenge_update(
            system_enabled,
            updateCameraVision());
        drive_loop();
        return MODE_RESULT_RUNNING;

    case MODE_CAMERA_CALIBRATION:
        if (updateCameraVision())
            printCameraCalibration();
        drive_loop();
        return MODE_RESULT_RUNNING;

    case MODE_CAMERA_DISTANCE_CAL:
        camera_distance_cal_update(updateCameraVision());
        drive_loop();
        if (camera_distance_cal_state == CAMERA_DISTANCE_CAL_DONE)
            return MODE_RESULT_COMPLETED;
        if (camera_distance_cal_state == CAMERA_DISTANCE_CAL_FAILED)
            return MODE_RESULT_FAILED;
        return MODE_RESULT_RUNNING;

    case MODE_TURN_RADIUS_CAL:
        turn_radius_cal_update();
        drive_loop();
        if (turn_radius_state == TR_DONE)
            return MODE_RESULT_COMPLETED;
        if (turn_radius_state == TR_FAILED)
            return MODE_RESULT_FAILED;
        return MODE_RESULT_RUNNING;

    case MODE_SERVO_CENTER_CAL:
        servo_center_cal_update();
        drive_loop();
        return servo_center_state == SC_DONE
            ? MODE_RESULT_COMPLETED
            : MODE_RESULT_RUNNING;

    case MODE_PID_AUTOTUNE:
        pid_autotune_update();
        if (pid_atune_state != AT_DONE)
            return MODE_RESULT_RUNNING;
        return (pid_atune_result.aborted ||
                !pid_atune_result.valid ||
                !pid_atune_result.applied)
            ? MODE_RESULT_FAILED
            : MODE_RESULT_COMPLETED;

    case MODE_MOTOR_MIN_CAL:
        motor_min_cal_update();
        drive_loop();
        return motor_min_cal_state == MC_DONE
            ? MODE_RESULT_COMPLETED
            : MODE_RESULT_RUNNING;

    case MODE_REVERSE_GYRO_TEST:
        reverse_gyro_test_update();
        drive_loop();
        return reverse_gyro_test_finished()
            ? MODE_RESULT_COMPLETED
            : MODE_RESULT_RUNNING;

    case MODE_NONE:
        // Service steering output while stopped without energizing the motor.
        drive_loop();
        return MODE_RESULT_RUNNING;
    }

    return MODE_RESULT_FAILED;
}

void mode_update()
{
    if (resume_after_save) {
        if (robot_logger.is_busy()) return;
        resume_after_save = false;
        mode_resume();
    }
    const RobotMode updated_mode = current_mode;
    const ModeResult result = update_active_mode();
    if (updated_mode == MODE_NONE || result == MODE_RESULT_RUNNING)
        return;

    Serial.print("Mode ");
    Serial.print(mode_name(updated_mode));
    Serial.println(
        result == MODE_RESULT_COMPLETED
            ? " completed."
            : " failed.");

    const bool wait_for_right_turn_cal =
        updated_mode == MODE_TURN_RADIUS_CAL &&
        turn_radius_cal_waiting_for_right();
    if ((updated_mode == MODE_OBSTACLE_CHALLENGE || updated_mode == MODE_FINAL_PARKING_PRACTICE) &&
        result == MODE_RESULT_COMPLETED && final_parking_complete()) {
        // Keep the verified parking target and motor hold. MODE_HOLD still
        // services drive_loop; an explicit pause/stop/mode change can release it.
        current_mode = MODE_HOLD;
        pending_mode = updated_mode == MODE_OBSTACLE_CHALLENGE ? MODE_OBSTACLE_CHALLENGE : MODE_NONE;
        return;
    }
    if(updated_mode==MODE_OBSTACLE_CHALLENGE)run_telemetry_finish(result==MODE_RESULT_COMPLETED?"completed":"failed","mode_result");
    stop_mode(updated_mode);
    current_mode = MODE_NONE;
    if (wait_for_right_turn_cal)
        pending_mode = MODE_TURN_RADIUS_CAL;
    else
        pending_mode = updated_mode == MODE_OBSTACLE_CHALLENGE &&
            result == MODE_RESULT_FAILED ? MODE_OBSTACLE_CHALLENGE : MODE_NONE;
}

void mode_pause()
{
    resume_after_save = false;
    if (current_mode != MODE_NONE) {
        const RobotMode paused_mode = current_mode;
        if(paused_mode==MODE_OBSTACLE_CHALLENGE)run_telemetry_finish("stopped","mode_pause");
        // A camera-distance calibration can only start while the pillar is
        // touching the configured robot-front plane. After any movement, a
        // generic resume would establish a false distance origin.
        if (paused_mode != MODE_HOLD || pending_mode != MODE_OBSTACLE_CHALLENGE)
            pending_mode = (paused_mode == MODE_CAMERA_DISTANCE_CAL || paused_mode == MODE_FINAL_PARKING_PRACTICE)
                ? MODE_NONE
                : paused_mode;
        stop_mode(current_mode);
        current_mode = MODE_NONE;

        if (paused_mode == MODE_FINAL_PARKING_PRACTICE)
            Serial.println("Parking practice stopped; return to the start pose and select the park command again.");
        else if (paused_mode == MODE_CAMERA_DISTANCE_CAL)
            Serial.println("Camera calibration cancelled; return to pillar contact and send camdrive again.");
        else {
            Serial.print("Paused. Pending mode: ");
            Serial.println(mode_name(pending_mode));
        }
    }

    system_disable();
}

void mode_resume()
{
    // Turn readiness feedback off at the switch event, before any controller
    // setup or motion can begin.
    set_obstacle_ready_led(false);
    if (robot_logger.is_busy()) {
        stop(false);
        resume_after_save = true;
        Serial.println("[MODE] Start queued until USB save finishes.");
        return;
    }
    resume_after_save = false;
    system_enable();

    if (pending_mode == MODE_NONE) {
        stop(false);
        Serial.println("System enabled (no pending mode).");
        return;
    }

    const RobotMode mode_to_start = pending_mode;
    pending_mode = MODE_NONE;

    if (!start_mode(mode_to_start)) {
        stop(false);
        if (mode_to_start == MODE_OBSTACLE_CHALLENGE) pending_mode = mode_to_start;
        Serial.print("Could not resume mode: ");
        Serial.println(mode_name(mode_to_start));
        return;
    }

    current_mode = mode_to_start;
    Serial.print("Resumed mode: ");
    Serial.println(mode_name(current_mode));
}

void mode_stop_all()
{
    resume_after_save = false;
    set_obstacle_ready_led(false);
    stop_mode(current_mode);
    current_mode = MODE_NONE;
    pending_mode = MODE_NONE;
    pending_manual_speed_mm_s = 0;
    stop(false);
    set_steering(0);
    Serial.println("All modes stopped.");
}

void mode_manual_set_speed(int speed_mm_s)
{
    if (system_enabled && current_mode == MODE_MANUAL)
    {
        pending_manual_speed_mm_s = 0;
        set_speed(speed_mm_s);
        return;
    }

    pending_manual_speed_mm_s = speed_mm_s;
    Serial.print("Manual speed armed for enable: ");
    Serial.print(speed_mm_s);
    Serial.println(" mm/s");
}

const char* mode_name(RobotMode mode)
{
    switch (mode) {
    case MODE_NONE:               return "NONE";
    case MODE_FINAL_PARKING_PRACTICE: return "FINAL_PARKING_PRACTICE";
    case MODE_MANUAL:             return "MANUAL";
    case MODE_HOLD:               return "HOLD";
    case MODE_OPEN_CHALLENGE:     return "OPEN_CHALLENGE";
    case MODE_OBSTACLE_CHALLENGE: return "OBSTACLE_CHALLENGE";
    case MODE_OBSTACLE_PATH_TEST: return "OBSTACLE_PATH_TEST";
    case MODE_OBSTACLE_LIVE_TEST: return "OBSTACLE_LIVE_TEST";
    case MODE_OBSTACLE_SEAT_TEST: return "OBSTACLE_SEAT_TEST";
    case MODE_OBSTACLE_BENCH:     return "OBSTACLE_BENCH";
    case MODE_CAMERA_CALIBRATION:  return "CAMERA_CALIBRATION";
    case MODE_CAMERA_DISTANCE_CAL: return "CAMERA_DISTANCE_CAL";
    case MODE_TURN_RADIUS_CAL:    return "TURN_RADIUS_CAL";
    case MODE_SERVO_CENTER_CAL:   return "SERVO_CENTER_CAL";
    case MODE_PID_AUTOTUNE:       return "PID_AUTOTUNE";
    case MODE_MOTOR_MIN_CAL:      return "MOTOR_MIN_CAL";
    case MODE_REVERSE_GYRO_TEST:  return "REVERSE_GYRO_TEST";
    default:                      return "UNKNOWN";
    }
}

void general_debug_print()
{
    if (!nav_debug_enabled)
        return;

    const float current_loop_us = last_loop_time * 1000000.0f;
    debug_loop_count++;
    debug_loop_time_sum_us += current_loop_us;
    if (current_loop_us > debug_loop_time_max_us) {
        debug_loop_time_max_us = current_loop_us;
    }

    if (current_time - debug_last_print_time < 200000)
        return;

    const float avg_loop_ms = (debug_loop_count > 0)
        ? (debug_loop_time_sum_us / debug_loop_count) / 1000.0f
        : 0.0f;
    const float max_loop_ms = debug_loop_time_max_us / 1000.0f;
    const float last_loop_ms = last_loop_time * 1000.0f;

    debug_last_print_time = current_time;

    Serial.print("[DEBUG] Mode: ");
    Serial.print(mode_name(current_mode));

    // Base telemetry (Speed, Steer, Heading, Position, ToF, Distance)
    Serial.print(" | Speed: ");
    Serial.print(current_speed, 1);
    Serial.print("/");
    Serial.print(measured_speed, 1);
    Serial.print(" | DC req/applied: ");
    Serial.print(dc_current_dc, 1);
    Serial.print("/");
    Serial.print(dc_out);
    Serial.print(" | PDM slots/on: ");
    Serial.print(low_speed_pulse_density_slots);
    Serial.print("/");
    Serial.print(low_speed_pulse_density_powered_slots);
    Serial.print(" | Steer: ");
    Serial.print(set_degree);
    Serial.print(" | Angle: ");
    Serial.print(get_angle(), 1);

    float px = 0, py = 0, pheading = 0;
    get_position(px, py, pheading);
    Serial.print(" | Pos: (");
    Serial.print(px, 0);
    Serial.print(", ");
    Serial.print(py, 0);
    Serial.print(")");

    Serial.print(" | Tof L/R/B: ");
    Serial.print(get_tof_distance(TOF_LEFT), 0);
    Serial.print("/");
    Serial.print(get_tof_distance(TOF_RIGHT), 0);
    Serial.print("/");
    Serial.print(get_tof_distance(TOF_REAR), 0);
    Serial.print(" | Dist: ");
    Serial.print(get_distance(), 0);

    // Call mode-specific debug printing routines if available
    if (current_mode == MODE_OPEN_CHALLENGE || current_mode == MODE_OBSTACLE_CHALLENGE || current_mode == MODE_OBSTACLE_BENCH) {
        navigation_print_debug();
    }

    // Loop timing metrics
    Serial.print(" | Loop Last: ");
    Serial.print(last_loop_ms, 3);
    Serial.print("ms | Avg: ");
    Serial.print(avg_loop_ms, 3);
    Serial.print("ms | Max: ");
    Serial.print(max_loop_ms, 3);
    Serial.println("ms");

    debug_loop_count = 0;
    debug_loop_time_sum_us = 0.0f;
    debug_loop_time_max_us = 0.0f;
}
