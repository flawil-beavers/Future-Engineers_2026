/**
 * @file main.cpp
 * @brief Hardware initialization and mode-independent application loop.
 */

#include <Arduino.h>
#include "config.h"
#include "motor_control.h"
#include "sensors.h"
#include "serial_handler.h"
#include "navigation_controller.h"
#include "obstacle.h"
#include "obstacle_path.h"
#include "calibration.h"
#include "position_estimator.h"
#include "final_parking.h"
#include "mode_manager.h"
#include "logger.h"
#include "run_telemetry.h"
#include "tof_diagnostic_test.h"
#include "tof_pose_diagnostic.h"
#define Serial robot_logger

// Obstacle resources are initialized lazily when an obstacle mode starts.
CameraSystem camera;
Vision vision;

/**
 * Initialize hardware and calibration, then select the configured startup mode.
 * The mode manager defers the start if the physical enable switch is off.
 */
void setup()
{
    Serial.println("\n===== ROBOT INITIALIZATION START =====\n");

    system_interface_setup();
    sensors_setup();
    motor_control_setup();
    navigation_setup();

    // Load the measured turn-radius model used by dead reckoning.
    float left_coeffs[4] = {
        CAL_LEFT_A0, CAL_LEFT_A1, CAL_LEFT_A2, CAL_LEFT_A3
    };
    float right_coeffs[4] = {
        CAL_RIGHT_A0, CAL_RIGHT_A1, CAL_RIGHT_A2, CAL_RIGHT_A3
    };
    calibration_set_coefficients(left_coeffs, right_coeffs);

    Serial.println("\n===== INITIALIZATION COMPLETE =====\n");

    // This starts immediately when enabled, otherwise mode_switch() stores it
    // as the pending mode for the physical enable switch.
    mode_switch(STARTUP_ROBOT_MODE);
    robot_logger.protect_from_terminal_disconnect();
}

/**
 * Refresh input and pose, then let the active mode run one control tick.
 * During gyro recovery, power to the drive is cut and motion controllers are
 * skipped while gyro polling and logging continue.
 */
void loop()
{
    loop_updater();
    handle_enable_switch();
    check_serial_available();

    update_lasers();
    tof_diagnostic_update();
    update_gyro();
    if (!gyro_is_healthy())
    {
        stop(false);
        final_parking_sensor_hold();
        obstacle_path_sensor_hold();
        run_telemetry_phase("gyro_hold");
        run_telemetry_tick();
        robot_logger.update();
        return;
    }
    final_parking_sensor_resume();
    obstacle_path_sensor_resume();
    update_position();
    tof_pose_diagnostic_update();
    check_stalling();

    mode_update();
    run_telemetry_tick();
    general_debug_print();
    robot_logger.update();
}
