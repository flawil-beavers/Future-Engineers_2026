#pragma once

/**
 * @file obstacle.h
 * @brief Camera based obstacle detection and avoidance for the
 *        WRO Future Engineers Obstacle Challenge.
 */

#include <Arduino.h>

#include "camera.h"
#include "vision.h"


// ==========================================
// GLOBAL OBJECTS
// ==========================================

extern CameraSystem camera;
extern Vision vision;


// ==========================================
// OBSTACLE AVOIDANCE STATES
// ==========================================

enum ObstacleAvoidanceState
{
    OA_IDLE,
    OA_TRACKING,
    OA_PASSING,
    OA_RECOVERING
};


// ==========================================
// CAMERA
// ==========================================

/**
 * Poll the camera and process a frame when one is available.
 *
 * @return True when vision has produced a new result on this tick.
 */
bool updateCameraVision();

void printVisionDebug();

void printCameraCalibration();

/**
 * @brief Set the measured camera-to-pillar distance used by calibration.
 *        A value of zero keeps blob diagnostics active without calculating
 *        focal-length samples.
 */
void camera_calibration_set_reference_distance(float distance_mm);


// ==========================================
// OBSTACLE DETECTION
// ==========================================

const Blob* getLargestObstacle();

/**
 * @brief Apply the production acquisition filters used before a new pillar
 *        can affect steering or the known-geometry path.
 */
bool obstacle_blob_valid_for_acquisition(const Blob *obstacle);

/** Camera bearing in robot coordinates: positive is left, negative is right. */
float obstacle_camera_bearing_deg(const Blob *obstacle);

/**
 * @brief Return the best red/green blob after production validation.
 *        Invalid edge lines and background regions cannot mask a valid pillar.
 */
const Blob* getLargestValidObstacle();

/**
 * @brief Estimate forward camera-to-block-foot depth in millimetres.
 *        This is the calibrated ground-plane quantity before bearing is
 *        applied.
 */
float obstacle_estimate_camera_forward_mm(const Blob *obstacle);

/**
 * @brief Estimate horizontal camera-to-block-foot ray range in millimetres.
 *        Seat projection combines this range with camera bearing.
 */
float obstacle_estimate_camera_range_mm(const Blob *obstacle);

void handleObstacleDetection();


// ==========================================
// OBSTACLE AVOIDANCE
// ==========================================

bool obstacle_avoidance_update(
    bool enabled,
    bool newCameraFrame
);

bool obstacle_avoidance_active();

void obstacle_avoidance_reset();

ObstacleAvoidanceState obstacle_avoidance_get_state();

const char* obstacle_avoidance_state_string(
    ObstacleAvoidanceState state
);


// ==========================================
// COMPLETE OBSTACLE CHALLENGE
// ==========================================

/**
 * Configure navigation for the Obstacle Challenge and reset its controllers.
 * The first enabled update starts the run.
 */
void obstacle_challenge_setup();

/**
 * Advance the active stage of the Obstacle Challenge.
 * The parking exit, lap controller and final parking take turns owning motion.
 *
 * @param enabled Whether the challenge is allowed to run.
 * @param newCameraFrame Whether vision produced a new result on this tick.
 */
void obstacle_challenge_update(
    bool enabled,
    bool newCameraFrame
);

/**
 * @brief Returns true while an obstacle challenge run is active.
 */
bool obstacle_challenge_active();
/**
 * Report whether the configured run has reached its terminal completion state.
 */
bool obstacle_challenge_complete();
/**
 * Report whether the parking exit still owns the start, including its test hold.
 */
bool obstacle_parking_exit_active();
/**
 * Return the phase label used for parking-exit telemetry.
 */
const char *obstacle_parking_exit_trace_phase();

/**
 * @brief Enable/disable a stationary camera/steering test.
 *        The drive motor is forced off while this mode is active.
 */
void obstacle_bench_test_set(bool enable);
bool obstacle_bench_test_active();
