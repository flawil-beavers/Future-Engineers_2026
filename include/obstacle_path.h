#pragma once

#include <Arduino.h>
#include "vision.h"

enum ObstacleObservationStatus : uint8_t {
    OBSTACLE_OBSERVATION_NO_BLOB,
    OBSTACLE_OBSERVATION_REJECTED_BLOB,
    OBSTACLE_OBSERVATION_INVALID_RANGE,
    OBSTACLE_OBSERVATION_NO_SEAT,
    OBSTACLE_OBSERVATION_VOTE,
    OBSTACLE_OBSERVATION_CONFIRMED,
    OBSTACLE_OBSERVATION_ALREADY_CONFIRMED
};

/**
 * Expose the nominal field position and current evidence for one possible sign seat.
 */
struct ObstacleSeatInfo {
    uint8_t id = 0;
    uint8_t section = 0;
    uint8_t station = 0;
    char side = '?';
    float xMm = 0.0f;
    float yMm = 0.0f;
    float headingDeg = 0.0f;
    float pathDistanceMm = 0.0f;
    float lateralMm = 0.0f;
    uint8_t redVotes = 0;
    uint8_t greenVotes = 0;
    bool confirmed = false;
    bool red = false;        ///< Effective passing colour used by the planner.
    bool injected = false;   ///< The live route already includes this bypass.
    bool visibleRed = false; ///< Colour seen by the camera.
    bool modifiedSign = false;
    uint8_t heightMm = 100;
};

struct ObstacleObservationResult {
    ObstacleObservationStatus status = OBSTACLE_OBSERVATION_NO_BLOB;
    bool productionValid = false;
    ColorType color = ColorType::NONE;
    int16_t left = 0;
    int16_t top = 0;
    int16_t right = 0;
    int16_t bottom = 0;
    float bearingDeg = 0.0f;
    float rangeMm = -1.0f;
    float robotXmm = 0.0f;
    float robotYmm = 0.0f;
    float robotHeadingDeg = 0.0f;
    float cameraXmm = 0.0f;
    float cameraYmm = 0.0f;
    float sightingXmm = 0.0f;
    float sightingYmm = 0.0f;
    int8_t seatId = -1;
    float snapErrorMm = -1.0f;
    uint8_t redVotes = 0;
    uint8_t greenVotes = 0;
    bool confirmed = false;
    bool injected = false;
    uint16_t injectionCount = 0;
    char passSide = '?';
    float peakDisplacementMm = 0.0f;
    float movementCircleClearanceMm = 0.0f;
};

struct ObstacleDiscoveryTelemetry {
    int8_t station = -1;
    uint8_t visibleMask = 0; // bit 0 = right seat, bit 1 = left seat
    uint8_t clearEvidenceMask = 0; // current frame, same side bits as visible
    uint8_t clearFrames[2] = {};
    // Predicted geometry from the camera to the station's right/left seats.
    // This is independent of whether the image contains an obstacle blob.
    float seatBearingDeg[2] = {};
    float seatRangeMm[2] = {};
    ObstacleObservationStatus observationStatus =
        OBSTACLE_OBSERVATION_NO_BLOB;
    int8_t observationSeat = -1;
    int16_t left = 0;
    int16_t top = 0;
    int16_t right = 0;
    int16_t bottom = 0;
    float bearingDeg = 0.0f;
    float rangeMm = -1.0f;
};

struct ObstacleTofCorrectionResult {
    bool geometryReady = false;
    bool leftUsed = false;
    bool rightUsed = false;
    bool leftCornerGated = false;
    bool rightCornerGated = false;
    bool leftResidualGated = false;
    bool rightResidualGated = false;
    float leftReadingMm = -1.0f;
    float rightReadingMm = -1.0f;
    float leftResidualMm = 0.0f;
    float rightResidualMm = 0.0f;
    float correctionXmm = 0.0f;
    float correctionYmm = 0.0f;
};

enum ObstacleWallFeature : uint8_t {
    OBSTACLE_WALL_UNKNOWN,
    OBSTACLE_WALL_OUTER_SOUTH,
    OBSTACLE_WALL_OUTER_EAST,
    OBSTACLE_WALL_OUTER_NORTH,
    OBSTACLE_WALL_OUTER_WEST,
    OBSTACLE_WALL_INNER_SOUTH,
    OBSTACLE_WALL_INNER_EAST,
    OBSTACLE_WALL_INNER_NORTH,
    OBSTACLE_WALL_INNER_WEST,
    OBSTACLE_WALL_INNER_CORNER_SW,
    OBSTACLE_WALL_INNER_CORNER_SE,
    OBSTACLE_WALL_INNER_CORNER_NE,
    OBSTACLE_WALL_INNER_CORNER_NW
};

/** One geometric clearance sample for the conservative complete-robot
 * capsule. Distances are to the pillar movement circle or physical wall;
 * negative values mean that the two safety envelopes overlap. */
struct ObstacleClearanceSample {
    bool valid = false;
    float pillarMm = 1.0e9f;
    float wallMm = 1.0e9f;
    ObstacleWallFeature wallFeature = OBSTACLE_WALL_UNKNOWN;
    float wallXmm = 0.0f;
    float wallYmm = 0.0f;
    float robotXmm = 0.0f;
    float robotYmm = 0.0f;
    float robotHeadingDeg = 0.0f;
    float wallRobotXmm = 0.0f;
    float wallRobotYmm = 0.0f;
    float wallRobotHeadingDeg = 0.0f;
    // SW, SE, NE, NW inner-wall corner clearance.
    float innerCornerMm[4] = {};
};

/** Section layout assumption for the complete Obstacle Challenge.
 * OFFICIAL uses the 2026 card rule to infer empty stations after confirmed
 * pillars. CHECK_ALL requires direct evidence at every station and supports
 * practice layouts with up to three occupied stations per section. Both use
 * the same parking exit, perception, route planner and safety checks. */
enum ObstacleSectionLayoutMode : uint8_t {
    OBSTACLE_SECTION_LAYOUT_OFFICIAL,
    OBSTACLE_SECTION_LAYOUT_CHECK_ALL
};

/** Select before starting a run. The choice survives obstacle_path_reset()
 * and lasts until restart, which restores the config.h startup selection. */
void obstacle_path_set_section_layout_mode(ObstacleSectionLayoutMode mode);
ObstacleSectionLayoutMode obstacle_path_section_layout_mode();

/**
 * Clear the route, observations and motion state before a new run.
 * The selected section-layout policy survives this reset.
 */
void obstacle_path_reset();
/**
 * Build the initial waypoint loop and initialize lap and discovery state.
 *
 * Production paths use the field centre as the origin. +X points along the
 * south straight toward the CCW corner, and +Y points north. Test paths
 * are anchored to the robot's pose at test start.
 *
 * @param turn_sign Negative for clockwise, positive for counterclockwise.
 * @param test_mode Anchor locally and use the test controller settings.
 * @param first_corner_distance_mm Distance to the first corner in the run frame.
 * @param lap_target Number of laps, or 0 for the mode default (1 test, 3 production).
 * @param speed_cap_mm_s Positive speed ceiling in mm/s, or 0 for the normal limits.
 * @param parking_entry_discovery Enable the scan and route join after leaving the bay.
 * @param ccw_first_edge_reference Use the CCW first-edge reference from the exit.
 */
void obstacle_path_start(
    int8_t turn_sign,
    bool test_mode = false,
    float first_corner_distance_mm = 500.0f,
    uint8_t lap_target = 0,
    float speed_cap_mm_s = 0.0f,
    bool parking_entry_discovery = false,
    bool ccw_first_edge_reference = false);
/**
 * Advance the active path phase and issue its steering and speed commands.
 * The start scan, recovery manoeuvres and lap follower run on the same tick.
 *
 * @param new_camera_frame True only when this tick produced a fresh vision result.
 */
void obstacle_path_update(bool new_camera_frame);
bool obstacle_path_started();
bool obstacle_path_complete();
/** Latched when lap-1 perception reaches an unresolved station's hold limit. */
bool obstacle_path_perception_blocked();
int8_t obstacle_path_blocked_station();
float obstacle_path_discovery_target_nudge_deg();
int8_t obstacle_path_discovery_scan_seat();
bool obstacle_path_get_discovery_telemetry(
    ObstacleDiscoveryTelemetry &telemetry);
/**
 * Return the number of completed laps. Zero is the discovery lap.
 */
uint8_t obstacle_path_lap();
uint16_t obstacle_path_progress_index();
/**
 * Report the CW lap-1 scan after the last RED bypass is active and the
 * remaining station still needs evidence. Gyro recovery uses this phase.
 */
bool obstacle_path_cw_final_scan_active();
uint16_t obstacle_path_waypoint_count();
float obstacle_path_loop_length_mm();
/** Baseline path distance travelled, unwrapped across completed laps. */
float obstacle_path_travel_distance_mm();
float obstacle_path_cross_track_error_mm();
float obstacle_path_heading_error_deg();
bool obstacle_path_geometry_valid();

/**
 * Project a camera observation onto a legal seat and update its evidence.
 * A newly confirmed sign can change the live route. The motion controller
 * runs separately in obstacle_path_update().
 *
 * @param blob The selected vision candidate, or nullptr for an empty frame.
 * @return The projection, seat match and voting outcome for this observation.
 */
ObstacleObservationResult obstacle_path_observe(const Blob *blob);

uint8_t obstacle_path_seat_count();
bool obstacle_path_get_seat(uint8_t seat_id, ObstacleSeatInfo &info);
/** Minimum clearance of the current planned Pure Pursuit route over the same
 * longitudinal passage window used by the ToF logger. */
bool obstacle_path_get_planned_clearance(
    uint8_t seat_id,
    ObstacleClearanceSample &sample);
/** Clearance of one calculated rear-axle odometry pose. */
bool obstacle_path_sample_pose_clearance(
    uint8_t seat_id,
    float x_mm,
    float y_mm,
    float heading_deg,
    ObstacleClearanceSample &sample);
const char *obstacle_path_wall_feature_name(ObstacleWallFeature feature);
void obstacle_path_clear_observations();
uint16_t obstacle_path_injection_count();

/** Prepare a motor-independent diagnostic pose on the centreline of a known
 * straight or corner. The production fixed-field geometry is used. */
bool obstacle_path_prepare_tof_diagnostic(
    int8_t turn_sign,
    bool corner,
    uint8_t index,
    float initial_lateral_mm,
    float &path_distance_mm,
    float &center_x_mm,
    float &center_y_mm,
    float &heading_deg);

/** Apply one production ToF correction at an explicitly selected path
 * position. This changes only the position estimator; it never drives. */
ObstacleTofCorrectionResult obstacle_path_apply_tof_diagnostic(
    float path_distance_mm);

/** Most recent fresh ToF frame evaluated by production pose correction. */
ObstacleTofCorrectionResult obstacle_path_last_tof_correction();

/** Deterministic checks for the currently generated direction. */
bool obstacle_path_geometry_preflight();

/** Motor-independent target on the learned start route, travelling toward
 * canonical +X. CW traverses this route backwards; CCW forwards. Final
 * parking uses this until the whole body has passed the last start pillar. */
bool obstacle_path_parking_approach_target(
    float x_mm, float y_mm, float &target_x_mm, float &target_y_mm);

void obstacle_path_log_run_telemetry();
/** Freeze only recovery motion timers during an actual main-loop gyro hold. */
void obstacle_path_sensor_hold();
void obstacle_path_sensor_resume();

struct PositionEstimate;
enum class ParkingApproach : uint8_t;
/**
 * Select the parking approach from the travel direction and effective colours
 * of the mapped signs on the start straight.
 */
ParkingApproach obstacle_path_parking_approach();
/**
 * Find the first optimized waypoint where the full vehicle clears the final corner.
 *
 * @param[out] pose Planned rear-axle pose in field coordinates.
 * @param[out] distanceMm Optional baseline route distance of that waypoint.
 * @return True when a qualifying waypoint was found.
 */
bool obstacle_path_parking_handoff_pose(PositionEstimate &pose,float *distanceMm=nullptr);
/**
 * Check whether the live lap-3 pose can try a rolling parking handoff.
 *
 * @param pose Current rear-axle pose in field coordinates.
 * @param[out] wallArc Whether the eligible approach uses the corner-to-wall arc.
 * @return True when the parking controller may try its own motion checks.
 */
bool obstacle_path_parking_corner_window(const PositionEstimate &pose,bool &wallArc);
/**
 * Let the parking controller report lap 3 while it owns the drive.
 * The lap controller still checks that the full vehicle has cleared the corner.
 */
bool obstacle_path_record_parking_finish(const PositionEstimate &pose);
/**
 * Permit the path controller to hand over without its normal finish brake
 * when the parking controller has a prepared rolling approach.
 */
void obstacle_path_allow_rolling_finish(bool allowed);
