#pragma once

#include <Arduino.h>

/** Reset the final-parking controller for a new obstacle run. */
void final_parking_reset();

/** Start an isolated autonomous approach/scan/entry test before the bay. */
void final_parking_start_practice(int8_t turn_sign);

/**
 * Run the entry sequence from the surveyed capture pose using the nominal
 * 247.5 mm bay. This practice mode starts at capture and skips the rail scan.
 */
void final_parking_start_entry_practice(int8_t turn_sign);

/** CW corner approach and marker registration followed by the fixed test sequence. */
void final_parking_start_cw_sequence_practice();

/**
 * Advance the active final-parking phase once per control tick.
 * A checked corner approach can take over while lap 3 is still being recorded.
 *
 * @param turn_sign +1 for the canonical CCW/east orientation, -1 for CW/west.
 * @return true while the controller owns the drive.
 */
bool final_parking_update(int8_t turn_sign);

/**
 * Report whether parking finished and reached motor hold.
 * The containment result is logged separately.
 */
bool final_parking_complete();
/**
 * Report whether a parking failure was latched for this run.
 */
bool final_parking_aborted();
/**
 * Report whether parking has taken ownership or reached a terminal state.
 */
bool final_parking_active();
/**
 * Begin tracking a main-loop gyro pause so parking can suspend motion timers.
 * The main loop handles the motor stop.
 */
void final_parking_sensor_hold();

/**
 * Resume the same parking state and exclude the gyro pause from its timers.
 */
void final_parking_sensor_resume();
/**
 * Return the phase label used for final-parking telemetry.
 */
const char *final_parking_trace_phase();

struct PositionEstimate;
/**
 * Approach chosen from the direction and confirmed map. CwAfterRed scans
 * back from the left, while CcwAfterMiddleGreen scans back from the right.
 */
enum class ParkingApproach : uint8_t
{
    Unbound,
    CwCorner,
    CwAfterRed,
    CcwCorner,
    CcwAfterFirstGreen,
    CcwAfterMiddleGreen,
};

/**
 * Set the map-selected approach for the remainder of this run.
 */
void final_parking_bind_approach(ParkingApproach approach);
/**
 * Extend the cached approach preflight in a bounded slice during laps 2 and 3.
 * This updates preparation state while the lap controller still drives.
 *
 * @param turn_sign Positive for CCW and negative for CW.
 * @param arrival Planned field pose near the handoff.
 */
void final_parking_prepare_approach(int8_t turn_sign,const PositionEstimate &arrival);
/**
 * Check whether the prepared approach matches the live pose and speed
 * and the drive and gyro are ready for a rolling handoff.
 */
bool final_parking_rolling_ready(const PositionEstimate &pose);
/**
 * Try to take over on the prepared approach after checking the first command.
 * @return True when the parking controller took ownership.
 */
bool final_parking_start_rolling(int8_t turn_sign);
/**
 * Try to take over from the lap follower in the rolling corner window.
 *
 * @param turn_sign Positive for CCW and negative for CW.
 * @param wallArc True to try a corner-to-wall arc, false for a straight merge.
 * @return True when the speed and swept-path checks allow parking to take over.
 */
bool final_parking_try_corner_approach(int8_t turn_sign,bool wallArc);
/**
 * Use the registered rail to adjust a copy of the pose for the lap-finish check.
 * The position estimator is unchanged by this call.
 */
void final_parking_adjust_lap_finish_pose(PositionEstimate &pose);
/**
 * Clear the pending lap-finish flag once the lap controller confirms completion.
 */
void final_parking_notify_lap_finish(bool complete);
