#pragma once

/**
 * @file sensors.h
 * @brief Sensor subsystem: Gyro (BNO085) and ToF distance sensors (VL53L4CX)
 */

#include <Arduino.h>
#include <Adafruit_BNO08x.h>
#include <vl53l4cx_class.h>

// ==========================================
// SENSOR TYPES
// ==========================================

enum TofSensor {
  TOF_LEFT = 0,
  TOF_RIGHT = 1,
  TOF_REAR = 2,
  TOF_COUNT
};

// Algorithms that reason about the two lateral sides must not accidentally
// include the rear-facing sensor when iterating.
constexpr uint8_t TOF_SIDE_COUNT = 2;

constexpr uint8_t TOF_DIAGNOSTIC_MAX_OBJECTS = 4;

struct TofObjectDiagnostic {
  int16_t distance_mm;
  float signal_mcps;
  float sigma_mm;
  uint8_t range_status;
  bool hardware_valid;
  bool filter_accepted;
};

struct TofDiagnosticSnapshot {
  uint32_t sequence;
  uint32_t sampled_ms;
  float filtered_distance_mm;
  float selected_raw_distance_mm;
  float selected_signal_mcps;
  float selected_sigma_mm;
  uint32_t timing_budget_us;
  VL53L4CX_DistanceModes distance_mode;
  uint8_t reported_object_count;
  uint8_t stored_object_count;
  int8_t selected_object_index;
  TofObjectDiagnostic objects[TOF_DIAGNOSTIC_MAX_OBJECTS];
};

// ==========================================
// SENSOR FUNCTIONS
// ==========================================

/**
 * @brief Refreshes the control-loop heading and handles gyro recovery requests.
 * The polling baseline also services SPI here.
 */
void update_gyro();

/** Reset the timing counters at the start of an obstacle run. */
void gyro_begin_run_metrics();

/** Write a bounded timing summary before the obstacle run footer. */
void gyro_log_run_metrics();

/** Age of the latest valid report in the SPI service context. */
uint32_t gyro_service_report_age_ms();

/** Select the historical SPI wait for the drive-disabled main-loop bench only. */
bool gyro_set_bench_legacy_spi_wait(bool enabled);

/**
 * @brief Update ToF distance sensor readings
 * Reads the left and right sensors and imports the newest M4 rear-sensor frame.
 * Should be called regularly in the main loop
 */
void update_lasers();

/**
 * @brief Reset VL53L4CX sensor via I2C protocol
 * Helper function to reset sensors without extra wires
 * @param wire Reference to TwoWire object (Wire or Wire2)
 */
void reset_VL53L4CX_via_I2C(TwoWire &wire);

// ==========================================
// INITIALIZATION
// ==========================================

/**
 * @brief Get current accumulated angle in degrees
 * @return Current angle in degrees (can exceed 360 for multiple rotations)
 */
float get_angle();

/**
 * @brief Get current heading in degrees (normalized to -180 to +180)
 * @return Current heading in degrees
 */
float get_heading();

/**
 * @brief Whether fresh game-rotation-vector data is available for control.
 * @return False during startup and genuine BNO085 reset recovery
 */
bool gyro_is_healthy();

/**
 * @brief Get the latest distance from a specific ToF sensor
 * @param sensor The sensor to query (TOF_LEFT, TOF_RIGHT, or TOF_REAR)
 * @return Fresh distance in millimeters; -1.0 if unavailable/stale/bus-failed.
 *         A fresh out-of-range frame remains TOF_OUT_OF_RANGE_MM (a gap).
 */
float get_tof_distance(TofSensor sensor);

/**
 * @brief Get the latest raw distance (before clamping) from a specific ToF sensor
 * @param sensor The sensor to query (TOF_LEFT, TOF_RIGHT, or TOF_REAR)
 * @return Fresh raw distance in millimeters, or -1.0 if invalid/stale.
 */
float get_tof_raw_distance(TofSensor sensor);

/**
 * @brief Get the latest signal rate from a specific ToF sensor.
 * @param sensor The sensor to query (TOF_LEFT, TOF_RIGHT, or TOF_REAR)
 * @return Signal rate in Mcps, or -1.0 if invalid
 */
float get_tof_signal_rate(TofSensor sensor);

/**
 * @brief Get the latest sigma (measurement uncertainty) from a specific ToF sensor.
 * @param sensor The sensor to query (TOF_LEFT, TOF_RIGHT, or TOF_REAR)
 * @return Sigma in mm, or -1.0 if invalid
 */
float get_tof_sigma(TofSensor sensor);

/** Copy the latest transport-valid frame, retaining its sequence and sampled_ms.
 * Consumers must check acquisition age; this also supports stale-frame diagnostics. */
bool get_tof_diagnostic_snapshot(TofSensor sensor,
                                 TofDiagnosticSnapshot &snapshot);

/** Change both directly connected side sensors' timing budget at runtime. */
void sensors_set_tof_timing_budget(uint32_t budget_us);

/** Stop, reconfigure, and restart both side sensors for a stationary test. */
bool sensors_configure_tof_for_test(VL53L4CX_DistanceModes distance_mode,
                                    uint32_t budget_us);

/**
 * @brief Initialize all sensors
 * Sets up I2C buses, gyro (SPI), and ToF sensors
 * Must be called during setup() before main loop
 */
void sensors_setup();
