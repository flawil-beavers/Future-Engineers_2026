/**
 * @file sensors.cpp
 * @brief Sensor subsystem implementation
 */

#include "sensors.h"
#include "runtime_safety.h"
#include "config.h"
#include <Wire.h>
#include <mbed.h>
#include "logger.h"
#include "motor_control.h"
#include "final_parking.h"
#include "obstacle_path.h"
#include "rear_tof_rpc.h"
#define Serial robot_logger


// ==========================================
// SENSOR STATE VARIABLES
// ==========================================

extern bool nav_long_range_active;

// Gyro
static Adafruit_BNO08x bno = Adafruit_BNO08x(BNO085_RST);
static sh2_SensorValue_t sensor_value;
static float current_degree = 0;
static float current_heading = 0;
static bool gyro_stream_healthy = false;
static uint32_t gyro_last_valid_report_ms = 0;

// Supplied by the M7 build middleware in the Adafruit SPI implementation.
uint32_t bno085_spi_wait_reset_count();
uint32_t bno085_spi_stream_timeout_count();
void bno085_set_bounded_spi_read(bool enabled);

struct GyroRunMetrics {
  uint32_t reports = 0;
  uint32_t recoveries = 0;
  uint32_t report_gap_max_ms = 0;
  uint32_t poll_max_ms = 0;
  uint32_t spi_max_us = 0;
  uint32_t ready_max_us = 0;
  uint32_t spi_timeouts = 0;
  uint32_t driver_resets = 0;
};

static GyroRunMetrics gyro_run_metrics;

#if !GYRO_DEDICATED_SERVICE
static bool gyro_bench_legacy_spi_wait = false;
#endif

#if GYRO_DEDICATED_SERVICE
struct GyroSample {
  float angle = 0;
  float heading = 0;
  uint32_t report_ms = 0;
  bool healthy = false;
};

// The worker owns SPI and the running yaw accumulator. The control loop latches
// one coherent sample and is the only context that can authorize motor recovery.
static GyroSample gyro_published;
static GyroSample gyro_control_sample;
static uint32_t gyro_fault_ms = 0;
static bool gyro_fault_pending = false;
static bool gyro_fault_notified = false;
static uint32_t gyro_authorized_stable_ms = 200;
struct GyroRecoveryResult {
  char diagnostic[320];
  bool restarted;
};
static GyroRecoveryResult gyro_recovery_result;
static bool gyro_result_pending = false;
static bool gyro_stable_pending = false;

constexpr uint32_t GYRO_READY_EVENT = 1U;
constexpr uint32_t GYRO_RESTART_EVENT = 2U;
alignas(8) static unsigned char gyro_worker_stack[4096];
static rtos::Thread gyro_worker(osPriorityAboveNormal, sizeof(gyro_worker_stack),
                               gyro_worker_stack, "BNO085");
static rtos::EventFlags gyro_events;
#endif

static volatile uint32_t gyro_int_edges = 0;
static volatile uint32_t gyro_last_int_us = 0;

static void record_gyro_ready_edge()
{
  gyro_last_int_us = micros();
  ++gyro_int_edges;
#if GYRO_DEDICATED_SERVICE
  gyro_events.set(GYRO_READY_EVENT);
#endif
}

struct GyroReportDiagnostics {
  uint32_t poll_max_ms = 0;
  uint32_t spi_max_us = 0;
  uint32_t ready_max_us = 0;
  uint32_t empty = 0;
  uint32_t other = 0;
  uint32_t invalid = 0;
  uint32_t first_edge = 0;
  uint32_t first_driver_reset = 0;
  uint32_t first_spi_timeout = 0;
  uint32_t serviced_edge = 0;

  void clear()
  {
    const uint32_t last_serviced_edge = serviced_edge;
    *this = {};
    serviced_edge = last_serviced_edge;
    first_edge = gyro_int_edges;
    first_driver_reset = bno085_spi_wait_reset_count();
    first_spi_timeout = bno085_spi_stream_timeout_count();
  }

  void notePoll(uint32_t gap_ms) { if (gap_ms > poll_max_ms) poll_max_ms = gap_ms; }

  void noteSpi(uint32_t call_us, bool has_event, bool expected_event)
  {
    if (call_us > spi_max_us) spi_max_us = call_us;
    if (!has_event) ++empty;
    else if (!expected_event) ++other;
  }

  void noteReady()
  {
    uint32_t edge_count;
    uint32_t edge_us;
    {
      mbed::CriticalSectionLock lock;
      edge_count = gyro_int_edges;
      edge_us = gyro_last_int_us;
    }
    if (edge_count == serviced_edge) return;
    serviced_edge = edge_count;
    const uint32_t age_us = uint32_t(micros() - edge_us);
    if (age_us > ready_max_us) ready_max_us = age_us;
  }

  void formatFault(char (&line)[320], bool notified, uint32_t at_ms,
                   uint32_t recovery_ms, uint32_t edge_count,
                   uint32_t driver_resets, bool int_high) const
  {
    snprintf(line, sizeof(line),
        "[GYRO FAULT] v=1 t=%lu cause=%s age_ms=%lu poll_max_ms=%lu int_high=%u"
        " edges=%lu latest_edge_service_max_us=%lu spi_max_us=%lu"
        " empty/other/invalid=%lu/%lu/%lu driver_resets_before/during=%lu/%lu"
        " spi_wait_timeouts=%lu recovery_ms=%lu",
        (unsigned long)at_ms, notified ? "sh2_reset" : "timeout",
        (unsigned long)(at_ms - gyro_last_valid_report_ms), (unsigned long)poll_max_ms,
        unsigned(int_high), (unsigned long)(edge_count - first_edge),
        (unsigned long)ready_max_us, (unsigned long)spi_max_us,
        (unsigned long)empty, (unsigned long)other, (unsigned long)invalid,
        (unsigned long)(driver_resets - first_driver_reset),
        (unsigned long)(bno085_spi_wait_reset_count() - driver_resets),
        (unsigned long)(bno085_spi_stream_timeout_count() - first_spi_timeout),
        (unsigned long)recovery_ms);
  }
};

static GyroReportDiagnostics gyro_diagnostics;

/**
 * @brief The timing budget (refresh rate) of ToF sensors captured at startup.
 * Used to restore standard operation after long-range discovery mode.
 */
uint32_t sensors_initial_tof_timing_budget = 0;

// ToF sensors (on separate I2C buses)
static VL53L4CX sensor_left(&Wire, -1);
static VL53L4CX sensor_right(&Wire2, -1);

// Distance readings in millimeters
static float tof_distances[TOF_COUNT] = {-1.0f, -1.0f, -1.0f};
static float tof_raw_distances[TOF_COUNT] = {-1.0f, -1.0f, -1.0f};
static float tof_signal_rates[TOF_COUNT] = {-1.0f, -1.0f, -1.0f};
static float tof_sigmas[TOF_COUNT] = {-1.0f, -1.0f, -1.0f};
static TofDiagnosticSnapshot tof_diagnostics[TOF_COUNT] = {};
static uint32_t rear_tof_rpc_sequence = 0;
static bool tof_transport_valid[TOF_COUNT] = {};

static bool tof_value_fresh(TofSensor sensor)
{
  if (static_cast<unsigned>(sensor) >= TOF_COUNT) return false;
  const auto &d = tof_diagnostics[sensor];
  return tof_transport_valid[sensor] && RuntimeSafety::sampleFresh(
      millis(), d.sampled_ms, d.sequence != 0, d.timing_budget_us, 250U);
}

static void hold_gyro_drive()
{
  stop(false);
  // Preserve the existing bounded parking fault evidence without changing the active mode.
  final_parking_sensor_hold();
  obstacle_path_sensor_hold();
}

static bool restart_gyro_stream()
{
  // The drive owner has already inhibited motion. A standalone reset does not
  // reliably restore the SPI/SH2 stream, so repeat the startup handshake.
  gyro_stream_healthy = false;
  // Preserve controller, route and accumulated angle across recovery.
  // The first valid raw yaw seeds a new baseline without adding sensor-zero
  // changes to current_degree. Fresh reports resume the same active mode.
  sh2_close();
  if (!bno.begin_SPI(BNO085_CS, BNO085_INT, &SPI1))
    return false;
  if (!bno.enableReport(SH2_GAME_ROTATION_VECTOR,
                        GYRO_REPORT_INTERVAL_US))
    return false;

  // Consume boot notifications so they cannot trigger another recovery after
  // the newly enabled report stream starts.
  delay(50);
  bno.getSensorEvent(&sensor_value);
  bno.wasReset();
  return true;
}

static uint32_t gyro_recovery_delay(uint32_t failure_ms)
{
  static bool restarted_before = false;
  static uint32_t last_restart_ms = 0;
  const bool repeated_in_final_scan = obstacle_path_cw_final_scan_active() &&
      restarted_before && uint32_t(failure_ms - last_restart_ms) <= 6000U;
  restarted_before = true;
  last_restart_ms = failure_ms;
  if (repeated_in_final_scan)
    Serial.println("[GYRO] Repeated loss at final scan; waiting for 700 ms of reports.");
  return repeated_in_final_scan ? 700U : 200U;
}

static void print_gyro_failure(bool notified)
{
  Serial.println(notified ? "BNO085 was reset! Restarting SPI/SH2..."
                          : "[GYRO] Sensor report timeout; restarting SPI/SH2...");
}

static void print_gyro_recovery_result(bool restarted, const char *diagnostic)
{
  Serial.println(diagnostic);
  Serial.println(restarted ? "[GYRO] SPI/SH2 stream restarted."
                           : "[GYRO] SPI/SH2 restart failed.");
}

// ==========================================
// SENSOR UPDATE FUNCTIONS
// ==========================================

static void service_gyro()
{
  static uint32_t observation_start_ms = 0;
  static uint32_t last_poll_ms = 0;
  static bool polled = false;
  static float last_yaw_deg = 0;
  static bool gyro_initialized = false;
  static bool reset_recovery_pending = false;
  static uint32_t recovery_streak_start_ms = 0;
  static bool recovery_streak_started = false;
  static uint32_t recovery_stable_ms = 200;
  constexpr uint32_t recovery_sample_gap_ms = 50;
  const auto recover_stream = [&](bool notified) {
    const uint32_t failure_ms = millis();
    const uint32_t edges = gyro_int_edges;
    const uint32_t driver_resets = bno085_spi_wait_reset_count();
    const bool int_high = digitalRead(BNO085_INT) == HIGH;
    gyro_stream_healthy = false;
    {
      mbed::CriticalSectionLock lock;
      ++gyro_run_metrics.recoveries;
#if GYRO_DEDICATED_SERVICE
      gyro_published.healthy = false;
      gyro_fault_ms = failure_ms;
      gyro_fault_notified = notified;
      gyro_fault_pending = true;
#endif
    }
#if GYRO_DEDICATED_SERVICE
    // The control loop acknowledges only after the drive has been stopped.
    for (;;) {
      const uint32_t flags = gyro_events.wait_any(GYRO_RESTART_EVENT);
      if ((flags & (osFlagsError | GYRO_RESTART_EVENT)) == GYRO_RESTART_EVENT) break;
      rtos::ThisThread::sleep_for(std::chrono::milliseconds(1));
    }
    {
      mbed::CriticalSectionLock lock;
      recovery_stable_ms = gyro_authorized_stable_ms;
    }
#else
    hold_gyro_drive();
    print_gyro_failure(notified);
    recovery_stable_ms = gyro_recovery_delay(failure_ms);
#endif
    const uint32_t recovery_start_ms = millis();
    const bool restarted = restart_gyro_stream();
    char diagnostic[320];
    gyro_diagnostics.formatFault(diagnostic, notified, failure_ms,
                                 millis() - recovery_start_ms,
                                 edges, driver_resets, int_high);
#if GYRO_DEDICATED_SERVICE
    {
      mbed::CriticalSectionLock lock;
      memcpy(gyro_recovery_result.diagnostic, diagnostic, strlen(diagnostic) + 1);
      gyro_recovery_result.restarted = restarted;
      gyro_result_pending = true;
    }
#else
    print_gyro_recovery_result(restarted, diagnostic);
#endif
    gyro_diagnostics.clear();
    gyro_initialized = false;
    reset_recovery_pending = true;
    recovery_streak_started = false;
    observation_start_ms = millis();
#if GYRO_DEDICATED_SERVICE
    // A deliberate maintenance wait is not a gap in streaming service.
    last_poll_ms = observation_start_ms;
#endif
  };
  const uint32_t now = millis();
  const uint32_t poll_gap_ms = polled ? uint32_t(now - last_poll_ms) : 0;
  if (!polled) observation_start_ms = now;
  polled = true;
  last_poll_ms = now;
  gyro_diagnostics.notePoll(poll_gap_ms);
  {
    mbed::CriticalSectionLock lock;
    if (poll_gap_ms > gyro_run_metrics.poll_max_ms)
      gyro_run_metrics.poll_max_ms = poll_gap_ms;
  }
  if (poll_gap_ms > GYRO_REPORT_TIMEOUT_MS) {
    // A loop pause is not a sensor failure. Defer transport recovery, but do
    // not renew the age of the last actual measurement or permit stale driving.
    gyro_stream_healthy = false;
    observation_start_ms = now;
#if !GYRO_DEDICATED_SERVICE
    Serial.print("[GYRO] Main loop did not poll gyro for ");
    Serial.print(poll_gap_ms);
    Serial.println("ms; deferring sensor timeout check.");
#endif
  }

  // SH2 services one transport packet per call. After a stopped preflight,
  // a control/notification packet can precede the quaternion. Drain a small
  // bounded batch instead of spending another whole control cycle on it.
  const uint32_t service_start_ms = millis();
  for (uint8_t packet = 0; packet < 4 && digitalRead(BNO085_INT) == LOW &&
       uint32_t(millis()-service_start_ms) < 3U; ++packet) {
    gyro_diagnostics.noteReady();
    const uint32_t spi_start_us = micros();
    const uint32_t old_timeouts = bno085_spi_stream_timeout_count();
    const uint32_t old_driver_resets = bno085_spi_wait_reset_count();
#if GYRO_DEDICATED_SERVICE
    bno085_set_bounded_spi_read(true);
#else
    bno085_set_bounded_spi_read(!gyro_bench_legacy_spi_wait);
#endif
    const bool has_event = bno.getSensorEvent(&sensor_value);
    bno085_set_bounded_spi_read(false);
    const bool expected_event = has_event && sensor_value.sensorId == SH2_GAME_ROTATION_VECTOR;
    const uint32_t call_us = micros() - spi_start_us;
    gyro_diagnostics.noteSpi(call_us, has_event, expected_event);
    {
      mbed::CriticalSectionLock lock;
      if (call_us > gyro_run_metrics.spi_max_us) gyro_run_metrics.spi_max_us = call_us;
      if (gyro_diagnostics.ready_max_us > gyro_run_metrics.ready_max_us)
        gyro_run_metrics.ready_max_us = gyro_diagnostics.ready_max_us;
      gyro_run_metrics.spi_timeouts += bno085_spi_stream_timeout_count() - old_timeouts;
      gyro_run_metrics.driver_resets += bno085_spi_wait_reset_count() - old_driver_resets;
    }
    if (bno.wasReset()) {
      recover_stream(true);
      return;
    }
    if (expected_event) {
      const auto &q = sensor_value.un.gameRotationVector;
      float yaw_deg = 0;
      if (RuntimeSafety::quaternionYaw(q.real, q.i, q.j, q.k, yaw_deg)) {
        current_heading = yaw_deg;
        if (!gyro_initialized) {
          last_yaw_deg = yaw_deg;
          gyro_initialized = true;
        }
        float delta = yaw_deg - last_yaw_deg;
        if (delta > 180) delta -= 360;
        else if (delta < -180) delta += 360;
        current_degree += delta;
        last_yaw_deg = yaw_deg;
        const uint32_t report_ms = millis();
        if (reset_recovery_pending) {
          if (!recovery_streak_started ||
              report_ms - gyro_last_valid_report_ms > recovery_sample_gap_ms) {
            recovery_streak_start_ms = report_ms;
            recovery_streak_started = true;
          }
          // One report after an SPI restart is insufficient to resume motion.
          if (report_ms - recovery_streak_start_ms >= recovery_stable_ms) {
            reset_recovery_pending = false;
#if GYRO_DEDICATED_SERVICE
            mbed::CriticalSectionLock lock;
            gyro_stable_pending = true;
#else
            Serial.println("[GYRO] Stable reports after restart; drive can resume.");
#endif
          }
        }
        {
          mbed::CriticalSectionLock lock;
          const uint32_t report_gap_ms = report_ms - gyro_last_valid_report_ms;
          if (gyro_run_metrics.reports && report_gap_ms > gyro_run_metrics.report_gap_max_ms)
            gyro_run_metrics.report_gap_max_ms = report_gap_ms;
          ++gyro_run_metrics.reports;
        }
        gyro_last_valid_report_ms = report_ms;
        observation_start_ms = report_ms;
        gyro_stream_healthy = !reset_recovery_pending;
        gyro_diagnostics.clear();
        return;
      }
      // Never publish NaN/zero quaternions or mark them as healthy.
      gyro_stream_healthy = false;
      recovery_streak_started = false;
      ++gyro_diagnostics.invalid;
    }
  }

  const uint32_t checked_ms = millis();
  if (uint32_t(checked_ms - gyro_last_valid_report_ms) > GYRO_REPORT_TIMEOUT_MS)
    gyro_stream_healthy = false;
  const uint32_t timeout_ms = reset_recovery_pending
      ? GYRO_RESET_RECOVERY_TIMEOUT_MS : GYRO_REPORT_TIMEOUT_MS;
  // This also covers INT stuck LOW, empty events and unrelated event types.
  if (uint32_t(checked_ms - observation_start_ms) > timeout_ms) {
    recover_stream(false);
  }
}

#if GYRO_DEDICATED_SERVICE
static void publish_gyro_sample()
{
  mbed::CriticalSectionLock lock;
  gyro_published.angle = current_degree;
  gyro_published.heading = current_heading;
  gyro_published.report_ms = gyro_last_valid_report_ms;
  gyro_published.healthy = gyro_stream_healthy;
}

static void gyro_worker_loop()
{
  for (;;) {
    service_gyro();
    publish_gyro_sample();
    gyro_events.wait_any_for(GYRO_READY_EVENT, std::chrono::milliseconds(1));
  }
}
#endif

void update_gyro()
{
#if GYRO_DEDICATED_SERVICE
  GyroRecoveryResult result;
  bool has_result, stable, fault, notified;
  uint32_t fault_ms;
  {
    mbed::CriticalSectionLock lock;
    gyro_control_sample = gyro_published;
    has_result = gyro_result_pending;
    if (has_result) result = gyro_recovery_result;
    gyro_result_pending = false;
    stable = gyro_stable_pending;
    gyro_stable_pending = false;
    fault = gyro_fault_pending;
    notified = gyro_fault_notified;
    fault_ms = gyro_fault_ms;
    gyro_fault_pending = false;
  }
  if (fault) hold_gyro_drive();
  if (has_result) print_gyro_recovery_result(result.restarted, result.diagnostic);
  if (stable) Serial.println("[GYRO] Stable reports after restart; drive can resume.");
  if (fault) {
    print_gyro_failure(notified);
    const uint32_t stable_ms = gyro_recovery_delay(fault_ms);
    {
      mbed::CriticalSectionLock lock;
      gyro_authorized_stable_ms = stable_ms;
    }
    gyro_events.set(GYRO_RESTART_EVENT);
  }
#else
  service_gyro();
#endif
}

void gyro_begin_run_metrics()
{
  mbed::CriticalSectionLock lock;
  gyro_run_metrics = {};
}

void gyro_log_run_metrics()
{
  GyroRunMetrics metrics;
  {
    mbed::CriticalSectionLock lock;
    metrics = gyro_run_metrics;
  }
  char line[256];
  snprintf(line, sizeof(line),
      "[GYRO RUN] v=1 service=%s reports=%lu recoveries=%lu report_gap_max_ms=%lu poll_max_ms=%lu"
      " latest_edge_service_max_us=%lu spi_max_us=%lu spi_wait_timeouts=%lu driver_resets=%lu",
      GYRO_DEDICATED_SERVICE ? "worker" : "loop", (unsigned long)metrics.reports,
      (unsigned long)metrics.recoveries, (unsigned long)metrics.report_gap_max_ms,
      (unsigned long)metrics.poll_max_ms,
      (unsigned long)metrics.ready_max_us, (unsigned long)metrics.spi_max_us,
      (unsigned long)metrics.spi_timeouts, (unsigned long)metrics.driver_resets);
  Serial.println(line);
}

uint32_t gyro_service_report_age_ms()
{
#if GYRO_DEDICATED_SERVICE
  uint32_t report_ms;
  {
    mbed::CriticalSectionLock lock;
    report_ms = gyro_published.report_ms;
  }
  return uint32_t(millis() - report_ms);
#else
  return uint32_t(millis() - gyro_last_valid_report_ms);
#endif
}

bool gyro_set_bench_legacy_spi_wait(bool enabled)
{
#if GYRO_DEDICATED_SERVICE
  return !enabled;
#else
  gyro_bench_legacy_spi_wait = enabled;
  return true;
#endif
}

// ==========================================
// HELPER FUNCTIONS
// ==========================================

/**
 * @brief Internal helper to poll a ToF sensor and update its distance value.
 * 
 * This function implements a professional polling strategy:
 * 1. Checks if hardware data is ready.
 * 2. Retrieves multi-ranging data (objects in field of view).
 * 3. Filters objects to find the one with the lowest Sigma (highest confidence).
 * 4. Validates the hardware range status before updating the state.
 * 
 * @param sensor Reference to the VL53L4CX sensor instance.
 * @param out_distance Reference to the static variable storing the result.
 */
static void read_single_tof(VL53L4CX &sensor, float &out_distance)
{
  const TofSensor sensor_index = (&sensor == &sensor_left) ? TOF_LEFT : TOF_RIGHT;
  TofDiagnosticSnapshot &diagnostic = tof_diagnostics[sensor_index];
  // Build a complete local frame and publish it atomically at the end. A
  // not-ready poll must not erase the candidates belonging to the last frame.
  TofDiagnosticSnapshot frame = diagnostic;
  frame.reported_object_count = 0;
  frame.stored_object_count = 0;
  frame.selected_object_index = -1;
  float min_accept_signal = 0.3f;
  float max_accept_sigma = nav_long_range_active ? 30.0f : 20.0f;
  float raw_measured_dist = -1.0f;
  float current_signal_rate = -1.0f;
  float current_sigma = -1.0f;
  // float min_accept_signal = nav_long_range_active ? 0.23f : 0.3f;
  // float max_accept_sigma = nav_long_range_active ? 50.0f : 10.0f;

  uint8_t data_ready = 0;
  if (sensor.VL53L4CX_GetMeasurementDataReady(&data_ready) != VL53L4CX_ERROR_NONE) {
    tof_transport_valid[sensor_index] = false;
    return;
  }
  if (!data_ready) return;

  VL53L4CX_MultiRangingData_t ranging_data;
  float measured_distance = TOF_OUT_OF_RANGE_MM; // Default to out of range
  int best_idx = -1;
  const bool measurement_ok =
      sensor.VL53L4CX_GetMultiRangingData(&ranging_data) == VL53L4CX_ERROR_NONE;
  if (measurement_ok)
  {
    frame.reported_object_count = ranging_data.NumberOfObjectsFound;
    if (ranging_data.NumberOfObjectsFound > 0)
    {
      int16_t largest_valid_dist = -1;

      for (int i = 0; i < ranging_data.NumberOfObjectsFound; i++)
      {
        uint8_t status = ranging_data.RangeData[i].RangeStatus;
        int16_t dist = ranging_data.RangeData[i].RangeMilliMeter;
        float signal = ranging_data.RangeData[i].SignalRateRtnMegaCps / 65536.0;
        float sigma = ranging_data.RangeData[i].SigmaMilliMeter / 65536.0;
        const bool hardware_valid =
            status == VL53L4CX_RANGESTATUS_RANGE_VALID ||
            status == VL53L4CX_RANGESTATUS_RANGE_VALID_MERGED_PULSE;
        const bool filter_accepted =
            hardware_valid && signal > min_accept_signal && sigma < max_accept_sigma;

        if (frame.stored_object_count < TOF_DIAGNOSTIC_MAX_OBJECTS)
        {
          TofObjectDiagnostic &object =
              frame.objects[frame.stored_object_count++];
          object.distance_mm = dist;
          object.signal_mcps = signal;
          object.sigma_mm = sigma;
          object.range_status = status;
          object.hardware_valid = hardware_valid;
          object.filter_accepted = filter_accepted;
        }

        // Enhanced reliability check:
        // 1. Status must be valid or merged pulse.
        // 2. Signal rate must be high enough (> 0.4 Mcps) to distinguish from noise.
        // 3. Sigma (standard deviation) must be low enough (< 25mm) for a stable reading.
        // This filters out "ghost" readings that occur with black/distant targets
        // which currently cause the sensor to report ~400mm instead of 9999mm (out of range).
        if (hardware_valid)
        {
          // if (&sensor == &sensor_right) {
          //   Serial.print("                    ");
          // }
          // Serial.print(dist);
          // Serial.print(" ");
          // Serial.print(signal);
          // Serial.print(" ");
          // Serial.println(sigma);
          
          // Always update telemetry variables for valid hardware status objects.
          // This ensures diagnostics reflect the current frame even if filters reject it for control.
          int s_idx = (&sensor == &sensor_left) ? TOF_LEFT : TOF_RIGHT;
          tof_signal_rates[s_idx] = signal;
          tof_sigmas[s_idx] = sigma;
          tof_raw_distances[s_idx] = (float)dist;

          if (filter_accepted)
          {
            if (dist > largest_valid_dist)
            {
              largest_valid_dist = dist;
              raw_measured_dist = (float)dist;
              current_signal_rate = signal;
              current_sigma = sigma;
              best_idx = i;
            }
          }
        }
      }
      if (best_idx != -1)
      {
        measured_distance = (float)largest_valid_dist;
      }
    }
  }

  // Enforce the 600mm limit: If the detected distance is beyond our reliable range
  // or the sensor hardware reported an out-of-bounds value, treat it as an edge (gap).
  // This forces the value to 9999.0 (TOF_OUT_OF_RANGE_MM) as requested.
  float detection_limit = nav_long_range_active ? TOF_MAX_LONG_DISTANCE_MM : TOF_MAX_RELIABLE_DISTANCE_MM;
  if (measured_distance > detection_limit)
  {
    measured_distance = TOF_OUT_OF_RANGE_MM;
  }

  // Consistency check: limit the change from the previous value (Slew Rate Limiter)
  // We skip this if the previous value was invalid (-1.0) or if either value is OUT_OF_RANGE
  // to ensure we still detect gaps (9999.0) and re-acquire walls instantly.
  if (tof_value_fresh(sensor_index) && measured_distance != TOF_OUT_OF_RANGE_MM &&
      out_distance != -1.0f && out_distance != TOF_OUT_OF_RANGE_MM)
  {
    float delta = measured_distance - out_distance;
    if (fabs(delta) > TOF_MAX_DELTA_MM)
    {
      measured_distance = out_distance + (delta > 0 ? TOF_MAX_DELTA_MM : -TOF_MAX_DELTA_MM);
    }
  }

  const bool restart_ok =
      sensor.VL53L4CX_ClearInterruptAndStartMeasurement() == VL53L4CX_ERROR_NONE;
  tof_transport_valid[sensor_index] = measurement_ok && restart_ok;
  if (!measurement_ok) measured_distance = -1.0f;
  
  // Use the raw measured distance. It will be 9999.0 only if detection truly failed.
  // The navigation_controller logic will still treat distances > 600mm as an edge/gap.
  out_distance = measured_distance;
  frame.filtered_distance_mm = measured_distance;
  frame.selected_raw_distance_mm = raw_measured_dist;
  frame.selected_signal_mcps = current_signal_rate;
  frame.selected_sigma_mm = current_sigma;
  frame.selected_object_index =
      best_idx >= 0 && best_idx < frame.stored_object_count
          ? static_cast<int8_t>(best_idx)
          : -1;
  frame.sequence = diagnostic.sequence + 1;
  frame.sampled_ms = millis();
  diagnostic = frame;

  // Publish the complete current selection, including invalid frames. Never
  // fall back to an old raw object after a fresh empty/out-of-range frame.
  tof_signal_rates[sensor_index] = current_signal_rate;
  tof_sigmas[sensor_index] = current_sigma;
  tof_raw_distances[sensor_index] = raw_measured_dist;

}

void update_lasers()
{
  static uint32_t last_poll_us = 0;
  const uint32_t now_us = micros();
  if (last_poll_us != 0 &&
      now_us - last_poll_us < TOF_READY_POLL_INTERVAL_US)
  {
    return;
  }
  last_poll_us = now_us;

  read_single_tof(sensor_left, tof_distances[TOF_LEFT]);
  read_single_tof(sensor_right, tof_distances[TOF_RIGHT]);

  RearTofRpcFrame rear_frame;
  if (!rear_tof_rpc_read(rear_frame)) {
    tof_transport_valid[TOF_REAR] = false;
    tof_distances[TOF_REAR] = -1.0f;
    tof_raw_distances[TOF_REAR] = -1.0f;
    tof_signal_rates[TOF_REAR] = -1.0f;
    tof_sigmas[TOF_REAR] = -1.0f;
    return;
  }
  tof_transport_valid[TOF_REAR] = true;
  if (rear_frame.sequence == rear_tof_rpc_sequence)
    return;

  rear_tof_rpc_sequence = rear_frame.sequence;
  tof_distances[TOF_REAR] = rear_frame.filtered_distance_mm;
  tof_raw_distances[TOF_REAR] = rear_frame.raw_distance_mm;
  tof_signal_rates[TOF_REAR] = rear_frame.signal_mcps;
  tof_sigmas[TOF_REAR] = rear_frame.sigma_mm;

  TofDiagnosticSnapshot &diagnostic = tof_diagnostics[TOF_REAR];
  diagnostic.sequence = rear_frame.sequence;
  diagnostic.sampled_ms = millis();
  diagnostic.filtered_distance_mm = rear_frame.filtered_distance_mm;
  diagnostic.selected_raw_distance_mm = rear_frame.raw_distance_mm;
  diagnostic.selected_signal_mcps = rear_frame.signal_mcps;
  diagnostic.selected_sigma_mm = rear_frame.sigma_mm;
  diagnostic.timing_budget_us = TOF_TIMING_BUDGET_US;
  diagnostic.distance_mode = TOF_DISTANCE_MODE;
  diagnostic.reported_object_count = rear_frame.raw_distance_mm >= 0.0f ? 1 : 0;
  diagnostic.stored_object_count = 0;
  diagnostic.selected_object_index = -1;
}

void sensors_set_tof_timing_budget(uint32_t budget_us)
{
  sensor_left.VL53L4CX_SetMeasurementTimingBudgetMicroSeconds(budget_us);
  sensor_right.VL53L4CX_SetMeasurementTimingBudgetMicroSeconds(budget_us);
  sensor_left.VL53L4CX_GetMeasurementTimingBudgetMicroSeconds(
      &tof_diagnostics[TOF_LEFT].timing_budget_us);
  sensor_right.VL53L4CX_GetMeasurementTimingBudgetMicroSeconds(
      &tof_diagnostics[TOF_RIGHT].timing_budget_us);
}

static bool configure_tof_for_test(VL53L4CX &sensor, TofSensor side,
                                   VL53L4CX_DistanceModes distance_mode,
                                   uint32_t budget_us)
{
  tof_transport_valid[side] = false; // Old objects belong to the previous configuration.
  VL53L4CX_Error status = sensor.VL53L4CX_StopMeasurement();
  if (status == VL53L4CX_ERROR_NONE)
    status = sensor.VL53L4CX_SetDistanceMode(distance_mode);
  if (status == VL53L4CX_ERROR_NONE)
    status = sensor.VL53L4CX_SetMeasurementTimingBudgetMicroSeconds(budget_us);

  VL53L4CX_DistanceModes actual_mode = distance_mode;
  uint32_t actual_budget_us = 0;
  if (status == VL53L4CX_ERROR_NONE)
    status = sensor.VL53L4CX_GetDistanceMode(&actual_mode);
  if (status == VL53L4CX_ERROR_NONE)
    status = sensor.VL53L4CX_GetMeasurementTimingBudgetMicroSeconds(
        &actual_budget_us);
  if (status == VL53L4CX_ERROR_NONE)
    status = sensor.VL53L4CX_StartMeasurement();

  if (status == VL53L4CX_ERROR_NONE) {
    tof_diagnostics[side].distance_mode = actual_mode;
    tof_diagnostics[side].timing_budget_us = actual_budget_us;
    tof_distances[side] = -1.0f;
  }
  return status == VL53L4CX_ERROR_NONE;
}

bool sensors_configure_tof_for_test(VL53L4CX_DistanceModes distance_mode,
                                    uint32_t budget_us)
{
  const bool left_ok = configure_tof_for_test(
      sensor_left, TOF_LEFT, distance_mode, budget_us);
  const bool right_ok = configure_tof_for_test(
      sensor_right, TOF_RIGHT, distance_mode, budget_us);
  return left_ok && right_ok;
}

/**
 * @brief Professional initialization helper for a single ToF sensor
 * Handles the full hardware handshake and configuration sequence.
 */
static void init_single_tof(VL53L4CX &sensor, TwoWire *bus, const char* name)
{
  Serial.print("Initializing ToF: ");
  Serial.println(name);

  sensor.setI2cDevice(bus);
  if (sensor.begin() != 0 || sensor.InitSensor(VL53L4CX_DEFAULT_DEVICE_ADDRESS) != VL53L4CX_ERROR_NONE)
  {
    Serial.print("CRITICAL ERROR: ");
    Serial.print(name);
    Serial.println(" failed initialization!");
    while (1) delay(10);
  }
  
  if (sensor.VL53L4CX_SetDistanceMode(TOF_DISTANCE_MODE) !=
      VL53L4CX_ERROR_NONE)
  {
    Serial.print("WARNING: ");
    Serial.print(name);
    Serial.println(" rejected the configured distance mode");
  }
  Serial.print("nav_long_range_active: ");
  Serial.println(nav_long_range_active);
  const uint32_t requested_timing_budget_us =
      nav_long_range_active ? 300000UL : TOF_TIMING_BUDGET_US;
  if (sensor.VL53L4CX_SetMeasurementTimingBudgetMicroSeconds(
          requested_timing_budget_us) != VL53L4CX_ERROR_NONE)
  {
    Serial.print("WARNING: ");
    Serial.print(name);
    Serial.println(" rejected the requested timing budget");
  }

  uint32_t timing_budget_us = 0;
  VL53L4CX_DistanceModes distance_mode = VL53L4CX_DISTANCEMODE_MEDIUM;
  sensor.VL53L4CX_GetDistanceMode(&distance_mode);
  sensor.VL53L4CX_GetMeasurementTimingBudgetMicroSeconds(&timing_budget_us);
  Serial.print(name);
  Serial.print(" distance_mode: ");
  Serial.println(static_cast<int>(distance_mode));
  Serial.print(name);
  Serial.print(" timing_budget_us: ");
  Serial.println(timing_budget_us);
  const TofSensor sensor_index = (&sensor == &sensor_left) ? TOF_LEFT : TOF_RIGHT;
  tof_diagnostics[sensor_index].distance_mode = distance_mode;
  tof_diagnostics[sensor_index].timing_budget_us = timing_budget_us;
  

  // Capture the initial budget (mode default) to restore to later
  if (sensors_initial_tof_timing_budget == 0) {
    sensors_initial_tof_timing_budget = timing_budget_us;
  }
  if (sensor.VL53L4CX_StartMeasurement() != 0)
  {
    Serial.print("ERROR: ");
    Serial.print(name);
    Serial.println(" could not start measurements!");
  }
}

float get_tof_distance(TofSensor sensor)
{
  if (tof_value_fresh(sensor))
  {
    return tof_distances[sensor];
  }
  return -1.0f;
}

float get_tof_raw_distance(TofSensor sensor)
{
  if (tof_value_fresh(sensor))
  {
    return tof_raw_distances[sensor];
  }
  return -1.0f;
}

float get_tof_signal_rate(TofSensor sensor)
{
  if (tof_value_fresh(sensor))
  {
    return tof_signal_rates[sensor];
  }
  return -1.0f;
}

float get_tof_sigma(TofSensor sensor)
{
  if (tof_value_fresh(sensor))
  {
    return tof_sigmas[sensor];
  }
  return -1.0f;
}

bool get_tof_diagnostic_snapshot(TofSensor sensor,
                                 TofDiagnosticSnapshot &snapshot)
{
  if (static_cast<unsigned>(sensor) >= TOF_COUNT ||
      !tof_transport_valid[sensor] || tof_diagnostics[sensor].sequence == 0)
    return false;
  snapshot = tof_diagnostics[sensor];
  return true;
}

float get_angle()
{
#if GYRO_DEDICATED_SERVICE
  return gyro_control_sample.angle;
#else
  return current_degree;
#endif
}

float get_heading()
{
#if GYRO_DEDICATED_SERVICE
  return gyro_control_sample.heading;
#else
  return current_heading;
#endif
}

bool gyro_is_healthy()
{
#if GYRO_DEDICATED_SERVICE
  bool published_healthy;
  {
    mbed::CriticalSectionLock lock;
    published_healthy = gyro_published.healthy;
  }
  return published_healthy && gyro_control_sample.healthy &&
      uint32_t(millis() - gyro_control_sample.report_ms) <= GYRO_REPORT_TIMEOUT_MS;
#else
  return gyro_stream_healthy &&
      uint32_t(millis() - gyro_last_valid_report_ms) <= GYRO_REPORT_TIMEOUT_MS;
#endif
}

void reset_VL53L4CX_via_I2C(TwoWire &wire)
{
  // Library address is pre-shifted (0x52); need raw 7-bit address (0x29)
  uint8_t raw_i2c_addr = VL53L4CX_DEFAULT_DEVICE_ADDRESS >> 1;

  // Put device in reset
  wire.beginTransmission(raw_i2c_addr);
  wire.write(0x00); // Register Address High Byte
  wire.write(0x00); // Register Address Low Byte
  wire.write(0x00); // 0x00 = active reset state
  wire.endTransmission();

  delay(50); // Hold reset long enough to drain internal registers

  // Release reset and reboot
  wire.beginTransmission(raw_i2c_addr);
  wire.write(0x00);
  wire.write(0x00);
  wire.write(0x01); // 0x01 = release reset and reboot
  wire.endTransmission();
}

// ==========================================
// INITIALIZATION
// ==========================================

void sensors_setup()
{
  Wire.begin();
  Wire.setClock(TOF_I2C_CLOCK);
  Wire2.begin();
  Wire2.setClock(TOF_I2C_CLOCK);

  reset_VL53L4CX_via_I2C(Wire);
  reset_VL53L4CX_via_I2C(Wire2);

  init_single_tof(sensor_left, &Wire, "Left_ToF");
  init_single_tof(sensor_right, &Wire2, "Right_ToF");

  // ==========================================
  // Initialize Gyro (BNO085) - SPI
  // ==========================================
  Serial.println("Initializing Gyro (BNO085) via SPI...");
  
  pinMode(BNO085_INT, INPUT_PULLUP);

  SPI1.begin();

  if (!bno.begin_SPI(BNO085_CS, BNO085_INT, &SPI1))
  {
    Serial.println("ERROR: Failed to find BNO085 chip on SPI");
    while (1)
    {
      delay(10);
    }
  }
  Serial.println("BNO085 Found on SPI!");

  // Enable Game Rotation Vector (ignores magnetometer interference from motors)
  // Frequency set to 10ms (100Hz) for better tracking during fast turns
  if (!bno.enableReport(SH2_GAME_ROTATION_VECTOR,
                        GYRO_REPORT_INTERVAL_US))
  {
    Serial.println("ERROR: Failed to enable game rotation vector");
    while (1)
    {
      delay(10);
    }
  }
  Serial.println("BNO085 Streaming reports enabled.");

  // Flush initial bootup flags
  delay(50);
  bno.getSensorEvent(&sensor_value);
  bno.wasReset();

  static mbed::InterruptIn gyro_ready_irq(digitalPinToPinName(BNO085_INT), PullUp);
  gyro_ready_irq.fall(record_gyro_ready_edge);
  gyro_diagnostics.clear();

  Serial.println("===== SENSORS INITIALIZED =====");

  Serial.println("Starting M4 rear ToF service...");
  Serial.println(rear_tof_rpc_setup()
                     ? "M4 rear ToF RPC connected."
                     : "WARNING: M4 rear ToF RPC unavailable.");

#if GYRO_DEDICATED_SERVICE
  if (gyro_worker.start(gyro_worker_loop) != osOK)
    Serial.println("ERROR: BNO085 worker failed to start; drive inhibited.");
#endif
}
