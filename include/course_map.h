#pragma once

#include <Arduino.h>
#include "vision.h"

constexpr uint8_t COURSE_SECTION_COUNT = 4;
constexpr uint8_t COURSE_MAX_OBSTACLES_PER_SECTION = 2;
constexpr uint8_t COURSE_STATIONS_PER_SECTION = 3;
constexpr uint8_t COURSE_SEATS_PER_STATION = 2;

enum CourseSeatState : uint8_t
{
    COURSE_SEAT_UNKNOWN,
    COURSE_SEAT_CLEAR,
    COURSE_SEAT_RED,
    COURSE_SEAT_GREEN
};

/**
 * Store the known state of a single possible traffic-sign position.
 */
struct CourseSeat
{
    CourseSeatState state = COURSE_SEAT_UNKNOWN;
    uint8_t observations = 0;
    float xMm = 0.0f;
    float yMm = 0.0f;
};

struct CourseObstacle
{
    bool known = false;
    ColorType color = ColorType::NONE;
    float firstDetectionDistanceMm = 0.0f;
    int16_t firstImageX = 0;
    int16_t firstBottomY = 0;
    uint8_t firstLap = 0;
    uint8_t observations = 0;
};

/**
 * Store one straight's sign observations and six possible seat positions.
 * Each station has two seats. Side index 0 is right and 1 is left, viewed
 * in the direction of travel.
 */
struct CourseSection
{
    CourseObstacle obstacles[COURSE_MAX_OBSTACLES_PER_SECTION];
    CourseSeat seats[COURSE_STATIONS_PER_SECTION]
                    [COURSE_SEATS_PER_STATION];
    bool originKnown = false;
    bool visited = false;
    int8_t successfulLane = 0;
};

/**
 * Clear all section records for a new Obstacle Challenge run.
 */
void course_map_reset();

/**
 * Mark a section visited and record whether its local distance origin is known.
 * A partial start straight can be visited before its origin is established.
 */
void course_map_enter_section(
    uint8_t section,
    bool originKnown);

/**
 * Record a detection in the section-relative obstacle list.
 * The distance and image coordinates preserve where the sign was first seen.
 */
void course_map_record_obstacle(
    uint8_t section,
    uint8_t lap,
    ColorType color,
    float sectionDistanceMm,
    int16_t imageX,
    int16_t bottomY);

/**
 * Record a confirmed sign at a known field position.
 * An unknown seat across from the confirmed sign becomes clear because a
 * station can contain at most one sign.
 *
 * @param side Seat row in travel direction (0 right, 1 left).
 * @param color Effective RED or GREEN used for the passing decision.
 * @param xMm Field X coordinate in millimetres.
 * @param yMm Field Y coordinate in millimetres.
 */
void course_map_record_seat_obstacle(
    uint8_t section,
    uint8_t station,
    uint8_t side,
    ColorType color,
    float xMm,
    float yMm);

/**
 * Record both field positions after the station has been observed empty.
 * Existing confirmed sign colours take precedence over a clear record.
 */
void course_map_record_clear_station(
    uint8_t section,
    uint8_t station,
    float rightXmm,
    float rightYmm,
    float leftXmm,
    float leftYmm);

/**
 * Read a section record. An out-of-range index returns an empty record.
 */
const CourseSection &course_map_get_section(uint8_t section);
/**
 * Record the passing lane for a section (-1 left, +1 right).
 */
void course_map_record_successful_lane(
    uint8_t section,
    int8_t lane);
void course_map_print();
