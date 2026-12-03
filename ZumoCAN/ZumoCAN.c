/*
 * ZumoCAN.c - Zumo 2040 follows a list of waypoints with Regulated Pure Pursuit (RPP),
 *             using positions received over CAN.
 *
 * A camera-based local positioning system tracks a marker on the Zumo. A Pico 2 W
 * (project wifi_LocalPositioning) receives those positions over Wi-Fi and sends them
 * on the CAN bus. This program reads them through the MCP2515 and drives the Zumo
 * along the path made by the waypoints.
 *
 * How Regulated Pure Pursuit works (one step per received position):
 *
 *   1. LOOKAHEAD POINT  Draw a circle of radius Ld around the robot. Where it crosses
 *                       the current path segment is the point L we "chase".
 *   2. PURE PURSUIT     Find the circular arc from the robot to L. Its curvature
 *                       kappa = 2 * y_local / dist^2 (y_local = how far L is to the
 *                       side of the robot) tells how hard to steer.
 *   3. REGULATION       (the "Regulated" part) reduce the speed:
 *                        - on tight curves (small radius 1/kappa)
 *                        - when getting close to a point where we must stop
 *                       and scale Ld with the speed (fast = look further ahead).
 *   4. WHEELS           Turn speed + curvature into left/right track speeds.
 *
 *   Sharp corners (> SHARP_CORNER_DEG, e.g. the 90 deg turns) are not cut: the Zumo
 *   stops on that waypoint, rotates in place toward the next segment and continues.
 *   After the last waypoint: park at the barn, yellow LED on, wait for the next start.
 *
 * What starts / changes a run (see "Tones, commands and telemetry"):
 *   button A or START on the PC dashboard -> the full route
 *   tone A (1000 Hz, heard by the Pico)   -> straight to the barn and park
 *   tone B (1600 Hz)                      -> straight to waypoint 1
 *   STOP on the dashboard                 -> stop and wait
 * Tones work at any time: while waiting, while driving or after finishing.
 * The Zumo sends its position, speed, waypoint and mode on CAN 5 times a second;
 * the Pico forwards them to the dashboard over Wi-Fi.
 */
#include <stdio.h>                     // printf over USB serial
#include <stdarg.h>                    // va_list for log_printf
#include <math.h>                      // sqrtf, atan2f, fabsf, sinf, cosf
#include "pico/stdlib.h"               // Pico SDK basics: stdio, time, GPIO
#include <pololu_zumo_2040_robot.h>    // Zumo motors, buttons, LEDs
#include "mcp2515.h"                   // CAN controller driver
#include "FreeRTOS.h"                  // FreeRTOS kernel (config/FreeRTOSConfig.h)
#include "task.h"                      // xTaskCreateAffinitySet, vTaskStartScheduler
#include "queue.h"                     // mailbox + log queue between the tasks

/* ===========================================================================
 * FreeRTOS layout (SMP, both RP2040 cores)
 *
 *   core 0  "can"   prio 3  the ONLY task that touches the MCP2515 (no SPI mutex
 *                           needed). Polls RX every 1 ms; position frames go to
 *                           pos_mailbox (1 slot, newest wins), tones and dashboard
 *                           commands go to cmd_queue. Every TELEM_PERIOD_MS it
 *                           sends the telemetry (telem_mailbox) to the Pico.
 *   core 0  "ctrl"  prio 2  START (button A / dashboard / tone), route, Regulated
 *                           Pure Pursuit, motors. Blocks on pos_mailbox: one
 *                           control step per position.
 *   core 1  "log"   prio 1  prints the lines the other tasks queue. USB printf
 *                           can block, so it is kept off the control core.
 *
 * CAN + control share core 0 (and later the encoder IRQ): no data crosses
 * cores except the log text.
 * ========================================================================= */
#define CORE0                  (1u << 0)
#define CORE1                  (1u << 1)
#define CAN_TASK_PRIORITY      (tskIDLE_PRIORITY + 3)
#define CTRL_TASK_PRIORITY     (tskIDLE_PRIORITY + 2)
#define LOG_TASK_PRIORITY      (tskIDLE_PRIORITY + 1)
#define CAN_TASK_STACK         1024    // words (4 KB)
#define CTRL_TASK_STACK        2048    // words (8 KB): printf with floats needs room
#define LOG_TASK_STACK         1024    // words (4 KB)
#define CAN_POLL_MS            1       // how often "can" checks the MCP2515
#define LOG_LINE_LEN           192     // longest log piece (the RPP line is ~150 chars)
#define LOG_QUEUE_LEN          48      // lines buffered for the log task (48 x 192 B = 9 KB)

static QueueHandle_t pos_mailbox;      // can_frame_t of the latest position frame (0x200)
static QueueHandle_t log_queue;        // log_line_t, filled by log_printf()
static QueueHandle_t cmd_queue;        // zumo_cmd_t: START/STOP from the dashboard, tones
static QueueHandle_t telem_mailbox;    // telemetry_t (1 slot): ctrl -> can -> Pico -> PC
#define CMD_QUEUE_LEN          4
static TaskHandle_t  can_task_handle;  // "ctrl" notifies it when the CAN may be started

/* Written by "can", read by "ctrl" for the status line while waiting. */
static volatile bool     can_init_done = false;
static volatile bool     can_ok = false;
static volatile uint32_t can_frames_rx = 0;      // all frames received (any ID)
static volatile uint8_t  can_rec = 0;            // MCP2515 receive error counter
static volatile uint8_t  can_mode = 0;           // MCP2515 operating mode bits

/* ---------------------------------------------------------------------------
 * Logging: every printf() in this file becomes log_printf(), which formats the
 * text and queues it (never blocks). The "log" task on core 1 prints it.
 * If the queue is full the line is dropped and counted.
 * ------------------------------------------------------------------------- */
typedef struct {
    char text[LOG_LINE_LEN];
} log_line_t;

static volatile uint32_t log_dropped = 0;

static void log_task(void *params) {
    (void)params;
    uint32_t reported = 0;
    log_line_t line;
    for (;;) {
        if (xQueueReceive(log_queue, &line, portMAX_DELAY) == pdTRUE) {
            printf("%s", line.text);                 // the real printf (macro defined below)
        }
        if (log_dropped != reported) {
            reported = log_dropped;
            printf("\n[log] %lu lines dropped so far (queue full)\n", (unsigned long)reported);
        }
    }
}

static int log_printf(const char *fmt, ...) {
    log_line_t line;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line.text, sizeof line.text, fmt, ap);
    va_end(ap);
    if (log_queue == NULL || xQueueSend(log_queue, &line, 0) != pdTRUE) {
        log_dropped++;
    }
    return n;
}

#define printf log_printf                // from here on: printf = queue to the "log" task

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define DEG2RAD(a)  ((a) * (float)M_PI / 180.0f)
#define RAD2DEG(a)  ((a) * 180.0f / (float)M_PI)

/* ---------------------------------------------------------------------------
 * CAN message from the Pico 2 W
 * ------------------------------------------------------------------------- */
// Must match the Pico 2 W
// Data layout, DLC = 8, all int16 big-endian:
//   D0-D1 x [mm]   D2-D3 y [mm]   D4-D5 angle [0.1 deg]
//   D6 marker id   D7 valid (1 = marker detected in this LPdata packet)
#define LP_CAN_ID        0x200
#define LP_CAN_DLC       8

/* ---------------------------------------------------------------------------
 * Tones, commands and telemetry (also in wifi_LocalPositioning.c: keep equal)
 * ------------------------------------------------------------------------- */
// FROM the Pico 2 W:
//   0x201 tone,    DLC 4: D0 tone (0 none, 1 = A 1000 Hz, 2 = B 1600 Hz)
//                         D1 event counter (+1 per NEW tone; the Pico repeats each
//                         tone every 100 ms with the same counter)  D2-D3 strength
//   0x210 command, DLC 2: D0 command (1 START, 2 STOP)  D1 id (new id = new command;
//                         the Pico sends each one 3 times, repeats are ignored)
// What they do:
//   tone A        -> drive straight to the barn (last waypoint) and park
//   tone B        -> drive straight to waypoint 1 and stop there
//   START/button A-> the full route (waypoint 1 ... barn)
//   STOP          -> stop the motors, wait for the next START or tone
// TO the Pico 2 W (it forwards them over Wi-Fi to the PC dashboard), every
// TELEM_PERIOD_MS, all int16/uint16 big-endian:
//   0x203 pose,  DLC 8: D0-D1 x [mm]  D2-D3 y [mm]  D4-D5 heading [0.1 deg]
//                       D6 target waypoint (1..15, 0 = none)  D7 mode (zumo_mode_t)
//   0x204 state, DLC 8: D0-D1 commanded speed [motor units]  D2-D3 run time [0.1 s]
//                       D4 last waypoint reached (0 = none)  D5 waypoints reached this run
//                       D6 route (route_t)  D7 flags: bit0 running, bit1 position valid,
//                       bit2 route finished, bits 4-7 run number (mod 16)
#define TONE_CAN_ID      0x201
#define CMD_CAN_ID       0x210
#define POSE_CAN_ID      0x203
#define STATE_CAN_ID     0x204
#define TELEM_PERIOD_MS  200

#define CAN_CMD_START    1
#define CAN_CMD_STOP     2

/* ---------------------------------------------------------------------------
 * Heading convention of the camera
 * ------------------------------------------------------------------------- */
// The controller assumes: heading 0 deg = pointing along +x, and the heading
// grows when the Zumo rotates toward +y (counter-clockwise in the x-y plane),
// the same convention as atan2f(dy, dx).
// CHECK THIS BEFORE THE FIRST RUN: while waiting for button A the program prints
// the heading. Point the Zumo along +x -> it must read ~0. Rotate it to the
// left -> it must increase. If it decreases, set HEADING_SIGN to -1. If it reads
// e.g. 90 when pointing along +x, set HEADING_OFFSET_DEG to -90.
#define HEADING_SIGN        1.0f
#define HEADING_OFFSET_DEG  -1.1f   // 2 calibration runs at 3116/3000 agreed (-1.2, -1.0)

/* ---------------------------------------------------------------------------
 * Stop points (sharp corners and the final waypoint)
 * ------------------------------------------------------------------------- */
// A stop waypoint counts as reached when the distance still to go ALONG the segment
// is below WAYPOINT_TOL_M + the expected roll (no side limit: the lookahead runs on
// past a stop point, so passing it must always stop the robot). Measuring along the
// segment (not a circle around the waypoint) means a robot that is off to the side
// does not stop early, so the next leg starts on its line.
// It is the distance the robot AIMS to stop before the waypoint (added to the roll),
// so keep it small: run 4 with 0.03 stopped 2-4 cm short at every corner, which put
// the robot 2-4 cm beside the next leg's line -> it swung from side to side.
#define WAYPOINT_TOL_M     0.02f

// "Close enough and not getting closer": inside WAYPOINT_NEAR_M, if to_go has not
// shrunk by at least WAYPOINT_PROGRESS_M within WAYPOINT_WAIT_MS, take the waypoint
// as reached anyway. This stops the slow creeping at the very end (the reason
// WAYPOINT_TOL_M had been raised) without making every stop short.
#define WAYPOINT_NEAR_M      0.05f
#define WAYPOINT_PROGRESS_M  0.005f
#define WAYPOINT_WAIT_MS     600

// Expected roll after the stop command (camera + CAN latency + braking). It grows
// with the arrival speed: run 1 measured ~0.5-1 cm at v=800, ~2.4 cm at v=1044,
// ~4.5 cm at v=1469. Model: roll = (v - STOP_ROLL_V0) * STOP_ROLL_PER_V, clamped.
#define STOP_ROLL_V0       800.0f
#define STOP_ROLL_PER_V    0.00004f   // m per motor unit above STOP_ROLL_V0 (runs 4+5 together:
                                      // ~1 cm at v=1200, ~2.3-4 cm at v=1500-1900)
#define STOP_ROLL_MAX_M    0.045f

// Corners that turn more than this are NOT cut: stop on the waypoint, rotate, go on.
// Smaller corners are followed smoothly. 30 = also the 45 deg corners (waypoints 11-13)
// are stop + rotate: the tracks can't curve tightly enough to take them smoothly.
#define SHARP_CORNER_DEG   30.0f

/* ---------------------------------------------------------------------------
 * Regulated Pure Pursuit parameters
 * ------------------------------------------------------------------------- */
// Distance between the centres of the left and right tracks [m]. MEASURE IT.
// Tracks skid when turning, so the effective value is often a bit larger:
// if the Zumo makes wider curves than it should, increase it.
// Run 3 (0.10): on straight legs a commanded curve of k=3-4 turned the robot only
// ~5-10 deg/s (under-steer), so it corrected too slowly and swung 2-3 cm past the line.
#define TRACK_WIDTH_M      0.15f

// Lookahead distance Ld [m]. It grows with the speed, between MIN and MAX.
// Bigger = smoother but cuts more; smaller = tighter but can snake.
// Keep LD_MAX well below the 0.15 m spacing between the parallel legs.
#define LD_MIN_M           0.12f
#define LD_MAX_M           0.18f

// Forward speed in motor units (this is the RIGHT track; the left one gets LEFT_GAIN).
#define V_MAX              2500.0f
#define V_MIN              1100.0f  // never slower than this while driving (run 5: at 800 the
                                    // robot stalled/crawled the last 2-3 cm before waypoints)
// Left/right calibration: left track needs a bit more power to drive straight.
// History: MotorTests 1602/1500 -> calibration run 1616/1500 -> at higher speed
// the calibration run (CAL_LSPEED/CAL_RSPEED = 3116/3000) suggests 2180/2000
// (not tried yet: test it in its own run after the stop detection change).
#define LEFT_GAIN          (2116.0f / 2000.0f)
// Allowed range of motors_set_speeds().
#define MOTOR_LIMIT        6000

// Curvature regulation: curves tighter than this radius make the Zumo slow down.
#define R_MIN_M            0.25f
// Approach regulation: start slowing down this far before a stop point.
#define APPROACH_DIST_M    0.16f

/* ---------------------------------------------------------------------------
 * Rotate in place (start, sharp corners, or when L ends up far to the side)
 * ------------------------------------------------------------------------- */
// Turning in place (left = -speed, right = +speed, like tractor_rotate_left).
// Speed is proportional to the angle error, clamped between MIN and MAX so the
// Zumo slows down as it lines up (the position arrives ~100 ms late).
#define TURN_MAX_SPEED   2475
#define TURN_MIN_SPEED   1650
#define TURN_KP          25.0f   // motor speed per degree of angle error

// Rotate in place if L is more than ROTATE_ENTER_DEG away from the nose; go back
// to pure pursuit once it is below ROTATE_EXIT_DEG (gap = hysteresis, no chattering).
#define ROTATE_ENTER_DEG 25.0f
#define ROTATE_EXIT_DEG  12.0f

// Latency compensation while rotating in place. The position arrives late, so when
// the camera says "lined up" the robot has already turned further (run 3: 20-25 deg
// overshoot after every rotation, e.g. WP3 -> extra rotations on the short leg 3->4).
// So the robot predicts its heading ROTATE_LATENCY_S ahead with the measured turn rate
// and uses that predicted angle to slow down and to stop rotating.
// Still overshooting -> increase it; stops rotating too early -> decrease it.
#define ROTATE_LATENCY_S 0.25f

// Adaptive stall rescue for rotating in place. Every TURN_STALL_MS:
//   heading moved < TURN_STALL_DEG  -> stuck: add TURN_BOOST_STEP (up to TURN_BOOST_MAX)
//   heading moved > TURN_FAST_DEG   -> turning well: remove TURN_BOOST_DECAY
// So the boost finds "just enough" power by itself (battery level and floor grip
// change during a run) without staying high and overshooting. Cleared when the
// robot leaves ROTATE mode.
#define TURN_STALL_DEG   2.0f
#define TURN_FAST_DEG    5.0f
#define TURN_STALL_MS    400
#define TURN_BOOST_STEP  300
#define TURN_BOOST_DECAY 150
#define TURN_BOOST_MAX   2000

// Stall rescue while driving: if the robot moves less than DRIVE_STALL_M within
// DRIVE_STALL_MS in DRIVE mode (curve too tight for the tracks), switch to ROTATE,
// where the turn stall boost takes over.
#define DRIVE_STALL_M    0.01f
#define DRIVE_STALL_MS   500

// Stop if the position updates stop arriving.
#define CAN_TIMEOUT_MS   500

/* ---------------------------------------------------------------------------
 * Calibration run (straight line test)
 * ------------------------------------------------------------------------- */
// 1 = after button A drive CAL_DISTANCE_M straight, stop and print the measured
//     values (heading offset, drift, speed, overshoot). The waypoints are NOT driven.
// 2 = turn test: rotate in place at increasing speeds and print how many deg/s each
//     speed really turns -> the lowest working speed is your TURN_MIN_SPEED.
// 0 = normal waypoint following.
#define CALIBRATION_RUN   0
#define TT_SPEED_FIRST    600     // turn test: first speed tried
#define TT_SPEED_LAST     3000    // turn test: last speed tried
#define TT_SPEED_STEP     300     // turn test: step between speeds
#define TT_TIME_MS        1000    // turn test: how long each speed is applied
#define CAL_DISTANCE_M    0.50f   // how far to drive [m] (measured by the camera)
#define CAL_LSPEED        3116   // the speeds being tested (your MotorTests values)
#define CAL_RSPEED        3000
#define CAL_MAX_TIME_S    8.0f    // safety: give up if 50 cm takes longer than this
#define CAL_SAMPLES       5       // position samples averaged at start and end

/* One decoded position sample, converted to SI-friendly units. */
typedef struct {
    float x;      // m
    float y;      // m
    float angle;  // deg
    uint8_t marker_id;   // which camera marker this sample belongs to
    bool valid;          // false = camera did not see the marker this time
} lp_data_t;

/* One waypoint on the field [m]. Also used for the lookahead point L. */
typedef struct {
    float x;
    float y;
} waypoint_t;

/* The route: waypoints 1..14 (index 0 here = waypoint 1). */
// The LAST waypoint is the barn: the tractor parks there precisely and turns to
// BARN_CAMERA_ANGLE_DEG (see "Parking at the barn"), then rests.
static const waypoint_t waypoints[] = {
    {-0.36f, 1.10f}, {-0.22f, 1.11f}, {-0.22f, 0.36f}, {-0.07f, 0.36f}, {-0.07f, 1.10f},
    { 0.07f, 1.10f}, { 0.07f, 0.42f}, { 0.22f, 0.42f}, { 0.22f, 1.11f}, { 0.36f, 1.10f},
    { 0.36f, 0.23f}, { 0.28f, 0.15f}, {-0.28f, 0.15f}, {-0.36f, 0.23f}, {0.67f, -1.01f}
};
#define PATH_LEN ((int)(sizeof(waypoints) / sizeof(waypoints[0])))

/* Which route the Zumo drives (chosen by what started it, see build_route()). */
typedef enum {
    ROUTE_FULL = 0,   // START / button A: start -> waypoint 1 -> ... -> barn
    ROUTE_BARN = 1,   // tone A: straight to the barn (last waypoint)
    ROUTE_WP1  = 2    // tone B: straight to waypoint 1
} route_t;
static const char *const ROUTE_NAME[] = { "FULL", "BARN", "WP1" };

/* The path actually driven, built when a route starts:
 *     path[0] = where the robot is when it starts
 *     FULL: path[1] = waypoint 1, path[2] = waypoint 2, ... path[PATH_LEN] = the barn
 *     BARN: path[1] = the barn        WP1: path[1] = waypoint 1
 * path_wp[i] = the waypoint number of path[i] (0 = the start point), used in the
 * log and the telemetry so "waypoint n" always means the same place.
 * Segment i goes from path[i] to path[i + 1]. */
static waypoint_t path[PATH_LEN + 1];
static int path_wp[PATH_LEN + 1];
static int path_len = PATH_LEN + 1;
static route_t route = ROUTE_FULL;
#define LAST_SEG (path_len - 2)   // index of the last segment of the path

typedef enum { MODE_TURN, MODE_DRIVE } drive_mode_t;

/* Commands for "ctrl", from the dashboard (CAN 0x210) or a tone (CAN 0x201). */
typedef enum { CMD_START, CMD_STOP, CMD_TONE_A, CMD_TONE_B } zumo_cmd_t;
static const char *const CMD_NAME[] = { "START", "STOP", "TONE A (1000 Hz)", "TONE B (1600 Hz)" };

/* What the robot is doing, sent in the telemetry (D7 of 0x203). */
typedef enum {
    ZM_WAITING = 0,      // waiting for START / button A / a tone
    ZM_ROTATE,           // rotating in place toward the path
    ZM_DRIVE,            // Regulated Pure Pursuit
    ZM_STOPPED,          // stopped on a waypoint
    ZM_MARKER_LOST,      // camera lost the marker -> stopped
    ZM_NO_POSITION,      // no CAN position for CAN_TIMEOUT_MS -> stopped
    ZM_PARKING,          // parking pulses at the barn
    ZM_DONE              // route finished
} zumo_mode_t;

/* Everything the telemetry frames carry. "ctrl" owns the master copy (tm) and
 * publishes it to telem_mailbox; "can" peeks at it and sends it. */
typedef struct {
    float    x, y, hdg;          // last valid pose [m, m, deg]
    bool     pos_valid;          // camera currently sees the marker
    uint8_t  mode;               // zumo_mode_t
    uint8_t  target_wp;          // waypoint number driven to (0 = none)
    uint8_t  last_reached;       // last waypoint number reached (0 = none)
    uint8_t  reached;            // waypoints reached in this run
    uint8_t  route;              // route_t
    uint8_t  run_id;             // +1 per started run
    uint16_t v_cmd;              // commanded forward speed [motor units]
    bool     running, done;
    absolute_time_t run_start, run_end;
} telemetry_t;

/* ===========================================================================
 * CAN helpers
 * ========================================================================= */

/* Join two bytes (high byte first = big-endian) into a signed 16-bit value. */
static int16_t be16(const uint8_t *d) {
    return (int16_t)((d[0] << 8) | d[1]);
}

/* Convert the raw 8-byte CAN payload into an lp_data_t:
 * mm -> m (/1000) and tenths of a degree -> degrees (/10). */
static lp_data_t decode_lp_frame(const can_frame_t *f) {
    lp_data_t lp = {
        .x = be16(&f->data[0]) / 1000.0f,
        .y = be16(&f->data[2]) / 1000.0f,
        .angle = be16(&f->data[4]) / 10.0f,
        .marker_id = f->data[6],
        .valid = f->data[7] != 0
    };
    return lp;
}

/* Debug: print ID, length and raw bytes (the caller finishes the line). */
static void print_frame(const can_frame_t *f) {
    printf("RX  ID=0x%03X DLC=%d Data=", (unsigned)f->id, f->dlc);
    for (int i = 0; i < f->dlc; i++) printf("%02X ", f->data[i]);
}

/* ===========================================================================
 * Small math helpers
 * ========================================================================= */

/* Bring any angle into the range (-180, 180] deg, so that e.g. 350 deg becomes
 * -10 deg and the Zumo always turns the short way round. */
static float wrap_deg(float a) {
    while (a > 180.0f)   a -= 360.0f;
    while (a <= -180.0f) a += 360.0f;
    return a;
}

/* Camera angle -> Zumo heading in the atan2 convention (see HEADING_SIGN). */
static float heading_deg(const lp_data_t *lp) {
    return wrap_deg(HEADING_SIGN * lp->angle + HEADING_OFFSET_DEG);
}

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static float clamp_f(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Straight-line distance between two points. */
static float dist2d(float ax, float ay, float bx, float by) {
    float dx = bx - ax;
    float dy = by - ay;
    return sqrtf(dx * dx + dy * dy);
}

/* ===========================================================================
 * Path helpers
 * ========================================================================= */

/* How many degrees the path turns at waypoint i (between segment i-1 and segment i).
 * 0 = straight on, 90 = right-angle corner. The first and last point have no corner. */
static float corner_angle_deg(int i) {
    if (i <= 0 || i >= path_len - 1) return 0.0f;
    float dir_in  = atan2f(path[i].y - path[i - 1].y,
                           path[i].x - path[i - 1].x);   // direction of segment i-1
    float dir_out = atan2f(path[i + 1].y - path[i].y,
                           path[i + 1].x - path[i].x);   // direction of segment i
    return fabsf(wrap_deg(RAD2DEG(dir_out - dir_in)));
}

/* Must the Zumo stop on the END waypoint of segment 'seg'?
 * Yes for waypoint 1 (end of the start segment, so it is never skipped),
 * for the final waypoint and for sharp corners. */
static bool is_stop_point(int seg) {
    return seg == 0 || seg >= LAST_SEG || corner_angle_deg(seg + 1) > SHARP_CORNER_DEG;
}

/* Distance ALONG THE PATH from the robot to the next waypoint where it must stop.
 * Used by the approach regulation to slow down in time. */
static float distance_to_stop(float x, float y, int seg) {
    float d = dist2d(x, y, path[seg + 1].x, path[seg + 1].y);  // to end of this segment
    while (!is_stop_point(seg)) {                                      // smooth corner: keep adding
        seg++;
        d += dist2d(path[seg].x, path[seg].y,
                    path[seg + 1].x, path[seg + 1].y);
    }
    return d;
}

/* Where is the robot relative to segment 'seg' (P1 -> P2)?
 *   *to_go = distance still to drive along the segment to P2 (< 0 = already past P2)
 *   *side  = distance to the side of the segment line (> 0 = left of it)
 * u = unit vector along the segment; to_go = (P2 - robot).u, side = cross(u, robot - P1). */
static void segment_offsets(float x, float y, int seg, float *to_go, float *side) {
    float P1_x = path[seg].x,     P1_y = path[seg].y;
    float P2_x = path[seg + 1].x, P2_y = path[seg + 1].y;
    float len = dist2d(P1_x, P1_y, P2_x, P2_y);
    if (len < 1e-4f) {                           // zero-length segment: plain distance
        *to_go = dist2d(x, y, P2_x, P2_y);
        *side = 0.0f;
        return;
    }
    float ux = (P2_x - P1_x) / len;
    float uy = (P2_y - P1_y) / len;
    *to_go = (P2_x - x) * ux + (P2_y - y) * uy;
    *side  = ux * (y - P1_y) - uy * (x - P1_x);
}

/* How far the robot will still roll after a stop command at speed v (see STOP_ROLL_*). */
static float stop_roll_m(float v) {
    return clamp_f((v - STOP_ROLL_V0) * STOP_ROLL_PER_V, 0.0f, STOP_ROLL_MAX_M);
}

/* ===========================================================================
 * Step 1 - Lookahead point
 * ========================================================================= */

/* Find the lookahead point L on segment 'seg' (P1 -> P2): the point where a circle of
 * radius Ld around the robot (x, y) crosses the segment, as far along it as possible.
 *
 * Any point on the segment is P = P1 + t * d, with d = P2 - P1 and t from 0 (at P1)
 * to 1 (at P2). Putting that into |P - robot|^2 = Ld^2 gives a quadratic in t:
 *     a t^2 + b t + c = 0,  a = d.d,  b = 2 f.d,  c = f.f - Ld^2,  f = P1 - robot
 * The larger root (-b + sqrt(disc)) / 2a is the crossing further along the path.
 *
 * Returns true if L lies on the circle (normal case), false if the robot is so far
 * from the segment that the circle does not reach it (then L is a fallback point). */
static bool find_L(float x, float y, int seg, float Ld, waypoint_t *L) {
    float P1_x = path[seg].x;        // start of the segment
    float P1_y = path[seg].y;
    float P2_x = path[seg + 1].x;    // end of the segment
    float P2_y = path[seg + 1].y;

    float dx = P2_x - P1_x;  // diferential distance in x from waypoint 1 to waypoint 2
    float dy = P2_y - P1_y;  // diferential distance in y from waypoint 1 to waypoint 2

    float fx = P1_x - x;     // diferential distance from robot position to waypoint in x
    float fy = P1_y - y;     // diferential distance from robot position to waypoint in y

    float Tdistance = sqrtf(dx * dx + dy * dy);   // length of the segment

    // Degenerate segment (two equal waypoints): just aim at its end.
    if (Tdistance < 1e-4f) {
        L->x = P2_x;
        L->y = P2_y;
        return true;
    }

    // Segment ends at a STOP point: treat the line as going on past P2 (t may be > 1).
    // Then L always stays Ld ahead ON the line, also in the last few cm, and the robot
    // drives straight along the line until the stop check fires. (Aiming at P2 itself
    // made the robot swing back and forth around it: a point 3 cm away gives a huge
    // curvature for a 1 cm side error.)
    bool extend = is_stop_point(seg);
    float t_max = extend ? 1e6f : 1.0f;

    // Smooth corner: end of the segment already inside the circle: we can't look past
    // it (the caller moves on to the next segment), so aim at it.
    if (!extend && dist2d(x, y, P2_x, P2_y) <= Ld) {
        L->x = P2_x;
        L->y = P2_y;
        return true;
    }

    // Circle-line intersection (see the formula above).
    float a = dx * dx + dy * dy;
    float b = 2.0f * (fx * dx + fy * dy);
    float c = fx * fx + fy * fy - Ld * Ld;
    float disc = b * b - 4.0f * a * c;        // < 0 means the circle misses the line

    if (disc >= 0.0f) {
        float t = (-b + sqrtf(disc)) / (2.0f * a);   // crossing further along the path
        if (t >= 0.0f && t <= t_max) {               // ON the segment (or its extension)
            L->x = P1_x + t * dx;
            L->y = P1_y + t * dy;
            return true;
        }
    }

    // Fallback: the robot is too far off the path. Take the point on the segment
    // closest to the robot (projection) and move Ld further along the segment.
    // Chasing that point brings the robot back onto the path at an angle.
    float t_proj = -(fx * dx + fy * dy) / a;               // projection of the robot, 0..1 on the segment
    float t = clamp_f(t_proj + Ld / Tdistance, 0.0f, t_max);
    L->x = P1_x + t * dx;
    L->y = P1_y + t * dy;
    return false;
}

/* ===========================================================================
 * Step 2 - Pure pursuit
 * ========================================================================= */

/* Curvature of the arc that takes the robot from (x, y), facing theta_deg, to L.
 *
 * First L is expressed in the ROBOT's frame (x_local = ahead, y_local = to the left):
 *     x_local =  cos(theta) dx + sin(theta) dy
 *     y_local = -sin(theta) dx + cos(theta) dy
 * Pure pursuit curvature:  kappa = 2 * y_local / dist^2   [1/m]
 *     kappa > 0 -> curve left, kappa < 0 -> curve right, 0 -> straight; radius = 1/|kappa|.
 *
 * Also returns alpha_deg: the angle of L seen from the robot's nose
 * (0 = straight ahead, +90 = to the left, 180 = behind). */
static float pure_pursuit(float x, float y, float theta_deg, waypoint_t L, float *alpha_deg) {
    float theta = DEG2RAD(theta_deg);   // sinf/cosf need radians
    float dx = L.x - x;                 // robot -> L, in field coordinates
    float dy = L.y - y;

    float x_local =  cosf(theta) * dx + sinf(theta) * dy;   // how far ahead
    float y_local = -sinf(theta) * dx + cosf(theta) * dy;   // how far to the left

    *alpha_deg = RAD2DEG(atan2f(y_local, x_local));

    float dist_sq = dx * dx + dy * dy;  // actual distance^2 (equals Ld^2 in the normal case)
    if (dist_sq < 1e-6f) return 0.0f;   // L on top of the robot: go straight
    return 2.0f * y_local / dist_sq;
}

/* ===========================================================================
 * Step 3 - Regulation (the "R" in RPP)
 * ========================================================================= */

/* Forward speed for this step, starting from V_MAX and reduced by:
 *   - curvature regulation: on an arc tighter than R_MIN_M, scale by R / R_MIN
 *     (tight curve -> slow, so the tracks don't skid and latency hurts less)
 *   - approach regulation: within APPROACH_DIST_M of a stop point, scale by
 *     distance / APPROACH_DIST (smooth stop instead of overshooting)
 * and never below V_MIN, so the motors don't stall. */
static float regulated_speed(float kappa, float stop_dist) {
    float v = V_MAX;

    float k = fabsf(kappa);
    if (k > 1e-3f) {                 // ~straight lines skip this
        float R = 1.0f / k;          // radius of the arc [m]
        if (R < R_MIN_M) {
            v *= R / R_MIN_M;
        }
    }

    if (stop_dist < APPROACH_DIST_M) {
        v *= stop_dist / APPROACH_DIST_M;
    }

    return v < V_MIN ? V_MIN : v;
}

/* Lookahead distance that grows with the speed (adaptive lookahead):
 * V_MIN -> LD_MIN_M, V_MAX -> LD_MAX_M, linear in between. */
static float lookahead_for_speed(float v) {
    float ratio = clamp_f((v - V_MIN) / (V_MAX - V_MIN), 0.0f, 1.0f);
    return LD_MIN_M + ratio * (LD_MAX_M - LD_MIN_M);
}

/* ===========================================================================
 * Step 4 - Motors
 * ========================================================================= */

/* Drive along an arc of curvature kappa at forward speed v (differential drive):
 *     v_left  = v * (1 - kappa * W/2)      inner track slower ...
 *     v_right = v * (1 + kappa * W/2)      ... outer track faster
 * The left track also gets LEFT_GAIN so that kappa = 0 really drives straight. */
static void drive_curvature(float v, float kappa) {
    float v_left  = v * (1.0f - kappa * TRACK_WIDTH_M / 2.0f) * LEFT_GAIN;
    float v_right = v * (1.0f + kappa * TRACK_WIDTH_M / 2.0f);
    motors_set_speeds(clamp_i32((int32_t)v_left,  -MOTOR_LIMIT, MOTOR_LIMIT),
                      clamp_i32((int32_t)v_right, -MOTOR_LIMIT, MOTOR_LIMIT));
}

/* Rotate in place toward an angle error (deg, > 0 = turn left), slower as it shrinks.
 * 'boost' is extra speed added by the stall rescue when the robot does not turn.
 * Returns the speed used, for the log. */
static int32_t rotate_in_place(float err_deg, int32_t boost) {
    int32_t s = clamp_i32((int32_t)(TURN_KP * fabsf(err_deg)), TURN_MIN_SPEED, TURN_MAX_SPEED);
    s = clamp_i32(s + boost, 0, MOTOR_LIMIT);
    if (err_deg > 0) {
        motors_set_speeds(-s, s);   // turn left (counter-clockwise)
    } else {
        motors_set_speeds(s, -s);   // turn right (clockwise)
    }
    return s;
}

/* ===========================================================================
 * Calibration run: drive straight, stop, print the values to tune
 * ========================================================================= */

/* Throw away the position waiting in the mailbox (it is old). */
static void drain_rx(void) {
    xQueueReset(pos_mailbox);
}

/* A START/STOP/tone is waiting for "ctrl" (it is left in the queue). */
static bool cmd_pending(void) {
    zumo_cmd_t c;
    return xQueuePeek(cmd_queue, &c, 0) == pdTRUE;
}

/* Wait up to timeout_ms for the next VALID position frame (blocks on the mailbox
 * filled by the "can" task, so the core is free while waiting). */
static bool wait_position(lp_data_t *out, uint32_t timeout_ms) {
    absolute_time_t deadline = make_timeout_time_ms(timeout_ms);
    can_frame_t rx;
    while (!time_reached(deadline)) {
        int64_t left_us = absolute_time_diff_us(get_absolute_time(), deadline);
        TickType_t wait = pdMS_TO_TICKS(left_us > 0 ? left_us / 1000 + 1 : 0);
        if (xQueueReceive(pos_mailbox, &rx, wait) == pdTRUE) {
            lp_data_t lp = decode_lp_frame(&rx);
            if (lp.valid) {
                *out = lp;
                return true;
            }
        }
    }
    return false;
}

/* Average n samples while the robot stands still (removes camera noise).
 * The angle is averaged as a unit vector (cos, sin), so that e.g. 179 and -179
 * average to 180 and not to 0. */
static bool average_pose(int n, float *x, float *y, float *angle_raw) {
    float sx = 0, sy = 0, sc = 0, ss = 0;
    for (int i = 0; i < n; i++) {
        lp_data_t lp;
        if (!wait_position(&lp, 2 * CAN_TIMEOUT_MS)) return false;
        sx += lp.x;
        sy += lp.y;
        sc += cosf(DEG2RAD(lp.angle));
        ss += sinf(DEG2RAD(lp.angle));
    }
    *x = sx / n;
    *y = sy / n;
    *angle_raw = RAD2DEG(atan2f(ss, sc));
    return true;
}

/* Turn test: rotate in place at TT_SPEED_FIRST, +TT_SPEED_STEP, ... TT_SPEED_LAST for
 * TT_TIME_MS each (alternating right/left so the robot stays where it is), and print
 * how many degrees per second the camera says it really turned at each speed.
 * The lowest speed that turns clearly (> 20 deg/s) is a good TURN_MIN_SPEED. */
static void turn_test(void) {
    printf("\n=== TURN TEST: rotate in place, %d..%d step %d, %d ms each ===\n",
           TT_SPEED_FIRST, TT_SPEED_LAST, TT_SPEED_STEP, TT_TIME_MS);

    int32_t first_working = -1;   // lowest speed that turned > 20 deg/s
    bool right = true;            // alternate direction each step
    for (int32_t s = TT_SPEED_FIRST; s <= TT_SPEED_LAST; s += TT_SPEED_STEP) {
        /* Heading before, averaged while standing still. */
        float x0, y0, a0;
        drain_rx();
        if (!average_pose(3, &x0, &y0, &a0)) {
            printf("No camera position -> ABORT\n");
            return;
        }

        /* Turn for TT_TIME_MS at speed s. */
        if (right) motors_set_speeds(s, -s);
        else       motors_set_speeds(-s, s);
        sleep_ms(TT_TIME_MS);
        motors_set_speeds(0, 0);
        sleep_ms(600);                         // let it settle and the camera catch up

        /* Heading after. */
        float x1, y1, a1;
        drain_rx();
        if (!average_pose(3, &x1, &y1, &a1)) {
            printf("No camera position -> ABORT\n");
            return;
        }

        float turned = fabsf(wrap_deg(a1 - a0));                    // degrees actually turned
        float rate = turned / (TT_TIME_MS / 1000.0f);               // deg/s
        float moved = dist2d(x0, y0, x1, y1);                       // should stay ~0 for in-place
        printf("TURN %s speed=%4ld -> turned %5.1f deg  = %6.1f deg/s  (centre moved %.3f m)%s\n",
               right ? "RIGHT" : "LEFT ", (long)s, turned, rate, moved,
               rate < 20.0f ? "  <- too weak" : "");
        if (first_working < 0 && rate >= 20.0f) first_working = s;
        right = !right;
    }

    printf("\n=============== RESULTS ===============\n");
    if (first_working < 0) {
        printf("No speed turned the robot! Check battery, motors and the floor.\n");
    } else {
        printf("-> set TURN_MIN_SPEED to about %ld (lowest working %ld + margin)\n",
               (long)(first_working + TT_SPEED_STEP / 2), (long)first_working);
        printf("-> set TURN_MAX_SPEED about 1.5x that, and look at deg/s for overshoot:\n");
        printf("   at ~5 positions/s the robot turns (deg/s / 5) degrees between updates,\n");
        printf("   keep that below ROTATE_EXIT_DEG*2 for TURN_MIN_SPEED.\n");
    }
    printf("=======================================\n");
}

/* Drive CAL_DISTANCE_M straight at CAL_LSPEED/CAL_RSPEED, then print:
 *   - HEADING_OFFSET_DEG : difference between where the robot really went and the
 *                          heading the camera reports
 *   - drift / LEFT_GAIN  : how much the robot curved, and the left speed that fixes it
 *   - speed              : m/s at these motor values
 *   - overshoot          : how far it rolled after the stop command (latency) */
static void calibration_run(void) {
    printf("\n=== CALIBRATION RUN: %.0f cm straight at L=%d R=%d ===\n",
           CAL_DISTANCE_M * 100.0f, CAL_LSPEED, CAL_RSPEED);

    /* 1. Start pose, averaged while standing still. */
    float x0, y0, a0;
    if (!average_pose(CAL_SAMPLES, &x0, &y0, &a0)) {
        printf("No camera position -> ABORT\n");
        return;
    }
    printf("START x=%.3f y=%.3f raw_angle=%.1f\n", x0, y0, a0);

    /* 2. Drive straight and log every position until 50 cm are covered. */
    absolute_time_t t_start = get_absolute_time();
    motors_set_speeds(CAL_LSPEED, CAL_RSPEED);

    float sc = 0, ss = 0;            // sum of the raw angle as a unit vector (for the mean)
    float travelled = 0;             // distance from start when we decided to stop
    lp_data_t lp;
    while (true) {
        if (!wait_position(&lp, CAN_TIMEOUT_MS)) {
            motors_set_speeds(0, 0);
            printf("No position for %d ms -> ABORT\n", CAN_TIMEOUT_MS);
            return;
        }
        float t = absolute_time_diff_us(t_start, get_absolute_time()) / 1e6f;
        travelled = dist2d(x0, y0, lp.x, lp.y);
        sc += cosf(DEG2RAD(lp.angle));
        ss += sinf(DEG2RAD(lp.angle));
        printf("CAL t=%.2f x=%.3f y=%.3f raw=%.1f hdg=%.1f dist=%.3f\n",
               t, lp.x, lp.y, lp.angle, heading_deg(&lp), travelled);

        if (travelled >= CAL_DISTANCE_M) break;          // done
        if (t > CAL_MAX_TIME_S) {
            motors_set_speeds(0, 0);
            printf("Time limit -> ABORT (is the robot moving?)\n");
            return;
        }
    }
    motors_set_speeds(0, 0);
    float t_drive = absolute_time_diff_us(t_start, get_absolute_time()) / 1e6f;

    /* 3. Let it settle, then measure the real end pose. */
    sleep_ms(1000);
    drain_rx();
    float x1, y1, a1;
    if (!average_pose(CAL_SAMPLES, &x1, &y1, &a1)) {
        printf("No camera position at the end -> ABORT\n");
        return;
    }
    printf("END   x=%.3f y=%.3f raw_angle=%.1f\n", x1, y1, a1);

    /* 4. Results. */
    float dx = x1 - x0, dy = y1 - y0;
    float dist = sqrtf(dx * dx + dy * dy);                    // real distance driven
    float travel_dir = RAD2DEG(atan2f(dy, dx));               // where it really went [deg]
    float raw_mean = RAD2DEG(atan2f(ss, sc));                 // what the camera said, on average
    float new_offset = wrap_deg(travel_dir - HEADING_SIGN * raw_mean);

    float turned = HEADING_SIGN * wrap_deg(a1 - a0);          // > 0 = it curved to the left
    float kappa = DEG2RAD(turned) / dist;                     // curvature of that drift [1/m]
    // Curving left means the right track is faster: scale the left speed up by (1 + kappa*W).
    float new_left = CAL_LSPEED * (1.0f + kappa * TRACK_WIDTH_M);

    float speed = travelled / t_drive;                        // m/s (includes start-up)
    float overshoot = dist - travelled;                       // rolled after the stop command

    printf("\n=============== RESULTS ===============\n");
    printf("Distance driven     : %.3f m (stop decided at %.3f m)\n", dist, travelled);
    printf("Travel direction    : %.1f deg   camera heading (mean raw): %.1f deg\n",
           travel_dir, raw_mean);
    printf("-> set HEADING_OFFSET_DEG to %.1f   (now %.1f)\n", new_offset, HEADING_OFFSET_DEG);
    printf("Heading change      : %.1f deg (%s)\n", turned,
           fabsf(turned) < 2.0f ? "straight enough" : (turned > 0 ? "curves LEFT" : "curves RIGHT"));
    printf("-> straight with L=%.0f R=%d  -> LEFT_GAIN = %.4f   (now %.4f)\n",
           new_left, CAL_RSPEED, new_left / CAL_RSPEED, LEFT_GAIN);
    printf("Speed               : %.3f m/s at R=%d (%.0f motor units per m/s)\n",
           speed, CAL_RSPEED, CAL_RSPEED / speed);
    printf("Overshoot after stop: %.3f m at R=%d  (compare with stop_roll_m(): %.3f)\n",
           overshoot, CAL_RSPEED, stop_roll_m((float)CAL_RSPEED));
    printf("=======================================\n");
}

/* ===========================================================================
 * Parking at the barn (the last waypoint)
 *
 * The path follower stops "close enough" and facing along the last leg. Here
 * the tractor fixes that in SHORT PULSES, because the camera position arrives
 * ~0.25 s late and the motors cannot turn slowly (continuous control overshoots):
 *     stand still -> fresh averaged pose -> one short turn or drive pulse -> repeat
 *   1. Position: turn to face the barn point (or back up if it is just behind),
 *      then drive a pulse toward it, until closer than PARK_POS_TOL_M.
 *   2. Heading: turn pulses until within PARK_HEADING_TOL_DEG of the barn angle.
 *      Turning shifts the marker a little, so the position is re-checked after.
 * Pulse length = error / rate, and the rate (deg/ms, m/ms) is LEARNED from what
 * each pulse really did, so it adapts to battery level and floor grip.
 * ========================================================================= */
#define PARK_AT_END            1        // 0 = just stop at the last waypoint (old behaviour)
#define BARN_CAMERA_ANGLE_DEG  93.0f    // final angle AS THE CAMERA REPORTS IT (raw angle)
#define PARK_POS_TOL_M         0.015f   // position accepted when closer than this
#define PARK_POS_RECHECK_M     0.03f    // after turning, redo the position only beyond this
#define PARK_HEADING_TOL_DEG   2.0f     // final angle accepted within +- this
#define PARK_AIM_TOL_DEG       10.0f    // face the point within this before a drive pulse
#define PARK_BACKUP_DIST_M     0.05f    // point behind and closer than this -> back up
#define PARK_TURN_SPEED        1800     // turn pulse power (TURN_MIN_SPEED 1650 just turns)
#define PARK_DRIVE_SPEED       1400     // drive pulse power (V_MIN 1100 can stall)
#define PARK_MIN_PULSE_MS      20
#define PARK_MAX_TURN_MS       600
#define PARK_MAX_DRIVE_MS      800
#define PARK_SETTLE_MS         500      // stand still before measuring (camera latency)
#define PARK_SAMPLES           3        // positions averaged per measurement
#define PARK_MAX_STEPS         40       // give up after this many pulses (~1 s each)

/* Camera angle -> controller heading (same formula as heading_deg()). */
static float camera_to_heading(float camera_deg) {
    return wrap_deg(HEADING_SIGN * camera_deg + HEADING_OFFSET_DEG);
}

/* Stand still, then average a few fresh positions. */
static bool park_measure(float *x, float *y, float *hdg) {
    vTaskDelay(pdMS_TO_TICKS(PARK_SETTLE_MS));
    drain_rx();                                   // positions from while moving are old
    float raw;
    if (!average_pose(PARK_SAMPLES, x, y, &raw)) return false;
    *hdg = camera_to_heading(raw);
    return true;
}

/* New rate estimate from one pulse: what it really did / how long it lasted.
 * Hardly moved -> the robot is stalling, so make the next pulse longer. */
static float park_learn_rate(float rate, float achieved, float noise, uint32_t ms,
                             float lo, float hi) {
    if (achieved > noise) {
        rate = 0.5f * rate + 0.5f * (achieved / (float)ms);
    } else {
        rate *= 0.6f;
    }
    return clamp_f(rate, lo, hi);
}

static void park_at(float tx, float ty, float target_hdg) {
    printf("PARK: barn (%.3f, %.3f), heading %.1f (camera %.1f)\n",
           tx, ty, target_hdg, BARN_CAMERA_ANGLE_DEG);

    float turn_rate  = 0.10f;      // deg per ms   (~100 deg/s while turning in place)
    float drive_rate = 0.00008f;   // m per ms     (~0.08 m/s for short pulses)
    bool  pos_ok = false;
    float x, y, h;
    if (!park_measure(&x, &y, &h)) {
        printf("PARK: no camera position -> stay here\n");
        return;
    }

    for (int step = 1; step <= PARK_MAX_STEPS; step++) {
        if (cmd_pending()) {                      // STOP / START / tone: let "ctrl" handle it
            printf("PARK: interrupted by a command\n");
            return;
        }
        float d = dist2d(x, y, tx, ty);
        float hdg_err = wrap_deg(target_hdg - h);
        if (pos_ok && d > PARK_POS_RECHECK_M) pos_ok = false;   // turning moved it too much
        if (!pos_ok && d <= PARK_POS_TOL_M) pos_ok = true;
        if (pos_ok && fabsf(hdg_err) <= PARK_HEADING_TOL_DEG) {
            printf("PARK: DONE after %d pulses: %.1f cm from the barn, heading %.1f (err %.1f deg)\n",
                   step - 1, d * 100.0f, h, hdg_err);
            return;
        }

        /* Decide the pulse: turn by 'err' degrees, or drive 'd' metres (dir = +1/-1). */
        float err;
        int dir = 1;
        bool turn;
        if (!pos_ok) {
            err = wrap_deg(RAD2DEG(atan2f(ty - y, tx - x)) - h);   // angle to the barn point
            if (d < PARK_BACKUP_DIST_M && fabsf(err) > 90.0f) {
                dir = -1;                                          // just behind: back up
                err = wrap_deg(err + 180.0f);
            }
            turn = fabsf(err) > PARK_AIM_TOL_DEG;
        } else {
            err = hdg_err;
            turn = true;
        }

        uint32_t ms;
        if (turn) {
            ms = (uint32_t)clamp_f(fabsf(err) / turn_rate, PARK_MIN_PULSE_MS, PARK_MAX_TURN_MS);
            printf("PARK %2d: x=%.3f y=%.3f hdg=%.1f d=%.1fcm -> TURN %s %.1f deg (%lu ms)\n",
                   step, x, y, h, d * 100.0f, err > 0 ? "LEFT" : "RIGHT", fabsf(err),
                   (unsigned long)ms);
            if (err > 0) motors_set_speeds(-PARK_TURN_SPEED, PARK_TURN_SPEED);
            else         motors_set_speeds(PARK_TURN_SPEED, -PARK_TURN_SPEED);
        } else {
            ms = (uint32_t)clamp_f(d / drive_rate, PARK_MIN_PULSE_MS, PARK_MAX_DRIVE_MS);
            printf("PARK %2d: x=%.3f y=%.3f hdg=%.1f d=%.1fcm -> %s %.1f cm (%lu ms)\n",
                   step, x, y, h, d * 100.0f, dir > 0 ? "FORWARD" : "BACK", d * 100.0f,
                   (unsigned long)ms);
            motors_set_speeds((int32_t)(dir * PARK_DRIVE_SPEED * LEFT_GAIN), dir * PARK_DRIVE_SPEED);
        }
        vTaskDelay(pdMS_TO_TICKS(ms));
        motors_set_speeds(0, 0);

        /* Measure what the pulse did and learn the rate for the next one. */
        float x0 = x, y0 = y, h0 = h;
        if (!park_measure(&x, &y, &h)) {
            printf("PARK: no camera position -> stay here\n");
            return;
        }
        if (turn) {
            float turned = wrap_deg(h - h0) * (err > 0 ? 1.0f : -1.0f);  // > 0 = right direction
            turn_rate = park_learn_rate(turn_rate, turned, 1.0f, ms, 0.02f, 0.5f);
        } else {
            float hr = DEG2RAD(h0);                                       // progress along the nose
            float moved = dir * ((x - x0) * cosf(hr) + (y - y0) * sinf(hr));
            drive_rate = park_learn_rate(drive_rate, moved, 0.003f, ms, 0.00001f, 0.0003f);
        }
    }

    printf("PARK: gave up after %d pulses: %.1f cm from the barn, heading err %.1f deg\n",
           PARK_MAX_STEPS, dist2d(x, y, tx, ty) * 100.0f, wrap_deg(target_hdg - h));
}

/* ===========================================================================
 * "can" task (core 0, highest priority): the only user of the MCP2515.
 *
 * Waits until "ctrl" says the start-up text is out, brings the controller up
 * (500 kbps, normal mode), then every CAN_POLL_MS empties the receive buffers:
 *   0x200 position -> pos_mailbox, overwriting an unread one (newest wins)
 *   0x201 tone     -> CMD_TONE_A / CMD_TONE_B into cmd_queue, once per new tone
 *   0x210 command  -> CMD_START / CMD_STOP into cmd_queue, once per new id
 * Every TELEM_PERIOD_MS it sends the telemetry (0x203 + 0x204) to the Pico.
 * Once a second it reads REC and the mode for the status line.
 * (The MCP2515 INT pin, GP29, could wake this task instead of polling; it is
 * not used yet because the encoders will need the GPIO IRQ callback.)
 * ========================================================================= */
static void queue_cmd(zumo_cmd_t c) {
    if (xQueueSend(cmd_queue, &c, 0) != pdTRUE) {
        printf("Command %s dropped (queue full)\n", CMD_NAME[c]);
    }
}

/* Tone and command frames are repeated by the Pico: act only on a NEW event
 * counter / id. A tone frame with tone 0 just says "the tone ended". */
static void handle_tone_or_command(const can_frame_t *rx) {
    static bool    tone_seen = false, cmd_seen = false;
    static uint8_t tone_event, cmd_id;

    if (rx->id == TONE_CAN_ID && rx->dlc >= 2) {
        uint8_t tone = rx->data[0], event = rx->data[1];
        if (tone_seen && event == tone_event) return;        // repeat / end of the same tone
        if (tone != 1 && tone != 2) return;                   // "ended" or unknown
        tone_seen = true;
        tone_event = event;
        queue_cmd(tone == 1 ? CMD_TONE_A : CMD_TONE_B);
    } else if (rx->id == CMD_CAN_ID && rx->dlc >= 2) {
        uint8_t cmd = rx->data[0], id = rx->data[1];
        if (cmd_seen && id == cmd_id) return;                 // repeat of the same command
        cmd_seen = true;
        cmd_id = id;
        if (cmd == CAN_CMD_START)     queue_cmd(CMD_START);
        else if (cmd == CAN_CMD_STOP) queue_cmd(CMD_STOP);
    }
}

static int16_t to_i16(float v) {
    return (int16_t)clamp_f(roundf(v), -32768.0f, 32767.0f);
}

/* Sends the latest telemetry from "ctrl" as 0x203 (pose) + 0x204 (state).
 * Nobody on the bus (no ACK) -> each send gives up after ~20 ms. */
static void send_telemetry(void) {
    telemetry_t t;
    if (xQueuePeek(telem_mailbox, &t, 0) != pdTRUE) return;

    int16_t x = to_i16(t.x * 1000.0f), y = to_i16(t.y * 1000.0f), h = to_i16(t.hdg * 10.0f);
    can_frame_t pose = {
        .id = POSE_CAN_ID, .dlc = 8,
        .data = { (uint8_t)(x >> 8), (uint8_t)x, (uint8_t)(y >> 8), (uint8_t)y,
                  (uint8_t)(h >> 8), (uint8_t)h, t.target_wp, t.mode }
    };

    uint32_t run_ds = 0;                         // run time [0.1 s]
    if (t.run_id != 0) {
        absolute_time_t end = t.running ? get_absolute_time() : t.run_end;
        int64_t us = absolute_time_diff_us(t.run_start, end);
        run_ds = us > 0 ? (uint32_t)(us / 100000) : 0;
        if (run_ds > 0xFFFF) run_ds = 0xFFFF;
    }
    uint8_t flags = (t.running ? 0x01 : 0) | (t.pos_valid ? 0x02 : 0) | (t.done ? 0x04 : 0) |
                    (uint8_t)((t.run_id & 0x0F) << 4);
    can_frame_t state = {
        .id = STATE_CAN_ID, .dlc = 8,
        .data = { (uint8_t)(t.v_cmd >> 8), (uint8_t)t.v_cmd,
                  (uint8_t)(run_ds >> 8), (uint8_t)run_ds,
                  t.last_reached, t.reached, t.route, flags }
    };

    if (mcp2515_send_message(&pose)) {           // no ACK -> skip the second frame too
        mcp2515_send_message(&state);
    }
}

static void can_task(void *params) {
    (void)params;
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);       // started by "ctrl"

    mcp2515_init();
    can_ok = mcp2515_set_bitrate_500kbps_8mhz() && mcp2515_set_mode(MCP2515_MODE_NORMAL);
    printf(can_ok ? "MCP2515 ready (500 kbps, normal mode)\n"
                  : "MCP2515 not responding. Check wiring.\n");
    can_init_done = true;

    TickType_t next_stats = xTaskGetTickCount();
    TickType_t next_telem = next_stats;
    for (;;) {
        can_frame_t rx;
        while (mcp2515_read_message(&rx)) {
            can_frames_rx++;
            if (rx.id == LP_CAN_ID && rx.dlc == LP_CAN_DLC) {
                xQueueOverwrite(pos_mailbox, &rx);
            } else {
                handle_tone_or_command(&rx);
            }
        }
        if (can_ok && (int32_t)(xTaskGetTickCount() - next_telem) >= 0) {
            next_telem = xTaskGetTickCount() + pdMS_TO_TICKS(TELEM_PERIOD_MS);
            send_telemetry();
        }
        if ((int32_t)(xTaskGetTickCount() - next_stats) >= 0) {
            // REC (0x1D) = receive error counter: >0 means bits arrive but are garbled.
            can_rec = mcp2515_read_register(0x1D);
            can_mode = mcp2515_read_register(MCP2515_CANSTAT) & MCP2515_MODE_MASK;
            next_stats += pdMS_TO_TICKS(1000);
        }
        vTaskDelay(pdMS_TO_TICKS(CAN_POLL_MS));
    }
}

/* ===========================================================================
 * "ctrl" task (core 0): the program itself.
 *   startup -> forever { wait for START / button A / tone -> drive the route }
 * Gets positions only from pos_mailbox and commands only from cmd_queue (never
 * touches the MCP2515). It never returns (FreeRTOS tasks must not return).
 * ========================================================================= */

/* ----- Telemetry: "ctrl" keeps the master copy and publishes it ----- */
static telemetry_t tm;

static void tm_publish(void) {
    xQueueOverwrite(telem_mailbox, &tm);
}

static void tm_mode(zumo_mode_t m) {
    tm.mode = (uint8_t)m;
    tm_publish();
}

static void tm_pose(float x, float y, float hdg) {
    tm.x = x;
    tm.y = y;
    tm.hdg = hdg;
    tm.pos_valid = true;
}

/* Build path[] for route r, starting at (x, y) = where the robot is now. */
static void build_route(route_t r, float x, float y) {
    route = r;
    path[0].x = x;
    path[0].y = y;
    path_wp[0] = 0;
    if (r == ROUTE_FULL) {
        for (int i = 0; i < PATH_LEN; i++) {
            path[i + 1] = waypoints[i];        // path[n] = waypoint n
            path_wp[i + 1] = i + 1;
        }
        path_len = PATH_LEN + 1;
    } else {
        int n = (r == ROUTE_BARN) ? PATH_LEN : 1;   // barn = last waypoint
        path[1] = waypoints[n - 1];
        path_wp[1] = n;
        path_len = 2;
    }
    tm.route = (uint8_t)r;
    tm.target_wp = (uint8_t)path_wp[1];
    tm_publish();

    printf("ROUTE %s from (%.3f, %.3f) -> waypoint %d (%.3f, %.3f)\n",
           ROUTE_NAME[r], x, y, path_wp[1], path[1].x, path[1].y);
    /* Show which waypoints are stop points and which are taken smoothly. */
    for (int i = 1; i < path_len - 1; i++) {
        printf("WP%d corner %.0f deg -> %s\n", path_wp[i], corner_angle_deg(i),
               is_stop_point(i - 1) ? "STOP + rotate" : "smooth");
    }
}

/* Wait until something starts a run and return the route it asks for:
 *   button A or dashboard START -> FULL, tone A -> BARN, tone B -> WP1.
 * Meanwhile print (and send) what the camera sees, to check the heading. */
static route_t wait_for_start(void) {
    motors_set_speeds(0, 0);
    tm.running = false;
    tm.v_cmd = 0;
    tm_mode(ZM_WAITING);
    printf("Waiting for START: button A, the dashboard, or a tone "
           "(A 1000 Hz = barn, B 1600 Hz = waypoint 1)\n");

    can_frame_t rx;
    absolute_time_t next_status = make_timeout_time_ms(1000);
    for (;;) {
        if (button_a_is_pressed()) {
            printf("Button A\n");
            return ROUTE_FULL;
        }
        zumo_cmd_t c;
        if (xQueueReceive(cmd_queue, &c, 0) == pdTRUE) {
            printf("%s received\n", CMD_NAME[c]);
            if (c == CMD_START)  return ROUTE_FULL;
            if (c == CMD_TONE_A) return ROUTE_BARN;
            if (c == CMD_TONE_B) return ROUTE_WP1;
            // CMD_STOP: already stopped
        }
        // Once per second: show we are alive and how many frames came in.
        if (time_reached(next_status)) {
            printf("Waiting for START... CAN frames received: %lu  REC=%u  mode=0x%02X\n",
                   (unsigned long)can_frames_rx, can_rec, can_mode);
            next_status = make_timeout_time_ms(1000);
        }
        // Block up to 20 ms for a position (button and commands are checked between).
        if (xQueueReceive(pos_mailbox, &rx, pdMS_TO_TICKS(20)) != pdTRUE) continue;
        lp_data_t lp = decode_lp_frame(&rx);
        if (lp.valid) {
            float bearing = RAD2DEG(atan2f(waypoints[0].y - lp.y, waypoints[0].x - lp.x));
            printf("WAIT x=%.3f y=%.3f heading=%.1f (raw %.1f) bearing to WP0=%.1f\n",
                   lp.x, lp.y, heading_deg(&lp), lp.angle, bearing);
            tm_pose(lp.x, lp.y, heading_deg(&lp));
        } else {
            printf("WAIT marker %d not seen\n", lp.marker_id);
            tm.pos_valid = false;
        }
        tm_publish();
    }
}

/* The run is over (finished, or stopped by a command): stop and report it. */
static void end_run(bool finished) {
    motors_set_speeds(0, 0);
    tm.running = false;
    tm.done = finished;
    tm.v_cmd = 0;
    tm.run_end = get_absolute_time();
    tm_mode(finished ? ZM_DONE : ZM_WAITING);
    yellow_led(finished ? 1 : 0);
}

static void run_route(route_t r);

static void control_task(void *params) {
    (void)params;

    /* ----- Startup ----- */
    vTaskDelay(pdMS_TO_TICKS(3000)); // give the USB serial connection time to enumerate
    printf("\n--- Zumo: CAN position -> Regulated Pure Pursuit over %d waypoints ---\n", PATH_LEN);
    printf("FreeRTOS: core 0 = can (prio 3) + ctrl (prio 2), core 1 = log (prio 1)\n");

    motors_init();
    motors_set_speeds(0, 0);   // make sure the robot is not moving
    tm_publish();              // telemetry exists from the start (mode WAITING)

    /* Let the "can" task bring up the CAN controller and wait until it is done.
     * The program continues even if it failed, but it will never receive data. */
    xTaskNotifyGive(can_task_handle);
    while (!can_init_done) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

#if CALIBRATION_RUN
    /* Test instead of the waypoints (see CALIBRATION_RUN). */
    wait_for_start();
    drain_rx();
    printf("Started\n");
#if CALIBRATION_RUN == 2
    turn_test();
#else
    calibration_run();
#endif
    motors_set_speeds(0, 0);
    yellow_led(1);
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));   // done: sleep, leave the core to the others
    }
#endif

    for (;;) {
        run_route(wait_for_start());
    }
}

/* One run: drive route r with Regulated Pure Pursuit until it is finished or a
 * STOP arrives. A tone during the run changes the route from where the robot is. */
static void run_route(route_t r) {
    // Throw away the position that waited while we were waiting.
    drain_rx();
    yellow_led(0);
    tm.run_id++;
    tm.reached = 0;
    tm.last_reached = 0;
    tm.done = false;
    tm.running = true;
    tm.run_start = get_absolute_time();
    tm_mode(ZM_STOPPED);
    printf("Started\n");

    /* ----- Build the path from the start position ----- */
    {
        lp_data_t start;
        float sx, sy;
        if (wait_position(&start, 2000)) {
            sx = start.x;
            sy = start.y;
            tm_pose(start.x, start.y, heading_deg(&start));
        } else if (tm.pos_valid) {
            sx = tm.x;                         // last position seen while waiting
            sy = tm.y;
        } else {
            int n = (r == ROUTE_BARN) ? PATH_LEN : 1;
            sx = waypoints[n - 1].x;           // no position yet: start segment has length 0
            sy = waypoints[n - 1].y;
            printf("No start position, assuming the robot is on waypoint %d\n", n);
        }
        build_route(r, sx, sy);
    }

    /* ----- Control state (kept between position updates) ----- */
    int seg = 0;                       // current path segment: path[seg] -> path[seg + 1]
    drive_mode_t mode = MODE_TURN;     // always line up first
    float v_cmd = V_MIN;               // last forward speed, sets the adaptive lookahead
    bool moving = false;               // are the motors currently running?
    bool done = false;                 // last waypoint reached
    absolute_time_t last_rx = get_absolute_time();   // time of the last valid-ID frame (for timeout)

    /* Measured turn rate (for the rotation latency compensation). */
    float turn_rate = 0.0f;                          // deg/s, > 0 = turning left
    float prev_hdg = 0.0f, prev_x = 0.0f, prev_y = 0.0f;
    absolute_time_t prev_hdg_time = get_absolute_time();
    bool prev_hdg_valid = false;

    /* Stall rescue state (only used in ROTATE mode). */
    int32_t turn_boost = 0;                          // extra turn speed while stuck
    float stall_ref_hdg = 0.0f;                      // heading at the last stall check
    absolute_time_t stall_check = get_absolute_time();
    bool stall_ref_valid = false;                    // false = take a new reference first

    /* "Close enough and not getting closer" state (see WAYPOINT_NEAR_M). */
    float near_ref_to_go = 0.0f;                     // to_go at the last progress check
    absolute_time_t near_check = get_absolute_time();
    bool near_valid = false;                         // false = take a new reference first

    /* Stall rescue state for DRIVE mode. */
    float drive_ref_x = 0.0f, drive_ref_y = 0.0f;    // position at the last check
    absolute_time_t drive_check = get_absolute_time();
    bool drive_ref_valid = false;

    /* ----- Main loop: one control step per received position ----- */
    can_frame_t rx;
    while (!done) {
        /* --- Commands between control steps: STOP ends the run, a tone changes
         * the route from where the robot is now, START is already running. --- */
        zumo_cmd_t c;
        if (xQueueReceive(cmd_queue, &c, 0) == pdTRUE) {
            if (c == CMD_STOP) {
                printf("STOP received -> stopped\n");
                end_run(false);
                return;
            }
            if (c == CMD_START) {
                printf("START received: already running\n");
            } else {
                route_t nr = (c == CMD_TONE_A) ? ROUTE_BARN : ROUTE_WP1;
                motors_set_speeds(0, 0);
                printf("%s heard -> go to %s\n", CMD_NAME[c],
                       nr == ROUTE_BARN ? "the barn" : "waypoint 1");
                build_route(nr, tm.x, tm.y);   // from the last known position
                seg = 0;                       // restart the controller on the new path
                mode = MODE_TURN;
                v_cmd = V_MIN;
                moving = false;
                near_valid = false;
                drive_ref_valid = false;
                stall_ref_valid = false;
                turn_boost = 0;
                tm.v_cmd = 0;
                tm_mode(ZM_STOPPED);
                drain_rx();                    // next position is a fresh one
                continue;
            }
        }

        // Wait (up to 20 ms, so the safety timeout below still runs) for the next
        // position frame from the "can" task. Only 0x200 / DLC 8 frames get there.
        if (xQueueReceive(pos_mailbox, &rx, pdMS_TO_TICKS(20)) == pdTRUE) {
            last_rx = get_absolute_time();   // reset the timeout
            lp_data_t lp = decode_lp_frame(&rx);
            print_frame(&rx);

            /* Camera lost the marker: position is unknown, so stop and wait. */
            if (!lp.valid) {
                motors_set_speeds(0, 0);
                moving = false;
                printf("| marker %d not seen -> STOP\n", lp.marker_id);
                tm.pos_valid = false;
                tm.v_cmd = 0;
                tm_mode(ZM_MARKER_LOST);
                continue;
            }

            float x = lp.x;
            float y = lp.y;
            float heading = heading_deg(&lp);
            tm_pose(x, y, heading);

            /* --- Turn rate [deg/s] from this and the previous position ---
             * Frames closer than 50 ms, or an exact repeat of the last pose within
             * 300 ms (same camera image sent twice), would give a wrong rate of 0:
             * keep the old rate and the old reference then. */
            {
                absolute_time_t now = get_absolute_time();
                float dt = prev_hdg_valid ? absolute_time_diff_us(prev_hdg_time, now) / 1e6f : 1.0f;
                bool repeat = prev_hdg_valid && heading == prev_hdg && x == prev_x && y == prev_y;
                if (dt > 0.05f && !(repeat && dt < 0.3f)) {
                    turn_rate = (prev_hdg_valid && dt < 0.5f) ? wrap_deg(heading - prev_hdg) / dt : 0.0f;
                    prev_hdg = heading;
                    prev_x = x;
                    prev_y = y;
                    prev_hdg_time = now;
                    prev_hdg_valid = true;
                }
            }

            /* --- Segment bookkeeping: have we reached a stop point? --- */
            float to_go, side;
            segment_offsets(x, y, seg, &to_go, &side);
            float roll = stop_roll_m(v_cmd);           // v_cmd = speed we are arriving with
            bool reached = to_go < WAYPOINT_TOL_M + roll;

            /* Close enough but no longer getting closer -> accept it (no endless creeping). */
            bool gave_up = false;
            if (!reached && is_stop_point(seg) && to_go < WAYPOINT_NEAR_M) {
                if (!near_valid) {
                    near_ref_to_go = to_go;
                    near_check = make_timeout_time_ms(WAYPOINT_WAIT_MS);
                    near_valid = true;
                } else if (time_reached(near_check)) {
                    if (near_ref_to_go - to_go < WAYPOINT_PROGRESS_M) {
                        reached = gave_up = true;
                    }
                    near_ref_to_go = to_go;
                    near_check = make_timeout_time_ms(WAYPOINT_WAIT_MS);
                }
            }

            if (is_stop_point(seg) && reached) {
                motors_set_speeds(0, 0);
                moving = false;
                near_valid = false;         // fresh progress check for the next waypoint
                printf("| -> WAYPOINT %d REACHED (%.3f, %.3f) to_go=%.3f side=%.3f v=%.0f roll=%.3f%s\n",
                       path_wp[seg + 1], path[seg + 1].x, path[seg + 1].y, to_go, side, v_cmd, roll,
                       gave_up ? " (close enough, no progress)" : "");
                tm.last_reached = (uint8_t)path_wp[seg + 1];
                tm.reached++;
                tm.v_cmd = 0;
                if (seg == LAST_SEG) {
                    done = true;            // that was the final waypoint
                } else {
                    seg++;                  // next segment starts at this corner
                    mode = MODE_TURN;       // rotate toward it before driving
                    v_cmd = V_MIN;
                    tm.target_wp = (uint8_t)path_wp[seg + 1];
                }
                tm_mode(ZM_STOPPED);
                continue;
            }

            /* --- Adaptive lookahead distance --- */
            float Ld = lookahead_for_speed(v_cmd);

            /* --- Smooth corners: switch to the next segment as soon as the end of
             * this one is inside the lookahead circle, so L slides around the corner.
             * (Never past a stop point, never backwards.) */
            while (!is_stop_point(seg) &&
                   dist2d(x, y, path[seg + 1].x, path[seg + 1].y) < Ld) {
                seg++;
                printf("| (smooth corner, now on segment %d) ", seg);
            }

            /* --- Step 1: lookahead point --- */
            waypoint_t L;
            bool on_path = find_L(x, y, seg, Ld, &L);

            /* --- Step 2: pure pursuit curvature --- */
            float alpha;   // angle of L from the nose [deg]
            float kappa = pure_pursuit(x, y, heading, L, &alpha);

            /* Angle to L as it will be after the latency: the heading grows by
             * turn_rate * ROTATE_LATENCY_S, so alpha shrinks by the same amount.
             * Used only while rotating in place (exit decision + rotation speed). */
            float alpha_pred = wrap_deg(alpha - turn_rate * ROTATE_LATENCY_S);

            /* --- Rotate in place or pursue? (with hysteresis) --- */
            if (mode == MODE_DRIVE && fabsf(alpha) > ROTATE_ENTER_DEG) {
                mode = MODE_TURN;
            } else if (mode == MODE_TURN &&
                       (fabsf(alpha_pred) < ROTATE_EXIT_DEG || alpha_pred * alpha < 0.0f)) {
                mode = MODE_DRIVE;   // lined up after the latency (or already turning past L)
            }

            /* Drive stall rescue: in DRIVE mode, if the robot moved less than
             * DRIVE_STALL_M in DRIVE_STALL_MS, the curve is too tight for the tracks
             * (inner track almost stopped) -> rotate in place instead. */
            if (mode == MODE_DRIVE) {
                if (!drive_ref_valid) {
                    drive_ref_x = x;
                    drive_ref_y = y;
                    drive_check = make_timeout_time_ms(DRIVE_STALL_MS);
                    drive_ref_valid = true;
                } else if (time_reached(drive_check)) {
                    if (dist2d(drive_ref_x, drive_ref_y, x, y) < DRIVE_STALL_M) {
                        mode = MODE_TURN;
                        printf("| DRIVE STALL -> ROTATE ");
                    }
                    drive_ref_x = x;
                    drive_ref_y = y;
                    drive_check = make_timeout_time_ms(DRIVE_STALL_MS);
                }
            }
            if (mode == MODE_TURN) {
                drive_ref_valid = false;   // new reference when driving starts again
            }

            tm.target_wp = (uint8_t)path_wp[seg + 1];
            printf("| seg%d wp%d x=%.3f y=%.3f hdg=%.1f Ld=%.3f L=(%.3f,%.3f)%s alpha=%.1f k=%.2f ",
                   seg, path_wp[seg + 1], x, y, heading, Ld, L.x, L.y,
                   on_path ? "" : " OFFPATH", alpha, kappa);

            if (mode == MODE_TURN) {
                /* Adaptive stall rescue: every TURN_STALL_MS, check how far the heading
                 * moved. Stuck -> more power; turning well -> take the extra power back. */
                if (!stall_ref_valid) {
                    stall_ref_hdg = heading;
                    stall_check = make_timeout_time_ms(TURN_STALL_MS);
                    stall_ref_valid = true;
                } else if (time_reached(stall_check)) {
                    float turned = fabsf(wrap_deg(heading - stall_ref_hdg));
                    if (turned < TURN_STALL_DEG) {
                        turn_boost = clamp_i32(turn_boost + TURN_BOOST_STEP, 0, TURN_BOOST_MAX);
                    } else if (turned > TURN_FAST_DEG) {
                        turn_boost = clamp_i32(turn_boost - TURN_BOOST_DECAY, 0, TURN_BOOST_MAX);
                    }
                    stall_ref_hdg = heading;
                    stall_check = make_timeout_time_ms(TURN_STALL_MS);
                }

                /* Speed from the predicted angle (slows down earlier); the direction
                 * is the same as alpha's, because a sign change already ended ROTATE. */
                int32_t s = rotate_in_place(alpha > 0 ? fabsf(alpha_pred) : -fabsf(alpha_pred),
                                            turn_boost);
                v_cmd = V_MIN;              // short lookahead when we start driving again
                printf("-> ROTATE %s %ld pred=%.1f rate=%.0f%s\n", alpha > 0 ? "LEFT" : "RIGHT",
                       (long)s, alpha_pred, turn_rate, turn_boost > 0 ? " (stall boost)" : "");
                tm.v_cmd = 0;               // no forward speed while rotating in place
                tm_mode(ZM_ROTATE);
            } else {
                /* Left ROTATE mode: forget the stall rescue. */
                turn_boost = 0;
                stall_ref_valid = false;

                /* --- Step 3: regulated speed --- */
                float stop_dist = distance_to_stop(x, y, seg);
                float v = regulated_speed(kappa, stop_dist);

                /* --- Step 4: wheels --- */
                drive_curvature(v, kappa);
                v_cmd = v;
                printf("-> RPP v=%.0f stop_in=%.3f\n", v, stop_dist);
                tm.v_cmd = (uint16_t)v;
                tm_mode(ZM_DRIVE);
            }
            moving = true;
        }

        /* Safety: if positions stop arriving while driving, stop instead of
         * driving blind. Driving resumes when a new valid frame arrives. */
        if (moving && absolute_time_diff_us(last_rx, get_absolute_time()) > CAN_TIMEOUT_MS * 1000) {
            motors_set_speeds(0, 0);
            moving = false;
            printf("No CAN message for %d ms -> STOP\n", CAN_TIMEOUT_MS);
            tm.v_cmd = 0;
            tm_mode(ZM_NO_POSITION);
        }
    }

    /* ----- Done: stop, park if this route ends at the barn, yellow LED on ----- */
    motors_set_speeds(0, 0);
    if (route == ROUTE_FULL) {
        printf("ALL %d WAYPOINTS REACHED\n", PATH_LEN);
    } else {
        printf("ROUTE %s DONE: waypoint %d reached\n", ROUTE_NAME[route], path_wp[path_len - 1]);
    }
#if PARK_AT_END
    /* The last waypoint is the barn: park on it precisely, facing the barn angle.
     * A STOP / START / tone during parking ends it (handled by wait_for_start). */
    if (path_wp[path_len - 1] == PATH_LEN) {
        tm_mode(ZM_PARKING);
        park_at(waypoints[PATH_LEN - 1].x, waypoints[PATH_LEN - 1].y,
                camera_to_heading(BARN_CAMERA_ANGLE_DEG));
        motors_set_speeds(0, 0);
    }
#endif
    end_run(true);
    printf("Run finished: send START, press A or play a tone to go again\n");
}

/* ===========================================================================
 * Main: start USB serial, create the queues and the tasks (each pinned to its
 * core, see "FreeRTOS layout" at the top), start the FreeRTOS scheduler.
 * ========================================================================= */
int main(void) {
    stdio_init_all();

    pos_mailbox = xQueueCreate(1, sizeof(can_frame_t));
    log_queue   = xQueueCreate(LOG_QUEUE_LEN, sizeof(log_line_t));
    cmd_queue   = xQueueCreate(CMD_QUEUE_LEN, sizeof(zumo_cmd_t));
    telem_mailbox = xQueueCreate(1, sizeof(telemetry_t));

    BaseType_t ok = (pos_mailbox != NULL) && (log_queue != NULL) &&
                    (cmd_queue != NULL) && (telem_mailbox != NULL);
    ok = ok && xTaskCreateAffinitySet(log_task, "log", LOG_TASK_STACK, NULL,
                                      LOG_TASK_PRIORITY, CORE1, NULL) == pdPASS;
    ok = ok && xTaskCreateAffinitySet(can_task, "can", CAN_TASK_STACK, NULL,
                                      CAN_TASK_PRIORITY, CORE0, &can_task_handle) == pdPASS;
    ok = ok && xTaskCreateAffinitySet(control_task, "ctrl", CTRL_TASK_STACK, NULL,
                                      CTRL_TASK_PRIORITY, CORE0, NULL) == pdPASS;
    if (!ok) {
        motors_set_speeds(0, 0);
        puts("Could not create the queues/tasks (FreeRTOS heap too small?)");   // direct, not queued
    }

    vTaskStartScheduler();   // never returns while FreeRTOS runs

    while (true) {           // only reached if the scheduler could not start
        tight_loop_contents();
    }
}
