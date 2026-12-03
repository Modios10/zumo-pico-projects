/*
 * ZumoCAN.c - Zumo 2040: waypoint following with Regulated Pure Pursuit (positions
 * from the camera via Pico 2 W -> CAN) and grey-strip distance measurement.
 *
 *   button A / dashboard START -> full route, then park at the barn
 *   tone A / tone B (held 3 s) -> barn / waypoint 1 (only after a START)
 *   MEASURE STRIP              -> strip measurement (encoders + IR sensors)
 *   STOP                       -> stop, tones off
 */
#include <stdio.h>                     // printf over USB serial
#include <stdarg.h>                    // va_list for log_printf
#include <math.h>                      // sqrtf, atan2f, fabsf, sinf, cosf
#include "pico/stdlib.h"               // Pico SDK basics: stdio, time, GPIO
#include <pololu_zumo_2040_robot.h>    // Zumo motors, buttons, LEDs
#include "mcp2515.h"                   // CAN controller driver
#include "encoders.h"                  // wheel encoders (strip measurement)
#include "FreeRTOS.h"                  // FreeRTOS kernel (config/FreeRTOSConfig.h)
#include "task.h"                      // xTaskCreateAffinitySet, vTaskStartScheduler
#include "queue.h"                     // mailbox + log queue between the tasks

/* FreeRTOS: core 0 = "can" (prio 3, only user of the MCP2515) + "ctrl" (prio 2,
 * control + motors); core 1 = "log" (prio 1, USB printf). */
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
static QueueHandle_t strip_req_mailbox;// strip_req_t (1 slot): settings of the last STRIP START
static QueueHandle_t can_tx_queue;     // can_frame_t: strip result / progress, ctrl -> can
#define CMD_QUEUE_LEN          4
#define CAN_TX_QUEUE_LEN       8
static TaskHandle_t  can_task_handle;  // "ctrl" notifies it when the CAN may be started

/* Written by "can", read by "ctrl" for the status line while waiting. */
static volatile bool     can_init_done = false;
static volatile bool     can_ok = false;
static volatile uint32_t can_frames_rx = 0;      // all frames received (any ID)
static volatile uint8_t  can_rec = 0;            // MCP2515 receive error counter
static volatile uint8_t  can_tec = 0;            // MCP2515 transmit error counter
static volatile uint8_t  can_eflg = 0;           // MCP2515 error flags (0x20 bus-off...)
static volatile uint32_t can_tx_fail = 0;        // telemetry frames not sent (no ACK)
static volatile uint8_t  can_mode = 0;           // MCP2515 operating mode bits

/* Tones act only after button A / START; STOP turns them off. */
static volatile bool     tones_armed = false;

/* printf() -> log queue -> "log" task on core 1 (never blocks; dropped if full). */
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

/* 0x200 position from the Pico, DLC 8, int16 BE:
 * x [mm], y [mm], angle [0.1 deg], D6 marker id, D7 valid. */
#define LP_CAN_ID        0x200
#define LP_CAN_DLC       8

/* CAN IDs (keep equal to wifi_LocalPositioning.c), all values big-endian:
 *   0x201 tone    <- Pico  D0 tone (1 A, 2 B), D1 event counter, D2-D3 strength
 *   0x210 command <- Pico  D0 1 START / 2 STOP / 3 STRIP, D1 id; STRIP: D2-D3 max mm,
 *                          D4 timeout s, D5 speed/100 (0 = default)
 *   0x203 pose    -> Pico  x mm, y mm, heading 0.1 deg, D6 target wp, D7 mode
 *   0x204 state   -> Pico  v, run time 0.1 s, D4 last wp, D5 reached, D6 route,
 *                          D7 flags (0 running, 1 pos valid, 2 done, 3 tones on, 4-7 run)
 *   0x202 strip result -> Pico  D0 seq, D1 status (0 OK 1 TIMEOUT 2 NO_STRIP 3 ABORTED),
 *                               D2-D3 TOTAL distance 0.1 mm, D4-D5 ms, D6 exit sensors,
 *                               D7 sides measured
 *   0x206 strip side   -> Pico  D0 seq, D1 side (1-4), D2-D3 side length 0.1 mm, D4-D5 ms,
 *                               D6 exit sensors (one per finished side)
 *   0x205 strip progress -> Pico  D0 seq, D1 phase, D2-D3 distance 0.1 mm, D4-D5 ms, D6 mask,
 *                                 D7 side
 * A tone must last TONE_HOLD_MS without a break (gap > TONE_GAP_MS = break). */
#define TONE_HOLD_MS     3000
#define TONE_GAP_MS      400
#define TONE_CAN_ID      0x201
#define CMD_CAN_ID       0x210
#define POSE_CAN_ID      0x203
#define STATE_CAN_ID     0x204
#define STRIP_CAN_ID     0x202
#define STRIP_LIVE_CAN_ID 0x205
#define STRIP_SIDE_CAN_ID 0x206
#define TELEM_PERIOD_MS  200

#define CAN_CMD_START    1
#define CAN_CMD_STOP     2
#define CAN_CMD_STRIP    3

// Heading: 0 deg = +x, grows counter-clockwise (atan2). Check while waiting:
// pointing along +x must read ~0 and turning left must increase it.
#define HEADING_SIGN        1.0f
#define HEADING_OFFSET_DEG  -1.1f   // from the calibration run

// Stop point reached when the distance left ALONG the segment < WAYPOINT_TOL_M + roll.
#define WAYPOINT_TOL_M     0.02f

// Inside WAYPOINT_NEAR_M with no progress for WAYPOINT_WAIT_MS -> reached anyway.
#define WAYPOINT_NEAR_M      0.05f
#define WAYPOINT_PROGRESS_M  0.005f
#define WAYPOINT_WAIT_MS     600

// Roll after the stop command: (v - STOP_ROLL_V0) * STOP_ROLL_PER_V, clamped.
#define STOP_ROLL_V0       800.0f
#define STOP_ROLL_PER_V    0.00004f   // m per motor unit above STOP_ROLL_V0
#define STOP_ROLL_MAX_M    0.045f

// Corners sharper than this: stop + rotate in place instead of a smooth curve.
#define SHARP_CORNER_DEG   30.0f

// --- Regulated Pure Pursuit ---
// Track width [m] (raise it if the Zumo curves wider than it should).
#define TRACK_WIDTH_M      0.15f

// Lookahead Ld [m], grows with speed (keep LD_MAX < 0.15 m leg spacing).
#define LD_MIN_M           0.12f
#define LD_MAX_M           0.18f

// Forward speed in motor units (this is the RIGHT track; the left one gets LEFT_GAIN).
#define V_MAX              2500.0f
#define V_MIN              1100.0f  // below this the robot stalls near waypoints
// Left track needs a bit more power to drive straight.
#define LEFT_GAIN          (2116.0f / 2000.0f)
// Allowed range of motors_set_speeds().
#define MOTOR_LIMIT        6000

// Curvature regulation: curves tighter than this radius make the Zumo slow down.
#define R_MIN_M            0.25f
// Approach regulation: start slowing down this far before a stop point.
#define APPROACH_DIST_M    0.16f

// --- Rotate in place: speed proportional to the angle error, clamped ---
#define TURN_MAX_SPEED   2475
#define TURN_MIN_SPEED   1650
#define TURN_KP          25.0f   // motor speed per degree of angle error

// Rotate in place if L is more than ROTATE_ENTER_DEG away from the nose; go back
// to pure pursuit once it is below ROTATE_EXIT_DEG (gap = hysteresis, no chattering).
#define ROTATE_ENTER_DEG 25.0f
#define ROTATE_EXIT_DEG  12.0f

// Predict the heading this far ahead while rotating (camera latency): more if it
// still overshoots, less if it stops too early.
#define ROTATE_LATENCY_S 0.25f

// Rotation stall rescue: every TURN_STALL_MS add/remove boost if it barely/fast turns.
#define TURN_STALL_DEG   2.0f
#define TURN_FAST_DEG    5.0f
#define TURN_STALL_MS    400
#define TURN_BOOST_STEP  300
#define TURN_BOOST_DECAY 150
#define TURN_BOOST_MAX   2000

// Drive stall: moved < DRIVE_STALL_M in DRIVE_STALL_MS -> rotate in place instead.
#define DRIVE_STALL_M    0.01f
#define DRIVE_STALL_MS   500

// Stop if the position updates stop arriving.
#define CAN_TIMEOUT_MS   500

// 1 = strip sensor monitor: motors off, prints encoders + raw IR (calibration), 0 = normal.
#define STRIP_MONITOR     0

/* --- Strip measurement (strip_run()) ---
 * LED blinks, IR reference read standing still, drive straight (encoders), each
 * sensor's reference follows the gradient slowly; when >= STRIP_EXIT_SENSORS jump by
 * > max(STRIP_JUMP_ABS, STRIP_JUMP_REL * ref) the distance is frozen, confirmed, brake.
 * The strip is a SQUARE: at each corner the robot centres itself on the corner, turns
 * 90 deg (STRIP_TURN_DIR first; if the sensors see no strip there, the other way) and
 * measures the next side. Result: each side + the total.
 * Distance = travel of the sensor line (front of the robot). */
#define BUTTON_A_STARTS_STRIP  0      // 1 = button A starts a strip measurement instead
                                      //     of the route (test without the dashboard)
#define STRIP_SPEED          1200     // default forward speed [motor units]
#define STRIP_SPEED_MIN       800     // limits for the speed sent by the dashboard
#define STRIP_SPEED_MAX      3000
#define STRIP_MAX_DIST_MM    1400     // default stop distance (mat ~1.3-1.4 m)
#define STRIP_TIMEOUT_S        60     // default time limit for the whole square
#define STRIP_SIDES             4     // sides of the square to measure
#define STRIP_TURN_DIR          1     // first corner tries +1 = LEFT, -1 = RIGHT
#define STRIP_WIDTH_MM         50     // strip width (the corner is a WIDTH x WIDTH square)
#define STRIP_SENSOR_AHEAD_MM  40     // line sensors ahead of the turning centre
#define STRIP_TURN90_M     0.0815f    // each track's travel for 90 deg in place (blink:
                                      // 650 counts); turns too far -> lower it
#define STRIP_TURN_SPEED     1800     // corner turn power
#define STRIP_MOVE_SPEED     1100     // corner positioning power
#define STRIP_CORNER_SETTLE_MS 250    // stand still after each corner move
#define STRIP_RAMP_MS         250     // speed ramp at the start (no wheel slip)
#define STRIP_ARM_BLINKS        3     // LED blinks before moving (200 ms each)
#define STRIP_LOOP_MS           2     // pause between samples (+ ~1 ms sensor read)

// Encoders. Blink measured -7976.5 counts per metre: forward = negative counts.
// CALIBRATE with STRIP_MONITOR 1 (push the robot exactly 1 m by hand).
#define ENC_COUNTS_PER_M   7976.5f
#define ENC_LEFT_SIGN       (-1)
#define ENC_RIGHT_SIGN      (-1)
#define STRIP_KP            6.0f      // motor units per count of left-right difference
#define STRIP_CORR_MAX       500      // limit of that correction

// Edge detection (raw sensor values 0..1024, higher = darker).
#define STRIP_REF_SAMPLES      20     // readings averaged for the reference
#define STRIP_JUMP_ABS        150     // a jump is at least this many raw units...
#define STRIP_JUMP_REL       0.35f    // ...and at least this fraction of the reference
#define STRIP_EXIT_SENSORS      3     // sensors that must jump together (of 5)
#define STRIP_CONFIRM_SAMPLES   3     // following samples that must agree (>= N-1 jumping)
#define STRIP_BASE_TAU_M     0.02f    // the reference follows the gradient over ~2 cm
#define STRIP_SIDE_RELEARN_M 0.03f    // one sensor jumping alone this long = side edge: relearn
#define STRIP_MIN_DIST_M     0.005f   // edge closer than this -> NO_STRIP
#define STRIP_STALL_MS        800     // not moving STRIP_STALL_M in this time -> ABORTED
#define STRIP_STALL_M        0.002f
#define STRIP_LOG_MS           50     // "STRIP d=..." serial line period (calibration data)
#define STRIP_LIVE_MS         100     // 0x205 progress frame period
#define STRIP_RESULT_REPEATS    3     // copies of the 0x202 result
#define STRIP_TX_GAP_MS        15     // gap between strip frames (the Pico reads every 10 ms)
#define STRIP_MONITOR_MS      100     // STRIP_MONITOR print period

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

/* Waypoints 1..15 (index 0 = waypoint 1); the last one is the barn. */
static const waypoint_t waypoints[] = {
    {-0.36f, 1.10f}, {-0.22f, 1.10f}, {-0.22f, 0.36f}, {-0.07f, 0.36f}, {-0.07f, 1.10f},
    { 0.07f, 1.10f}, { 0.07f, 0.42f}, { 0.22f, 0.42f}, { 0.22f, 1.10f}, { 0.36f, 1.10f},
    { 0.36f, 0.23f}, { 0.28f, 0.15f}, {-0.28f, 0.15f}, {-0.36f, 0.23f}, {0.67f, -1.01f}
};
#define PATH_LEN ((int)(sizeof(waypoints) / sizeof(waypoints[0])))

/* Which route the Zumo drives (chosen by what started it, see build_route()). */
typedef enum {
    ROUTE_FULL = 0,   // START / button A: start -> waypoint 1 -> ... -> barn
    ROUTE_BARN = 1,   // tone A: straight to the barn (last waypoint)
    ROUTE_WP1  = 2,   // tone B: straight to waypoint 1
    ROUTE_STRIP = 3   // not a route: the strip measurement (dashboard MEASURE STRIP)
} route_t;
static const char *const ROUTE_NAME[] = { "FULL", "BARN", "WP1", "STRIP" };

/* Path driven: path[0] = start position, then the route's waypoints.
 * path_wp[i] = waypoint number of path[i]; segment i = path[i] -> path[i+1]. */
static waypoint_t path[PATH_LEN + 1];
static int path_wp[PATH_LEN + 1];
static int path_len = PATH_LEN + 1;
static route_t route = ROUTE_FULL;
#define LAST_SEG (path_len - 2)   // index of the last segment of the path

typedef enum { MODE_TURN, MODE_DRIVE } drive_mode_t;

/* Commands for "ctrl", from the dashboard (CAN 0x210) or a tone (CAN 0x201). */
typedef enum { CMD_START, CMD_STOP, CMD_TONE_A, CMD_TONE_B, CMD_STRIP } zumo_cmd_t;
static const char *const CMD_NAME[] = { "START", "STOP", "TONE A (1000 Hz)", "TONE B (1600 Hz)",
                                        "STRIP START" };

/* Settings of a strip measurement (from the 0x210 STRIP START frame). */
typedef struct {
    uint16_t max_mm;      // stop after this distance (0 = STRIP_MAX_DIST_MM)
    uint8_t  timeout_s;   // stop after this time (0 = STRIP_TIMEOUT_S)
    uint16_t speed;       // forward speed [motor units] (0 = STRIP_SPEED)
} strip_req_t;

/* What the robot is doing, sent in the telemetry (D7 of 0x203). */
typedef enum {
    ZM_WAITING = 0,      // waiting for START / button A / a tone
    ZM_ROTATE,           // rotating in place toward the path
    ZM_DRIVE,            // Regulated Pure Pursuit
    ZM_STOPPED,          // stopped on a waypoint
    ZM_MARKER_LOST,      // camera lost the marker -> stopped
    ZM_NO_POSITION,      // no CAN position for CAN_TIMEOUT_MS -> stopped
    ZM_PARKING,          // parking pulses at the barn
    ZM_DONE,             // route finished
    ZM_STRIP             // strip measurement running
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

/* --- CAN helpers --- */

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

/* --- Math helpers --- */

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

/* --- Path helpers --- */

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

/* Stop on the end of segment 'seg'? (waypoint 1, last waypoint, sharp corners) */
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

/* Position relative to segment 'seg': distance left along it, and side offset (> 0 = left). */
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

/* --- RPP step 1: lookahead point --- */

/* Lookahead point L: where the Ld circle around the robot crosses segment 'seg'
 * (larger root of the circle/line quadratic). false = circle misses, fallback point. */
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

    // Stop point: extend the line past P2 so L stays Ld ahead (no swinging at the end).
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

    // Too far off the path: closest point on the segment, moved Ld further along.
    float t_proj = -(fx * dx + fy * dy) / a;               // projection of the robot, 0..1 on the segment
    float t = clamp_f(t_proj + Ld / Tdistance, 0.0f, t_max);
    L->x = P1_x + t * dx;
    L->y = P1_y + t * dy;
    return false;
}

/* --- RPP step 2: pure pursuit --- */

/* Curvature to L: kappa = 2 * y_local / dist^2 (> 0 = left). alpha_deg = angle of L
 * from the robot's nose. */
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

/* --- RPP step 3: speed regulation --- */

/* Speed: V_MAX, slower on tight curves and near stop points, never below V_MIN. */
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

/* --- RPP step 4: motors --- */

/* Differential drive: v * (1 -/+ kappa * W/2), left track scaled by LEFT_GAIN. */
static void drive_curvature(float v, float kappa) {
    float v_left  = v * (1.0f - kappa * TRACK_WIDTH_M / 2.0f) * LEFT_GAIN;
    float v_right = v * (1.0f + kappa * TRACK_WIDTH_M / 2.0f);
    motors_set_speeds(clamp_i32((int32_t)v_left,  -MOTOR_LIMIT, MOTOR_LIMIT),
                      clamp_i32((int32_t)v_right, -MOTOR_LIMIT, MOTOR_LIMIT));
}

/* Rotate in place toward err_deg (> 0 = left) + stall boost. Returns the speed. */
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

/* --- Position helpers --- */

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

/* Average n still positions (angle averaged as a unit vector). */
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

/* --- Parking at the barn: short turn/drive pulses with fresh camera poses (latency),
 * first the position, then the heading; pulse rates are learned. --- */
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

/* --- "can" task: polls the MCP2515, routes received frames, sends telemetry and
 * strip frames --- */
static void queue_cmd(zumo_cmd_t c) {
    if (xQueueSend(cmd_queue, &c, 0) != pdTRUE) {
        printf("Command %s dropped (queue full)\n", CMD_NAME[c]);
    }
}

/* A tone acts once, after TONE_HOLD_MS without a break, and only if tones are armed. */
static void handle_tone(uint8_t tone, uint8_t event) {
    static uint8_t    hold_tone = 0;          // tone being held (0 = none)
    static uint8_t    hold_event;
    static TickType_t hold_start, last_seen;
    static bool       fired = false;          // this held tone already acted
    static const char *const NAME[] = { "none", "A (1000 Hz)", "B (1600 Hz)" };
    TickType_t now = xTaskGetTickCount();

    bool same = hold_tone != 0 && tone == hold_tone && event == hold_event &&
                (now - last_seen) <= pdMS_TO_TICKS(TONE_GAP_MS);
    if (!same && hold_tone != 0 && !fired) {
        printf("TONE %s stopped after %lu ms (needs %d ms): ignored\n", NAME[hold_tone],
               (unsigned long)((last_seen - hold_start) * portTICK_PERIOD_MS), TONE_HOLD_MS);
    }
    if (tone != 1 && tone != 2) {             // "ended" / unknown: nothing held now
        hold_tone = 0;
        return;
    }
    if (!same) {                              // a new tone starts: count from now
        hold_tone = tone;
        hold_event = event;
        hold_start = now;
        fired = false;
        printf("TONE %s heard: keep it for %d s to act\n", NAME[tone], TONE_HOLD_MS / 1000);
    }
    last_seen = now;
    if (!fired && (now - hold_start) >= pdMS_TO_TICKS(TONE_HOLD_MS)) {
        fired = true;
        if (!tones_armed) {                   // not started yet (or STOP): do nothing
            printf("TONE %s held %d s: IGNORED, tones are off until button A / START\n",
                   NAME[tone], TONE_HOLD_MS / 1000);
            return;
        }
        printf("TONE %s held %d s -> %s\n", NAME[tone], TONE_HOLD_MS / 1000,
               tone == 1 ? "barn" : "waypoint 1");
        queue_cmd(tone == 1 ? CMD_TONE_A : CMD_TONE_B);
    }
}

/* Command frames are repeated by the Pico: act only on a NEW id. */
static void handle_tone_or_command(const can_frame_t *rx) {
    static bool    cmd_seen = false;
    static uint8_t cmd_id;

    if (rx->id == TONE_CAN_ID && rx->dlc >= 2) {
        handle_tone(rx->data[0], rx->data[1]);
    } else if (rx->id == CMD_CAN_ID && rx->dlc >= 2) {
        uint8_t cmd = rx->data[0], id = rx->data[1];
        if (cmd_seen && id == cmd_id) return;                 // repeat of the same command
        cmd_seen = true;
        cmd_id = id;
        if (cmd == CAN_CMD_START)     queue_cmd(CMD_START);
        else if (cmd == CAN_CMD_STOP) {
            tones_armed = false;                         // at once: a tone held now is ignored
            queue_cmd(CMD_STOP);
        }
        else if (cmd == CAN_CMD_STRIP) {
            strip_req_t req = { 0, 0, 0 };              // 0 = default (short frame)
            if (rx->dlc >= 6) {
                req.max_mm = (uint16_t)((rx->data[2] << 8) | rx->data[3]);
                req.timeout_s = rx->data[4];
                req.speed = (uint16_t)(rx->data[5] * 100u);
            }
            xQueueOverwrite(strip_req_mailbox, &req);   // settings first, then the command
            queue_cmd(CMD_STRIP);
        }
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
                    (tones_armed ? 0x08 : 0) |
                    (uint8_t)((t.run_id & 0x0F) << 4);
    can_frame_t state = {
        .id = STATE_CAN_ID, .dlc = 8,
        .data = { (uint8_t)(t.v_cmd >> 8), (uint8_t)t.v_cmd,
                  (uint8_t)(run_ds >> 8), (uint8_t)run_ds,
                  t.last_reached, t.reached, t.route, flags }
    };

    if (!mcp2515_send_message(&pose) || !mcp2515_send_message(&state)) {
        can_tx_fail++;                           // no ACK: the Pico did not get it
    }
}

/* RTOS health, printed every RTOS_REPORT_S: free stack of every task (words, the
 * lowest it ever got) and free heap (now / lowest ever). A task near 0 would
 * overflow -> make its stack bigger. */
#define RTOS_REPORT_S          10
#define RTOS_LOW_STACK_WORDS   64
static void rtos_report(void) {
    TaskStatus_t st[12];
    UBaseType_t n = uxTaskGetSystemState(st, 12, NULL);
    char text[160];
    int len = snprintf(text, sizeof text, "RTOS free stack [words]:");
    bool low = false;
    for (UBaseType_t i = 0; i < n && len < (int)sizeof text - 20; i++) {
        unsigned w = (unsigned)st[i].usStackHighWaterMark;
        low |= w < RTOS_LOW_STACK_WORDS;
        len += snprintf(text + len, sizeof text - len, " %s=%u", st[i].pcTaskName, w);
    }
    printf("%s\n", text);
    printf("RTOS heap free %u B (lowest %u B)%s\n", (unsigned)xPortGetFreeHeapSize(),
           (unsigned)xPortGetMinimumEverFreeHeapSize(), low ? "  WARNING: a task is low on stack" : "");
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
    TickType_t next_strip_tx = next_stats;
    for (;;) {
        can_frame_t rx;
        for (int n = 0; n < 4 && mcp2515_read_message(&rx); n++) {   // bounded: never hog the core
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
        // Strip result / progress from "ctrl": one frame per STRIP_TX_GAP_MS, so the
        // Pico (reads every 10 ms, 2 receive buffers) never loses one.
        can_frame_t tx;
        if (can_ok && (int32_t)(xTaskGetTickCount() - next_strip_tx) >= 0 &&
            xQueueReceive(can_tx_queue, &tx, 0) == pdTRUE) {
            if (!mcp2515_send_message(&tx) && tx.id == STRIP_CAN_ID) {   // progress: quiet
                printf("CAN TX 0x%03X failed (no ACK: is the Pico on the bus?)\n",
                       (unsigned)tx.id);
            }
            next_strip_tx = xTaskGetTickCount() + pdMS_TO_TICKS(STRIP_TX_GAP_MS);
        }
        if ((int32_t)(xTaskGetTickCount() - next_stats) >= 0) {
            // REC / TEC = receive / transmit error counters (> 0 = garbled bits: wiring).
            // EFLG: 0x20 bus-off, 0x10 TX passive, 0x08 RX passive, 0xC0 RX overflow
            // (frames lost because they were read too late = a code problem).
            can_rec = mcp2515_read_register(0x1D);
            can_tec = mcp2515_read_register(0x1C);
            can_eflg = mcp2515_read_register(0x2D);
            can_mode = mcp2515_read_register(MCP2515_CANSTAT) & MCP2515_MODE_MASK;
            next_stats += pdMS_TO_TICKS(1000);
            if (can_eflg & 0xC0) {
                mcp2515_modify_register(0x2D, 0xC0, 0x00);
                printf("CAN RX overflow: frames from the Pico were lost (read too late)\n");
            }
            {
                static uint8_t last_err = 0;
                static uint32_t last_fail = 0;
                uint8_t err = can_eflg & 0x3F;
                if (err != last_err || can_tx_fail != last_fail) {   // only when it changes
                    printf("CAN health: TEC=%u REC=%u EFLG=0x%02X%s  telemetry not sent: %lu\n",
                           can_tec, can_rec, can_eflg, (can_eflg & 0x20) ? " BUS-OFF" : "",
                           (unsigned long)can_tx_fail);
                    last_err = err;
                    last_fail = can_tx_fail;
                }
            }
            static int report_s = 0;
            if (++report_s >= RTOS_REPORT_S) {
                report_s = 0;
                rtos_report();
            }
            // Reset by a power glitch (config mode): set it up again.
            if (can_mode != MCP2515_MODE_NORMAL) {
                printf("MCP2515 not in normal mode (mode 0x%02X: reset by a power glitch?) "
                       "-> setting it up again\n", can_mode);
                mcp2515_init();
                can_ok = mcp2515_set_bitrate_500kbps_8mhz() &&
                         mcp2515_set_mode(MCP2515_MODE_NORMAL);
                can_mode = mcp2515_read_register(MCP2515_CANSTAT) & MCP2515_MODE_MASK;
                printf(can_ok ? "MCP2515 ready again (500 kbps, normal mode)\n"
                              : "MCP2515 still not responding. Check its power and wiring.\n");
            }
        }
        vTaskDelay(pdMS_TO_TICKS(CAN_POLL_MS));
    }
}

/* --- "ctrl" task: wait for a start, then run the route or the strip measurement --- */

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

/* Wait for button A / START / tone / MEASURE STRIP and return what to do. */
static route_t wait_for_start(void) {
    motors_set_speeds(0, 0);
    tm.running = false;
    tm.v_cmd = 0;
    tm_mode(ZM_WAITING);
    if (tones_armed) {
        printf("Waiting: tones ON (hold A 1000 Hz 3 s = barn, B 1600 Hz = waypoint 1), "
               "START / button A = route again, MEASURE STRIP, STOP = tones off\n");
    } else {
        printf("Waiting for START: button A (%s) or dashboard START. MEASURE STRIP works "
               "any time. Tones are OFF until started.\n",
               BUTTON_A_STARTS_STRIP ? "strip measurement" : "route");
    }

    can_frame_t rx;
    absolute_time_t next_status = make_timeout_time_ms(1000);
    for (;;) {
        if (button_a_is_pressed()) {
            printf("Button A\n");
            if (BUTTON_A_STARTS_STRIP) return ROUTE_STRIP;
            tones_armed = true;
            return ROUTE_FULL;
        }
        zumo_cmd_t c;
        if (xQueueReceive(cmd_queue, &c, 0) == pdTRUE) {
            printf("%s received\n", CMD_NAME[c]);
            if (c == CMD_START) {
                tones_armed = true;
                return ROUTE_FULL;
            }
            if (c == CMD_STRIP) return ROUTE_STRIP;
            if (c == CMD_STOP) {
                tones_armed = false;                     // already stopped: tones off
                printf("Tones OFF until button A / START\n");
            } else if (tones_armed) {                    // only queued when armed anyway
                return c == CMD_TONE_A ? ROUTE_BARN : ROUTE_WP1;
            }
        }
        // Once per second: show we are alive and how many frames came in.
        if (time_reached(next_status)) {
            printf("Waiting for START... CAN frames received: %lu  REC=%u TEC=%u EFLG=0x%02X  "
                   "mode=0x%02X  telemetry not sent: %lu\n",
                   (unsigned long)can_frames_rx, can_rec, can_tec, can_eflg, can_mode,
                   (unsigned long)can_tx_fail);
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

/* --- Strip measurement --- */
typedef enum {
    STRIP_PH_IDLE = 0,      // not measuring
    STRIP_PH_REFERENCE,     // standing still, reading the reference
    STRIP_PH_DRIVING,       // driving, looking for the edge
    STRIP_PH_CONFIRMING,    // edge candidate: distance frozen, confirming
    STRIP_PH_DONE,          // stopped, result sent
    STRIP_PH_CORNER         // at a corner: positioning + 90 deg turn
} strip_phase_t;

enum { STRIP_OK = 0, STRIP_TIMEOUT = 1, STRIP_NO_STRIP = 2, STRIP_ABORTED = 3 };
static const char *const STRIP_STATUS_NAME[] = { "OK", "TIMEOUT", "NO_STRIP", "ABORTED" };

#define STRIP_MS_SINCE(t) ((uint32_t)(absolute_time_diff_us((t), get_absolute_time()) / 1000))

/* Distance driven [m] since encoders_reset(), each wheel and their mean. */
static float enc_dist(float *dl, float *dr) {
    int32_t l, r;
    encoders_get_counts(&l, &r);
    *dl = (float)(ENC_LEFT_SIGN * l) / ENC_COUNTS_PER_M;
    *dr = (float)(ENC_RIGHT_SIGN * r) / ENC_COUNTS_PER_M;
    return 0.5f * (*dl + *dr);
}

/* Each wheel's travel [m] since the counts l0 / r0. */
static void enc_delta(int32_t l0, int32_t r0, float *dl, float *dr) {
    int32_t l, r;
    encoders_get_counts(&l, &r);
    *dl = (float)(ENC_LEFT_SIGN * (l - l0)) / ENC_COUNTS_PER_M;
    *dr = (float)(ENC_RIGHT_SIGN * (r - r0)) / ENC_COUNTS_PER_M;
}

static void put_u16(uint8_t *d, uint32_t v) {
    if (v > 0xFFFF) v = 0xFFFF;
    d[0] = (uint8_t)(v >> 8);
    d[1] = (uint8_t)v;
}

/* Queue a strip frame for the "can" task (it sends them STRIP_TX_GAP_MS apart). */
static void strip_send(uint32_t id, uint8_t seq, uint8_t b1, float dist_m, uint32_t ms,
                       uint8_t mask, uint8_t b7) {
    can_frame_t f = { .id = id, .dlc = 8, .data = { seq, b1, 0, 0, 0, 0, mask, b7 } };
    put_u16(&f.data[2], (uint32_t)(dist_m > 0.0f ? dist_m * 10000.0f + 0.5f : 0.0f));
    put_u16(&f.data[4], ms);
    if (xQueueSend(can_tx_queue, &f, 0) != pdTRUE && id != STRIP_LIVE_CAN_ID) {
        printf("STRIP: CAN TX queue full, frame 0x%03X dropped\n", (unsigned)id);
    }
}

/* Stop the measurement? STOP / START / tone / button A (after release) -> yes;
 * START and tones stay queued for wait_for_start(). */
static bool strip_abort_requested(bool *button_armed, const char **why) {
    zumo_cmd_t c;
    if (xQueuePeek(cmd_queue, &c, 0) == pdTRUE) {
        if (c == CMD_STRIP) {
            xQueueReceive(cmd_queue, &c, 0);
            printf("STRIP START ignored: already measuring\n");
        } else {
            if (c == CMD_STOP) xQueueReceive(cmd_queue, &c, 0);
            *why = CMD_NAME[c];
            return true;
        }
    }
    bool pressed = button_a_is_pressed();
    if (!pressed) {
        *button_armed = true;
    } else if (*button_armed) {
        *why = "button A";
        return true;
    }
    return false;
}

/* Average n readings of the 5 raw line sensors (robot standing still). */
static void strip_read_reference(float ref[5], int n) {
    float sum[5] = { 0 };
    for (int k = 0; k < n; k++) {
        line_sensors_read();
        for (int i = 0; i < 5; i++) sum[i] += line_sensors[i];
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    for (int i = 0; i < 5; i++) ref[i] = sum[i] / (float)n;
}

/* One side: drive straight from here until the strip's end (see "Strip measurement").
 * Returns the status; *d_out = distance to the edge (frozen at the first sample past
 * it), *ms_out = time, *mask_out = sensors that saw the edge. ref[] follows the
 * gradient and is left with the strip colour near the edge. */
static int strip_side(uint8_t seq, int side, float speed, float max_m, absolute_time_t deadline,
                      float ref[5], bool *button_armed, const char **why,
                      float *d_out, uint32_t *ms_out, uint8_t *mask_out) {
    encoders_reset();
    absolute_time_t t0 = get_absolute_time();
    float d_prev = 0.0f, d = 0.0f;
    float side_m[5] = { 0 };                     // distance each sensor jumped alone
    bool cand = false;                           // edge candidate (distance frozen)
    int confirm = 0;
    float stall_ref = 0.0f;
    absolute_time_t stall_t = t0;
    absolute_time_t next_log = t0, next_live = t0;
    *d_out = 0.0f;
    *ms_out = 0;
    *mask_out = 0;

    for (;;) {
        line_sensors_read();                     // ~1 ms, then the encoders right after
        float dl, dr;
        d = enc_dist(&dl, &dr);
        uint32_t ms = STRIP_MS_SINCE(t0);
        float ds = d - d_prev;
        d_prev = d;

        /* Which sensors jumped away from their reference? */
        uint8_t mask = 0;
        int n_jump = 0;
        for (int i = 0; i < 5; i++) {
            float thr = fmaxf((float)STRIP_JUMP_ABS, STRIP_JUMP_REL * ref[i]);
            if (fabsf((float)line_sensors[i] - ref[i]) > thr) {
                mask |= (uint8_t)(1u << i);
                n_jump++;
            }
        }

        if (!cand) {
            if (n_jump >= STRIP_EXIT_SENSORS) {
                /* First sample past the edge: FREEZE the distance now. */
                cand = true;
                confirm = 0;
                *d_out = d;
                *ms_out = ms;
                *mask_out = mask;
                printf("STRIP edge? side %d d=%.1f mm  ir %u %u %u %u %u  mask 0x%02X\n",
                       side, d * 1000.0f, line_sensors[0], line_sensors[1], line_sensors[2],
                       line_sensors[3], line_sensors[4], mask);
            } else {
                /* Follow the gradient: each sensor that did not jump moves its
                 * reference toward its reading, in proportion to the distance driven. */
                float a = clamp_f(fabsf(ds) / STRIP_BASE_TAU_M, 0.0f, 1.0f);
                for (int i = 0; i < 5; i++) {
                    if (mask & (1u << i)) {
                        side_m[i] += fabsf(ds);
                        if (side_m[i] > STRIP_SIDE_RELEARN_M) {   // side edge, not the end
                            printf("STRIP sensor %d off the strip on its own (side edge?): "
                                   "new reference %u (was %.0f)\n", i + 1, line_sensors[i], ref[i]);
                            ref[i] = line_sensors[i];
                            side_m[i] = 0.0f;
                        }
                    } else {
                        side_m[i] = 0.0f;
                        ref[i] += a * ((float)line_sensors[i] - ref[i]);
                    }
                }
            }
        } else if (n_jump >= (STRIP_EXIT_SENSORS > 1 ? STRIP_EXIT_SENSORS - 1 : 1)) {
            *mask_out |= mask;
            if (++confirm >= STRIP_CONFIRM_SAMPLES) {
                motors_set_speeds(0, 0);         // confirmed: brake now
                return *d_out < STRIP_MIN_DIST_M ? STRIP_NO_STRIP : STRIP_OK;
            }
        } else {
            printf("STRIP edge at %.1f mm was noise (only %d sensors on the next sample)\n",
                   *d_out * 1000.0f, n_jump);
            cand = false;
        }

        /* Safety limits. */
        if (d >= max_m || time_reached(deadline)) {
            motors_set_speeds(0, 0);
            *d_out = d;
            *ms_out = ms;
            printf(d >= max_m ? "STRIP side %d: max distance reached without an edge\n"
                              : "STRIP side %d: time limit reached without an edge\n", side);
            return STRIP_TIMEOUT;
        }
        if (fabsf(d - stall_ref) >= STRIP_STALL_M) {
            stall_ref = d;
            stall_t = get_absolute_time();
        } else if (ms > STRIP_RAMP_MS && STRIP_MS_SINCE(stall_t) > STRIP_STALL_MS) {
            *why = "stalled (encoders not moving: battery? stuck? encoder cable?)";
        }
        if (*why != NULL || strip_abort_requested(button_armed, why)) {
            motors_set_speeds(0, 0);
            *d_out = d;
            *ms_out = ms;
            return STRIP_ABORTED;
        }

        /* Motors: speed ramp + keep both wheels' distances equal. */
        float v = speed * (ms < STRIP_RAMP_MS ? 0.3f + 0.7f * ms / (float)STRIP_RAMP_MS : 1.0f);
        float corr = clamp_f(STRIP_KP * (dl - dr) * ENC_COUNTS_PER_M,
                             -(float)STRIP_CORR_MAX, (float)STRIP_CORR_MAX);
        motors_set_speeds(clamp_i32((int32_t)(v * LEFT_GAIN - corr), -MOTOR_LIMIT, MOTOR_LIMIT),
                          clamp_i32((int32_t)(v + corr), -MOTOR_LIMIT, MOTOR_LIMIT));
        tm.v_cmd = (uint16_t)v;

        /* Calibration log + live progress. */
        if (time_reached(next_log)) {
            next_log = make_timeout_time_ms(STRIP_LOG_MS);
            printf("STRIP d=%6.1f mm L=%6.1f R=%6.1f  ir %4u %4u %4u %4u %4u  "
                   "ref %4.0f %4.0f %4.0f %4.0f %4.0f\n",
                   d * 1000.0f, dl * 1000.0f, dr * 1000.0f,
                   line_sensors[0], line_sensors[1], line_sensors[2], line_sensors[3],
                   line_sensors[4], ref[0], ref[1], ref[2], ref[3], ref[4]);
        }
        if (time_reached(next_live)) {
            next_live = make_timeout_time_ms(STRIP_LIVE_MS);
            strip_send(STRIP_LIVE_CAN_ID, seq, cand ? STRIP_PH_CONFIRMING : STRIP_PH_DRIVING,
                       cand ? *d_out : d, ms, mask, (uint8_t)side);
            tm_publish();
        }
        vTaskDelay(pdMS_TO_TICKS(STRIP_LOOP_MS));
    }
}

/* Drive straight dist_m (> 0 forward, < 0 backward) slowly, by the encoders.
 * false = aborted (STOP / button A / command). */
static bool strip_move(float dist_m, bool *button_armed, const char **why) {
    bool ok = true;
    if (fabsf(dist_m) >= 0.002f) {
        int32_t l0, r0;
        encoders_get_counts(&l0, &r0);
        float sgn = dist_m > 0.0f ? 1.0f : -1.0f;
        absolute_time_t limit = make_timeout_time_ms(3000);
        for (;;) {
            float dl, dr;
            enc_delta(l0, r0, &dl, &dr);
            if (sgn * 0.5f * (dl + dr) >= fabsf(dist_m) - 0.002f) break;
            if (time_reached(limit)) {
                printf("STRIP corner: move not finished in 3 s (stuck?)\n");
                break;
            }
            if (strip_abort_requested(button_armed, why)) {
                ok = false;
                break;
            }
            float corr = clamp_f(STRIP_KP * (dl - dr) * ENC_COUNTS_PER_M,
                                 -(float)STRIP_CORR_MAX, (float)STRIP_CORR_MAX);
            float v = sgn * STRIP_MOVE_SPEED;
            motors_set_speeds((int32_t)(v * LEFT_GAIN - corr), (int32_t)(v + corr));
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
    motors_set_speeds(0, 0);
    vTaskDelay(pdMS_TO_TICKS(STRIP_CORNER_SETTLE_MS));
    return ok;
}

/* Rotate in place by deg (> 0 = left / counter-clockwise), by the encoders.
 * false = aborted. */
static bool strip_turn(float deg, bool *button_armed, const char **why) {
    int32_t l0, r0;
    encoders_get_counts(&l0, &r0);
    float sgn = deg > 0.0f ? 1.0f : -1.0f;
    float target = fabsf(deg) / 90.0f * STRIP_TURN90_M;     // each track's travel
    absolute_time_t limit = make_timeout_time_ms(4000);
    bool ok = true;
    for (;;) {
        float dl, dr;
        enc_delta(l0, r0, &dl, &dr);
        if (sgn * 0.5f * (dr - dl) >= target) break;
        if (time_reached(limit)) {
            printf("STRIP corner: turn not finished in 4 s (stuck?)\n");
            break;
        }
        if (strip_abort_requested(button_armed, why)) {
            ok = false;
            break;
        }
        motors_set_speeds((int32_t)(-sgn * STRIP_TURN_SPEED), (int32_t)(sgn * STRIP_TURN_SPEED));
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    motors_set_speeds(0, 0);
    vTaskDelay(pdMS_TO_TICKS(STRIP_CORNER_SETTLE_MS));
    return ok;
}

/* Is the strip under the sensors? (fewer than STRIP_EXIT_SENSORS far from ref) */
static bool strip_sees_strip(const float ref[5]) {
    float now[5];
    strip_read_reference(now, 5);
    int n_jump = 0;
    for (int i = 0; i < 5; i++) {
        float thr = fmaxf((float)STRIP_JUMP_ABS, STRIP_JUMP_REL * ref[i]);
        if (fabsf(now[i] - ref[i]) > thr) n_jump++;
    }
    printf("STRIP corner check: ir %4.0f %4.0f %4.0f %4.0f %4.0f -> %s\n",
           now[0], now[1], now[2], now[3], now[4],
           n_jump < STRIP_EXIT_SENSORS ? "strip" : "no strip");
    return n_jump < STRIP_EXIT_SENSORS;
}

/* At the end of a side: put the turning centre in the middle of the corner square,
 * turn 90 deg toward *turn_dir and check the sensors see the strip; if not, turn
 * 180 deg and try the other side (and remember it). over_m = how far the sensors
 * rolled past the edge after braking.
 * Returns 1 = on the next side, 0 = no strip on either side, -1 = aborted. */
static int strip_corner(int side, float over_m, const float ref[5], int *turn_dir,
                        bool *button_armed, const char **why) {
    float move = (STRIP_SENSOR_AHEAD_MM - 0.5f * STRIP_WIDTH_MM) / 1000.0f - over_m;
    printf("STRIP corner %d: %s %.0f mm to centre the turn, turn %s\n", side,
           move >= 0.0f ? "forward" : "back", fabsf(move) * 1000.0f,
           *turn_dir > 0 ? "LEFT" : "RIGHT");
    if (!strip_move(move, button_armed, why)) return -1;
    if (!strip_turn(90.0f * (float)*turn_dir, button_armed, why)) return -1;
    if (strip_sees_strip(ref)) return 1;
    printf("STRIP corner %d: no strip on the %s, trying the other side\n", side,
           *turn_dir > 0 ? "left" : "right");
    if (!strip_turn(-180.0f * (float)*turn_dir, button_armed, why)) return -1;
    if (strip_sees_strip(ref)) {
        *turn_dir = -*turn_dir;                  // the square turns this way
        return 1;
    }
    return 0;
}

static void strip_run(void) {
    static uint8_t seq = 0;
    static bool seq_init = false;
    if (!seq_init) {            // random first seq: the Pico/dashboard must not take the
        seq = (uint8_t)(time_us_32() ^ (time_us_32() >> 8));   // first one after a reset
        seq_init = true;        // for a repeat of an old one
    }
    seq++;

    /* ----- Settings: from the dashboard, 0 / missing = default ----- */
    strip_req_t req = { 0, 0, 0 };
    xQueueReceive(strip_req_mailbox, &req, 0);   // button A start: none -> defaults
    float max_m = (req.max_mm ? req.max_mm : STRIP_MAX_DIST_MM) / 1000.0f;
    uint32_t timeout_ms = (req.timeout_s ? req.timeout_s : STRIP_TIMEOUT_S) * 1000u;
    float speed = (float)(req.speed ? req.speed : STRIP_SPEED);
    speed = clamp_f(speed, STRIP_SPEED_MIN, STRIP_SPEED_MAX);

    tm.run_id++;
    tm.route = ROUTE_STRIP;
    tm.target_wp = 0;
    tm.reached = 0;
    tm.last_reached = 0;
    tm.done = false;
    tm.running = true;
    tm.v_cmd = 0;
    tm.run_start = get_absolute_time();
    tm_mode(ZM_STRIP);
    route = ROUTE_STRIP;
    printf("STRIP #%u START: %d sides, max %.0f mm per side, timeout %lu s, speed %.0f\n",
           seq, STRIP_SIDES, max_m * 1000.0f, (unsigned long)(timeout_ms / 1000), speed);

    bool button_armed = false;
    const char *why = NULL;
    int status = STRIP_ABORTED;
    float side_d[STRIP_SIDES] = { 0 };
    int sides = 0;                               // sides measured completely
    float partial = 0.0f;                        // side 1 cut short (TIMEOUT / ABORTED)
    uint8_t mask_last = 0;
    int turn_dir = STRIP_TURN_DIR;

    /* ----- LED signal (hands off) ----- */
    strip_send(STRIP_LIVE_CAN_ID, seq, STRIP_PH_REFERENCE, 0.0f, 0, 0, 1);
    for (int i = 0; i < STRIP_ARM_BLINKS * 2 && why == NULL; i++) {
        yellow_led(i % 2 == 0);
        vTaskDelay(pdMS_TO_TICKS(100));
        strip_abort_requested(&button_armed, &why);
    }
    yellow_led(1);                               // on while measuring
    absolute_time_t t_start = get_absolute_time();
    absolute_time_t deadline = make_timeout_time_ms(timeout_ms);

    /* ----- One side after the other, a corner turn between them ----- */
    float ref[5];
    for (int side = 1; side <= STRIP_SIDES && why == NULL; side++) {
        strip_send(STRIP_LIVE_CAN_ID, seq, STRIP_PH_REFERENCE, 0.0f, 0, 0, (uint8_t)side);
        strip_read_reference(ref, STRIP_REF_SAMPLES);
        printf("STRIP REF side %d  %4.0f %4.0f %4.0f %4.0f %4.0f  (raw, higher = darker)\n",
               side, ref[0], ref[1], ref[2], ref[3], ref[4]);

        float d;
        uint32_t ms;
        uint8_t mask;
        int st = strip_side(seq, side, speed, max_m, deadline, ref, &button_armed, &why,
                            &d, &ms, &mask);
        vTaskDelay(pdMS_TO_TICKS(300));          // let it roll out before measuring that
        float dl, dr;
        float d_end = enc_dist(&dl, &dr);
        printf("STRIP side %d stopped at %.1f mm (%.1f mm past the frozen value, not counted), "
               "L-R difference %.1f mm\n", side, d_end * 1000.0f, (d_end - d) * 1000.0f,
               (dl - dr) * 1000.0f);

        if (st == STRIP_ABORTED) {
            if (sides == 0) partial = d;
            status = STRIP_ABORTED;
            break;
        }
        if (st == STRIP_TIMEOUT) {
            if (sides == 0) partial = d;
            status = STRIP_TIMEOUT;
            break;
        }
        if (st == STRIP_NO_STRIP) {              // edge right at the start of this side
            status = sides == 0 ? STRIP_NO_STRIP : STRIP_OK;
            printf("STRIP side %d: edge right away -> %s\n", side,
                   sides == 0 ? "not on the strip" : "no next side, finished");
            break;
        }

        side_d[sides++] = d;
        mask_last = mask;
        status = STRIP_OK;
        printf("STRIP SIDE %d: %.1f mm (%lu ms) mask 0x%02X\n", side, d * 1000.0f,
               (unsigned long)ms, mask);
        strip_send(STRIP_SIDE_CAN_ID, seq, (uint8_t)side, d, ms, mask, 0);
        if (side == STRIP_SIDES) break;          // square complete

        strip_send(STRIP_LIVE_CAN_ID, seq, STRIP_PH_CORNER, d, ms, mask, (uint8_t)side);
        tm.v_cmd = 0;
        tm_publish();
        int c = strip_corner(side, d_end - d, ref, &turn_dir, &button_armed, &why);
        if (c < 0) {
            status = STRIP_ABORTED;
            break;
        }
        if (c == 0) {
            printf("STRIP corner %d: no strip on either side -> finished with %d sides\n",
                   side, sides);
            break;
        }
    }
    motors_set_speeds(0, 0);
    if (why != NULL) printf("STRIP aborted: %s\n", why);

    /* ----- Result: total of the complete sides (or how far side 1 got) ----- */
    float total = partial;
    for (int i = 0; i < sides; i++) total += side_d[i];
    uint32_t ms_total = STRIP_MS_SINCE(t_start);
    printf("STRIP RESULT seq=%u status=%s distance=%.1f mm time=%lu ms mask=0x%02X sides=%d",
           seq, STRIP_STATUS_NAME[status], total * 1000.0f, (unsigned long)ms_total,
           mask_last, sides);
    for (int i = 0; i < sides; i++) printf(" L%d=%.1f", i + 1, side_d[i] * 1000.0f);
    printf("\n");
    for (int i = 0; i < STRIP_RESULT_REPEATS; i++) {
        strip_send(STRIP_CAN_ID, seq, (uint8_t)status, total, ms_total, mask_last, (uint8_t)sides);
    }
    strip_send(STRIP_LIVE_CAN_ID, seq, STRIP_PH_DONE, total, ms_total, mask_last, (uint8_t)sides);

    tm.running = false;
    tm.done = true;
    tm.v_cmd = 0;
    tm.run_end = get_absolute_time();
    tm_mode(ZM_DONE);
    yellow_led(0);
}

#if STRIP_MONITOR
/* Motors off: print the encoder distance and the raw sensors (STRIP_MONITOR 1). */
static void strip_monitor(void) {
    printf("STRIP MONITOR: motors off. Push the Zumo exactly 1 m forward by hand:\n"
           "  d must read +1000 mm (sign: ENC_*_SIGN, scale: ENC_COUNTS_PER_M).\n"
           "  Then slide it over the end of the strip and look at the jump of 'ir'.\n"
           "  Button A = encoders to 0.\n");
    encoders_reset();
    for (;;) {
        if (button_a_is_pressed()) {
            encoders_reset();
            printf("encoders reset\n");
            vTaskDelay(pdMS_TO_TICKS(300));
        }
        line_sensors_read();
        int32_t l, r;
        encoders_get_counts(&l, &r);
        float dl, dr;
        float d = enc_dist(&dl, &dr);
        printf("MON d=%7.1f mm L=%7.1f R=%7.1f (counts %ld %ld)  ir %4u %4u %4u %4u %4u\n",
               d * 1000.0f, dl * 1000.0f, dr * 1000.0f, (long)l, (long)r,
               line_sensors[0], line_sensors[1], line_sensors[2], line_sensors[3],
               line_sensors[4]);
        vTaskDelay(pdMS_TO_TICKS(STRIP_MONITOR_MS));
    }
}
#endif

static void run_route(route_t r);

static void control_task(void *params) {
    (void)params;

    /* ----- Startup ----- */
    vTaskDelay(pdMS_TO_TICKS(3000)); // give the USB serial connection time to enumerate
    printf("\n--- Zumo: CAN position -> Regulated Pure Pursuit over %d waypoints ---\n", PATH_LEN);
    printf("FreeRTOS: core 0 = can (prio 3) + ctrl (prio 2), core 1 = log (prio 1)\n");

    motors_init();
    motors_set_speeds(0, 0);   // make sure the robot is not moving
    // Buzzer (GP7): never used here. Left floating it can hum quietly with
    // electrical noise, so hold it low (silent).
    gpio_init(7);
    gpio_put(7, 0);
    gpio_set_dir(7, GPIO_OUT);
    encoders_init();          // GPIO IRQ on THIS core (0), like the rest of the control
    tm_publish();              // telemetry exists from the start (mode WAITING)

#if STRIP_MONITOR
    strip_monitor();           // never returns (no CAN needed)
#endif

    /* Let the "can" task bring up the CAN controller and wait until it is done.
     * The program continues even if it failed, but it will never receive data. */
    xTaskNotifyGive(can_task_handle);
    while (!can_init_done) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    for (;;) {
        route_t r = wait_for_start();
        if (r == ROUTE_STRIP) {
            strip_run();
            printf("Strip measurement finished: MEASURE STRIP again, or START for the route\n");
        } else {
            run_route(r);
        }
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
            } else if (c == CMD_STRIP) {
                printf("STRIP START ignored: a route is running (send STOP first)\n");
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

            /* Turn rate from consecutive poses (skip frames < 50 ms apart or repeats). */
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

            /* Smooth corner: move to the next segment once its end is inside Ld. */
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

            /* Angle to L after the rotation latency (used only while rotating). */
            float alpha_pred = wrap_deg(alpha - turn_rate * ROTATE_LATENCY_S);

            /* --- Rotate in place or pursue? (with hysteresis) --- */
            if (mode == MODE_DRIVE && fabsf(alpha) > ROTATE_ENTER_DEG) {
                mode = MODE_TURN;
            } else if (mode == MODE_TURN &&
                       (fabsf(alpha_pred) < ROTATE_EXIT_DEG || alpha_pred * alpha < 0.0f)) {
                mode = MODE_DRIVE;   // lined up after the latency (or already turning past L)
            }

            /* Drive stall: barely moving in DRIVE -> rotate in place instead. */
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

/* --- Main: queues, tasks pinned to their cores, scheduler --- */
int main(void) {
    stdio_init_all();

    pos_mailbox = xQueueCreate(1, sizeof(can_frame_t));
    log_queue   = xQueueCreate(LOG_QUEUE_LEN, sizeof(log_line_t));
    cmd_queue   = xQueueCreate(CMD_QUEUE_LEN, sizeof(zumo_cmd_t));
    telem_mailbox = xQueueCreate(1, sizeof(telemetry_t));
    strip_req_mailbox = xQueueCreate(1, sizeof(strip_req_t));
    can_tx_queue = xQueueCreate(CAN_TX_QUEUE_LEN, sizeof(can_frame_t));

    BaseType_t ok = (pos_mailbox != NULL) && (log_queue != NULL) &&
                    (cmd_queue != NULL) && (telem_mailbox != NULL) &&
                    (strip_req_mailbox != NULL) && (can_tx_queue != NULL);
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
