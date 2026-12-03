#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
/*
 * wifi_LocalPositioning.c - Pico 2 W: camera positions (Wi-Fi) + microphone
 * tones -> CAN bus -> Zumo. FreeRTOS SMP on both cores (same kernel and
 * configuration style as ZumoCAN):
 *
 *   core 1  "tone"  (highest prio)  mic -> filter -> Goertzel   (tone_detector.c)
 *   core 0  "can"                   owns the MCP2515: sends positions, tones and
 *                                   dashboard commands; receives the Zumo telemetry
 *   core 0  "wifi"                  joins Wi-Fi, opens UDP 5000 (camera) and
 *                                   5002 (dashboard commands), reconnects
 *   core 0  "dash"                  sends telemetry/heartbeat to the PC (UDP 5001)
 *   (SDK)   cyw43 + lwIP tasks      Wi-Fi driver; our UDP callbacks run there
 *
 *   camera --UDP 5000--> Pico --CAN 0x200 position, 0x201 tone, 0x210 command--> Zumo
 *   PC dashboard <--UDP 5001-- Pico <--CAN 0x203 pose, 0x204 state-- Zumo
 *   PC dashboard --UDP 5002 START/STOP/STRIP--> Pico
 *   PC dashboard <--UDP 5001-- Pico <--CAN 0x202 strip result, 0x205 strip progress-- Zumo
 *
 * Data between tasks goes through 1-slot queues ("mailboxes"), so no task
 * ever reads half-updated data from another one.
 */
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "pico/async_context_freertos.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "lwip/netif.h"                // netif_ip4_addr: our IP address
#include "mcp2515.h"
#include "tone_detector.h"

// Wi-Fi network the Pico W joins. The real name/password live in
// wifi_credentials.h (not committed, see wifi_credentials.example.h).
#if __has_include("wifi_credentials.h")
#include "wifi_credentials.h"
#else
#define WIFI_SSID_VALUE     "your-ssid"
#define WIFI_PASSWORD_VALUE "your-password"
#endif
static const char *WIFI_SSID = WIFI_SSID_VALUE;
static const char *WIFI_PASSWORD = WIFI_PASSWORD_VALUE;
static const uint16_t TELEMETRY_PORT = 5000;

// ArUco marker on top of our Zumo.
#define ZUMO_MARKER_ID   15

// CAN message carrying the Zumo position (TODO: take the ID from the
// challenge's CAN-ID database).
// Data layout, DLC = 8, all int16 big-endian:
//   D0-D1 x [mm]   D2-D3 y [mm]   D4-D5 angle [0.1 deg]
//   D6 marker id   D7 valid (1 = marker detected in this LPdata packet)
#define LP_CAN_ID        0x200
#define LP_CAN_DLC       8
#define CAN_PERIOD_MS    100

// CAN message carrying the microphone tone (detected on core 1).
// Data layout, DLC = 4:
//   D0 tone (0 = none, 1 = Field A 1000 Hz, 2 = Field B 1600 Hz)
//   D1 event counter (+1 every time a NEW tone is confirmed, so the Zumo can
//      tell a new detection from a repeat of the same one)
//   D2-D3 strength (Goertzel magnitude of the tone, uint16 big-endian)
// Sent immediately when the tone changes, then every TONE_REPEAT_MS while a
// tone is present, so one lost frame does not matter.
#define TONE_CAN_ID      0x201
#define TONE_CAN_DLC     4
#define TONE_REPEAT_MS   100
// A confirmed tone only counts as ended after it has been gone this long
// (one noisy 10 ms window must not end it and start a "new" event).
#define TONE_RELEASE_MS  200

// CAN message FROM the Zumo: grey-strip measurement (Zumo -> Pico -> dashboard).
// Data layout, DLC = 8, big-endian:
//   D0 seq (uint8, +1 per measurement; the Zumo may send each one 3 times)
//   D1 status (0 OK, 1 TIMEOUT, 2 NO_STRIP, 3 ABORTED)
//   D2-D3 distance [0.1 mm] uint16   D4-D5 duration [ms] uint16
//   D6 exit_mask (bit 0 = sensor 1 ... bit 4 = sensor 5)   D7 reserved
#define STRIP_CAN_ID     0x202
#define STRIP_CAN_DLC    8
// The same seq again within STRIP_DUP_MS is a repeat; later it is a new measurement
// (the Zumo's seq starts at a random value after a reset, but may still repeat).
#define STRIP_DUP_MS     2000

// CAN message FROM the Zumo: strip measurement progress, every 100 ms while measuring.
//   D0 seq  D1 phase (1 reference, 2 driving, 3 edge being confirmed, 4 done)
//   D2-D3 distance [0.1 mm] uint16 BE  D4-D5 time since the start [ms] uint16 BE
//   D6 sensors over the jump threshold now (bit 0 = sensor 1)  D7 reserved
// Forwarded as {"type":"strip_live","seq":..,"phase":..,"distance_01mm":..,"elapsed_ms":..,"mask":..}
#define STRIP_LIVE_CAN_ID 0x205
// CAN message FROM the Zumo: one side of the square finished (same layout as 0x202,
// D1 = side number). Forwarded as {"type":"strip_side","seq":..,"side":..,...}.
// 0x202 then carries the TOTAL distance and D7 = number of sides; 0x205 D7 = side.
#define STRIP_SIDE_CAN_ID 0x206

// Dashboard on the PC (tools/zumo_dashboard.py): UDP, one JSON line per datagram.
//   {"type":"strip","seq":17,"status":0,"distance_01mm":12345,"duration_ms":850,"exit_mask":5}
//   {"type":"heartbeat","ip":"192.168.12.40","rssi":-55,"can_ok":1,"strips":0,"last_seq":-1,"uptime_s":42}
// Sent to DASH_UDP_HOST, or to every device on the network (broadcast) when it
// is empty, so the PC's IP (DHCP) does not have to be known. Set
// DASH_UDP_HOST_VALUE in wifi_credentials.h to send to one PC only.
#define DASH_UDP_PORT    5001
#ifdef DASH_UDP_HOST_VALUE
#define DASH_UDP_HOST    DASH_UDP_HOST_VALUE
#else
#define DASH_UDP_HOST    ""               // "" = broadcast 255.255.255.255
#endif
#define DASH_HEARTBEAT_MS  1000           // "Pico alive" message period
#define DASH_STRIP_REPEATS 3              // each measurement sent 3 times (UDP can drop one)
#define DASH_REPEAT_MS     100

// Telemetry FROM the Zumo, every 200 ms (same layout in ZumoCAN.c), forwarded to
// the dashboard as {"type":"zumo",...} with the raw integer values:
//   0x203 pose,  DLC 8: D0-D1 x [mm]  D2-D3 y [mm]  D4-D5 heading [0.1 deg] (int16 BE)
//                       D6 target waypoint  D7 mode
//   0x204 state, DLC 8: D0-D1 commanded speed (uint16 BE)  D2-D3 run time [0.1 s]
//                       D4 last waypoint reached  D5 waypoints reached  D6 route
//                       D7 flags (bit0 running, bit1 position valid, bit2 finished, bit3 tones on,
//                       bits 4-7 run number)
#define POSE_CAN_ID      0x203
#define STATE_CAN_ID     0x204

// Commands FROM the dashboard TO the Zumo. The PC sends UDP to port 5002:
//   {"dev":"zumo15","cmd":"start","id":7}  /  {...,"cmd":"stop","id":8}  -> CAN 0x210, DLC 2:
//        D0 command (1 START, 2 STOP)  D1 id (the Zumo ignores a repeated id)
//   {"dev":"zumo15","cmd":"strip","id":9,"max_mm":1400,"timeout_s":20,"speed":1200}
//        -> CAN 0x210, DLC 8: D0 3 (STRIP START)  D1 id  D2-D3 max_mm (uint16 BE)
//           D4 timeout_s  D5 speed / 100   (a missing field = 0 = the Zumo's default)
//        Cancel a measurement with "stop" (same as for the route).
//   {"cmd":"hello"}  -> only tells the Pico where the dashboard is: from then on
//        everything for the dashboard goes straight to that PC (unicast) instead
//        of broadcast, until no message came for DASH_ADDR_TIMEOUT_MS.
// Each command goes on the bus CMD_CAN_REPEATS times (10 ms apart) and the
// dashboard gets {"type":"ack","cmd":"start","id":7,"can":1} (can 0 = no ACK on CAN).
// The "embedded" network is shared with other teams: every message to the
// dashboard carries "dev":"zumo<marker>" so it can ignore other teams' devices,
// and commands are only accepted when they carry the same "dev".
#define STR_(x)          #x
#define STR(x)           STR_(x)
#define DASH_DEV         "zumo" STR(ZUMO_MARKER_ID)          // "zumo15"
#define DEV_FIELD        "\"dev\":\"" DASH_DEV "\","         // first field of every message

#define CMD_CAN_ID       0x210
#define CMD_UDP_PORT     5002
#define CMD_CAN_REPEATS  3
#define CMD_START        1
#define CMD_STOP         2
#define CMD_STRIP        3
#define DASH_ADDR_TIMEOUT_MS 10000

typedef struct {
    float x;      // m
    float y;      // m
    float angle;  // deg
    bool  valid;
} lp_data_t;

typedef struct {
    uint8_t  seq;
    uint8_t  status;
    uint16_t distance_01mm;
    uint16_t duration_ms;
    uint8_t  exit_mask;
    uint8_t  sides;      // sides of the square measured
} strip_msg_t;

// Latest position from the camera: written by the UDP callback, taken by the
// CAN task. A position is sent once, so an empty mailbox means "nothing new".
static QueueHandle_t lp_mailbox;

// New strip measurements from the Zumo: written by the CAN task, taken by the
// dashboard task (a few slots, so two quick measurements are not lost).
static QueueHandle_t strip_queue;

// Zumo telemetry: the two raw frames, written by the CAN task when a pair is
// complete, taken by the dashboard task (1 slot, newest wins).
typedef struct {
    uint8_t pose[8];    // 0x203
    uint8_t state[8];   // 0x204
} zumo_telem_t;
static QueueHandle_t telem_mailbox;

// Strip measurement progress (0x205): written by the CAN task, taken by the
// dashboard task (1 slot, newest wins).
typedef struct {
    uint8_t  seq;
    uint8_t  phase;
    uint16_t distance_01mm;
    uint16_t elapsed_ms;
    uint8_t  mask;
    uint8_t  side;       // side of the square (1-4)
} strip_live_t;
static QueueHandle_t strip_live_mailbox;

// Dashboard commands: written by the UDP callback, taken by the CAN task.
typedef struct {
    uint8_t  cmd;        // CMD_START / CMD_STOP / CMD_STRIP
    uint8_t  id;
    uint16_t max_mm;     // CMD_STRIP settings (0 = the Zumo's default)
    uint8_t  timeout_s;
    uint8_t  speed_100;  // speed / 100
} dash_cmd_t;
static QueueHandle_t cmd_queue;

// Camera feed statistics, counted by the UDP callback, sent and reset once a second
// by the heartbeat: packets, packets with our marker, longest gap between packets.
static volatile uint32_t cam_pkts = 0, cam_seen = 0, cam_gap_max_ms = 0;
static volatile uint32_t cam_last_ms = 0;          // arrival of the last camera packet

// CAN health, read once a second by the CAN task, sent in the heartbeat:
// TEC / REC = MCP2515 transmit / receive error counters (> 0 = wiring / module),
// eflg = error flags seen since the last heartbeat (0x20 bus-off, 0x10 TX passive,
// 0x08 RX passive, 0xC0 receive overflow), ovr = seconds with a receive overflow
// (frames lost because the CAN task did not read them in time = a CODE problem).
static volatile uint8_t  can_tec = 0, can_rec = 0, can_eflg_acc = 0;
static volatile uint32_t can_ovr = 0;

// Shared status for the dashboard heartbeat (written by one task, read by another).
static volatile bool     can_ok = false;       // MCP2515 started
static volatile bool     wifi_up = false;      // joined the network, UDP ready
static volatile uint32_t strips_rx = 0;        // new measurements received from the Zumo
static volatile int      last_strip_seq = -1;  // -1 = none yet
static volatile uint32_t zumo_rx = 0;          // telemetry pairs received from the Zumo

// Where the dashboard is. Learned from its UDP messages (lwIP task); used by
// dash_send() under the lwIP lock, so the address is never half-written.
static struct udp_pcb   *dash_pcb = NULL;      // created by the dashboard task
static ip_addr_t         dash_addr;
static bool              dash_addr_known = false;
static uint32_t          dash_addr_ms = 0;     // time of the last message from it

static void dash_printf(const char *fmt, ...);

// Finds `"key":` after `from` and returns a pointer to its value, or NULL.
static const char *json_value(const char *from, const char *key) {
    char pattern[24];
    snprintf(pattern, sizeof pattern, "\"%s\":", key);
    const char *p = strstr(from, pattern);
    return p ? p + strlen(pattern) : NULL;
}

// Extracts our marker from a line like:
// {"timestamp": ..., "board_detected": true, "markers": [{"id": 15, "x": -0.04, "y": 0.261, "angle": 58.0}]}
static bool parse_lp_line(const char *line, lp_data_t *out) {
    const char *p = json_value(line, "markers");
    while (p && (p = json_value(p, "id")) != NULL) {
        if (strtol(p, NULL, 10) != ZUMO_MARKER_ID) continue;
        const char *x = json_value(p, "x");
        const char *y = json_value(p, "y");
        const char *a = json_value(p, "angle");
        if (!x || !y || !a) return false;
        out->x = strtof(x, NULL);
        out->y = strtof(y, NULL);
        out->angle = strtof(a, NULL);
        return true;
    }
    return false;
}

// Called by lwIP (in its own task) when a UDP packet arrives. Parses the line
// and puts the result in lp_mailbox for the CAN task.
static void on_udp_packet(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                       	const ip_addr_t *addr, u16_t port) {
	(void)arg;
	(void)pcb;
	(void)addr;
	(void)port;
	if (p != NULL) {
    	char line[512];
    	u16_t len = pbuf_copy_partial(p, line, sizeof line - 1, 0);
    	line[len] = '\0';
    	pbuf_free(p);

    	static lp_data_t last = {0};        // keeps the last x/y when the marker is missing
    	last.valid = parse_lp_line(line, &last);
    	xQueueOverwrite(lp_mailbox, &last);

    	// Camera feed statistics (sent in the heartbeat): packets, packets with our
    	// marker, longest gap between packets. Shows whether holes come from the
    	// camera/Wi-Fi (gap seen HERE) or from the CAN side (no gap here).
    	static uint32_t next_print_ms = 0;
    	uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    	if (cam_last_ms != 0 && now_ms - cam_last_ms > cam_gap_max_ms) cam_gap_max_ms = now_ms - cam_last_ms;
    	cam_last_ms = now_ms;
    	cam_pkts++;
    	if (last.valid) cam_seen++;
    	// One summary line per second (printing every packet here would hold up the
    	// Wi-Fi stack whenever the USB serial is slow).
    	if ((int32_t)(now_ms - next_print_ms) >= 0) {
    	    next_print_ms = now_ms + 1000;
    	    printf("LP  x=%.3f y=%.3f angle=%.1f valid=%d | %.100s\n",
    	           last.x, last.y, last.angle, last.valid, line);
    	}
	}
}

// Called by lwIP when the dashboard sends to UDP port 5002 (see "Commands FROM
// the dashboard"). Remembers where the dashboard is and queues START/STOP for
// the CAN task. The dashboard sends every command 3 times: only the first counts.
static void on_cmd_packet(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                          const ip_addr_t *addr, u16_t port) {
    (void)arg;
    (void)pcb;
    (void)port;
    if (p == NULL) return;
    char buf[128];
    u16_t len = pbuf_copy_partial(p, buf, sizeof buf - 1, 0);
    buf[len] = '\0';
    pbuf_free(p);

    // Only our dashboard: the message must name this device ("dev":"zumo15").
    const char *dev = json_value(buf, "dev");
    if (dev == NULL) return;
    while (*dev == ' ' || *dev == '"') dev++;
    if (strncmp(dev, DASH_DEV "\"", strlen(DASH_DEV) + 1) != 0) return;

    // We run in the lwIP task, which holds the lwIP lock: dash_send() reads these
    // under the same lock.
    bool first = !dash_addr_known || !ip_addr_cmp(&dash_addr, addr);
    ip_addr_copy(dash_addr, *addr);
    dash_addr_known = true;
    dash_addr_ms = to_ms_since_boot(get_absolute_time());
    if (first) printf("Dashboard found at %s: sending to it directly\n", ipaddr_ntoa(addr));

    const char *c = json_value(buf, "cmd");
    if (c == NULL) return;
    while (*c == ' ' || *c == '"') c++;
    uint8_t cmd;
    if (strncmp(c, "start", 5) == 0)      cmd = CMD_START;
    else if (strncmp(c, "stop", 4) == 0)  cmd = CMD_STOP;
    else if (strncmp(c, "strip", 5) == 0) cmd = CMD_STRIP;
    else return;                                       // "hello": address only

    const char *i = json_value(buf, "id");
    uint8_t id = i ? (uint8_t)strtol(i, NULL, 10) : 0;
    static dash_cmd_t last = { 0 };
    if (cmd == last.cmd && id == last.id) return;      // repeat of the same command
    dash_cmd_t dc = { .cmd = cmd, .id = id };
    if (cmd == CMD_STRIP) {                            // optional settings, 0 = default
        const char *v;
        if ((v = json_value(buf, "max_mm")) != NULL) {
            long mm = strtol(v, NULL, 10);
            dc.max_mm = (uint16_t)(mm < 0 ? 0 : mm > 65535 ? 65535 : mm);
        }
        if ((v = json_value(buf, "timeout_s")) != NULL) {
            long s = strtol(v, NULL, 10);
            dc.timeout_s = (uint8_t)(s < 0 ? 0 : s > 255 ? 255 : s);
        }
        if ((v = json_value(buf, "speed")) != NULL) {
            long sp = strtol(v, NULL, 10) / 100;
            dc.speed_100 = (uint8_t)(sp < 0 ? 0 : sp > 255 ? 255 : sp);
        }
    }
    last = dc;
    if (xQueueSend(cmd_queue, &dc, 0) != pdTRUE) {
        printf("Command queue full, dashboard command dropped\n");
    }
}

// Sends one position over CAN.
static void send_lp_can_message(const lp_data_t *lp) {
    int16_t x_mm  = (int16_t)(lp->x * 1000.0f);
    int16_t y_mm  = (int16_t)(lp->y * 1000.0f);
    int16_t ang10 = (int16_t)(lp->angle * 10.0f);

    can_frame_t frame = {
        .id = LP_CAN_ID,
        .dlc = LP_CAN_DLC,
        .data = {
            (uint8_t)(x_mm >> 8),  (uint8_t)x_mm,
            (uint8_t)(y_mm >> 8),  (uint8_t)y_mm,
            (uint8_t)(ang10 >> 8), (uint8_t)ang10,
            ZUMO_MARKER_ID,
            lp->valid ? 1 : 0
        }
    };

    if (mcp2515_send_message(&frame)) {
        printf("TX  ID=0x%03X DLC=%d Data=", (unsigned)frame.id, frame.dlc);
        for (int i = 0; i < frame.dlc; i++) printf("%02X ", frame.data[i]);
        printf("| x=%d mm y=%d mm angle=%.1f valid=%d\n",
               x_mm, y_mm, ang10 / 10.0f, lp->valid);
    } else {
        printf("TX  failed (no ACK: is the Zumo on the bus?)\n");
    }
}

static const char *TONE_NAME[] = { "none", "FIELD A (1000 Hz)", "FIELD B (1600 Hz)" };

// Sends the current tone state over CAN.
static void send_tone_can_message(tone_t tone, uint8_t event, uint16_t strength) {
    can_frame_t frame = {
        .id = TONE_CAN_ID,
        .dlc = TONE_CAN_DLC,
        .data = { (uint8_t)tone, event, (uint8_t)(strength >> 8), (uint8_t)strength }
    };
    if (mcp2515_send_message(&frame)) {
        printf("TX  ID=0x%03X DLC=%d Data=%02X %02X %02X %02X | tone=%s event=%u strength=%u\n",
               (unsigned)frame.id, frame.dlc, frame.data[0], frame.data[1], frame.data[2],
               frame.data[3], TONE_NAME[tone], event, strength);
    } else {
        printf("TX  tone failed (no ACK: is the Zumo on the bus?)\n");
    }
}

// Called every 10 ms by the CAN task: follows the detector on core 1 and sends
// the tone frame when it changes, and every TONE_REPEAT_MS while it lasts.
static void update_tone(void) {
    static tone_t sent = TONE_NONE;         // tone the Zumo currently knows about
    static uint8_t event = 0;
    static absolute_time_t last_heard;      // last time the detector confirmed `sent`
    static absolute_time_t next_repeat;

    uint16_t strength;
    tone_t now = tone_detector_get(&strength);

    if (now != TONE_NONE && now != sent) {
        // A new tone was confirmed (from silence or from the other tone).
        sent = now;
        event++;
        last_heard = get_absolute_time();
        printf("TONE %s confirmed\n", TONE_NAME[sent]);
        send_tone_can_message(sent, event, strength);
        dash_printf("{" DEV_FIELD "\"type\":\"tone\",\"tone\":%d,\"event\":%u,\"strength\":%u}\n",
                    (int)sent, event, strength);
        next_repeat = make_timeout_time_ms(TONE_REPEAT_MS);
    } else if (sent != TONE_NONE) {
        if (now == sent) last_heard = get_absolute_time();
        if (absolute_time_diff_us(last_heard, get_absolute_time()) > TONE_RELEASE_MS * 1000) {
            // Tone gone for long enough: tell the Zumo once that it ended.
            printf("TONE %s ended\n", TONE_NAME[sent]);
            sent = TONE_NONE;
            send_tone_can_message(TONE_NONE, event, 0);
            dash_printf("{" DEV_FIELD "\"type\":\"tone\",\"tone\":0,\"event\":%u,\"strength\":0}\n", event);
        } else if (time_reached(next_repeat)) {
            send_tone_can_message(sent, event, strength);
            next_repeat = make_timeout_time_ms(TONE_REPEAT_MS);
        }
    }
}


/* ===========================================================================
 * TASKS
 * ========================================================================= */
#define TONE_TASK_PRIORITY   (tskIDLE_PRIORITY + 3)   // never miss audio
#define CAN_TASK_PRIORITY    (tskIDLE_PRIORITY + 2)
#define WIFI_TASK_PRIORITY   (tskIDLE_PRIORITY + 1)
#define CAN_TASK_STACK       2048                     // words (8 KB): printf with floats
#define WIFI_TASK_STACK      2048
#define CORE0                (1u << 0)

// Reads what the Zumo sent:
//   0x203 + 0x204 telemetry -> telem_mailbox (when the pair is complete)
//   0x202 strip measurement -> strip_queue once per new seq (the Zumo repeats each one)
// Other IDs are ignored.
static void receive_can_frames(void) {
    static zumo_telem_t zt;
    static bool have_pose = false;
    can_frame_t rx;
    for (int n = 0; n < 4 && mcp2515_read_message(&rx); n++) {   // bounded: never hog the core
        if (rx.id == POSE_CAN_ID && rx.dlc == 8) {
            memcpy(zt.pose, rx.data, 8);
            have_pose = true;
            continue;
        }
        if (rx.id == STATE_CAN_ID && rx.dlc == 8) {
            memcpy(zt.state, rx.data, 8);         // the Zumo sends it right after the pose
            if (have_pose) {
                zumo_rx++;
                xQueueOverwrite(telem_mailbox, &zt);
            }
            continue;
        }
        if (rx.id == STRIP_LIVE_CAN_ID && rx.dlc == 8) {
            static uint8_t last_phase = 0xFF, last_seq = 0;
            strip_live_t lv = {
                .seq = rx.data[0],
                .phase = rx.data[1],
                .distance_01mm = (uint16_t)((rx.data[2] << 8) | rx.data[3]),
                .elapsed_ms = (uint16_t)((rx.data[4] << 8) | rx.data[5]),
                .mask = rx.data[6],
                .side = rx.data[7],
            };
            if (lv.phase != last_phase || lv.seq != last_seq) {   // log phase changes only
                static const char *PH[] = { "idle", "reference", "driving", "edge?", "done",
                                            "corner" };
                printf("RX  strip #%u side %u progress: %s  %u.%u mm\n", lv.seq, lv.side,
                       lv.phase < 6 ? PH[lv.phase] : "?", lv.distance_01mm / 10u,
                       lv.distance_01mm % 10u);
                last_phase = lv.phase;
                last_seq = lv.seq;
            }
            xQueueOverwrite(strip_live_mailbox, &lv);
            continue;
        }
        if (rx.id == STRIP_SIDE_CAN_ID && rx.dlc == 8) {
            // One side of the square finished: straight to the dashboard (2 copies, the
            // dashboard ignores the repeat).
            unsigned dist = (unsigned)((rx.data[2] << 8) | rx.data[3]);
            unsigned ms = (unsigned)((rx.data[4] << 8) | rx.data[5]);
            printf("RX  strip #%u side %u: %u.%u mm  %u ms  mask=0x%02X\n", rx.data[0],
                   rx.data[1], dist / 10u, dist % 10u, ms, rx.data[6]);
            for (int i = 0; i < 2; i++) {
                dash_printf("{" DEV_FIELD "\"type\":\"strip_side\",\"seq\":%u,\"side\":%u,"
                            "\"distance_01mm\":%u,\"duration_ms\":%u,\"exit_mask\":%u}\n",
                            rx.data[0], rx.data[1], dist, ms, rx.data[6]);
            }
            continue;
        }
        if (rx.id != STRIP_CAN_ID || rx.dlc != STRIP_CAN_DLC) continue;
        strip_msg_t m = {
            .seq = rx.data[0],
            .status = rx.data[1],
            .distance_01mm = (uint16_t)((rx.data[2] << 8) | rx.data[3]),
            .duration_ms = (uint16_t)((rx.data[4] << 8) | rx.data[5]),
            .exit_mask = rx.data[6],
            .sides = rx.data[7],
        };
        static uint32_t last_strip_ms = 0;
        uint32_t now_ms = to_ms_since_boot(get_absolute_time());
        if ((int)m.seq == last_strip_seq && now_ms - last_strip_ms < STRIP_DUP_MS) {
            continue;                                         // repeat of the same one
        }
        last_strip_seq = m.seq;
        last_strip_ms = now_ms;
        strips_rx++;
        printf("RX  strip seq=%u status=%u distance=%u.%u mm time=%u ms mask=0x%02X\n",
               m.seq, m.status, m.distance_01mm / 10u, m.distance_01mm % 10u,
               m.duration_ms, m.exit_mask);
        if (xQueueSend(strip_queue, &m, 0) != pdTRUE) {
            printf("strip queue full, measurement dropped\n");
        }
    }
}

// Puts dashboard commands on the bus: each one CMD_CAN_REPEATS times, one per
// call (= 10 ms apart), and tells the dashboard whether the Zumo ACKed it.
static void forward_commands(void) {
    static dash_cmd_t cur;
    static int repeats_left = 0;
    if (repeats_left == 0) {
        if (xQueueReceive(cmd_queue, &cur, 0) != pdTRUE) return;
        repeats_left = CMD_CAN_REPEATS;
    }
    can_frame_t frame = { .id = CMD_CAN_ID, .dlc = 2, .data = { cur.cmd, cur.id } };
    if (cur.cmd == CMD_STRIP) {                      // + the measurement settings
        frame.dlc = 8;
        frame.data[2] = (uint8_t)(cur.max_mm >> 8);
        frame.data[3] = (uint8_t)cur.max_mm;
        frame.data[4] = cur.timeout_s;
        frame.data[5] = cur.speed_100;
    }
    bool ok = mcp2515_send_message(&frame);
    if (repeats_left == CMD_CAN_REPEATS) {           // report the first copy
        const char *name = cur.cmd == CMD_START ? "start" : cur.cmd == CMD_STOP ? "stop" : "strip";
        if (cur.cmd == CMD_STRIP) {
            printf("CMD strip id=%u max=%u mm timeout=%u s speed=%u (0 = Zumo default)\n",
                   cur.id, cur.max_mm, cur.timeout_s, cur.speed_100 * 100u);
        }
        printf("CMD %s id=%u -> Zumo: %s\n", name, cur.id,
               ok ? "sent" : "FAILED (no ACK: is the Zumo on the bus?)");
        dash_printf("{" DEV_FIELD "\"type\":\"ack\",\"cmd\":\"%s\",\"id\":%u,\"can\":%d}\n",
                    name, cur.id, ok ? 1 : 0);
    }
    repeats_left--;
}

// CAN task (core 0): the ONLY task that uses the MCP2515, so the SPI bus needs
// no mutex. Every 10 ms: read frames from the Zumo, forward new tones and
// dashboard commands; every 100 ms: forward a new position.
static void can_task(void *params) {
    (void)params;
    vTaskDelay(pdMS_TO_TICKS(3000));   // give the USB serial connection time to enumerate
    printf("\n--- Pico 2 W: LPdata over Wi-Fi -> CAN + microphone tone detection (FreeRTOS SMP) ---\n");

    mcp2515_init();
    if (!mcp2515_set_bitrate_500kbps_8mhz() || !mcp2515_set_mode(MCP2515_MODE_NORMAL)) {
        printf("MCP2515 not responding. Check wiring.\n");
    } else {
        printf("MCP2515 ready (500 kbps, normal mode)\n");
        can_ok = true;
    }

    TickType_t last_wake = xTaskGetTickCount();
    TickType_t next_position = last_wake;
    TickType_t next_check = last_wake + pdMS_TO_TICKS(1000);
    while (true) {
        receive_can_frames();
        update_tone();
        forward_commands();

        if ((int32_t)(xTaskGetTickCount() - next_position) >= 0) {
            // Only forward positions we actually received; stale data
            // would make the Zumo think it is still short of the goal.
            lp_data_t pos;
            if (xQueueReceive(lp_mailbox, &pos, 0) == pdTRUE) {
                send_lp_can_message(&pos);
            }
            next_position += pdMS_TO_TICKS(CAN_PERIOD_MS);
        }

        // Once a second: a power glitch (a wire re-plugged while running) resets the
        // MCP2515 into config mode, where it neither sends nor receives. Set it up again.
        if ((int32_t)(xTaskGetTickCount() - next_check) >= 0) {
            next_check += pdMS_TO_TICKS(1000);
            uint8_t eflg = mcp2515_read_register(0x2D);          // EFLG
            can_tec = mcp2515_read_register(0x1C);               // TEC
            can_rec = mcp2515_read_register(0x1D);               // REC
            can_eflg_acc |= eflg;
            if (eflg & 0xC0) {                                   // RX0OVR / RX1OVR
                can_ovr++;
                mcp2515_modify_register(0x2D, 0xC0, 0x00);       // clear them
                printf("CAN RX overflow: frames from the Zumo were lost (read too late)\n");
            }
            uint8_t mode = mcp2515_read_register(MCP2515_CANSTAT) & MCP2515_MODE_MASK;
            if (mode != MCP2515_MODE_NORMAL) {
                printf("MCP2515 not in normal mode (mode 0x%02X: reset by a power glitch?) "
                       "-> setting it up again\n", mode);
                mcp2515_init();
                can_ok = mcp2515_set_bitrate_500kbps_8mhz() &&
                         mcp2515_set_mode(MCP2515_MODE_NORMAL);
                printf(can_ok ? "MCP2515 ready again (500 kbps, normal mode)\n"
                              : "MCP2515 still not responding. Check its power and wiring.\n");
            }
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
    }
}

// Prints the network, the IP address the Pico got by DHCP and the signal level,
// e.g. "Wi-Fi up: "embedded"  IP 192.168.12.40  RSSI -55 dBm".
static void print_wifi_status(const char *what) {
    char ip[16];
    int32_t rssi = 0;
    cyw43_arch_lwip_begin();
    ip4addr_ntoa_r(netif_ip4_addr(&cyw43_state.netif[CYW43_ITF_STA]), ip, sizeof ip);
    cyw43_arch_lwip_end();
    cyw43_wifi_get_rssi(&cyw43_state, &rssi);
    printf("%s: \"%s\"  IP %s  RSSI %ld dBm\n", what, WIFI_SSID, ip, (long)rssi);
}

// Wi-Fi task (core 0): starts the Wi-Fi chip, joins the network, opens the
// UDP port, then checks the link once a second and reconnects if it drops.
static void wifi_task(void *params) {
    (void)params;

    // Run the Wi-Fi driver's own task on core 0 too, so core 1 stays free for
    // the microphone (by default it may run on either core).
    static async_context_freertos_t wifi_context;
    async_context_freertos_config_t cfg = async_context_freertos_default_config();
    cfg.task_core_id = 0;
    cfg.task_stack_size = 1024;
    if (!async_context_freertos_init(&wifi_context, &cfg)) {
        printf("Wi-Fi async context failed\n");
        vTaskDelete(NULL);
    }
    cyw43_arch_set_async_context(&wifi_context.core);

    if (cyw43_arch_init()) {
        printf("Wi-Fi init failed\n");
        vTaskDelete(NULL);
    }
    cyw43_arch_enable_sta_mode();

    printf("Wi-Fi: joining \"%s\"...\n", WIFI_SSID);
    int err;
    while ((err = cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD,
                                                     CYW43_AUTH_WPA2_AES_PSK, 30000)) != 0) {
        // PICO_ERROR_TIMEOUT (-2): network not found / no answer;
        // PICO_ERROR_BADAUTH (-7): wrong password; PICO_ERROR_CONNECT_FAILED (-6): refused.
        printf("Wi-Fi connect to \"%s\" failed (error %d), retrying...\n", WIFI_SSID, err);
    }
    print_wifi_status("Connected");

    // Equivalent of Arduino's WiFi.noLowPowerMode(): without this, the
    // radio buffers broadcast packets until periodic wake-ups instead of
    // receiving them promptly, causing multi-second delays.
    cyw43_wifi_pm(&cyw43_state, CYW43_NO_POWERSAVE_MODE);

    // lwIP runs in its own task: lock it while we call its API from here.
    cyw43_arch_lwip_begin();
    struct udp_pcb *pcb = udp_new();
    udp_bind(pcb, IP_ADDR_ANY, TELEMETRY_PORT);
    udp_recv(pcb, on_udp_packet, NULL);
    struct udp_pcb *cmd_pcb = udp_new();               // dashboard START/STOP
    udp_bind(cmd_pcb, IP_ADDR_ANY, CMD_UDP_PORT);
    udp_recv(cmd_pcb, on_cmd_packet, NULL);
    cyw43_arch_lwip_end();
    printf("UDP: camera on port %u, dashboard commands on port %u\n",
           TELEMETRY_PORT, CMD_UDP_PORT);
    wifi_up = true;                       // the dashboard task may send now

    uint32_t seconds = 0;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) != CYW43_LINK_UP) {
            wifi_up = false;
            printf("Wi-Fi link lost, reconnecting...\n");
            if (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD,
                                                   CYW43_AUTH_WPA2_AES_PSK, 30000) == 0) {
                print_wifi_status("Reconnected");
                wifi_up = true;
            }
        } else if (++seconds % 5 == 0) {
            print_wifi_status("Wi-Fi up");   // every 5 s, so the IP shows even if the
        }                                     // serial monitor was opened late
    }
}

/* ===========================================================================
 * Dashboard task (core 0): sends to the PC dashboard over UDP port 5001
 *   - the Zumo telemetry (position, speed, waypoint, mode) every 200 ms
 *   - every new strip measurement from the Zumo (3 copies, 100 ms apart)
 *   - a heartbeat every second, so the PC can see the Pico is alive
 * Tones and command ACKs are sent right away by the CAN task (dash_printf).
 * ========================================================================= */
#define DASH_TASK_PRIORITY   (tskIDLE_PRIORITY + 1)
#define DASH_TASK_STACK      1024                     // words (4 KB)
#define DASH_POLL_MS         50                       // how often telemetry is checked

// Sends one JSON line to the dashboard: straight to it once it said hello
// (unicast), otherwise to DASH_UDP_HOST or to everyone (broadcast).
static void dash_send(struct udp_pcb *pcb, const char *json) {
    size_t len = strlen(json);
    cyw43_arch_lwip_begin();                          // lwIP runs in its own task
    ip_addr_t dst;
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (dash_addr_known && now - dash_addr_ms < DASH_ADDR_TIMEOUT_MS) {
        ip_addr_copy(dst, dash_addr);
    } else if (DASH_UDP_HOST[0] == '\0' || !ipaddr_aton(DASH_UDP_HOST, &dst)) {
        ip_addr_copy(dst, *IP_ADDR_BROADCAST);        // 255.255.255.255
    }
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, (u16_t)len, PBUF_RAM);
    if (p != NULL) {
        memcpy(p->payload, json, len);
        udp_sendto(pcb, p, &dst, DASH_UDP_PORT);
        pbuf_free(p);
    }
    cyw43_arch_lwip_end();
}

// printf-style dash_send, usable from any task (does nothing before Wi-Fi is up).
static void dash_printf(const char *fmt, ...) {
    if (!wifi_up || dash_pcb == NULL) return;
    char json[192];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(json, sizeof json, fmt, ap);
    va_end(ap);
    dash_send(dash_pcb, json);
}

static int16_t be_i16(const uint8_t *d) {
    return (int16_t)((d[0] << 8) | d[1]);
}

// One Zumo telemetry pair -> {"type":"zumo",...} (raw integers, see 0x203/0x204).
static void dash_send_telemetry(struct udp_pcb *pcb, const zumo_telem_t *z) {
    char json[224];
    snprintf(json, sizeof json,
             "{" DEV_FIELD "\"type\":\"zumo\",\"x_mm\":%d,\"y_mm\":%d,\"hdg10\":%d,\"wp\":%u,\"mode\":%u,"
             "\"v\":%u,\"run_ds\":%u,\"last\":%u,\"reached\":%u,\"route\":%u,\"flags\":%u}\n",
             be_i16(&z->pose[0]), be_i16(&z->pose[2]), be_i16(&z->pose[4]),
             z->pose[6], z->pose[7],
             (unsigned)((z->state[0] << 8) | z->state[1]),
             (unsigned)((z->state[2] << 8) | z->state[3]),
             z->state[4], z->state[5], z->state[6], z->state[7]);
    dash_send(pcb, json);
}

/* RTOS health, printed every RTOS_REPORT_S: free stack of every task (words, the
 * lowest it ever got) and free heap (now / lowest ever). */
#define RTOS_REPORT_S          10
#define RTOS_LOW_STACK_WORDS   64
static void rtos_report(void) {
    TaskStatus_t st[16];
    UBaseType_t n = uxTaskGetSystemState(st, 16, NULL);
    char text[200];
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

static void dash_task(void *params) {
    (void)params;
    while (!wifi_up) {                                // wait for the network
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    cyw43_arch_lwip_begin();
    struct udp_pcb *pcb = udp_new();
    cyw43_arch_lwip_end();
    dash_pcb = pcb;                                   // dash_printf() may use it now
    printf("Dashboard: sending to %s:%d (UDP) until the dashboard says hello\n",
           DASH_UDP_HOST[0] ? DASH_UDP_HOST : "255.255.255.255 (broadcast)", DASH_UDP_PORT);

    char json[256];
    TickType_t next_heartbeat = xTaskGetTickCount();
    while (true) {
        // Zumo telemetry: forward the newest one (the Zumo sends 5 per second).
        zumo_telem_t z;
        if (xQueueReceive(telem_mailbox, &z, 0) == pdTRUE && wifi_up) {
            dash_send_telemetry(pcb, &z);
        }

        // Strip measurement progress (the Zumo sends 10 per second while measuring).
        strip_live_t lv;
        if (xQueueReceive(strip_live_mailbox, &lv, 0) == pdTRUE && wifi_up) {
            snprintf(json, sizeof json,
                     "{" DEV_FIELD "\"type\":\"strip_live\",\"seq\":%u,\"phase\":%u,"
                     "\"distance_01mm\":%u,\"elapsed_ms\":%u,\"mask\":%u,\"side\":%u}\n",
                     lv.seq, lv.phase, lv.distance_01mm, lv.elapsed_ms, lv.mask, lv.side);
            dash_send(pcb, json);
        }

        // Wait for a strip measurement, up to DASH_POLL_MS.
        strip_msg_t m;
        if (xQueueReceive(strip_queue, &m, pdMS_TO_TICKS(DASH_POLL_MS)) == pdTRUE && wifi_up) {
            snprintf(json, sizeof json,
                     "{" DEV_FIELD "\"type\":\"strip\",\"seq\":%u,\"status\":%u,\"distance_01mm\":%u,"
                     "\"duration_ms\":%u,\"exit_mask\":%u,\"sides\":%u}\n",
                     m.seq, m.status, m.distance_01mm, m.duration_ms, m.exit_mask, m.sides);
            for (int i = 0; i < DASH_STRIP_REPEATS; i++) {
                dash_send(pcb, json);
                vTaskDelay(pdMS_TO_TICKS(DASH_REPEAT_MS));
            }
            printf("Dashboard: strip seq=%u sent\n", m.seq);
        }

        if ((int32_t)(xTaskGetTickCount() - next_heartbeat) >= 0) {
            next_heartbeat = xTaskGetTickCount() + pdMS_TO_TICKS(DASH_HEARTBEAT_MS);
            if (!wifi_up) continue;
            char ip[16];
            int32_t rssi = 0;
            cyw43_arch_lwip_begin();
            ip4addr_ntoa_r(netif_ip4_addr(&cyw43_state.netif[CYW43_ITF_STA]), ip, sizeof ip);
            cyw43_arch_lwip_end();
            cyw43_wifi_get_rssi(&cyw43_state, &rssi);
            // Camera feed in the last second: packets, packets with our marker, longest
            // gap (including the time since the last packet, if none came since).
            uint32_t now_ms = to_ms_since_boot(get_absolute_time());
            uint32_t pkts = cam_pkts, seen = cam_seen, gap = cam_gap_max_ms;
            if (cam_last_ms != 0 && now_ms - cam_last_ms > gap) gap = now_ms - cam_last_ms;
            if (cam_last_ms == 0) gap = 0;               // camera not heard yet
            cam_pkts = cam_seen = cam_gap_max_ms = 0;
            snprintf(json, sizeof json,
                     "{" DEV_FIELD "\"type\":\"heartbeat\",\"ip\":\"%s\",\"rssi\":%ld,\"can_ok\":%d,"
                     "\"zumo\":%lu,\"strips\":%lu,\"last_seq\":%d,\"uptime_s\":%lu,"
                     "\"cam\":%lu,\"cam_seen\":%lu,\"cam_gap\":%lu,"
                     "\"tec\":%u,\"rec\":%u,\"eflg\":%u,\"ovr\":%lu}\n",
                     ip, (long)rssi, can_ok ? 1 : 0, (unsigned long)zumo_rx,
                     (unsigned long)strips_rx, last_strip_seq, (unsigned long)(now_ms / 1000),
                     (unsigned long)pkts, (unsigned long)seen, (unsigned long)gap,
                     can_tec, can_rec, can_eflg_acc, (unsigned long)can_ovr);
            can_eflg_acc = 0;
            dash_send(pcb, json);
            static int report_s = 0;
            if (++report_s >= RTOS_REPORT_S) {
                report_s = 0;
                rtos_report();
            }
            if (gap > 400) {
                printf("CAMERA: %lu packets in the last second (%lu with marker %d), "
                       "longest gap %lu ms\n", (unsigned long)pkts, (unsigned long)seen,
                       ZUMO_MARKER_ID, (unsigned long)gap);
            }
        }
    }
}

/* ===========================================================================
 * Main: start USB serial, create the mailbox and the tasks, start FreeRTOS
 * ========================================================================= */
int main(void) {
    stdio_init_all();

    lp_mailbox = xQueueCreate(1, sizeof(lp_data_t));
    strip_queue = xQueueCreate(4, sizeof(strip_msg_t));
    telem_mailbox = xQueueCreate(1, sizeof(zumo_telem_t));
    cmd_queue = xQueueCreate(4, sizeof(dash_cmd_t));
    strip_live_mailbox = xQueueCreate(1, sizeof(strip_live_t));

    // Core 1: microphone (created already pinned, see tone_detector.c).
    tone_detector_start(TONE_TASK_PRIORITY);

    // Core 0: CAN, Wi-Fi and the dashboard sender.
    BaseType_t ok = xTaskCreateAffinitySet(can_task, "can", CAN_TASK_STACK, NULL,
                                           CAN_TASK_PRIORITY, CORE0, NULL);
    ok &= xTaskCreateAffinitySet(wifi_task, "wifi", WIFI_TASK_STACK, NULL,
                                 WIFI_TASK_PRIORITY, CORE0, NULL);
    ok &= xTaskCreateAffinitySet(dash_task, "dash", DASH_TASK_STACK, NULL,
                                 DASH_TASK_PRIORITY, CORE0, NULL);
    if (ok != pdPASS) {
        printf("Could not create the tasks\n");
    }

    vTaskStartScheduler();   // never returns while FreeRTOS runs

    while (true) {           // only reached if the scheduler could not start
        tight_loop_contents();
    }
}
