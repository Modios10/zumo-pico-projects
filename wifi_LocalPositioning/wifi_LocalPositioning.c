#include <stdio.h>
#include <stdlib.h>
#include <string.h>
/*
 * wifi_LocalPositioning.c - Pico 2 W: camera positions (Wi-Fi) + microphone
 * tones -> CAN bus -> Zumo. FreeRTOS SMP on both cores (same kernel and
 * configuration style as ZumoCAN):
 *
 *   core 1  "tone"  (highest prio)  mic -> filter -> Goertzel   (tone_detector.c)
 *   core 0  "can"                   owns the MCP2515: sends positions + tones
 *   core 0  "wifi"                  joins Wi-Fi, opens UDP port 5000, reconnects
 *   (SDK)   cyw43 + lwIP tasks      Wi-Fi driver; our UDP callback runs there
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

typedef struct {
    float x;      // m
    float y;      // m
    float angle;  // deg
    bool  valid;
} lp_data_t;

// Latest position from the camera: written by the UDP callback, taken by the
// CAN task. A position is sent once, so an empty mailbox means "nothing new".
static QueueHandle_t lp_mailbox;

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

    	printf("LP  %s\n", line);
    	static lp_data_t last = {0};        // keeps the last x/y when the marker is missing
    	last.valid = parse_lp_line(line, &last);
    	xQueueOverwrite(lp_mailbox, &last);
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
        next_repeat = make_timeout_time_ms(TONE_REPEAT_MS);
    } else if (sent != TONE_NONE) {
        if (now == sent) last_heard = get_absolute_time();
        if (absolute_time_diff_us(last_heard, get_absolute_time()) > TONE_RELEASE_MS * 1000) {
            // Tone gone for long enough: tell the Zumo once that it ended.
            printf("TONE %s ended\n", TONE_NAME[sent]);
            sent = TONE_NONE;
            send_tone_can_message(TONE_NONE, event, 0);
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

// CAN task (core 0): the ONLY task that uses the MCP2515, so the SPI bus needs
// no mutex. Every 10 ms: forward new tones; every 100 ms: forward a new position.
static void can_task(void *params) {
    (void)params;
    vTaskDelay(pdMS_TO_TICKS(3000));   // give the USB serial connection time to enumerate
    printf("\n--- Pico 2 W: LPdata over Wi-Fi -> CAN + microphone tone detection (FreeRTOS SMP) ---\n");

    mcp2515_init();
    if (!mcp2515_set_bitrate_500kbps_8mhz() || !mcp2515_set_mode(MCP2515_MODE_NORMAL)) {
        printf("MCP2515 not responding. Check wiring.\n");
    } else {
        printf("MCP2515 ready (500 kbps, normal mode)\n");
    }

    TickType_t last_wake = xTaskGetTickCount();
    TickType_t next_position = last_wake;
    while (true) {
        update_tone();

        if ((int32_t)(xTaskGetTickCount() - next_position) >= 0) {
            // Only forward positions we actually received; stale data
            // would make the Zumo think it is still short of the goal.
            lp_data_t pos;
            if (xQueueReceive(lp_mailbox, &pos, 0) == pdTRUE) {
                send_lp_can_message(&pos);
            }
            next_position += pdMS_TO_TICKS(CAN_PERIOD_MS);
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
    }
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

    while (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD,
                                              CYW43_AUTH_WPA2_AES_PSK, 30000) != 0) {
        printf("Wi-Fi connect failed, retrying...\n");
    }
    printf("Connected\n");

    // Equivalent of Arduino's WiFi.noLowPowerMode(): without this, the
    // radio buffers broadcast packets until periodic wake-ups instead of
    // receiving them promptly, causing multi-second delays.
    cyw43_wifi_pm(&cyw43_state, CYW43_NO_POWERSAVE_MODE);

    // lwIP runs in its own task: lock it while we call its API from here.
    cyw43_arch_lwip_begin();
    struct udp_pcb *pcb = udp_new();
    udp_bind(pcb, IP_ADDR_ANY, TELEMETRY_PORT);
    udp_recv(pcb, on_udp_packet, NULL);
    cyw43_arch_lwip_end();

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) != CYW43_LINK_UP) {
            printf("Wi-Fi link lost, reconnecting...\n");
            cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD,
                                               CYW43_AUTH_WPA2_AES_PSK, 30000);
        }
    }
}

/* ===========================================================================
 * Main: start USB serial, create the mailbox and the tasks, start FreeRTOS
 * ========================================================================= */
int main(void) {
    stdio_init_all();

    lp_mailbox = xQueueCreate(1, sizeof(lp_data_t));

    // Core 1: microphone (created already pinned, see tone_detector.c).
    tone_detector_start(TONE_TASK_PRIORITY);

    // Core 0: CAN and Wi-Fi.
    BaseType_t ok = xTaskCreateAffinitySet(can_task, "can", CAN_TASK_STACK, NULL,
                                           CAN_TASK_PRIORITY, CORE0, NULL);
    ok &= xTaskCreateAffinitySet(wifi_task, "wifi", WIFI_TASK_STACK, NULL,
                                 WIFI_TASK_PRIORITY, CORE0, NULL);
    if (ok != pdPASS) {
        printf("Could not create the tasks\n");
    }

    vTaskStartScheduler();   // never returns while FreeRTOS runs

    while (true) {           // only reached if the scheduler could not start
        tight_loop_contents();
    }
}
