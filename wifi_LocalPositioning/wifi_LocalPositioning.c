#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "mcp2515.h"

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

typedef struct {
    float x;      // m
    float y;      // m
    float angle;  // deg
    bool  valid;
    bool  fresh;  // updated since the last CAN message
} lp_data_t;

static lp_data_t lp = {0};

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

// Called by lwIP when a UDP packet arrives. Parses the line and updates `lp`.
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
    	lp_data_t parsed = lp;
    	parsed.valid = parse_lp_line(line, &parsed);
    	parsed.fresh = true;
    	lp = parsed;
	}
}

// Sends the current `lp` data over CAN.
static void send_lp_can_message(void) {
    int16_t x_mm  = (int16_t)(lp.x * 1000.0f);
    int16_t y_mm  = (int16_t)(lp.y * 1000.0f);
    int16_t ang10 = (int16_t)(lp.angle * 10.0f);

    can_frame_t frame = {
        .id = LP_CAN_ID,
        .dlc = LP_CAN_DLC,
        .data = {
            (uint8_t)(x_mm >> 8),  (uint8_t)x_mm,
            (uint8_t)(y_mm >> 8),  (uint8_t)y_mm,
            (uint8_t)(ang10 >> 8), (uint8_t)ang10,
            ZUMO_MARKER_ID,
            lp.valid ? 1 : 0
        }
    };

    if (mcp2515_send_message(&frame)) {
        printf("TX  ID=0x%03X DLC=%d Data=", (unsigned)frame.id, frame.dlc);
        for (int i = 0; i < frame.dlc; i++) printf("%02X ", frame.data[i]);
        printf("| x=%d mm y=%d mm angle=%.1f valid=%d\n",
               x_mm, y_mm, ang10 / 10.0f, lp.valid);
    } else {
        printf("TX  failed (no ACK: is the Zumo on the bus?)\n");
    }
    lp.fresh = false;
}


int main(void) {
	stdio_init_all();
	sleep_ms(3000); // give the USB serial connection time to enumerate
	printf("\n--- Pico 2 W: LPdata over Wi-Fi -> CAN ---\n");

	mcp2515_init();
	if (!mcp2515_set_bitrate_500kbps_8mhz() || !mcp2515_set_mode(MCP2515_MODE_NORMAL)) {
    	printf("MCP2515 not responding. Check wiring.\n");
	} else {
    	printf("MCP2515 ready (500 kbps, normal mode)\n");
	}

	if (cyw43_arch_init()) {
    	printf("Wi-Fi init failed\n");
    	return -1;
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
	struct udp_pcb *pcb = udp_new();
	udp_bind(pcb, IP_ADDR_ANY, TELEMETRY_PORT);
	udp_recv(pcb, on_udp_packet, NULL);

	absolute_time_t next_send = make_timeout_time_ms(CAN_PERIOD_MS);
	while (true) {
    	cyw43_arch_poll();
    	if (time_reached(next_send)) {
        	// Only forward positions we actually received; stale data
        	// would make the Zumo think it is still short of the goal.
        	if (lp.fresh) {
            	send_lp_can_message();
        	}
        	next_send = make_timeout_time_ms(CAN_PERIOD_MS);
    	}
    	cyw43_arch_wait_for_work_until(make_timeout_time_ms(1));
	}
}
