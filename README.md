# Zumo 2040 + Raspberry Pi Pico 2 W projects

Embedded C projects (Raspberry Pi Pico SDK) for a Pololu Zumo 2040 robot and a
Raspberry Pi Pico 2 W, built around camera-based local positioning, a CAN bus
link and audio signal processing.

| Project | Board | What it does |
|---|---|---|
| [`wifi_LocalPositioning`](wifi_LocalPositioning) | Pico 2 W + MCP2515 | Receives ArUco marker positions (JSON over Wi-Fi/UDP port 5000), keeps the Zumo's marker and forwards x, y and heading on the CAN bus every 100 ms. |
| [`ZumoCAN`](ZumoCAN) | Zumo 2040 + MCP2515 | Reads the position frames from CAN and follows a list of waypoints with Regulated Pure Pursuit (RPP): adaptive lookahead, curvature-based speed regulation, and rotation in place (with hysteresis) when the heading error is large. Runs as FreeRTOS tasks (CAN, control, logging) split across the two RP2040 cores. |
| [`DSP_microphone`](DSP_microphone) | Pico 2 W | Samples a microphone on GP26 with ADC + DMA at 16 kHz and detects a 1000 Hz or 1600 Hz tone using Goertzel and an FFT, with optional FIR / IIR filtering. Detection hit rate with and without injected noise is measured in [`tests/`](DSP_microphone/tests). |

## System overview

```
Camera + PC  --Wi-Fi/UDP-->  Pico 2 W  --CAN 500 kbps-->  Zumo 2040
(ArUco x, y, angle)          (wifi_LocalPositioning)      (ZumoCAN: RPP waypoint following)
```

CAN frame `0x200`, DLC 8, big-endian int16 values:

| Bytes | D0-D1 | D2-D3 | D4-D5 | D6 | D7 |
|---|---|---|---|---|---|
| Value | x [mm] | y [mm] | angle [0.1 deg] | marker id | valid |

## Wiring (MCP2515 modules, 8 MHz crystal, VCC 3.3 V)

| MCP2515 | Zumo 2040 | Pico 2 W |
|---|---|---|
| SO / MISO | GP0 | GP16 |
| CS | GP1 | GP17 |
| SCK | GP2 | GP18 |
| SI / MOSI | GP3 | GP19 |
| INT | GP28 | GP20 |

## Building

Each folder is a standalone Pico SDK project (SDK 2.x, e.g. via the Raspberry Pi
Pico VS Code extension). Clone with the Pololu library submodule:

```
git clone --recurse-submodules <this repo>
```

`wifi_LocalPositioning` needs your Wi-Fi credentials: copy
`wifi_LocalPositioning/wifi_credentials.example.h` to `wifi_credentials.h` and
fill it in (that file is git-ignored).

`ZumoCAN` uses the [Pololu Zumo 2040 library](https://github.com/pololu/zumo-2040-robot),
included as the `zumo-2040-robot` submodule.
