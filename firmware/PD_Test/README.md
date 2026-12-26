# PD Test — ko_dich_test_PD (TEST03)

Firmware ID: `V1_T03_100Hz`.

Closed-loop track testing without automatic avoidance or finish-line stopping. Includes ultrasonic safety stop at the configured 7 cm threshold, short-gap command holding and line recovery. Any valid line detection returns control to PD without waiting for an inner sensor.

## Setup / Cài đặt

1. Open this project directory in VS Code with PlatformIO (ESP32 Arduino framework).
2. Copy `include/secrets.example.h` to `include/secrets.h` and set your local Wi-Fi credentials. The real header is ignored by Git.
3. Set `TELEPLOT_IP` in your local `src/main.cpp` to the receiving computer's LAN IP. The author's original private LAN IP is retained in the published source. UDP ports: Teleplot 47269, CSV logger 47270.
4. Run `pio run` to build and `pio run -t upload` to flash from this project directory. Serial monitor: 115200 baud.
5. Verify supply rails, sensor logic and motor directions with wheels lifted before track testing. Check HC-SR04 Echo level shifting.

Original source and PlatformIO configuration are preserved (text line endings may be normalized). No new build or hardware test was performed during upload.

## Baseline control settings

| Parameter | Value |
| --- | ---: |
| Kp | 20 |
| Kd (sample-difference form) | 145 |
| Nominal PD period | 10 ms |
| Nominal PD rate | 100 Hz |
| Derivative filter | 0.82 previous + 0.18 difference |
| Base / curve PWM | 132 / 112 |
| Max PWM | 185 |
| Minimum PWM | 85 |
| Right motor trim | 0.94 |
| Teleplot task period | 25 ms (nominal 40 Hz) |

The time-normalized derivative option is disabled in this baseline. Ring buffer overflow overwrites older samples and UDP may lose packets. Use sample IDs and dt_us to evaluate log completeness and actual timing.
