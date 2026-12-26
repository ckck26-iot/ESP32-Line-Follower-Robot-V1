# ESP32 Line Follower Robot V1

<p align="center">
  <img src="media/diagrams/robot_v1_banner.png" alt="Robot V1 project banner — ESP32 autonomous line follower" width="100%">
</p>

*Project banner: AI-assisted illustration based on the actual prototype. Original photographs and measured specifications are provided below.*

**Autonomous line following · PD control · Obstacle avoidance · T-junction merging · Real-time telemetry**

Robot V1 is an educational embedded systems and mobile robotics project developed at Cao Thang Technical College (CKC), Vietnam.

Robot V1 là mô hình xe tự hành dò line, tránh vật cản và nhập làn chữ T, kết hợp điều khiển nhúng với thu thập và phân tích dữ liệu thực nghiệm.

<p align="center">
  <img src="media/images/robot_v1_side_view.webp" alt="Robot V1 — actual side view of the two-tier chassis" width="850">
</p>

<p align="center"><em>Robot V1 — actual prototype / Mô hình thực tế</em></p>

## Features / Chức năng

- Five HW-511 digital reflectance sensors for line detection.
- PD steering control with a nominal 100 Hz sampling rate in TEST03.
- HC-SR04 ultrasonic sensing with an SG90 scanning servo.
- Finite state machine (FSM) for obstacle avoidance, line recovery and finish-line detection.
- `needMerge` state flag to distinguish T-junction merging from the finish line.
- OLED status display, buzzer and Wi-Fi telemetry.
- Teleplot visualization and CSV logging for offline analysis.

## Hardware / Phần cứng

| Component | Configuration |
| --- | --- |
| Microcontroller | ESP32 DevKit V1 |
| Line sensors | 5 × HW-511 (TCRT5000-based) |
| Distance sensor | HC-SR04 |
| Servo | SG90 |
| Motor driver | L298N dual H-bridge |
| Drive motors | 2 × TT geared DC motors |
| Display | SSD1306 I2C OLED |
| Power | 3S 18650 battery, two buck regulator branches |
| Chassis | Two-tier aluminum chassis, two driven wheels and rear caster |

## Hardware design & fabrication / Thiết kế và chế tạo phần cứng

Robot V1 uses two hand-soldered perfboard assemblies to integrate the power and control electronics.

Robot V1 sử dụng hai bo đục lỗ được hàn thủ công để tích hợp khối nguồn và khối điều khiển, thay vì chỉ kết nối các module bằng dây rời.

| Power board / Bo nguồn | ESP32 control board / Bo điều khiển |
| --- | --- |
| <img src="hardware/boards/power_board.png" alt="Power board" width="300"> | <img src="hardware/boards/esp32_control_board.png" alt="ESP32 control board" width="300"> |
| LM2596 buck module, filter capacitors, switch, indicator LED and screw terminals. | ESP32 DevKit V1, buzzer, passive components and peripheral connectors. |

[Board documentation / Chi tiết hai bo mạch](hardware/boards/README.md) · [BOM](hardware/BOM.md) · [Measurements](hardware/MEASUREMENTS.md)

## Measured specifications / Thông số thực tế

| Parameter | Value |
| --- | ---: |
| Total mass | 812 g |
| Three battery cells | 135 g |
| Wheel diameter | 65.6 mm |
| Drive wheel center spacing | 126.7 mm |
| Overall length × width × height | 283.9 × 151.6 × 106.1 mm |
| Line sensor height | 6.5 mm |
| Black line width | 32.8 mm |
| Battery voltage | 12.3 V |
| Logic supply buck output | 5.011 V |
| Motor supply buck output | 8.11 V |
| ESP32 3.3 V rail | 3.28 V |
| Sensor HIGH / LOW | 3.205 V / 0.145 V |

## System architecture / Kiến trúc hệ thống

```mermaid
flowchart TD
    A["5 × HW-511"] --> C["ESP32: PD + FSM"]
    B["HC-SR04"] --> C
    C --> D["L298N"]
    D --> E["Left TT motor"]
    D --> F["Right TT motor"]
    C --> G["SG90 / OLED / Buzzer"]
    C --> H["Wi-Fi telemetry"]
    H --> I["Teleplot / CSV logger"]
```

## Firmware / Phần mềm nhúng

Both original firmware configurations are now available:

- **[PD Test — TEST03](firmware/PD_Test/):** closed-loop line following without automatic obstacle avoidance or finish-line stopping.
- **[Full Mission](firmware/Full_Mission/):** line following, obstacle avoidance, T-junction merging and finish-line stopping.

Development environment: C/C++, Arduino framework and PlatformIO.

### Build and operation / Biên dịch và vận hành

Each project includes the original C++ source and PlatformIO configuration, plus a safe example Wi-Fi header.

1. Open the appropriate firmware project folder in VS Code with PlatformIO.
2. Copy `include/secrets.example.h` to `include/secrets.h`, set your local Wi-Fi credentials, review the [GPIO mapping](hardware/PIN_MAPPING.md), and set `TELEPLOT_IP` to your receiving computer's LAN IP.
3. Build using `pio run` and upload using `pio run -t upload` from the corresponding project directory.
4. Verify sensors and motor direction with the wheels safely lifted before testing on the track.
5. Use the PD test configuration for controlled experiments and the full mission configuration for obstacle avoidance and finish-line demonstrations.

Source uploaded without algorithm changes. No new build or hardware test was performed during upload. Ring buffer overflow and UDP loss remain possible.

## Experimental results / Kết quả thực nghiệm

Three 1 m straight-line runs were recorded:

| Run | Time | Average speed |
| --- | ---: | ---: |
| 1 | 2.11 s | 0.474 m/s |
| 2 | 2.31 s | 0.433 m/s |
| 3 | 2.36 s | 0.424 m/s |

Aggregate speed: 3 m / 6.78 s ≈ **0.4425 m/s**.

Estimated wheel speed assuming no slip: approximately 129 RPM. This is a calculated value, not an encoder measurement.

TEST03 uses a nominal control period of 10 ms (100 Hz). Comparisons with 50 Hz and 200 Hz are theoretical until additional experiments are conducted.

## Documentation and media / Tài liệu và minh họa

The original photographs are available in [media/images](media/images/). Both firmware projects are available. All 20 selected technical figures and one user-uploaded demonstration MP4 are available; the full report and presentation remain offline. The historical and TEST03 CSV logs and two original legacy Python loggers are available. TEST01/TEST02 CSV files, a verified current-format logger and physical wiring verification remain pending.

## Engineering evidence / Minh chứng kỹ thuật

- [Technical diagrams and control architecture](media/diagrams/)
- [Test tracks](experiments/tracks/)
- [Experimental evidence and TEST03 timing](experiments/)
- [Hardware fabrication and HW-511 logic-level troubleshooting](hardware/boards/)
- [Final mission demo evidence](media/demo/)
- [Selected documentation policy](docs/)

Selected figures were extracted from the final report and presentation. Original full DOCX/PPTX remain private and are not uploaded. All selected image paths were confirmed in the repository. See the individual galleries for the remaining figures. Functional diagrams are not verified electrical schematics.

### System and control / Hệ thống và điều khiển

<p align="center"><img src="media/diagrams/system_architecture.png" alt="Robot V1 functional architecture" width="800"></p>

<p align="center"><img src="media/diagrams/dual_core_telemetry.png" alt="Dual-core control and telemetry architecture" width="800"></p>

<p align="center"><img src="media/diagrams/pd_control_loop.png" alt="PD line-feedback control loop" width="800"></p>

[View all nine technical diagrams](media/diagrams/)

### Test tracks / Hai sa bàn

| PD test – closed loop | Full Mission – obstacle and finish |
| --- | --- |
| <img src="experiments/tracks/closed_loop.jpg" width="330" alt="Closed-loop test track"> | <img src="experiments/tracks/full_mission.jpg" width="330" alt="Full mission test track"> |

### TEST03 evidence / Kết quả TEST03

<p align="center"><img src="experiments/plots/test03_dt_histogram.png" alt="TEST03 received sampling interval histogram" width="800"></p>

<p align="center"><img src="experiments/plots/test03_seven_channels.png" alt="TEST03 seven-channel experiment plot" width="800"></p>

Verified from the recovered TEST03 CSV: 18,644 received records; 53 missing IDs (0.2835% of expected IDs); mean dt_us approximately 10,000 us. The extracted plots themselves have not been regenerated. [All plots and data limitations](experiments/plots/).

### Reproducible data / Dữ liệu thực nghiệm gốc

| Dataset | Records | Source |
| --- | ---: | --- |
| Historical log | 6,311 | [CSV (15 columns)](experiments/historical/log_chay_xe.csv) |
| TEST01 | 12,535 (report only) | Original CSV not yet recovered |
| TEST02 | 18,990 (report only) | Original CSV not yet recovered |
| TEST03 | 18,644 | [CSV (18 columns)](experiments/TEST03/log_20261217_215608.csv) |

[Python logging tools and compatibility notes](tools/). The recovered scripts use a legacy 15-column format, not the current firmware's 18-column protocol.

### Video demonstration / Video thực tế

[Watch Robot V1 – demo_xe_v1.mp4](media/demo/demo_xe_v1.mp4)

[![Final mission frame montage extracted from the report](media/demo/final_demo_frames.jpg)](media/demo/)

The MP4 is a separate author-uploaded running demonstration. The frame montage comes from the final report; correspondence between the two has not been verified. See [demo details](media/demo/).

## Repository layout / Cấu trúc dự án

| Folder | Contents |
| --- | --- |
| [firmware/PD_Test](firmware/PD_Test/) | Original PlatformIO PD test project |
| [firmware/Full_Mission](firmware/Full_Mission/) | Original full mission project |
| [hardware](hardware/) | BOM, measured specifications, hand-soldered boards, wiring and pin mapping |
| [docs](docs/) | Selected engineering documentation; full report and presentation retained offline |
| [media/images](media/images/) | Original robot photos and development history |
| [media/diagrams](media/diagrams/) | Technical diagrams and project banner |
| [media/demo](media/demo/) | Final mission demonstration |
| [experiments](experiments/) | Original CSV logs and plots |
| [tools](tools/) | Original recording and analysis scripts |

See [UPLOAD_CHECKLIST.md](UPLOAD_CHECKLIST.md) for the asset inventory and publication checklist.

## Hardware development / Quá trình phát triển

The early V1 prototype used the older chassis configuration and an LCD display. The final V1 uses the ESP32 configuration, two TT drive motors, five HW-511 line sensors, and an OLED display. Keep photos of the early prototype separate from the final build.

| Final V1 — front view | Final V1 — low-light view |
| --- | --- |
| <img src="media/images/robot_v1_front_view.webp" alt="Front view with ultrasonic sensor and OLED" width="300"> | <img src="media/images/robot_v1_dark_demo.webp" alt="Robot operating in low light" width="300"> |

<details>
<summary>Early prototype / Phiên bản V1 cũ (LCD)</summary>

<img src="media/images/robot_v1_early_prototype.webp" alt="Earlier V1 prototype with LCD" width="350">

</details>

[View the original photographs / Xem ảnh gốc](media/images/).

## Project status

Physical prototype and technical documentation completed. Repository assets are being organized. No license has been selected yet.
