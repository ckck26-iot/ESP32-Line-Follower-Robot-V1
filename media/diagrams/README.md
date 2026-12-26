# Technical diagrams

System architecture, PD control, FSM and mechanical dimension illustrations. Assets pending upload. Distinguish measured dimensions from conceptual drawings.

## Project banner

![Robot V1 project banner](robot_v1_banner.png)

AI-assisted project illustration based on prototype photos; not a verified wiring diagram or original photograph. See [original photographs](../images/).

## Selected figures — prepared, pending binary upload

Extracted from the final Word report (2026-12-26); original figure numbering below.

| Filename | Source figure | Scope |
| --- | --- | --- |
| `system_architecture.png` | 3 | Functional block diagram |
| `mechanical_geometry.png` | 6a | Geometry and coordinate system, not to scale |
| `measured_specifications.png` | 6d | Measured values and separately derived estimates |
| `power_distribution.png` | 7 | Functional power branches, common GND |
| `gpio_interfaces.png` | 11 | Functional interfaces checked against firmware GPIO |
| `line_sensor_weights.png` | 13 | Five digital inputs, weighted error |
| `pd_control_loop.png` | 15b | PD line-feedback loop, not wheel-speed feedback |
| `dual_core_telemetry.png` | 16 | Ring buffer, OLED and UDP tasks |
| `full_mission_flow.png` | 17 | Simplified mission and merge logic |

The older five-block wiring image (report Fig. 11b / slide 8) is intentionally excluded: it contains GPIO and peripheral inconsistencies. Use [source-derived pin mapping](../../hardware/PIN_MAPPING.md) and verify physical connections. No construction-ready schematic or ERC validation is claimed.
