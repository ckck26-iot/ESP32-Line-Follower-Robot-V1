# Technical diagrams

System architecture, PD control, FSM and mechanical dimension illustrations. Nine selected figures are available. Distinguish measured dimensions from conceptual drawings.

## Project banner

![Robot V1 project banner](robot_v1_banner.png)

AI-assisted project illustration based on prototype photos; not a verified wiring diagram or original photograph. See [original photographs](../images/).

## Selected figures — uploaded

Extracted from the final Word report (2026-12-26); original figure numbering below.

| Filename | Source figure | Scope |
| --- | --- | --- |
| [system_architecture.png](system_architecture.png) | 3 | Functional block diagram |
| [mechanical_geometry.png](mechanical_geometry.png) | 6a | Geometry and coordinate system, not to scale |
| [measured_specifications.png](measured_specifications.png) | 6d | Measured values and separately derived estimates |
| [power_distribution.png](power_distribution.png) | 7 | Functional power branches, common GND |
| [gpio_interfaces.png](gpio_interfaces.png) | 11 | Functional interfaces checked against firmware GPIO |
| [line_sensor_weights.png](line_sensor_weights.png) | 13 | Five digital inputs, weighted error |
| [pd_control_loop.png](pd_control_loop.png) | 15b | PD line-feedback loop, not wheel-speed feedback |
| [dual_core_telemetry.png](dual_core_telemetry.png) | 16 | Ring buffer, OLED and UDP tasks |
| [full_mission_flow.png](full_mission_flow.png) | 17 | Simplified mission and merge logic |

The older five-block wiring image (report Fig. 11b / slide 8) is intentionally excluded: it contains GPIO and peripheral inconsistencies. Use [source-derived pin mapping](../../hardware/PIN_MAPPING.md) and verify physical connections. No construction-ready schematic or ERC validation is claimed.

## Diagram gallery

### System architecture

<p align="center"><img src="system_architecture.png" alt="System architecture" width="800"></p>

### Mechanical geometry (not to scale)

<p align="center"><img src="mechanical_geometry.png" alt="Mechanical geometry (not to scale)" width="800"></p>

### Measured specifications and derived estimates

<p align="center"><img src="measured_specifications.png" alt="Measured specifications and derived estimates" width="800"></p>

### Functional power distribution

<p align="center"><img src="power_distribution.png" alt="Functional power distribution" width="800"></p>

### GPIO interfaces

<p align="center"><img src="gpio_interfaces.png" alt="GPIO interfaces" width="800"></p>

### Line sensor weights

<p align="center"><img src="line_sensor_weights.png" alt="Line sensor weights" width="800"></p>

### PD control loop

<p align="center"><img src="pd_control_loop.png" alt="PD control loop" width="800"></p>

### Dual-core telemetry

<p align="center"><img src="dual_core_telemetry.png" alt="Dual-core telemetry" width="800"></p>

### Full Mission flow

<p align="center"><img src="full_mission_flow.png" alt="Full Mission flow" width="800"></p>
