# Experiments

- TEST01, TEST02, TEST03: original CSV logs and run metadata.
- plots: Teleplot captures and analysis figures.

Keep raw logs unchanged. Record firmware version, nominal sampling frequency, units and run conditions when known. TEST03 was reported at nominal 100 Hz; 50 and 200 Hz comparisons are theoretical until measured. Do not infer actual timing or sample counts from nominal frequency alone.

The historical and TEST03 CSV files and two legacy loggers are available. TEST01/TEST02 raw files are not yet recovered.

## Reported experimental evidence

Source: final report, Chapter 6, Figures 21–27 and Table 21 (TEST03 statistics). Historical and TEST03 CSV files were recovered from earlier project uploads. TEST03 timing and sample ID statistics were independently recalculated from the recovered CSV. TEST01/TEST02 counts are reported only.

| Dataset | Received records |
| --- | ---: |
| [Historical log](historical/log_chay_xe.csv) | 6,311 |
| TEST01 | 12,535 |
| TEST02 | 18,990 |
| [TEST03](TEST03/log_20261217_215608.csv) | 18,644 |

The historical run used earlier controller settings. Its 2,294 DO_LINE records and reported RMS error 1.382 (sensor-weight units, not millimeters) must not be attributed to the final TEST03 firmware.

### TEST03 timing

| Metric | Verified from recovered CSV |
| --- | ---: |
| Received records | 18,644 |
| First / last sample ID | 2,679 / 21,375 |
| Expected IDs in range | 18,697 |
| Missing IDs / gaps | 53 / 12 |
| Missing-ID fraction (calculated) | 0.2835% |
| dt_us minimum / maximum | 9,983 / 10,017 us |
| Mean dt_us | Approximately 10,000 us |
| Standard deviation | 0.894 us |

CSV text was transferred with normalized line endings; row content and order were preserved. The received intervals are close to nominal 100 Hz. Missing IDs cannot be uniquely attributed to UDP, ring-buffer overwrite or receiver behavior. TEST01–03 are historical run identifiers, not a measured 50/100/200 Hz comparison. Do not treat reacquisition events as mission failures or infer actual motor speed from PWM. See the [uploaded plot gallery](plots/) and [test tracks](tracks/).
