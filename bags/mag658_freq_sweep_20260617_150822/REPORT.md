# MAG658 Frequency Sweep Report

Campaign: `mag658_freq_sweep_20260617_150822`

Configuration:
- Node: `mag658_coms_analysis`
- Baudrate: `115200`
- `scan_data_type`: `3`
- `scan_average_count`: `1`
- `scan_start_delay`: `100 ms`
- Failure criteria: packet/serial errors, `max_gap_ms > 3 * scan_time_delay`, or `mean_frequency_hz < 80% expected`

## Summary

| Test | Delay | Expected | Mean | Loss | Lost | Checksum | Framing | Max gap | Result |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| T01 | 1000 ms | 1.000 Hz | 0.982 Hz | 0.00000% | 0 | 0 | 0 | 1024.324 ms | PASS |
| T02 | 500 ms | 2.000 Hz | 1.923 Hz | 0.00000% | 0 | 0 | 0 | 528.370 ms | PASS |
| T03 | 200 ms | 5.000 Hz | 4.568 Hz | 0.00000% | 0 | 0 | 0 | 224.878 ms | PASS |
| T04 | 100 ms | 10.000 Hz | 8.359 Hz | 0.00000% | 0 | 0 | 0 | 129.381 ms | PASS |
| T05 | 50 ms | 20.000 Hz | 14.299 Hz | 0.00000% | 0 | 0 | 0 | 81.018 ms | FAIL |
| T05 repeat | 50 ms | 20.000 Hz | 14.298 Hz | 0.00000% | 0 | 0 | 0 | 80.859 ms | FAIL |
| Confirm stable | 100 ms | 10.000 Hz | 8.359 Hz | 0.00000% | 0 | 0 | 0 | 128.802 ms | PASS |
| Confirm unstable | 50 ms | 20.000 Hz | 14.299 Hz | 0.00000% | 0 | 0 | 0 | 81.051 ms | FAIL |

## Conclusion

Communication quality stayed clean throughout the campaign: no lost packets, checksum errors, framing errors, duplicate packets, out-of-order packets, or raw queue drops were recorded.

The first confirmed failing point is `scan_time_delay=50 ms`. The failure is not packet corruption; it is that the sensor/driver combination does not achieve the requested 20 Hz with `scan_data_type=3` and `scan_average_count=1`. It stabilizes around 14.30 Hz instead.

The highest confirmed stable point in this campaign is `scan_time_delay=100 ms`, with an effective rate of about 8.36 Hz and clean communication over the 5 minute confirmation run.

## Artifacts

- Full CSV summary: `summary.csv`
- Full JSON summary: `summary.json`
- One rosbag directory per test point in this campaign folder
