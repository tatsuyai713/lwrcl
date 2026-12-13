# Fixed VGA IPC including allocation and filling

Counts are totals across 5 runs. Other values are medians of trial statistics.
Latency in µs covers received samples. Brackets show the range of trial p50s.
Memory in MiB includes both endpoints. See the [protocol](../../README.md).

## ipc / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| fixed-c | middleware | 394.4 | 1005.3 [593.4–1520.6] | 1745.7 | 2187.9 | 30.00 | 600 / 600 | 0 | 0 | 0 | 4.35 | 11.4 | 23.9 | 708.5 |
| native-fixed | shm | 134.8 | 421.4 [249.7–558.8] | 588.6 | 828.8 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.86 | 2.5 | 10.2 | 87.6 |
| native-loan | shm | 130.1 | 371.1 [301.4–545.1] | 706.6 | 974.2 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.68 | 2.2 | 9.9 | 87.2 |

## Observed files

| Mode | Direct dependencies | Loaded DSOs | Executable KiB | Stripped KiB | Total MiB | Stripped total MiB |
|---|---:|---:|---:|---:|---:|---:|
| fixed-c | 8 | 15 | 391.4 | 262.4 | 17.08 | 16.03 |
| native-fixed | 6 | 11 | 180.2 | 130.3 | 7.30 | 7.05 |
| native-loan | 6 | 11 | 174.6 | 126.3 | 7.30 | 7.04 |

## Wrapper, RMW and transport libraries

Selected libraries in KiB, already counted in the totals above. Static code is included in the ELF that contains it.

| Mode | File | As built | Stripped |
|---|---|---:|---:|
| fixed-c | `libddsc.so.11.1.0` | 1927.7 | 1713.0 |
| fixed-c | `libddscxx.so.11.1.0` | 1598.0 | 1197.3 |
| fixed-c | `liblwrcl.so` | 642.1 | 482.3 |
| fixed-c | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| native-fixed | `liblwrcl_native.so` | 470.7 | 373.0 |
| native-fixed | `libyaml-cpp.so.0.8.0` | 286.8 | 286.8 |
| native-loan | `liblwrcl_native.so` | 470.7 | 373.0 |
| native-loan | `libyaml-cpp.so.0.8.0` | 286.8 | 286.8 |
