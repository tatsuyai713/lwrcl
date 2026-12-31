# Fixed VGA IPC including allocation and filling

Counts are totals across 5 runs. Other values are medians of trial statistics.
Latency in µs covers received samples. Brackets show the range of trial p50s.
Memory in MiB includes both endpoints. See the [protocol](../../README.md).

## ipc / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| fixed-c | middleware | 277.3 | 861.6 [578.9–1256.7] | 1115.6 | 1549.7 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.58 | 12.5 | 27.0 | 712.8 |
| native-fixed | shm | 126.7 | 441.6 [343.3–457.7] | 575.1 | 681.0 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.84 | 3.2 | 12.0 | 89.7 |
| native-loan | shm | 143.3 | 630.7 [558.1–647.2] | 789.8 | 984.8 | 30.00 | 600 / 600 | 0 | 0 | 0 | 2.40 | 2.9 | 11.7 | 89.4 |

## Transmit schedule

Delay runs from the scheduled slot start to publish, including preparation. Miss counts show where the sender observed the expired slot.

| Mode | Scope | Payload | Delay p99 (µs) | Busy | Wake | Prepare | Unknown |
|---|---|---|---:|---:|---:|---:|---:|
| fixed-c | ipc | image | 203.0 | 0 | 0 | 0 | 0 |
| native-fixed | ipc | image | 175.8 | 0 | 0 | 0 | 0 |
| native-loan | ipc | image | 781.4 | 0 | 0 | 0 | 0 |

## Observed files

| Mode | Direct dependencies | Loaded DSOs | Executable KiB | Stripped KiB | Total MiB | Stripped total MiB |
|---|---:|---:|---:|---:|---:|---:|
| fixed-c | 10 | 16 | 473.2 | 322.4 | 19.87 | 18.14 |
| native-fixed | 8 | 12 | 303.9 | 226.4 | 8.53 | 8.04 |
| native-loan | 8 | 12 | 302.1 | 226.4 | 8.53 | 8.04 |

## Wrapper, RMW and transport libraries

Selected libraries in KiB, already counted in the totals above. Static code is included in the ELF that contains it.

| Mode | File | As built | Stripped |
|---|---|---:|---:|
| fixed-c | `libddsc.so.11.1.0` | 1927.7 | 1713.0 |
| fixed-c | `libddscxx.so.11.1.0` | 1598.0 | 1197.3 |
| fixed-c | `liblwrcl.so` | 3288.2 | 2479.7 |
| fixed-c | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| native-fixed | `liblwrcl_native.so` | 1138.0 | 931.6 |
| native-fixed | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| native-loan | `liblwrcl_native.so` | 1138.0 | 931.6 |
| native-loan | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
