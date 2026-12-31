# Fixed VGA IPC including allocation and filling

Counts are totals across 3 runs. Other values are medians of trial statistics.
Latency in µs covers received samples. Brackets show the range of trial p50s.
Memory in MiB includes both endpoints. See the [protocol](../../README.md).

## ipc / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| fixed-c | middleware | 232.1 | 1011.5 [974.1–1682.4] | 1119.2 | 1303.7 | 30.00 | 360 / 360 | 0 | 0 | 0 | 3.91 | 11.6 | 25.1 | 710.4 |
| native-fixed | shm | 74.5 | 271.8 [214.1–276.5] | 319.1 | 371.6 | 30.00 | 360 / 360 | 0 | 0 | 0 | 2.53 | 3.0 | 11.5 | 161.1 |
| native-loan | shm | 53.5 | 205.1 [139.4–232.3] | 307.8 | 376.4 | 30.00 | 360 / 360 | 0 | 0 | 0 | 2.30 | 2.7 | 11.1 | 160.8 |

## Transmit schedule

Delay runs from the scheduled slot start to publish, including preparation. Miss counts show where the sender observed the expired slot.

| Mode | Scope | Payload | Delay p99 (µs) | Busy | Wake | Prepare | Unknown |
|---|---|---|---:|---:|---:|---:|---:|
| fixed-c | ipc | image | 219.1 | 0 | 0 | 0 | 0 |
| native-fixed | ipc | image | 217.0 | 0 | 0 | 0 | 0 |
| native-loan | ipc | image | 227.1 | 0 | 0 | 0 | 0 |

## Observed files

| Mode | Direct dependencies | Loaded DSOs | Executable KiB | Stripped KiB | Total MiB | Stripped total MiB |
|---|---:|---:|---:|---:|---:|---:|
| fixed-c | 10 | 16 | 457.4 | 306.4 | 18.72 | 16.96 |
| native-fixed | 8 | 12 | 285.5 | 206.4 | 8.08 | 7.58 |
| native-loan | 8 | 12 | 283.6 | 206.4 | 8.08 | 7.58 |

## Wrapper, RMW and transport libraries

Selected libraries in KiB, already counted in the totals above. Static code is included in the ELF that contains it.

| Mode | File | As built | Stripped |
|---|---|---:|---:|
| fixed-c | `libddsc.so.11.1.0` | 1927.7 | 1713.0 |
| fixed-c | `libddscxx.so.11.1.0` | 1598.0 | 1197.3 |
| fixed-c | `liblwrcl.so` | 2126.5 | 1294.1 |
| fixed-c | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| native-fixed | `liblwrcl_native.so` | 700.6 | 477.1 |
| native-fixed | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| native-loan | `liblwrcl_native.so` | 700.6 | 477.1 |
| native-loan | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
