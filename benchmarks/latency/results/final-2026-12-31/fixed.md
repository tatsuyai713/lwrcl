# Fixed VGA IPC including allocation and filling

Counts are totals across 5 runs. Other values are medians of trial statistics.
Latency in µs covers received samples. Brackets show the range of trial p50s.
Memory in MiB includes both endpoints. See the [protocol](../../README.md).

## ipc / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| fixed-c | middleware | 252.8 | 974.1 [890.3–1681.0] | 1154.4 | 1379.2 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.95 | 11.6 | 25.1 | 710.3 |
| native-fixed | shm | 89.9 | 261.2 [248.4–262.1] | 328.5 | 397.3 | 30.00 | 600 / 600 | 0 | 0 | 0 | 2.82 | 3.0 | 11.4 | 161.1 |
| native-loan | shm | 74.8 | 241.3 [201.7–262.8] | 303.5 | 366.5 | 30.00 | 600 / 600 | 0 | 0 | 0 | 2.74 | 2.7 | 11.2 | 160.8 |

## Transmit schedule

Delay runs from the scheduled slot start to publish, including preparation. Miss counts show where the sender observed the expired slot.

| Mode | Scope | Payload | Delay p99 (µs) | Busy | Wake | Prepare | Unknown |
|---|---|---|---:|---:|---:|---:|---:|
| fixed-c | ipc | image | 214.2 | 0 | 0 | 0 | 0 |
| native-fixed | ipc | image | 223.6 | 0 | 0 | 0 | 0 |
| native-loan | ipc | image | 219.6 | 0 | 0 | 0 | 0 |

## Observed files

| Mode | Direct dependencies | Loaded DSOs | Executable KiB | Stripped KiB | Total MiB | Stripped total MiB |
|---|---:|---:|---:|---:|---:|---:|
| fixed-c | 10 | 16 | 453.6 | 302.4 | 18.66 | 16.93 |
| native-fixed | 8 | 12 | 285.5 | 206.4 | 8.08 | 7.58 |
| native-loan | 8 | 12 | 283.6 | 206.4 | 8.08 | 7.58 |

## Wrapper, RMW and transport libraries

Selected libraries in KiB, already counted in the totals above. Static code is included in the ELF that contains it.

| Mode | File | As built | Stripped |
|---|---|---:|---:|
| fixed-c | `libddsc.so.11.1.0` | 1927.7 | 1713.0 |
| fixed-c | `libddscxx.so.11.1.0` | 1598.0 | 1197.3 |
| fixed-c | `liblwrcl.so` | 2071.8 | 1266.1 |
| fixed-c | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| native-fixed | `liblwrcl_native.so` | 700.6 | 477.1 |
| native-fixed | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| native-loan | `liblwrcl_native.so` | 700.6 | 477.1 |
| native-loan | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
