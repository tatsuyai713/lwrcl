# Fixed VGA IPC including allocation and filling

Counts are totals across 5 runs. Other values are medians of trial statistics.
Latency in µs covers received samples. Brackets show the range of trial p50s.
Memory in MiB includes both endpoints. See the [protocol](../../README.md).

## ipc / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| fixed-c | middleware | 254.3 | 404.5 [298.3–763.1] | 1115.6 | 1302.3 | 30.00 | 600 / 600 | 0 | 0 | 0 | 2.59 | 12.8 | 26.5 | 712.4 |
| native-fixed | shm | 120.8 | 151.8 [140.1–517.7] | 189.2 | 345.9 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.62 | 3.3 | 11.6 | 89.4 |
| native-loan | shm | 134.7 | 169.6 [153.3–427.0] | 581.1 | 829.7 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.31 | 3.0 | 11.3 | 89.0 |

## Observed files

| Mode | Direct dependencies | Loaded DSOs | Executable KiB | Stripped KiB | Total MiB | Stripped total MiB |
|---|---:|---:|---:|---:|---:|---:|
| fixed-c | 10 | 16 | 456.7 | 310.4 | 19.73 | 17.97 |
| native-fixed | 8 | 12 | 290.6 | 214.4 | 8.42 | 7.89 |
| native-loan | 8 | 12 | 289.1 | 214.4 | 8.41 | 7.89 |

## Wrapper, RMW and transport libraries

Selected libraries in KiB, already counted in the totals above. Static code is included in the ELF that contains it.

| Mode | File | As built | Stripped |
|---|---|---:|---:|
| fixed-c | `libddsc.so.11.1.0` | 1927.7 | 1713.0 |
| fixed-c | `libddscxx.so.11.1.0` | 1598.0 | 1197.3 |
| fixed-c | `liblwrcl.so` | 3183.8 | 2403.3 |
| fixed-c | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| native-fixed | `liblwrcl_native.so` | 1076.7 | 879.3 |
| native-fixed | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| native-loan | `liblwrcl_native.so` | 1076.7 | 879.3 |
| native-loan | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
