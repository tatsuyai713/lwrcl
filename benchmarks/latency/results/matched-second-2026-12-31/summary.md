# Same-host delivery

Counts are totals across 3 runs. Other values are medians of trial statistics.
Latency in µs covers received samples. Brackets show the range of trial p50s.
Memory in MiB includes both endpoints. See the [protocol](../../README.md).

## local / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cyclone | middleware | 3.1 | 15.6 [11.1–22.8] | 29.2 | 74.7 | 1000.00 | 11995 / 12000 | 5 | 0 | 0 | 2.69 | 5.9 | 10.7 | 331.1 |
| ros-c | middleware | 3.5 | 26.2 [18.8–27.7] | 35.0 | 70.2 | 1000.00 | 11999 / 12000 | 1 | 0 | 0 | 4.14 | 11.9 | 17.2 | 772.7 |
| ros-z | middleware | 4.4 | 31.4 [30.5–35.3] | 42.6 | 79.4 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 4.71 | 15.1 | 23.8 | 596.5 |
| zenoh | middleware | 2.6 | 19.4 [18.9–19.8] | 26.9 | 84.6 | 1000.00 | 12000 / 12000 | 0 | 0 | 1 | 3.11 | 11.5 | 15.4 | 491.8 |

## local / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cyclone | middleware | 223.8 | 957.8 [785.8–963.2] | 1069.3 | 1254.2 | 30.00 | 360 / 360 | 0 | 0 | 0 | 3.18 | 7.7 | 12.3 | 396.5 |
| ros-c | middleware | 167.8 | 702.7 [507.9–801.2] | 870.9 | 1092.1 | 30.00 | 360 / 360 | 0 | 0 | 0 | 2.80 | 12.9 | 18.0 | 773.3 |
| ros-z | middleware | 105.5 | 222.8 [214.3–262.9] | 330.3 | 365.4 | 30.00 | 360 / 360 | 0 | 0 | 0 | 1.04 | 43.1 | 51.7 | 755.9 |
| zenoh | middleware | 64.4 | 192.7 [185.2–227.2] | 277.4 | 421.2 | 30.00 | 360 / 360 | 0 | 0 | 0 | 0.87 | 38.3 | 42.2 | 650.5 |

## ipc / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cyclone | middleware | 7.8 | 45.0 [37.0–63.3] | 68.9 | 126.7 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 6.79 | 7.5 | 21.3 | 710.2 |
| ros-c | middleware | 7.6 | 57.3 [53.6–57.5] | 85.5 | 175.2 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 7.77 | 15.5 | 34.4 | 1473.3 |
| ros-z | middleware | 32.9 | 231.9 [184.0–235.9] | 338.7 | 476.2 | 1000.00 | 11999 / 12000 | 1 | 0 | 6 | 14.43 | 20.1 | 47.6 | 1121.1 |
| zenoh | middleware | 26.7 | 244.0 [186.8–250.2] | 353.4 | 496.4 | 1000.00 | 11999 / 12000 | 1 | 0 | 4 | 14.01 | 13.1 | 30.5 | 911.6 |

## ipc / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cyclone | middleware | 254.3 | 826.3 [725.3–859.2] | 1130.9 | 1378.9 | 30.00 | 360 / 360 | 0 | 0 | 0 | 3.63 | 11.2 | 25.0 | 709.8 |
| ros-c | middleware | 253.3 | 1048.2 [435.0–1276.8] | 1353.1 | 1572.8 | 30.00 | 360 / 360 | 0 | 0 | 0 | 5.26 | 18.1 | 37.2 | 1472.4 |
| ros-z | middleware | 288.8 | 1146.1 [990.7–1203.1] | 1676.4 | 2233.0 | 30.00 | 360 / 360 | 0 | 0 | 0 | 3.30 | 49.4 | 77.0 | 1280.7 |
| zenoh | middleware | 539.5 | 1815.3 [1309.4–1838.7] | 2440.9 | 2643.7 | 30.00 | 360 / 360 | 0 | 0 | 0 | 4.05 | 42.5 | 59.9 | 1070.2 |

## Transmit schedule

Delay runs from the scheduled slot start to publish, including preparation. Miss counts show where the sender observed the expired slot.

| Mode | Scope | Payload | Delay p99 (µs) | Busy | Wake | Prepare | Unknown |
|---|---|---|---:|---:|---:|---:|---:|
| cyclone | ipc | image | 184.6 | 0 | 0 | 0 | 0 |
| cyclone | ipc | string | 78.5 | 0 | 0 | 0 | 0 |
| cyclone | local | image | 195.9 | 0 | 0 | 0 | 0 |
| cyclone | local | string | 77.9 | 0 | 5 | 0 | 0 |
| ros-c | ipc | image | 515.3 | 0 | 0 | 0 | 0 |
| ros-c | ipc | string | 83.1 | 0 | 0 | 0 | 0 |
| ros-c | local | image | 584.1 | 0 | 0 | 0 | 0 |
| ros-c | local | string | 85.7 | 0 | 1 | 0 | 0 |
| ros-z | ipc | image | 196.0 | 0 | 0 | 0 | 0 |
| ros-z | ipc | string | 77.2 | 0 | 1 | 0 | 0 |
| ros-z | local | image | 199.3 | 0 | 0 | 0 | 0 |
| ros-z | local | string | 76.4 | 0 | 0 | 0 | 0 |
| zenoh | ipc | image | 173.1 | 0 | 0 | 0 | 0 |
| zenoh | ipc | string | 80.3 | 0 | 1 | 0 | 0 |
| zenoh | local | image | 203.1 | 0 | 0 | 0 | 0 |
| zenoh | local | string | 78.9 | 0 | 0 | 0 | 0 |

## External processes

Zenoh uses rmw_zenohd. AUTOSAR uses iceoryx RouDi. Combined values are medians of trial sums.
The endpoint-only tables above exclude these processes.

| Mode | Scope | Payload | Daemon CPU % | PSS MiB | RSS MiB | VmSize MiB | Combined CPU % | Combined PSS MiB |
|---|---|---|---:|---:|---:|---:|---:|---:|
| ros-z | ipc | image | 2.585 | 6.1 | 15.9 | 484.0 | 6.00 | 55.5 |
| ros-z | ipc | string | 15.101 | 5.5 | 15.2 | 484.0 | 29.53 | 25.6 |
| ros-z | local | image | 0.008 | 6.8 | 15.0 | 484.0 | 1.05 | 49.8 |
| ros-z | local | string | 0.008 | 6.8 | 14.9 | 484.0 | 4.72 | 21.9 |
| zenoh | ipc | image | 3.031 | 12.1 | 15.9 | 484.0 | 8.34 | 54.6 |
| zenoh | ipc | string | 15.103 | 11.4 | 15.2 | 484.0 | 29.11 | 24.5 |
| zenoh | local | image | 0.011 | 11.2 | 15.0 | 484.0 | 0.88 | 49.5 |
| zenoh | local | string | 0.013 | 11.2 | 15.0 | 484.0 | 3.12 | 22.7 |

## Observed files

| Mode | Direct dependencies | Loaded DSOs | Executable KiB | Stripped KiB | Total MiB | Stripped total MiB |
|---|---:|---:|---:|---:|---:|---:|
| cyclone | 10 | 17 | 595.8 | 406.4 | 18.91 | 17.11 |
| ros-c | 12 | 69 | 1382.1 | 906.6 | 23.11 | 22.65 |
| ros-z | 12 | 60 | 1382.1 | 906.6 | 30.59 | 30.12 |
| zenoh | 9 | 14 | 649.8 | 466.5 | 26.04 | 22.49 |

## Wrapper, RMW and transport libraries

Selected libraries in KiB, already counted in the totals above. Static code is included in the ELF that contains it.

| Mode | File | As built | Stripped |
|---|---|---:|---:|
| cyclone | `libddsc.so.11.1.0` | 1927.7 | 1713.0 |
| cyclone | `libddscxx.so.11.1.0` | 1598.0 | 1197.3 |
| cyclone | `liblwrcl.so` | 2071.8 | 1266.1 |
| cyclone | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| ros-c | `libddsc.so.0.10.5` | 1380.6 | 1380.6 |
| ros-c | `libiceoryx_binding_c.so` | 183.9 | 183.9 |
| ros-c | `libiceoryx_hoofs.so` | 272.6 | 272.6 |
| ros-c | `libiceoryx_platform.so` | 14.1 | 14.1 |
| ros-c | `libiceoryx_posh.so` | 381.3 | 381.3 |
| ros-c | `librclcpp.so` | 2595.7 | 2595.7 |
| ros-c | `librmw_cyclonedds_cpp.so` | 462.5 | 462.5 |
| ros-c | `librmw_dds_common.so` | 127.4 | 127.4 |
| ros-c | `librmw_dds_common__rosidl_generator_c.so` | 32.0 | 32.0 |
| ros-c | `librmw_dds_common__rosidl_typesupport_cpp.so` | 18.2 | 18.2 |
| ros-c | `librmw_dds_common__rosidl_typesupport_introspection_cpp.so` | 27.3 | 27.3 |
| ros-c | `librmw_implementation.so` | 46.4 | 46.4 |
| ros-z | `libfastcdr.so.2.2.9` | 95.0 | 95.0 |
| ros-z | `librclcpp.so` | 2595.7 | 2595.7 |
| ros-z | `librmw_implementation.so` | 46.4 | 46.4 |
| ros-z | `librmw_zenoh_cpp.so` | 448.8 | 448.8 |
| ros-z | `libzenohc.so` | 15640.0 | 15640.0 |
| zenoh | `liblwrcl.so` | 934.1 | 630.2 |
| zenoh | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| zenoh | `libzenohc.so` | 17652.8 | 14755.2 |
