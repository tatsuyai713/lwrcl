# Same-host delivery

Counts are totals across 3 runs. Other values are medians of trial statistics.
Latency in µs covers received samples. Brackets show the range of trial p50s.
Memory in MiB includes both endpoints. See the [protocol](../../README.md).

## local / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cyclone | middleware | 3.0 | 21.9 [17.7–24.0] | 27.2 | 53.6 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 3.26 | 5.9 | 10.7 | 331.1 |
| ros-c | middleware | 3.6 | 27.8 [27.2–28.7] | 35.4 | 67.3 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 4.47 | 11.9 | 17.2 | 772.7 |
| ros-z | middleware | 4.1 | 33.4 [5.6–35.8] | 41.5 | 101.9 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 4.82 | 15.1 | 23.9 | 596.6 |
| zenoh | middleware | 2.7 | 20.5 [4.2–32.3] | 26.4 | 55.4 | 1000.00 | 12000 / 12000 | 0 | 0 | 3 | 3.31 | 11.5 | 15.4 | 491.8 |

## local / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cyclone | middleware | 218.3 | 845.2 [795.9–964.7] | 1064.9 | 1386.4 | 30.00 | 360 / 360 | 0 | 0 | 0 | 2.91 | 7.8 | 12.4 | 396.5 |
| ros-c | middleware | 149.6 | 712.4 [686.6–751.8] | 886.3 | 990.3 | 30.00 | 360 / 360 | 0 | 0 | 0 | 2.85 | 12.9 | 18.0 | 773.3 |
| ros-z | middleware | 70.8 | 213.2 [198.7–249.0] | 303.0 | 378.0 | 30.00 | 360 / 360 | 0 | 0 | 0 | 0.97 | 43.2 | 51.9 | 755.9 |
| zenoh | middleware | 66.2 | 189.9 [148.1–198.0] | 258.7 | 326.6 | 30.00 | 360 / 360 | 0 | 0 | 0 | 0.81 | 38.5 | 42.3 | 650.5 |

## ipc / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cyclone | middleware | 7.6 | 58.1 [52.9–58.9] | 70.6 | 146.2 | 1000.00 | 12000 / 12000 | 0 | 0 | 1 | 8.60 | 7.5 | 21.3 | 710.3 |
| ros-c | middleware | 7.9 | 60.6 [58.0–61.1] | 71.5 | 169.3 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 7.65 | 15.4 | 34.4 | 1473.3 |
| ros-z | middleware | 26.1 | 245.3 [230.8–245.3] | 366.7 | 519.4 | 1000.00 | 12000 / 12000 | 0 | 0 | 4 | 15.25 | 20.1 | 47.6 | 1121.1 |
| zenoh | middleware | 24.7 | 61.8 [39.2–212.5] | 284.8 | 485.9 | 1000.00 | 11999 / 12000 | 1 | 0 | 7 | 8.12 | 13.1 | 30.6 | 911.6 |

## ipc / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cyclone | middleware | 220.2 | 964.4 [956.5–973.8] | 1058.1 | 1125.4 | 30.00 | 360 / 360 | 0 | 0 | 0 | 3.93 | 11.2 | 24.9 | 709.8 |
| ros-c | middleware | 244.1 | 1260.0 [1165.1–1266.0] | 1426.3 | 1741.9 | 30.00 | 360 / 360 | 0 | 0 | 0 | 5.53 | 18.1 | 37.2 | 1472.4 |
| ros-z | middleware | 344.3 | 1175.1 [1092.9–1378.0] | 1587.1 | 2125.6 | 30.00 | 360 / 360 | 0 | 0 | 0 | 3.54 | 49.3 | 77.1 | 1280.6 |
| zenoh | middleware | 382.5 | 1318.2 [417.5–1797.4] | 1892.6 | 2151.5 | 30.00 | 360 / 360 | 0 | 0 | 0 | 3.36 | 42.5 | 59.9 | 1070.2 |

## Transmit schedule

Delay runs from the scheduled slot start to publish, including preparation. Miss counts show where the sender observed the expired slot.

| Mode | Scope | Payload | Delay p99 (µs) | Busy | Wake | Prepare | Unknown |
|---|---|---|---:|---:|---:|---:|---:|
| cyclone | ipc | image | 200.7 | 0 | 0 | 0 | 0 |
| cyclone | ipc | string | 70.8 | 0 | 0 | 0 | 0 |
| cyclone | local | image | 186.5 | 0 | 0 | 0 | 0 |
| cyclone | local | string | 81.3 | 0 | 0 | 0 | 0 |
| ros-c | ipc | image | 639.1 | 0 | 0 | 0 | 0 |
| ros-c | ipc | string | 77.0 | 0 | 0 | 0 | 0 |
| ros-c | local | image | 515.4 | 0 | 0 | 0 | 0 |
| ros-c | local | string | 76.3 | 0 | 0 | 0 | 0 |
| ros-z | ipc | image | 194.7 | 0 | 0 | 0 | 0 |
| ros-z | ipc | string | 77.5 | 0 | 0 | 0 | 0 |
| ros-z | local | image | 188.1 | 0 | 0 | 0 | 0 |
| ros-z | local | string | 76.8 | 0 | 0 | 0 | 0 |
| zenoh | ipc | image | 194.8 | 0 | 0 | 0 | 0 |
| zenoh | ipc | string | 71.7 | 0 | 1 | 0 | 0 |
| zenoh | local | image | 160.7 | 0 | 0 | 0 | 0 |
| zenoh | local | string | 100.3 | 0 | 0 | 0 | 0 |

## External processes

Zenoh uses rmw_zenohd. AUTOSAR uses iceoryx RouDi. Combined values are medians of trial sums.
The endpoint-only tables above exclude these processes.

| Mode | Scope | Payload | Daemon CPU % | PSS MiB | RSS MiB | VmSize MiB | Combined CPU % | Combined PSS MiB |
|---|---|---|---:|---:|---:|---:|---:|---:|
| ros-z | ipc | image | 2.423 | 6.2 | 16.0 | 484.0 | 5.87 | 55.5 |
| ros-z | ipc | string | 15.751 | 5.5 | 15.2 | 484.0 | 31.28 | 25.6 |
| ros-z | local | image | 0.010 | 6.8 | 14.9 | 484.0 | 0.98 | 49.9 |
| ros-z | local | string | 0.012 | 6.8 | 15.1 | 484.0 | 4.83 | 22.0 |
| zenoh | ipc | image | 3.054 | 12.2 | 15.9 | 484.0 | 6.42 | 54.6 |
| zenoh | ipc | string | 8.508 | 11.4 | 15.2 | 484.0 | 16.63 | 24.5 |
| zenoh | local | image | 0.012 | 11.2 | 15.0 | 484.0 | 0.82 | 49.7 |
| zenoh | local | string | 0.012 | 11.2 | 15.0 | 484.0 | 3.32 | 22.7 |

## Observed files

| Mode | Direct dependencies | Loaded DSOs | Executable KiB | Stripped KiB | Total MiB | Stripped total MiB |
|---|---:|---:|---:|---:|---:|---:|
| cyclone | 10 | 17 | 607.8 | 414.4 | 18.92 | 17.12 |
| ros-c | 12 | 69 | 1382.1 | 906.6 | 23.11 | 22.65 |
| ros-z | 12 | 60 | 1382.1 | 906.6 | 30.59 | 30.12 |
| zenoh | 9 | 14 | 645.9 | 462.5 | 26.03 | 22.49 |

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
| zenoh | `liblwrcl.so` | 934.0 | 630.2 |
| zenoh | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| zenoh | `libzenohc.so` | 17652.8 | 14755.2 |
