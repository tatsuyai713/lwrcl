# Same-host delivery

Counts are totals across 5 runs. Other values are medians of trial statistics.
Latency in µs covers received samples. Brackets show the range of trial p50s.
Memory in MiB includes both endpoints. See the [protocol](../../README.md).

## local / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 5.3 | 24.3 [20.1–30.1] | 48.9 | 82.3 | 1000.00 | 19997 / 20000 | 3 | 0 | 2 | 4.73 | 7.6 | 12.5 | 453.4 |
| cyclone | middleware | 3.2 | 14.5 [12.8–15.3] | 27.8 | 75.2 | 1000.00 | 19998 / 20000 | 2 | 0 | 1 | 2.57 | 6.3 | 10.1 | 330.2 |
| fast | middleware | 3.7 | 16.5 [14.5–17.2] | 35.0 | 81.8 | 1000.00 | 19999 / 20000 | 1 | 0 | 1 | 3.01 | 16.6 | 20.6 | 321.3 |
| native | local | 2.3 | 10.0 [9.2–10.8] | 19.1 | 43.7 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 1.88 | 2.2 | 5.3 | 80.1 |
| ros-c | middleware | 3.5 | 17.9 [15.3–18.2] | 34.5 | 97.9 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 3.42 | 13.1 | 17.0 | 772.7 |
| ros-f | middleware | 5.1 | 23.8 [19.8–26.2] | 50.0 | 99.5 | 1000.00 | 19999 / 20000 | 1 | 0 | 0 | 4.83 | 24.0 | 28.0 | 414.0 |
| ros-z | middleware | 4.3 | 19.6 [19.0–20.8] | 40.6 | 83.3 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 3.52 | 14.9 | 22.9 | 596.6 |
| zenoh | middleware | 2.5 | 11.4 [10.0–12.4] | 25.1 | 51.0 | 1000.00 | 20000 / 20000 | 0 | 0 | 1 | 2.23 | 10.3 | 14.0 | 491.2 |

## local / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 168.5 | 221.8 [218.4–227.9] | 263.3 | 318.1 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.84 | 7.7 | 14.1 | 453.6 |
| cyclone | middleware | 84.8 | 194.9 [121.9–227.4] | 281.5 | 339.9 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.72 | 7.0 | 11.9 | 331.6 |
| fast | middleware | 43.6 | 121.3 [75.3–174.2] | 238.6 | 275.1 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.53 | 17.2 | 22.4 | 321.7 |
| native | local | 12.4 | 31.9 [27.4–39.7] | 61.6 | 108.8 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.24 | 2.2 | 5.3 | 80.1 |
| ros-c | middleware | 133.1 | 176.8 [169.2–257.8] | 354.4 | 466.5 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.94 | 13.1 | 18.2 | 773.3 |
| ros-f | middleware | 53.1 | 153.8 [89.9–190.2] | 277.4 | 340.1 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.71 | 24.2 | 29.9 | 415.0 |
| ros-z | middleware | 58.4 | 105.8 [100.1–109.6] | 130.8 | 189.3 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.48 | 42.8 | 51.2 | 755.9 |
| zenoh | middleware | 48.4 | 71.6 [62.9–75.2] | 86.7 | 125.5 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.31 | 10.9 | 14.8 | 491.9 |

## ipc / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 5.5 | 30.1 [25.5–33.4] | 67.9 | 117.8 | 1000.00 | 19998 / 20000 | 2 | 0 | 1 | 5.87 | 10.0 | 24.6 | 754.9 |
| cyclone | middleware | 7.8 | 41.0 [33.1–45.9] | 97.3 | 180.6 | 1000.00 | 19998 / 20000 | 2 | 0 | 6 | 7.42 | 7.8 | 20.0 | 708.4 |
| fast | middleware | 7.1 | 41.7 [37.8–46.5] | 96.4 | 173.3 | 1000.00 | 20000 / 20000 | 0 | 0 | 4 | 6.34 | 21.7 | 43.3 | 755.1 |
| native | uds | 4.2 | 23.0 [20.9–24.8] | 52.8 | 94.4 | 1000.00 | 20000 / 20000 | 0 | 0 | 1 | 3.56 | 2.5 | 10.4 | 88.0 |
| ros-c | middleware | 7.8 | 40.5 [34.2–50.8] | 104.1 | 194.4 | 1000.00 | 20000 / 20000 | 0 | 0 | 1 | 7.10 | 16.6 | 34.4 | 1473.3 |
| ros-f | middleware | 8.2 | 47.7 [41.0–50.6] | 115.1 | 216.8 | 1000.00 | 19996 / 20000 | 4 | 0 | 5 | 8.40 | 32.6 | 57.5 | 1461.1 |
| ros-z | middleware | 28.2 | 159.6 [150.6–197.2] | 382.9 | 605.4 | 999.75 | 19990 / 20000 | 10 | 0 | 54 | 13.36 | 20.4 | 47.6 | 1121.1 |
| zenoh | middleware | 27.6 | 166.1 [141.9–193.3] | 401.0 | 613.5 | 1000.00 | 19999 / 20000 | 1 | 0 | 34 | 12.37 | 12.6 | 29.6 | 910.3 |

## ipc / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 264.9 | 515.7 [273.9–808.6] | 1065.2 | 1244.4 | 30.00 | 600 / 600 | 0 | 0 | 0 | 2.39 | 11.0 | 26.1 | 754.8 |
| cyclone | middleware | 273.5 | 499.9 [478.3–679.3] | 1033.4 | 1412.5 | 30.00 | 600 / 600 | 0 | 0 | 0 | 2.85 | 11.5 | 23.7 | 708.0 |
| fast | middleware | 190.6 | 331.2 [286.9–439.3] | 520.2 | 594.9 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.44 | 22.9 | 44.6 | 755.6 |
| native | shm | 178.2 | 482.0 [413.0–825.2] | 963.2 | 1350.1 | 30.00 | 600 / 600 | 0 | 0 | 0 | 2.28 | 3.0 | 10.8 | 87.9 |
| ros-c | middleware | 330.7 | 803.2 [616.4–1211.9] | 1492.6 | 1884.8 | 30.00 | 600 / 600 | 0 | 0 | 0 | 4.24 | 19.2 | 37.3 | 1472.3 |
| ros-f | middleware | 209.2 | 461.3 [322.0–635.9] | 593.1 | 663.9 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.97 | 34.4 | 60.0 | 1462.9 |
| ros-z | middleware | 412.4 | 871.2 [730.8–1428.3] | 1613.7 | 2081.1 | 30.00 | 600 / 600 | 0 | 0 | 0 | 2.91 | 49.6 | 77.1 | 1280.6 |
| zenoh | middleware | 478.6 | 832.4 [716.7–1645.6] | 1882.3 | 2693.8 | 30.00 | 600 / 600 | 0 | 0 | 0 | 2.86 | 15.5 | 32.4 | 910.5 |

## External processes

Zenoh uses rmw_zenohd. AUTOSAR uses iceoryx RouDi. Combined values are medians of trial sums.
The endpoint-only tables above exclude these processes.

| Mode | Scope | Payload | Daemon CPU % | PSS MiB | RSS MiB | VmSize MiB | Combined CPU % | Combined PSS MiB |
|---|---|---|---:|---:|---:|---:|---:|---:|
| autosar | ipc | image | 0.102 | 208.5 | 213.7 | 322.2 | 2.50 | 219.5 |
| autosar | ipc | string | 0.096 | 208.7 | 213.7 | 322.2 | 5.96 | 218.7 |
| autosar | local | image | 0.034 | 208.6 | 213.7 | 322.2 | 0.87 | 216.3 |
| autosar | local | string | 0.089 | 209.1 | 213.6 | 322.2 | 4.82 | 216.7 |
| ros-z | ipc | image | 2.256 | 6.4 | 16.0 | 484.0 | 5.17 | 55.9 |
| ros-z | ipc | string | 12.158 | 5.6 | 15.2 | 484.0 | 25.45 | 26.0 |
| ros-z | local | image | 0.003 | 6.5 | 14.4 | 484.0 | 0.48 | 49.3 |
| ros-z | local | string | 0.006 | 6.6 | 14.3 | 484.0 | 3.53 | 21.5 |
| zenoh | ipc | image | 2.476 | 12.2 | 15.9 | 484.0 | 5.33 | 27.7 |
| zenoh | ipc | string | 13.063 | 11.5 | 15.1 | 484.0 | 25.40 | 24.1 |
| zenoh | local | image | 0.003 | 10.6 | 14.3 | 484.0 | 0.32 | 21.5 |
| zenoh | local | string | 0.006 | 10.7 | 14.2 | 484.0 | 2.23 | 21.0 |

## Observed files

| Mode | Direct dependencies | Loaded DSOs | Executable KiB | Stripped KiB | Total MiB | Stripped total MiB |
|---|---:|---:|---:|---:|---:|---:|
| autosar | 9 | 25 | 662.6 | 462.4 | 111.35 | 21.48 |
| cyclone | 9 | 16 | 538.6 | 366.3 | 17.34 | 16.22 |
| fast | 7 | 18 | 262.3 | 186.3 | 133.99 | 29.45 |
| native | 7 | 12 | 225.2 | 162.3 | 7.48 | 7.18 |
| ros-c | 12 | 69 | 1377.8 | 902.6 | 23.11 | 22.64 |
| ros-f | 12 | 80 | 1377.8 | 902.6 | 31.44 | 30.98 |
| ros-z | 12 | 60 | 1377.8 | 902.6 | 30.58 | 30.12 |
| zenoh | 8 | 13 | 333.7 | 246.3 | 25.22 | 21.97 |

## Wrapper, RMW and transport libraries

Selected libraries in KiB, already counted in the totals above. Static code is included in the ELF that contains it.

| Mode | File | As built | Stripped |
|---|---|---:|---:|
| autosar | `libddsc.so.11.1.0` | 1927.7 | 1713.0 |
| autosar | `libddscxx.so.11.1.0` | 1598.0 | 1197.3 |
| autosar | `libiceoryx_hoofs.so` | 359.9 | 296.7 |
| autosar | `libiceoryx_platform.so` | 16.6 | 14.1 |
| autosar | `libiceoryx_posh.so` | 715.6 | 613.7 |
| autosar | `liblwrcl.so` | 835.1 | 635.1 |
| autosar | `libvsomeip3.so.3.8.0` | 94226.5 | 3572.0 |
| autosar | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| cyclone | `libddsc.so.11.1.0` | 1927.7 | 1713.0 |
| cyclone | `libddscxx.so.11.1.0` | 1598.0 | 1197.3 |
| cyclone | `liblwrcl.so` | 642.1 | 482.3 |
| cyclone | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| fast | `libfastcdr.so.2.3.8` | 131.3 | 99.0 |
| fast | `libfastdds.so.3.6.3.0` | 15983.7 | 13090.2 |
| fast | `liblwrcl.so` | 498.2 | 381.0 |
| fast | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| native | `liblwrcl_native.so` | 470.7 | 373.0 |
| native | `libyaml-cpp.so.0.8.0` | 286.8 | 286.8 |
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
| ros-f | `libfastcdr.so.2.2.8` | 95.0 | 95.0 |
| ros-f | `libfastrtps.so.2.14.7` | 9044.0 | 9044.0 |
| ros-f | `librclcpp.so` | 2595.7 | 2595.7 |
| ros-f | `librmw_dds_common.so` | 127.4 | 127.4 |
| ros-f | `librmw_dds_common__rosidl_generator_c.so` | 32.0 | 32.0 |
| ros-f | `librmw_dds_common__rosidl_typesupport_cpp.so` | 18.2 | 18.2 |
| ros-f | `librmw_dds_common__rosidl_typesupport_fastrtps_cpp.so` | 30.9 | 30.9 |
| ros-f | `librmw_dds_common__rosidl_typesupport_introspection_cpp.so` | 27.3 | 27.3 |
| ros-f | `librmw_fastrtps_cpp.so` | 256.3 | 256.3 |
| ros-f | `librmw_fastrtps_shared_cpp.so` | 469.4 | 469.4 |
| ros-f | `librmw_implementation.so` | 46.4 | 46.4 |
| ros-z | `libfastcdr.so.2.2.8` | 95.0 | 95.0 |
| ros-z | `librclcpp.so` | 2595.7 | 2595.7 |
| ros-z | `librmw_implementation.so` | 46.4 | 46.4 |
| ros-z | `librmw_zenoh_cpp.so` | 448.8 | 448.8 |
| ros-z | `libzenohc.so` | 15640.0 | 15640.0 |
| zenoh | `liblwrcl.so` | 553.4 | 433.6 |
| zenoh | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| zenoh | `libzenohc.so` | 17652.8 | 14755.2 |

## Clean Release wrapper builds

| Backend | Jobs | Runs | Median (s) | Range (s) |
|---|---:|---:|---:|---:|
| adaptive-autosar | 2 | 3 | 3.88 | 3.86–3.88 |
| cyclonedds | 2 | 3 | 3.31 | 3.27–3.33 |
| fastdds | 2 | 3 | 3.35 | 3.33–3.52 |
| native | 2 | 3 | 3.37 | 3.32–3.37 |
| zenoh | 2 | 3 | 3.71 | 3.70–3.75 |
