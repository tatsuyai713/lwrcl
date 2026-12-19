# Same-host delivery

Counts are totals across 5 runs. Other values are medians of trial statistics.
Latency in µs covers received samples. Brackets show the range of trial p50s.
Memory in MiB includes both endpoints. See the [protocol](../../README.md).

## local / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 5.4 | 43.8 [7.7–59.0] | 59.4 | 95.5 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 7.29 | 8.4 | 14.0 | 455.8 |
| cyclone | middleware | 3.1 | 13.2 [4.3–24.5] | 27.7 | 68.2 | 1000.00 | 19997 / 20000 | 3 | 0 | 0 | 2.53 | 7.0 | 11.5 | 332.3 |
| fast | middleware | 3.7 | 27.2 [5.3–28.6] | 43.4 | 103.3 | 1000.00 | 19999 / 20000 | 1 | 0 | 0 | 4.11 | 18.2 | 23.0 | 323.1 |
| native | local | 2.2 | 18.0 [2.9–18.9] | 24.0 | 39.3 | 1000.00 | 19996 / 20000 | 4 | 0 | 0 | 2.94 | 2.7 | 6.1 | 81.1 |
| ros-c | middleware | 3.5 | 28.4 [5.4–36.8] | 34.5 | 79.3 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 4.47 | 12.3 | 17.1 | 772.7 |
| ros-f | middleware | 5.0 | 41.9 [7.3–42.2] | 56.5 | 109.4 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 7.71 | 23.5 | 28.5 | 414.0 |
| ros-z | middleware | 4.1 | 10.6 [6.7–36.2] | 45.8 | 108.8 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 3.52 | 15.2 | 23.6 | 596.6 |
| zenoh | middleware | 2.8 | 22.4 [3.9–23.5] | 32.1 | 72.1 | 1000.00 | 19996 / 20000 | 4 | 0 | 4 | 3.63 | 38.3 | 42.1 | 650.7 |

## local / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 234.1 | 1079.2 [270.5–1126.1] | 1173.8 | 1270.7 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.62 | 9.5 | 15.4 | 455.9 |
| cyclone | middleware | 228.1 | 269.8 [249.7–1047.4] | 318.2 | 400.7 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.02 | 8.8 | 13.0 | 333.7 |
| fast | middleware | 70.4 | 131.5 [101.4–266.8] | 263.3 | 370.0 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.71 | 19.1 | 23.9 | 323.5 |
| native | local | 7.9 | 35.2 [12.8–36.1] | 43.7 | 60.9 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.24 | 3.2 | 6.5 | 81.4 |
| ros-c | middleware | 159.1 | 814.7 [198.3–847.0] | 878.6 | 1010.7 | 30.00 | 600 / 600 | 0 | 0 | 0 | 2.82 | 13.3 | 17.9 | 773.3 |
| ros-f | middleware | 80.1 | 271.9 [115.7–275.1] | 339.1 | 408.2 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.09 | 24.8 | 29.8 | 415.0 |
| ros-z | middleware | 84.2 | 245.8 [110.3–283.0] | 333.3 | 373.1 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.97 | 43.2 | 51.5 | 756.0 |
| zenoh | middleware | 64.5 | 95.1 [84.9–198.7] | 213.0 | 305.7 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.54 | 38.9 | 42.7 | 651.2 |

## ipc / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 5.3 | 8.1 [7.5–44.8] | 43.0 | 95.5 | 1000.00 | 19999 / 20000 | 1 | 0 | 1 | 2.56 | 11.0 | 27.5 | 759.5 |
| cyclone | middleware | 7.8 | 63.2 [14.7–66.4] | 92.4 | 167.4 | 1000.00 | 20000 / 20000 | 0 | 0 | 4 | 10.01 | 8.8 | 22.8 | 712.5 |
| fast | middleware | 7.0 | 55.4 [10.2–61.7] | 78.0 | 164.7 | 1000.00 | 19993 / 20000 | 7 | 0 | 8 | 7.02 | 22.7 | 46.4 | 758.6 |
| native | uds | 4.0 | 6.2 [5.4–34.0] | 26.4 | 47.2 | 1000.00 | 20000 / 20000 | 0 | 0 | 1 | 1.46 | 3.4 | 12.0 | 90.1 |
| ros-c | middleware | 7.8 | 13.5 [10.7–63.1] | 39.6 | 99.0 | 1000.00 | 19997 / 20000 | 3 | 0 | 1 | 2.42 | 15.9 | 34.1 | 1473.3 |
| ros-f | middleware | 8.1 | 15.0 [10.9–80.3] | 45.0 | 121.8 | 1000.00 | 19994 / 20000 | 6 | 0 | 10 | 3.28 | 32.0 | 57.5 | 1461.1 |
| ros-z | middleware | 26.5 | 55.8 [47.2–257.7] | 104.3 | 320.5 | 1000.00 | 19999 / 20000 | 1 | 0 | 8 | 4.29 | 20.2 | 47.1 | 1121.1 |
| zenoh | middleware | 27.4 | 275.6 [43.4–305.9] | 457.7 | 640.0 | 1000.00 | 19998 / 20000 | 2 | 0 | 17 | 16.26 | 40.0 | 57.4 | 1071.1 |

## ipc / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 223.1 | 1086.7 [266.7–1102.6] | 1173.4 | 1336.8 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.66 | 11.9 | 28.8 | 759.5 |
| cyclone | middleware | 237.7 | 1017.8 [286.3–1035.1] | 1135.6 | 1197.5 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.87 | 12.5 | 26.5 | 712.1 |
| fast | middleware | 119.3 | 428.6 [185.4–447.8] | 518.2 | 580.3 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.59 | 23.9 | 47.8 | 759.1 |
| native | shm | 171.6 | 213.6 [202.4–906.7] | 479.0 | 939.6 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.13 | 3.8 | 12.4 | 89.9 |
| ros-c | middleware | 258.6 | 1342.3 [303.9–1371.7] | 1483.5 | 1645.7 | 30.00 | 600 / 600 | 0 | 0 | 0 | 5.76 | 18.6 | 37.0 | 1472.4 |
| ros-f | middleware | 145.6 | 488.5 [204.7–505.9] | 572.2 | 643.8 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.97 | 33.8 | 60.0 | 1462.9 |
| ros-z | middleware | 373.8 | 620.4 [511.1–2067.1] | 794.6 | 1449.0 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.57 | 49.5 | 76.7 | 1280.6 |
| zenoh | middleware | 383.6 | 679.9 [465.4–1855.6] | 2040.0 | 2844.5 | 30.00 | 600 / 600 | 0 | 0 | 0 | 2.37 | 42.1 | 59.5 | 1071.2 |

## External processes

Zenoh uses rmw_zenohd. AUTOSAR uses iceoryx RouDi. Combined values are medians of trial sums.
The endpoint-only tables above exclude these processes.

| Mode | Scope | Payload | Daemon CPU % | PSS MiB | RSS MiB | VmSize MiB | Combined CPU % | Combined PSS MiB |
|---|---|---|---:|---:|---:|---:|---:|---:|
| autosar | ipc | image | 0.139 | 208.6 | 213.6 | 322.2 | 3.80 | 220.4 |
| autosar | ipc | string | 0.061 | 208.8 | 213.7 | 322.2 | 2.62 | 219.8 |
| autosar | local | image | 0.140 | 208.8 | 213.7 | 322.2 | 3.77 | 218.4 |
| autosar | local | string | 0.126 | 209.0 | 213.6 | 322.2 | 7.42 | 217.4 |
| ros-z | ipc | image | 1.019 | 6.2 | 15.8 | 484.0 | 2.56 | 55.8 |
| ros-z | ipc | string | 3.777 | 5.5 | 15.0 | 484.0 | 7.87 | 25.8 |
| ros-z | local | image | 0.007 | 6.8 | 14.9 | 484.0 | 0.98 | 50.0 |
| ros-z | local | string | 0.007 | 6.9 | 14.8 | 484.0 | 3.53 | 22.1 |
| zenoh | ipc | image | 1.885 | 12.2 | 15.7 | 484.0 | 3.89 | 54.2 |
| zenoh | ipc | string | 17.988 | 11.4 | 14.9 | 484.0 | 34.25 | 51.4 |
| zenoh | local | image | 0.003 | 11.2 | 14.8 | 484.0 | 0.54 | 50.1 |
| zenoh | local | string | 0.010 | 11.2 | 14.8 | 484.0 | 3.64 | 49.5 |

## Observed files

| Mode | Direct dependencies | Loaded DSOs | Executable KiB | Stripped KiB | Total MiB | Stripped total MiB |
|---|---:|---:|---:|---:|---:|---:|
| autosar | 10 | 26 | 719.6 | 506.4 | 114.33 | 23.73 |
| cyclone | 10 | 17 | 612.3 | 422.4 | 20.03 | 18.24 |
| fast | 7 | 19 | 320.5 | 230.4 | 148.85 | 31.19 |
| native | 8 | 13 | 348.1 | 254.4 | 8.65 | 8.11 |
| ros-c | 12 | 69 | 1377.8 | 902.6 | 23.11 | 22.64 |
| ros-f | 12 | 80 | 1377.8 | 902.6 | 31.44 | 30.98 |
| ros-z | 12 | 60 | 1377.8 | 902.6 | 30.58 | 30.12 |
| zenoh | 9 | 14 | 641.5 | 462.5 | 26.53 | 22.99 |

## Wrapper, RMW and transport libraries

Selected libraries in KiB, already counted in the totals above. Static code is included in the ELF that contains it.

| Mode | File | As built | Stripped |
|---|---|---:|---:|
| autosar | `libddsc.so.11.1.0` | 1927.7 | 1713.0 |
| autosar | `libddscxx.so.11.1.0` | 1598.0 | 1197.3 |
| autosar | `libiceoryx_hoofs.so` | 359.9 | 296.7 |
| autosar | `libiceoryx_platform.so` | 16.6 | 14.1 |
| autosar | `libiceoryx_posh.so` | 715.6 | 613.7 |
| autosar | `liblwrcl.so` | 3681.7 | 2817.3 |
| autosar | `libvsomeip3.so.3.8.0` | 94226.5 | 3572.0 |
| autosar | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| cyclone | `libddsc.so.11.1.0` | 1927.7 | 1713.0 |
| cyclone | `libddscxx.so.11.1.0` | 1598.0 | 1197.3 |
| cyclone | `liblwrcl.so` | 3183.8 | 2403.3 |
| cyclone | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| fast | `libfastcdr.so.2.3.8` | 131.3 | 99.0 |
| fast | `libfastdds.so.3.6.3.0` | 15983.7 | 13090.2 |
| fast | `liblwrcl.so` | 1272.0 | 986.9 |
| fast | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| native | `liblwrcl_native.so` | 1076.7 | 879.3 |
| native | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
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
| zenoh | `liblwrcl.so` | 1441.5 | 1153.0 |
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
