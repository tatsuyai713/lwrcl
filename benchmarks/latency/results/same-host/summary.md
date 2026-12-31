# Same-host delivery

Counts are totals across 5 runs. Other values are medians of trial statistics.
Latency in µs covers received samples. Brackets show the range of trial p50s.
Memory in MiB includes both endpoints. See the [protocol](../../README.md).

## local / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 5.6 | 26.8 [23.1–37.3] | 56.2 | 123.5 | 1000.00 | 19999 / 20000 | 1 | 0 | 0 | 5.15 | 8.0 | 14.0 | 455.8 |
| cyclone | middleware | 3.3 | 15.5 [12.5–21.7] | 34.5 | 69.0 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 2.88 | 6.9 | 11.7 | 396.4 |
| fast | middleware | 3.7 | 18.1 [14.5–23.9] | 41.4 | 95.4 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 3.30 | 17.2 | 22.4 | 323.1 |
| native | local | 2.4 | 10.8 [9.7–16.4] | 20.0 | 38.1 | 1000.00 | 19998 / 20000 | 2 | 0 | 0 | 2.22 | 2.7 | 6.2 | 81.1 |
| ros-c | middleware | 3.6 | 17.2 [15.1–27.0] | 37.7 | 90.4 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 3.38 | 11.9 | 17.2 | 772.7 |
| ros-f | middleware | 5.0 | 25.3 [22.9–31.2] | 50.1 | 112.8 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 5.15 | 23.1 | 28.6 | 414.0 |
| ros-z | middleware | 4.1 | 21.2 [13.7–24.4] | 44.4 | 85.1 | 1000.00 | 19999 / 20000 | 1 | 0 | 1 | 3.68 | 15.1 | 23.6 | 596.6 |
| zenoh | middleware | 2.8 | 13.7 [11.6–18.9] | 28.3 | 60.2 | 1000.00 | 19997 / 20000 | 3 | 0 | 0 | 2.59 | 38.2 | 42.0 | 650.8 |

## local / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 248.6 | 633.0 [567.9–857.5] | 1091.8 | 1260.8 | 30.00 | 600 / 600 | 0 | 0 | 0 | 2.60 | 8.9 | 15.1 | 455.9 |
| cyclone | middleware | 243.6 | 483.9 [397.2–828.3] | 800.3 | 1102.4 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.96 | 8.8 | 13.3 | 397.7 |
| fast | middleware | 88.3 | 201.6 [146.0–226.0] | 274.5 | 345.6 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.85 | 18.1 | 23.2 | 323.6 |
| native | local | 12.1 | 29.2 [27.2–39.0] | 55.3 | 114.3 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.26 | 3.1 | 6.6 | 81.5 |
| ros-c | middleware | 174.3 | 565.9 [356.4–720.0] | 819.5 | 1093.5 | 30.00 | 600 / 600 | 0 | 0 | 0 | 2.55 | 12.8 | 17.9 | 773.3 |
| ros-f | middleware | 117.6 | 281.0 [212.5–290.9] | 354.5 | 426.1 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.16 | 24.4 | 30.0 | 415.1 |
| ros-z | middleware | 97.5 | 234.5 [178.5–284.4] | 300.6 | 418.5 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.01 | 43.0 | 51.6 | 755.9 |
| zenoh | middleware | 73.8 | 158.8 [129.8–203.9] | 220.6 | 321.3 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.68 | 38.5 | 42.3 | 651.1 |

## ipc / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 5.4 | 26.2 [20.0–38.7] | 53.2 | 100.1 | 1000.00 | 19998 / 20000 | 2 | 0 | 1 | 4.99 | 10.4 | 27.4 | 759.6 |
| cyclone | middleware | 7.8 | 39.3 [36.6–53.2] | 82.4 | 145.2 | 1000.00 | 19999 / 20000 | 1 | 0 | 2 | 6.70 | 8.5 | 23.2 | 712.7 |
| fast | middleware | 7.1 | 33.1 [32.6–49.1] | 70.7 | 142.5 | 1000.00 | 19998 / 20000 | 2 | 0 | 0 | 4.98 | 21.7 | 45.3 | 758.7 |
| native | uds | 3.9 | 19.3 [16.0–23.4] | 38.1 | 63.6 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 3.10 | 3.2 | 12.2 | 90.3 |
| ros-c | middleware | 7.6 | 36.5 [35.4–46.9] | 75.4 | 136.9 | 1000.00 | 20000 / 20000 | 0 | 0 | 4 | 5.62 | 15.4 | 34.3 | 1473.3 |
| ros-f | middleware | 8.2 | 36.3 [13.6–53.3] | 74.1 | 131.6 | 1000.00 | 19999 / 20000 | 1 | 0 | 0 | 5.88 | 31.5 | 57.8 | 1461.2 |
| ros-z | middleware | 31.2 | 149.8 [54.1–181.2] | 287.6 | 402.9 | 1000.00 | 20000 / 20000 | 0 | 0 | 3 | 11.23 | 20.0 | 47.2 | 1121.1 |
| zenoh | middleware | 30.8 | 149.6 [114.6–224.8] | 311.5 | 466.7 | 1000.00 | 19999 / 20000 | 1 | 0 | 11 | 10.96 | 39.7 | 57.2 | 1071.2 |

## ipc / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 244.0 | 704.0 [629.6–852.3] | 1003.2 | 1268.1 | 30.00 | 600 / 600 | 0 | 0 | 0 | 2.53 | 11.3 | 28.8 | 759.6 |
| cyclone | middleware | 249.5 | 660.5 [483.6–757.7] | 946.9 | 1102.0 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.04 | 12.1 | 26.8 | 712.3 |
| fast | middleware | 189.0 | 365.9 [283.8–437.5] | 504.0 | 591.0 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.52 | 22.8 | 46.7 | 759.2 |
| native | shm | 172.7 | 489.9 [416.4–728.4] | 773.7 | 1083.1 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.94 | 3.7 | 12.5 | 90.0 |
| ros-c | middleware | 273.0 | 799.2 [539.9–1076.7] | 1145.9 | 1410.4 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.84 | 18.1 | 37.2 | 1472.4 |
| ros-f | middleware | 220.6 | 474.5 [362.7–597.7] | 615.2 | 691.5 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.97 | 33.3 | 60.4 | 1463.0 |
| ros-z | middleware | 479.8 | 1351.4 [819.1–1412.7] | 1936.6 | 2365.3 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.50 | 49.3 | 76.8 | 1280.6 |
| zenoh | middleware | 421.7 | 1249.4 [749.2–1524.6] | 1943.7 | 2678.9 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.21 | 42.1 | 59.6 | 1071.4 |

## Transmit schedule

Delay runs from the scheduled slot start to publish, including preparation. Miss counts show where the sender observed the expired slot.

| Mode | Scope | Payload | Delay p99 (µs) | Busy | Wake | Prepare | Unknown |
|---|---|---|---:|---:|---:|---:|---:|
| autosar | ipc | image | 171.5 | 0 | 0 | 0 | 0 |
| autosar | ipc | string | 73.8 | 0 | 2 | 0 | 0 |
| autosar | local | image | 176.7 | 0 | 0 | 0 | 0 |
| autosar | local | string | 75.7 | 0 | 1 | 0 | 0 |
| cyclone | ipc | image | 178.2 | 0 | 0 | 0 | 0 |
| cyclone | ipc | string | 78.1 | 0 | 1 | 0 | 0 |
| cyclone | local | image | 140.0 | 0 | 0 | 0 | 0 |
| cyclone | local | string | 80.1 | 0 | 0 | 0 | 0 |
| fast | ipc | image | 196.4 | 0 | 0 | 0 | 0 |
| fast | ipc | string | 75.9 | 0 | 2 | 0 | 0 |
| fast | local | image | 183.0 | 0 | 0 | 0 | 0 |
| fast | local | string | 80.3 | 0 | 0 | 0 | 0 |
| native | ipc | image | 172.6 | 0 | 0 | 0 | 0 |
| native | ipc | string | 76.0 | 0 | 0 | 0 | 0 |
| native | local | image | 160.6 | 0 | 0 | 0 | 0 |
| native | local | string | 78.0 | 0 | 2 | 0 | 0 |
| ros-c | ipc | image | 468.4 | 0 | 0 | 0 | 0 |
| ros-c | ipc | string | 76.0 | 0 | 0 | 0 | 0 |
| ros-c | local | image | 484.6 | 0 | 0 | 0 | 0 |
| ros-c | local | string | 92.9 | 0 | 0 | 0 | 0 |
| ros-f | ipc | image | 198.1 | 0 | 0 | 0 | 0 |
| ros-f | ipc | string | 73.3 | 0 | 1 | 0 | 0 |
| ros-f | local | image | 172.3 | 0 | 0 | 0 | 0 |
| ros-f | local | string | 78.5 | 0 | 0 | 0 | 0 |
| ros-z | ipc | image | 171.8 | 0 | 0 | 0 | 0 |
| ros-z | ipc | string | 75.2 | 0 | 0 | 0 | 0 |
| ros-z | local | image | 176.8 | 0 | 0 | 0 | 0 |
| ros-z | local | string | 79.5 | 0 | 1 | 0 | 0 |
| zenoh | ipc | image | 154.2 | 0 | 0 | 0 | 0 |
| zenoh | ipc | string | 76.5 | 0 | 1 | 0 | 0 |
| zenoh | local | image | 175.2 | 0 | 0 | 0 | 0 |
| zenoh | local | string | 77.4 | 0 | 3 | 0 | 0 |

## External processes

Zenoh uses rmw_zenohd. AUTOSAR uses iceoryx RouDi. Combined values are medians of trial sums.
The endpoint-only tables above exclude these processes.

| Mode | Scope | Payload | Daemon CPU % | PSS MiB | RSS MiB | VmSize MiB | Combined CPU % | Combined PSS MiB |
|---|---|---|---:|---:|---:|---:|---:|---:|
| autosar | ipc | image | 0.103 | 208.4 | 213.7 | 322.2 | 2.64 | 219.7 |
| autosar | ipc | string | 0.084 | 208.6 | 213.6 | 322.2 | 5.07 | 219.0 |
| autosar | local | image | 0.081 | 208.6 | 213.7 | 322.2 | 2.67 | 217.5 |
| autosar | local | string | 0.092 | 208.8 | 213.6 | 322.2 | 5.24 | 216.8 |
| ros-z | ipc | image | 2.895 | 6.2 | 15.8 | 484.0 | 6.40 | 55.5 |
| ros-z | ipc | string | 9.958 | 5.4 | 15.0 | 484.0 | 21.43 | 25.5 |
| ros-z | local | image | 0.007 | 6.7 | 14.9 | 484.0 | 1.02 | 49.7 |
| ros-z | local | string | 0.005 | 6.7 | 14.8 | 484.0 | 3.68 | 21.8 |
| zenoh | ipc | image | 2.758 | 12.0 | 15.8 | 484.0 | 5.97 | 54.1 |
| zenoh | ipc | string | 10.265 | 11.2 | 14.9 | 484.0 | 21.23 | 50.9 |
| zenoh | local | image | 0.006 | 11.0 | 14.7 | 484.0 | 0.69 | 49.5 |
| zenoh | local | string | 0.005 | 11.0 | 14.8 | 484.0 | 2.59 | 49.2 |

## Observed files

| Mode | Direct dependencies | Loaded DSOs | Executable KiB | Stripped KiB | Total MiB | Stripped total MiB |
|---|---:|---:|---:|---:|---:|---:|
| autosar | 10 | 26 | 724.8 | 510.4 | 114.36 | 23.78 |
| cyclone | 10 | 17 | 630.8 | 434.4 | 20.13 | 18.33 |
| fast | 7 | 19 | 355.2 | 250.4 | 160.81 | 31.24 |
| native | 8 | 13 | 369.4 | 274.4 | 8.73 | 8.19 |
| ros-c | 12 | 69 | 1382.1 | 906.6 | 23.11 | 22.65 |
| ros-f | 12 | 80 | 1382.1 | 906.6 | 31.49 | 31.02 |
| ros-z | 12 | 60 | 1382.1 | 906.6 | 30.59 | 30.12 |
| zenoh | 9 | 14 | 665.7 | 486.5 | 26.60 | 23.07 |

## Wrapper, RMW and transport libraries

Selected libraries in KiB, already counted in the totals above. Static code is included in the ELF that contains it.

| Mode | File | As built | Stripped |
|---|---|---:|---:|
| autosar | `libddsc.so.11.1.0` | 1927.7 | 1713.0 |
| autosar | `libddscxx.so.11.1.0` | 1598.0 | 1197.3 |
| autosar | `libiceoryx_hoofs.so` | 359.9 | 296.7 |
| autosar | `libiceoryx_platform.so` | 16.6 | 14.1 |
| autosar | `libiceoryx_posh.so` | 715.6 | 613.7 |
| autosar | `liblwrcl.so` | 3733.5 | 2857.4 |
| autosar | `libvsomeip3.so.3.8.0` | 94226.5 | 3572.0 |
| autosar | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| cyclone | `libddsc.so.11.1.0` | 1927.7 | 1713.0 |
| cyclone | `libddscxx.so.11.1.0` | 1598.0 | 1197.3 |
| cyclone | `liblwrcl.so` | 3288.2 | 2479.7 |
| cyclone | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| fast | `libfastcdr.so.2.3.8` | 131.3 | 99.0 |
| fast | `libfastdds.so.3.6.3.0` | 15983.7 | 13090.2 |
| fast | `liblwrcl.so` | 1454.4 | 1119.2 |
| fast | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| native | `liblwrcl_native.so` | 1138.0 | 931.6 |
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
| ros-f | `libfastcdr.so.2.2.9` | 95.0 | 95.0 |
| ros-f | `libfastrtps.so.2.14.8` | 9080.0 | 9080.0 |
| ros-f | `librclcpp.so` | 2595.7 | 2595.7 |
| ros-f | `librmw_dds_common.so` | 127.4 | 127.4 |
| ros-f | `librmw_dds_common__rosidl_generator_c.so` | 32.0 | 32.0 |
| ros-f | `librmw_dds_common__rosidl_typesupport_cpp.so` | 18.2 | 18.2 |
| ros-f | `librmw_dds_common__rosidl_typesupport_fastrtps_cpp.so` | 30.9 | 30.9 |
| ros-f | `librmw_dds_common__rosidl_typesupport_introspection_cpp.so` | 27.3 | 27.3 |
| ros-f | `librmw_fastrtps_cpp.so` | 256.3 | 256.3 |
| ros-f | `librmw_fastrtps_shared_cpp.so` | 473.4 | 473.4 |
| ros-f | `librmw_implementation.so` | 46.4 | 46.4 |
| ros-z | `libfastcdr.so.2.2.9` | 95.0 | 95.0 |
| ros-z | `librclcpp.so` | 2595.7 | 2595.7 |
| ros-z | `librmw_implementation.so` | 46.4 | 46.4 |
| ros-z | `librmw_zenoh_cpp.so` | 448.8 | 448.8 |
| ros-z | `libzenohc.so` | 15640.0 | 15640.0 |
| zenoh | `liblwrcl.so` | 1490.5 | 1197.1 |
| zenoh | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| zenoh | `libzenohc.so` | 17652.8 | 14755.2 |

## Clean Release wrapper builds

| Backend | Jobs | Runs | Median (s) | Range (s) |
|---|---:|---:|---:|---:|
| adaptive-autosar | 2 | 3 | 22.50 | 21.81–22.89 |
| cyclonedds | 2 | 3 | 18.20 | 17.95–18.29 |
| fastdds | 2 | 3 | 10.56 | 10.11–10.62 |
| native | 2 | 3 | 9.61 | 9.51–9.76 |
| zenoh | 2 | 3 | 12.48 | 12.31–12.62 |
