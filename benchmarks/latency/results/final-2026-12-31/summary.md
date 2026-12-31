# Same-host delivery

Counts are totals across 5 runs. Other values are medians of trial statistics.
Latency in µs covers received samples. Brackets show the range of trial p50s.
Memory in MiB includes both endpoints. See the [protocol](../../README.md).

## local / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 5.5 | 40.0 [35.5–43.6] | 54.7 | 106.2 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 6.67 | 7.2 | 13.2 | 454.5 |
| cyclone | middleware | 3.1 | 23.0 [22.4–24.1] | 30.9 | 68.9 | 1000.00 | 19998 / 20000 | 2 | 0 | 1 | 3.57 | 6.0 | 10.8 | 331.1 |
| fast | middleware | 3.8 | 26.2 [25.5–27.1] | 35.5 | 85.7 | 1000.00 | 19999 / 20000 | 1 | 0 | 0 | 3.94 | 17.6 | 22.8 | 322.5 |
| native | local | 2.3 | 17.1 [14.9–17.5] | 21.3 | 46.4 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 2.55 | 2.2 | 5.7 | 80.7 |
| ros-c | middleware | 3.7 | 27.2 [26.0–28.6] | 35.4 | 84.3 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 4.49 | 12.0 | 17.3 | 772.7 |
| ros-f | middleware | 5.0 | 38.8 [34.8–42.2] | 47.4 | 87.4 | 1000.00 | 19997 / 20000 | 3 | 0 | 0 | 6.57 | 23.1 | 28.7 | 414.0 |
| ros-z | middleware | 4.2 | 35.4 [34.8–35.9] | 43.8 | 97.9 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 5.57 | 15.1 | 23.8 | 596.6 |
| zenoh | middleware | 2.6 | 19.7 [14.9–21.4] | 27.1 | 55.4 | 1000.00 | 19999 / 20000 | 1 | 0 | 0 | 3.14 | 11.6 | 15.4 | 491.8 |

## local / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 228.5 | 940.1 [748.6–1067.9] | 1179.4 | 1522.3 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.17 | 8.1 | 14.3 | 454.7 |
| cyclone | middleware | 210.0 | 932.1 [782.1–1008.7] | 1061.5 | 1178.5 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.06 | 7.7 | 12.3 | 396.5 |
| fast | middleware | 76.2 | 199.6 [188.3–252.4] | 254.5 | 322.7 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.78 | 18.4 | 23.7 | 323.0 |
| native | local | 8.8 | 27.9 [24.6–40.4] | 46.8 | 122.1 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.24 | 2.7 | 6.2 | 81.0 |
| ros-c | middleware | 157.6 | 751.7 [524.5–787.3] | 868.1 | 1110.0 | 30.00 | 600 / 600 | 0 | 0 | 0 | 2.99 | 12.8 | 17.9 | 773.3 |
| ros-f | middleware | 96.0 | 224.0 [203.1–265.2] | 315.0 | 372.8 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.00 | 24.5 | 30.0 | 415.1 |
| ros-z | middleware | 73.4 | 222.9 [188.9–240.8] | 289.0 | 368.9 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.94 | 43.1 | 51.8 | 755.9 |
| zenoh | middleware | 59.2 | 166.6 [164.9–200.1] | 227.0 | 307.7 | 30.00 | 600 / 600 | 0 | 0 | 0 | 0.66 | 12.4 | 16.2 | 492.5 |

## ipc / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 5.5 | 43.0 [33.6–54.9] | 57.2 | 102.6 | 1000.00 | 19997 / 20000 | 3 | 0 | 2 | 7.08 | 9.6 | 25.9 | 757.1 |
| cyclone | middleware | 7.9 | 58.5 [51.1–70.4] | 72.6 | 154.8 | 1000.00 | 19999 / 20000 | 1 | 0 | 3 | 8.65 | 7.5 | 21.2 | 710.3 |
| fast | middleware | 6.9 | 52.0 [42.0–54.2] | 66.4 | 131.8 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 6.42 | 21.8 | 45.9 | 757.6 |
| native | uds | 4.1 | 30.6 [26.7–31.2] | 37.4 | 69.2 | 1000.00 | 19999 / 20000 | 1 | 0 | 1 | 4.25 | 2.8 | 11.2 | 89.3 |
| ros-c | middleware | 7.8 | 59.8 [49.0–60.6] | 76.8 | 137.3 | 1000.00 | 20000 / 20000 | 0 | 0 | 7 | 7.73 | 15.4 | 34.3 | 1473.3 |
| ros-f | middleware | 8.2 | 63.8 [56.0–75.1] | 77.6 | 177.5 | 1000.00 | 20000 / 20000 | 0 | 0 | 0 | 9.33 | 31.6 | 58.0 | 1461.2 |
| ros-z | middleware | 30.7 | 246.1 [227.5–254.2] | 353.6 | 494.7 | 1000.00 | 19998 / 20000 | 2 | 0 | 12 | 15.25 | 20.1 | 47.5 | 1121.1 |
| zenoh | middleware | 30.7 | 254.5 [217.6–259.6] | 352.8 | 506.9 | 1000.00 | 19999 / 20000 | 1 | 0 | 10 | 14.79 | 13.1 | 30.6 | 911.6 |

## ipc / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 223.7 | 980.2 [792.3–1047.0] | 1164.5 | 1270.0 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.26 | 10.5 | 27.3 | 757.0 |
| cyclone | middleware | 216.1 | 915.3 [477.4–966.3] | 1046.2 | 1180.1 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.63 | 11.2 | 24.9 | 709.9 |
| fast | middleware | 119.8 | 370.4 [348.7–380.7] | 473.8 | 535.1 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.47 | 23.0 | 47.3 | 758.1 |
| native | shm | 99.5 | 380.2 [331.9–393.4] | 452.6 | 634.2 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.11 | 3.5 | 12.1 | 161.7 |
| ros-c | middleware | 243.2 | 1195.0 [819.4–1284.8] | 1356.9 | 1460.8 | 30.00 | 600 / 600 | 0 | 0 | 0 | 5.40 | 18.1 | 37.2 | 1472.4 |
| ros-f | middleware | 159.7 | 427.4 [370.4–457.7] | 528.4 | 626.6 | 30.00 | 600 / 600 | 0 | 0 | 0 | 1.85 | 33.4 | 60.6 | 1463.0 |
| ros-z | middleware | 315.8 | 1233.6 [854.6–1275.0] | 1839.5 | 2245.5 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.71 | 49.3 | 77.1 | 1280.6 |
| zenoh | middleware | 316.8 | 1155.0 [1101.0–1552.4] | 1823.5 | 2281.6 | 30.00 | 600 / 600 | 0 | 0 | 0 | 3.26 | 16.0 | 33.4 | 911.9 |

## Transmit schedule

Delay runs from the scheduled slot start to publish, including preparation. Miss counts show where the sender observed the expired slot.

| Mode | Scope | Payload | Delay p99 (µs) | Busy | Wake | Prepare | Unknown |
|---|---|---|---:|---:|---:|---:|---:|
| autosar | ipc | image | 185.5 | 0 | 0 | 0 | 0 |
| autosar | ipc | string | 81.5 | 0 | 3 | 0 | 0 |
| autosar | local | image | 206.8 | 0 | 0 | 0 | 0 |
| autosar | local | string | 75.0 | 0 | 0 | 0 | 0 |
| cyclone | ipc | image | 194.3 | 0 | 0 | 0 | 0 |
| cyclone | ipc | string | 77.0 | 0 | 1 | 0 | 0 |
| cyclone | local | image | 196.6 | 0 | 0 | 0 | 0 |
| cyclone | local | string | 80.1 | 0 | 2 | 0 | 0 |
| fast | ipc | image | 179.2 | 0 | 0 | 0 | 0 |
| fast | ipc | string | 77.0 | 0 | 0 | 0 | 0 |
| fast | local | image | 188.8 | 0 | 0 | 0 | 0 |
| fast | local | string | 76.7 | 0 | 1 | 0 | 0 |
| native | ipc | image | 120.2 | 0 | 0 | 0 | 0 |
| native | ipc | string | 77.5 | 0 | 1 | 0 | 0 |
| native | local | image | 141.5 | 0 | 0 | 0 | 0 |
| native | local | string | 74.2 | 0 | 0 | 0 | 0 |
| ros-c | ipc | image | 444.8 | 0 | 0 | 0 | 0 |
| ros-c | ipc | string | 76.8 | 0 | 0 | 0 | 0 |
| ros-c | local | image | 505.1 | 0 | 0 | 0 | 0 |
| ros-c | local | string | 80.1 | 0 | 0 | 0 | 0 |
| ros-f | ipc | image | 196.8 | 0 | 0 | 0 | 0 |
| ros-f | ipc | string | 72.7 | 0 | 0 | 0 | 0 |
| ros-f | local | image | 183.9 | 0 | 0 | 0 | 0 |
| ros-f | local | string | 75.0 | 0 | 3 | 0 | 0 |
| ros-z | ipc | image | 188.5 | 0 | 0 | 0 | 0 |
| ros-z | ipc | string | 78.9 | 0 | 2 | 0 | 0 |
| ros-z | local | image | 155.5 | 0 | 0 | 0 | 0 |
| ros-z | local | string | 75.5 | 0 | 0 | 0 | 0 |
| zenoh | ipc | image | 186.9 | 0 | 0 | 0 | 0 |
| zenoh | ipc | string | 74.4 | 0 | 1 | 0 | 0 |
| zenoh | local | image | 192.8 | 0 | 0 | 0 | 0 |
| zenoh | local | string | 77.6 | 0 | 1 | 0 | 0 |

## External processes

Zenoh uses rmw_zenohd. AUTOSAR uses iceoryx RouDi. Combined values are medians of trial sums.
The endpoint-only tables above exclude these processes.

| Mode | Scope | Payload | Daemon CPU % | PSS MiB | RSS MiB | VmSize MiB | Combined CPU % | Combined PSS MiB |
|---|---|---|---:|---:|---:|---:|---:|---:|
| autosar | ipc | image | 0.154 | 208.4 | 213.6 | 322.2 | 3.43 | 218.9 |
| autosar | ipc | string | 0.147 | 208.6 | 213.7 | 322.2 | 7.24 | 218.2 |
| autosar | local | image | 0.130 | 208.6 | 213.6 | 322.2 | 3.33 | 216.7 |
| autosar | local | string | 0.101 | 208.8 | 213.6 | 322.2 | 6.77 | 216.0 |
| ros-z | ipc | image | 2.939 | 6.2 | 16.0 | 484.0 | 6.54 | 55.5 |
| ros-z | ipc | string | 15.992 | 5.5 | 15.2 | 484.0 | 30.59 | 25.6 |
| ros-z | local | image | 0.008 | 6.8 | 15.0 | 484.0 | 0.95 | 49.9 |
| ros-z | local | string | 0.012 | 6.8 | 15.0 | 484.0 | 5.58 | 21.9 |
| zenoh | ipc | image | 2.605 | 12.1 | 15.9 | 484.0 | 5.86 | 28.2 |
| zenoh | ipc | string | 16.047 | 11.4 | 15.2 | 484.0 | 30.56 | 24.5 |
| zenoh | local | image | 0.011 | 11.2 | 14.9 | 484.0 | 0.67 | 23.5 |
| zenoh | local | string | 0.011 | 11.2 | 14.9 | 484.0 | 3.15 | 22.8 |

## Observed files

| Mode | Direct dependencies | Loaded DSOs | Executable KiB | Stripped KiB | Total MiB | Stripped total MiB |
|---|---:|---:|---:|---:|---:|---:|
| autosar | 10 | 26 | 708.8 | 494.4 | 113.16 | 22.52 |
| cyclone | 10 | 17 | 607.8 | 414.4 | 18.92 | 17.12 |
| fast | 7 | 19 | 351.3 | 246.4 | 160.26 | 30.68 |
| native | 8 | 13 | 354.6 | 258.4 | 8.28 | 7.73 |
| ros-c | 12 | 69 | 1382.1 | 906.6 | 23.11 | 22.65 |
| ros-f | 12 | 80 | 1382.1 | 906.6 | 31.49 | 31.02 |
| ros-z | 12 | 60 | 1382.1 | 906.6 | 30.59 | 30.12 |
| zenoh | 9 | 14 | 661.9 | 470.5 | 26.07 | 22.51 |

## Wrapper, RMW and transport libraries

Selected libraries in KiB, already counted in the totals above. Static code is included in the ELF that contains it.

| Mode | File | As built | Stripped |
|---|---|---:|---:|
| autosar | `libddsc.so.11.1.0` | 1927.7 | 1713.0 |
| autosar | `libddscxx.so.11.1.0` | 1598.0 | 1197.3 |
| autosar | `libiceoryx_hoofs.so` | 359.9 | 296.7 |
| autosar | `libiceoryx_platform.so` | 16.6 | 14.1 |
| autosar | `libiceoryx_posh.so` | 715.6 | 613.7 |
| autosar | `liblwrcl.so` | 2518.9 | 1587.3 |
| autosar | `libvsomeip3.so.3.8.0` | 94226.5 | 3572.0 |
| autosar | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| cyclone | `libddsc.so.11.1.0` | 1927.7 | 1713.0 |
| cyclone | `libddscxx.so.11.1.0` | 1598.0 | 1197.3 |
| cyclone | `liblwrcl.so` | 2071.8 | 1266.1 |
| cyclone | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| fast | `libfastcdr.so.2.3.8` | 131.3 | 99.0 |
| fast | `libfastdds.so.3.6.3.0` | 15983.7 | 13090.2 |
| fast | `liblwrcl.so` | 894.5 | 549.0 |
| fast | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| native | `liblwrcl_native.so` | 700.6 | 477.1 |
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
| zenoh | `liblwrcl.so` | 951.7 | 642.3 |
| zenoh | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| zenoh | `libzenohc.so` | 17652.8 | 14755.2 |
