# Same-host delivery

Counts are totals across 3 runs. Other values are medians of trial statistics.
Latency in µs covers received samples. Brackets show the range of trial p50s.
Memory in MiB includes both endpoints. See the [protocol](../../README.md).

## local / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 5.3 | 43.4 [42.4–50.1] | 59.9 | 146.9 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 7.54 | 7.2 | 13.2 | 454.5 |
| cyclone | middleware | 3.1 | 23.1 [22.5–24.4] | 29.6 | 115.1 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 3.66 | 6.0 | 10.8 | 331.2 |
| fast | middleware | 3.7 | 26.6 [26.6–27.0] | 34.3 | 95.6 | 1000.00 | 11998 / 12000 | 2 | 0 | 0 | 4.00 | 17.7 | 22.9 | 322.5 |
| native | local | 2.3 | 17.3 [14.5–17.5] | 20.6 | 32.5 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 2.78 | 2.2 | 5.7 | 80.7 |
| ros-c | middleware | 3.6 | 26.9 [26.8–27.3] | 35.2 | 106.9 | 1000.00 | 11999 / 12000 | 1 | 0 | 3 | 4.38 | 11.9 | 17.2 | 772.7 |
| ros-f | middleware | 4.9 | 39.9 [39.4–52.9] | 56.6 | 191.6 | 1000.00 | 11998 / 12000 | 2 | 0 | 1 | 7.16 | 23.2 | 28.8 | 414.0 |
| ros-z | middleware | 4.3 | 33.5 [32.6–35.3] | 46.7 | 109.6 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 4.96 | 15.1 | 23.9 | 596.5 |
| zenoh | middleware | 2.6 | 18.9 [17.8–19.8] | 27.2 | 53.6 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 2.99 | 11.6 | 15.4 | 491.8 |

## local / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 236.4 | 965.1 [815.0–1041.7] | 1141.3 | 1396.7 | 30.00 | 360 / 360 | 0 | 0 | 0 | 3.30 | 8.1 | 14.3 | 454.7 |
| cyclone | middleware | 207.6 | 925.4 [881.3–1018.4] | 1105.3 | 1198.4 | 30.00 | 360 / 360 | 0 | 0 | 0 | 3.12 | 7.8 | 12.4 | 396.6 |
| fast | middleware | 76.8 | 182.6 [182.1–209.8] | 251.7 | 314.2 | 30.00 | 360 / 360 | 0 | 0 | 0 | 0.74 | 18.4 | 23.7 | 323.0 |
| native | local | 10.1 | 33.2 [29.5–35.7] | 84.5 | 137.7 | 30.00 | 360 / 360 | 0 | 0 | 0 | 0.25 | 2.7 | 6.2 | 81.0 |
| ros-c | middleware | 155.7 | 736.7 [604.4–758.9] | 879.1 | 954.2 | 30.00 | 360 / 360 | 0 | 0 | 0 | 2.81 | 12.8 | 18.0 | 773.3 |
| ros-f | middleware | 98.2 | 267.0 [214.8–282.4] | 338.2 | 402.2 | 30.00 | 360 / 360 | 0 | 0 | 0 | 1.07 | 24.5 | 30.1 | 415.1 |
| ros-z | middleware | 84.9 | 219.5 [210.1–247.4] | 304.0 | 378.0 | 30.00 | 360 / 360 | 0 | 0 | 0 | 0.96 | 43.0 | 51.8 | 756.0 |
| zenoh | middleware | 74.2 | 182.5 [181.3–182.8] | 292.0 | 339.1 | 30.00 | 360 / 360 | 0 | 0 | 0 | 0.77 | 38.5 | 42.4 | 650.6 |

## ipc / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 5.4 | 43.3 [8.3–45.1] | 58.4 | 116.4 | 1000.00 | 11998 / 12000 | 2 | 0 | 1 | 7.38 | 9.7 | 26.0 | 757.1 |
| cyclone | middleware | 8.1 | 61.3 [9.7–75.5] | 74.4 | 119.0 | 1000.00 | 12000 / 12000 | 0 | 0 | 2 | 9.21 | 7.6 | 21.3 | 710.4 |
| fast | middleware | 6.9 | 48.5 [9.6–64.6] | 72.0 | 155.1 | 1000.00 | 11998 / 12000 | 2 | 0 | 1 | 6.10 | 21.9 | 46.1 | 757.6 |
| native | uds | 3.9 | 29.2 [27.6–30.0] | 37.9 | 80.0 | 1000.00 | 11998 / 12000 | 2 | 0 | 0 | 4.08 | 2.8 | 11.3 | 89.3 |
| ros-c | middleware | 7.4 | 50.0 [15.1–50.9] | 66.3 | 129.6 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 6.55 | 15.4 | 34.4 | 1473.3 |
| ros-f | middleware | 7.8 | 60.7 [12.1–63.0] | 81.1 | 175.2 | 999.75 | 11998 / 12000 | 2 | 0 | 1 | 8.82 | 31.6 | 58.1 | 1461.2 |
| ros-z | middleware | 31.1 | 213.0 [41.3–257.9] | 297.9 | 448.7 | 1000.00 | 12000 / 12000 | 0 | 0 | 5 | 12.48 | 20.1 | 47.6 | 1121.1 |
| zenoh | middleware | 29.3 | 229.1 [43.0–251.3] | 320.0 | 468.7 | 1000.00 | 12000 / 12000 | 0 | 0 | 2 | 13.64 | 13.1 | 30.5 | 911.6 |

## ipc / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| autosar | middleware | 208.7 | 857.3 [258.2–1009.0] | 1140.0 | 1236.9 | 30.00 | 360 / 360 | 0 | 0 | 0 | 3.09 | 10.6 | 27.3 | 757.0 |
| cyclone | middleware | 212.7 | 872.9 [786.6–969.5] | 1050.4 | 1209.8 | 30.00 | 360 / 360 | 0 | 0 | 0 | 3.61 | 11.1 | 24.9 | 709.9 |
| fast | middleware | 87.6 | 355.8 [147.7–388.5] | 462.9 | 503.5 | 30.00 | 360 / 360 | 0 | 0 | 0 | 1.33 | 22.9 | 47.1 | 758.1 |
| native | shm | 84.1 | 346.3 [111.6–398.2] | 426.3 | 552.6 | 30.00 | 360 / 360 | 0 | 0 | 0 | 2.89 | 3.5 | 12.2 | 161.7 |
| ros-c | middleware | 239.1 | 1161.4 [1076.4–1251.8] | 1419.8 | 1697.3 | 30.00 | 360 / 360 | 0 | 0 | 0 | 5.47 | 18.1 | 37.2 | 1472.3 |
| ros-f | middleware | 149.6 | 461.8 [446.6–475.3] | 554.4 | 632.5 | 30.00 | 360 / 360 | 0 | 0 | 0 | 1.95 | 33.3 | 60.5 | 1463.0 |
| ros-z | middleware | 395.4 | 1273.1 [476.8–1382.6] | 1556.6 | 1839.2 | 30.00 | 360 / 360 | 0 | 0 | 0 | 3.77 | 49.4 | 77.2 | 1280.7 |
| zenoh | middleware | 393.9 | 1418.2 [614.1–1461.7] | 1929.1 | 2372.1 | 30.00 | 360 / 360 | 0 | 0 | 0 | 4.08 | 41.7 | 59.2 | 1070.2 |

## Transmit schedule

Delay runs from the scheduled slot start to publish, including preparation. Miss counts show where the sender observed the expired slot.

| Mode | Scope | Payload | Delay p99 (µs) | Busy | Wake | Prepare | Unknown |
|---|---|---|---:|---:|---:|---:|---:|
| autosar | ipc | image | 194.6 | 0 | 0 | 0 | 0 |
| autosar | ipc | string | 74.5 | 0 | 2 | 0 | 0 |
| autosar | local | image | 188.2 | 0 | 0 | 0 | 0 |
| autosar | local | string | 84.5 | 0 | 0 | 0 | 0 |
| cyclone | ipc | image | 191.7 | 0 | 0 | 0 | 0 |
| cyclone | ipc | string | 73.8 | 0 | 0 | 0 | 0 |
| cyclone | local | image | 206.5 | 0 | 0 | 0 | 0 |
| cyclone | local | string | 73.6 | 0 | 0 | 0 | 0 |
| fast | ipc | image | 130.4 | 0 | 0 | 0 | 0 |
| fast | ipc | string | 76.8 | 0 | 2 | 0 | 0 |
| fast | local | image | 121.3 | 0 | 0 | 0 | 0 |
| fast | local | string | 74.4 | 0 | 2 | 0 | 0 |
| native | ipc | image | 138.0 | 0 | 0 | 0 | 0 |
| native | ipc | string | 81.4 | 0 | 2 | 0 | 0 |
| native | local | image | 191.3 | 0 | 0 | 0 | 0 |
| native | local | string | 76.2 | 0 | 0 | 0 | 0 |
| ros-c | ipc | image | 505.2 | 0 | 0 | 0 | 0 |
| ros-c | ipc | string | 74.1 | 0 | 0 | 0 | 0 |
| ros-c | local | image | 460.3 | 0 | 0 | 0 | 0 |
| ros-c | local | string | 77.8 | 0 | 1 | 0 | 0 |
| ros-f | ipc | image | 200.4 | 0 | 0 | 0 | 0 |
| ros-f | ipc | string | 76.4 | 0 | 2 | 0 | 0 |
| ros-f | local | image | 136.2 | 0 | 0 | 0 | 0 |
| ros-f | local | string | 119.5 | 0 | 2 | 0 | 0 |
| ros-z | ipc | image | 132.5 | 0 | 0 | 0 | 0 |
| ros-z | ipc | string | 73.0 | 0 | 0 | 0 | 0 |
| ros-z | local | image | 164.5 | 0 | 0 | 0 | 0 |
| ros-z | local | string | 77.8 | 0 | 0 | 0 | 0 |
| zenoh | ipc | image | 197.0 | 0 | 0 | 0 | 0 |
| zenoh | ipc | string | 70.2 | 0 | 0 | 0 | 0 |
| zenoh | local | image | 119.8 | 0 | 0 | 0 | 0 |
| zenoh | local | string | 81.9 | 0 | 0 | 0 | 0 |

## External processes

Zenoh uses rmw_zenohd. AUTOSAR uses iceoryx RouDi. Combined values are medians of trial sums.
The endpoint-only tables above exclude these processes.

| Mode | Scope | Payload | Daemon CPU % | PSS MiB | RSS MiB | VmSize MiB | Combined CPU % | Combined PSS MiB |
|---|---|---|---:|---:|---:|---:|---:|---:|
| autosar | ipc | image | 0.169 | 208.4 | 213.7 | 322.2 | 3.26 | 219.0 |
| autosar | ipc | string | 0.157 | 208.6 | 213.6 | 322.2 | 7.54 | 218.2 |
| autosar | local | image | 0.133 | 208.6 | 213.7 | 322.2 | 3.44 | 216.7 |
| autosar | local | string | 0.111 | 208.8 | 213.7 | 322.2 | 7.67 | 216.0 |
| ros-z | ipc | image | 2.763 | 6.2 | 16.0 | 484.0 | 6.53 | 55.5 |
| ros-z | ipc | string | 13.443 | 5.5 | 15.2 | 484.0 | 25.92 | 25.6 |
| ros-z | local | image | 0.012 | 6.8 | 15.0 | 484.0 | 0.97 | 49.8 |
| ros-z | local | string | 0.010 | 6.8 | 15.0 | 484.0 | 4.98 | 21.9 |
| zenoh | ipc | image | 3.184 | 12.1 | 15.9 | 484.0 | 7.26 | 53.9 |
| zenoh | ipc | string | 14.350 | 11.4 | 15.2 | 484.0 | 27.99 | 24.4 |
| zenoh | local | image | 0.012 | 11.2 | 15.0 | 484.0 | 0.78 | 49.7 |
| zenoh | local | string | 0.007 | 11.2 | 15.0 | 484.0 | 2.99 | 22.8 |

## Observed files

| Mode | Direct dependencies | Loaded DSOs | Executable KiB | Stripped KiB | Total MiB | Stripped total MiB |
|---|---:|---:|---:|---:|---:|---:|
| autosar | 10 | 26 | 708.8 | 494.4 | 113.16 | 22.52 |
| cyclone | 10 | 17 | 615.1 | 418.4 | 18.98 | 17.15 |
| fast | 7 | 19 | 351.3 | 246.4 | 160.26 | 30.68 |
| native | 8 | 13 | 354.6 | 258.4 | 8.28 | 7.73 |
| ros-c | 12 | 69 | 1382.1 | 906.6 | 23.11 | 22.65 |
| ros-f | 12 | 80 | 1382.1 | 906.6 | 31.49 | 31.02 |
| ros-z | 12 | 60 | 1382.1 | 906.6 | 30.59 | 30.12 |
| zenoh | 9 | 14 | 638.7 | 458.5 | 26.03 | 22.48 |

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
| cyclone | `liblwrcl.so` | 2126.5 | 1294.1 |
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
| zenoh | `liblwrcl.so` | 932.1 | 630.2 |
| zenoh | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| zenoh | `libzenohc.so` | 17652.8 | 14755.2 |
