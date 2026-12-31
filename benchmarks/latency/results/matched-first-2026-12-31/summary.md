# Same-host delivery

Counts are totals across 3 runs. Other values are medians of trial statistics.
Latency in µs covers received samples. Brackets show the range of trial p50s.
Memory in MiB includes both endpoints. See the [protocol](../../README.md).

## local / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cyclone | middleware | 3.1 | 22.1 [21.8–22.6] | 32.5 | 115.6 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 3.62 | 5.9 | 10.7 | 331.2 |
| ros-c | middleware | 3.6 | 27.6 [25.8–27.7] | 38.9 | 155.6 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 4.52 | 11.9 | 17.2 | 772.7 |
| ros-z | middleware | 4.3 | 35.6 [35.0–37.0] | 52.8 | 144.7 | 1000.00 | 12000 / 12000 | 0 | 0 | 1 | 5.62 | 15.2 | 23.9 | 596.6 |
| zenoh | middleware | 2.7 | 18.0 [16.4–20.2] | 24.6 | 51.3 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 2.80 | 11.6 | 15.4 | 491.8 |

## local / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cyclone | middleware | 197.3 | 317.1 [226.9–795.6] | 1040.3 | 1133.5 | 30.00 | 360 / 360 | 0 | 0 | 0 | 1.97 | 7.4 | 12.0 | 396.6 |
| ros-c | middleware | 153.9 | 754.6 [268.1–827.7] | 852.7 | 946.5 | 30.00 | 360 / 360 | 0 | 0 | 0 | 2.91 | 12.9 | 18.0 | 773.3 |
| ros-z | middleware | 69.4 | 165.0 [80.1–189.2] | 268.8 | 371.1 | 30.00 | 360 / 360 | 0 | 0 | 0 | 0.78 | 43.1 | 51.7 | 755.9 |
| zenoh | middleware | 71.1 | 202.9 [146.0–209.8] | 294.3 | 399.2 | 30.00 | 360 / 360 | 0 | 0 | 0 | 0.88 | 38.3 | 42.1 | 650.5 |

## ipc / string

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cyclone | middleware | 7.7 | 15.4 [9.7–68.7] | 26.0 | 62.8 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 2.52 | 7.5 | 21.3 | 710.3 |
| ros-c | middleware | 7.4 | 9.8 [9.7–63.3] | 20.9 | 70.4 | 1000.00 | 12000 / 12000 | 0 | 0 | 0 | 1.70 | 15.4 | 34.4 | 1473.3 |
| ros-z | middleware | 31.4 | 237.5 [211.9–250.9] | 349.5 | 510.3 | 1000.00 | 11999 / 12000 | 1 | 0 | 10 | 14.96 | 20.1 | 47.5 | 1121.1 |
| zenoh | middleware | 32.3 | 254.8 [245.0–255.8] | 358.9 | 483.7 | 1000.00 | 12000 / 12000 | 0 | 0 | 2 | 15.12 | 13.1 | 30.5 | 911.6 |

## ipc / image

| Mode | Path | Min | p50 [range] | p90 | p99 | Hz | Received / scheduled | Missed | Lost | Late | CPU % | PSS | RSS | VmSize |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cyclone | middleware | 224.3 | 892.4 [437.1–1044.8] | 1010.7 | 1196.3 | 30.00 | 360 / 360 | 0 | 0 | 0 | 3.68 | 10.9 | 24.7 | 709.9 |
| ros-c | middleware | 231.9 | 1020.7 [999.6–1192.1] | 1335.8 | 1506.0 | 30.00 | 360 / 360 | 0 | 0 | 0 | 4.98 | 18.1 | 37.2 | 1472.4 |
| ros-z | middleware | 385.1 | 1262.7 [1202.0–1491.0] | 1735.2 | 2140.6 | 30.00 | 360 / 360 | 0 | 0 | 0 | 3.87 | 49.2 | 77.1 | 1280.6 |
| zenoh | middleware | 329.1 | 1299.8 [1203.6–1454.8] | 1814.5 | 2457.4 | 30.00 | 360 / 360 | 0 | 0 | 0 | 3.74 | 42.4 | 59.9 | 1070.1 |

## Transmit schedule

Delay runs from the scheduled slot start to publish, including preparation. Miss counts show where the sender observed the expired slot.

| Mode | Scope | Payload | Delay p99 (µs) | Busy | Wake | Prepare | Unknown |
|---|---|---|---:|---:|---:|---:|---:|
| cyclone | ipc | image | 140.7 | 0 | 0 | 0 | 0 |
| cyclone | ipc | string | 58.0 | 0 | 0 | 0 | 0 |
| cyclone | local | image | 201.5 | 0 | 0 | 0 | 0 |
| cyclone | local | string | 81.4 | 0 | 0 | 0 | 0 |
| ros-c | ipc | image | 482.7 | 0 | 0 | 0 | 0 |
| ros-c | ipc | string | 57.8 | 0 | 0 | 0 | 0 |
| ros-c | local | image | 497.1 | 0 | 0 | 0 | 0 |
| ros-c | local | string | 150.5 | 0 | 0 | 0 | 0 |
| ros-z | ipc | image | 192.1 | 0 | 0 | 0 | 0 |
| ros-z | ipc | string | 73.9 | 0 | 1 | 0 | 0 |
| ros-z | local | image | 147.3 | 0 | 0 | 0 | 0 |
| ros-z | local | string | 84.4 | 0 | 0 | 0 | 0 |
| zenoh | ipc | image | 202.3 | 0 | 0 | 0 | 0 |
| zenoh | ipc | string | 77.9 | 0 | 0 | 0 | 0 |
| zenoh | local | image | 193.1 | 0 | 0 | 0 | 0 |
| zenoh | local | string | 76.6 | 0 | 0 | 0 | 0 |

## External processes

Zenoh uses rmw_zenohd. AUTOSAR uses iceoryx RouDi. Combined values are medians of trial sums.
The endpoint-only tables above exclude these processes.

| Mode | Scope | Payload | Daemon CPU % | PSS MiB | RSS MiB | VmSize MiB | Combined CPU % | Combined PSS MiB |
|---|---|---|---:|---:|---:|---:|---:|---:|
| ros-z | ipc | image | 2.842 | 6.2 | 16.0 | 484.0 | 6.50 | 55.4 |
| ros-z | ipc | string | 14.675 | 5.5 | 15.1 | 484.0 | 29.64 | 25.6 |
| ros-z | local | image | 0.006 | 6.8 | 15.0 | 484.0 | 0.78 | 49.8 |
| ros-z | local | string | 0.010 | 6.8 | 15.0 | 484.0 | 5.62 | 22.0 |
| zenoh | ipc | image | 3.100 | 12.1 | 15.9 | 484.0 | 6.89 | 54.6 |
| zenoh | ipc | string | 16.020 | 11.4 | 15.2 | 484.0 | 31.20 | 24.5 |
| zenoh | local | image | 0.011 | 11.2 | 14.9 | 484.0 | 0.90 | 49.5 |
| zenoh | local | string | 0.009 | 11.2 | 15.0 | 484.0 | 2.81 | 22.7 |

## Observed files

| Mode | Direct dependencies | Loaded DSOs | Executable KiB | Stripped KiB | Total MiB | Stripped total MiB |
|---|---:|---:|---:|---:|---:|---:|
| cyclone | 10 | 17 | 623.0 | 422.4 | 18.99 | 17.16 |
| ros-c | 12 | 69 | 1382.1 | 906.6 | 23.11 | 22.65 |
| ros-z | 12 | 60 | 1382.1 | 906.6 | 30.59 | 30.12 |
| zenoh | 9 | 14 | 638.9 | 458.5 | 26.03 | 22.48 |

## Wrapper, RMW and transport libraries

Selected libraries in KiB, already counted in the totals above. Static code is included in the ELF that contains it.

| Mode | File | As built | Stripped |
|---|---|---:|---:|
| cyclone | `libddsc.so.11.1.0` | 1927.7 | 1713.0 |
| cyclone | `libddscxx.so.11.1.0` | 1598.0 | 1197.3 |
| cyclone | `liblwrcl.so` | 2126.5 | 1294.1 |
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
| zenoh | `liblwrcl.so` | 932.3 | 630.2 |
| zenoh | `libyaml-cpp.so.0.9.0` | 604.0 | 533.4 |
| zenoh | `libzenohc.so` | 17652.8 | 14755.2 |
