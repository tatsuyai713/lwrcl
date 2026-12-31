# 最終計測　2026-12-31

同じPCで LWRCL 5構成と ROS 2 Jazzy 3構成を再実行した。通常通信は8構成 × 4条件 × 5回の160試行。固定長画像は3構成 × 5回の15試行。すべての性能表は各試行で求めた統計量の中央値。送受信数は合計。通常通信の比較対象は同じバックエンド、同じメッセージ、同じプロセス構成に限った。

[通常通信の統計と試行範囲](summary.md) · [固定長画像](fixed.md) · [通常通信CSV](delivery.csv) · [固定長CSV](fixed.csv) · [同方式の比率](ratios.csv) · [ファイル一覧](footprint.csv) · [再現手順](../../README.md#optimized-matrix)

## ROS 2 との比較

ROS 2 Jazzy と LWRCL の各指標を隣り合う列で比較し、小さい方を太字で示す。CPU は論理1コアを100%とし、送受信アプリの全スレッドを合算した。PSS は共有ページを按分した値。外部ルーターを含む場合は別表を参照。

### 遅延（µs）

| 方式 | 条件 | ROS 2 p50 | LWRCL p50 | ROS 2 p99 | LWRCL p99 |
|---|---|---:|---:|---:|---:|
| Cyclone DDS | 同一プロセス String | 27.2 | **23.0** | 84.3 | **68.9** |
| Cyclone DDS | 同一プロセス Image | **751.7** | 932.1 | **1110.0** | 1178.5 |
| Cyclone DDS | IPC String | 59.8 | **58.5** | **137.3** | 154.8 |
| Cyclone DDS | IPC Image | 1195.0 | **915.3** | 1460.8 | **1180.1** |
| Fast DDS | 同一プロセス String | 38.8 | **26.2** | 87.4 | **85.7** |
| Fast DDS | 同一プロセス Image | 224.0 | **199.6** | 372.8 | **322.7** |
| Fast DDS | IPC String | 63.8 | **52.0** | 177.5 | **131.8** |
| Fast DDS | IPC Image | 427.4 | **370.4** | 626.6 | **535.1** |
| Zenoh | 同一プロセス String | 35.4 | **19.7** | 97.9 | **55.4** |
| Zenoh | 同一プロセス Image | 222.9 | **166.6** | 368.9 | **307.7** |
| Zenoh | IPC String | **246.1** | 254.5 | **494.7** | 506.9 |
| Zenoh | IPC Image | 1233.6 | **1155.0** | **2245.5** | 2281.6 |

### CPU 使用率（%）とメモリ（MiB）

| 方式 | 条件 | ROS 2 CPU | LWRCL CPU | ROS 2 PSS | LWRCL PSS |
|---|---|---:|---:|---:|---:|
| Cyclone DDS | 同一プロセス String | 4.49 | **3.57** | 12.00 | **5.98** |
| Cyclone DDS | 同一プロセス Image | **2.99** | 3.06 | 12.83 | **7.72** |
| Cyclone DDS | IPC String | **7.73** | 8.65 | 15.38 | **7.50** |
| Cyclone DDS | IPC Image | 5.40 | **3.63** | 18.09 | **11.21** |
| Fast DDS | 同一プロセス String | 6.57 | **3.94** | 23.12 | **17.56** |
| Fast DDS | 同一プロセス Image | 1.00 | **0.78** | 24.48 | **18.44** |
| Fast DDS | IPC String | 9.33 | **6.42** | 31.56 | **21.85** |
| Fast DDS | IPC Image | 1.85 | **1.47** | 33.35 | **22.98** |
| Zenoh | 同一プロセス String | 5.57 | **3.14** | 15.15 | **11.57** |
| Zenoh | 同一プロセス Image | 0.94 | **0.66** | 43.10 | **12.37** |
| Zenoh | IPC String | 15.25 | **14.79** | 20.07 | **13.08** |
| Zenoh | IPC Image | 3.71 | **3.26** | 49.33 | **15.99** |

### 目標の判定

| 指標 | ROS 2 未満 | ROS 2 の半分以下 |
|---|---:|---:|
| p50 | 10 / 12 | 0 / 12 |
| p99 | 8 / 12 | 0 / 12 |
| CPU | 10 / 12 | 0 / 12 |
| PSS | 12 / 12 | 4 / 12 |

本体サイズを含む全5指標が半分以下で、送信見送り・欠落がない条件は **0/12**。判定には丸め前の値を使用した。

| 方式 | LWRCL KiB | ROS 2 KiB | ROS 2 比 |
|---|---:|---:|---:|
| Cyclone DDS | 1,266.1 | 2,595.7 | 48.78% |
| Fast DDS | 549.0 | 2,595.7 | 21.15% |
| Zenoh | 642.3 | 2,595.7 | 24.74% |

strip 後の liblwrcl.so と librclcpp.so を比較した。本体以外の実行ファイルや依存ライブラリは[実際にロードされたファイルの集計](summary.md#observed-files)に示す。

### Zenoh ルーターを含む比較

各試行で両端とルーターの使用量を足してから中央値を計算した。

| 条件 | ROS 2 CPU % | LWRCL CPU % | ROS 2 PSS MiB | LWRCL PSS MiB |
|---|---:|---:|---:|---:|
| 同一プロセス String | 5.58 | 3.15 | 21.94 | 22.76 |
| 同一プロセス Image | 0.95 | 0.67 | 49.87 | 23.55 |
| IPC String | 30.59 | 30.56 | 25.55 | 24.47 |
| IPC Image | 6.54 | 5.86 | 55.52 | 28.15 |

### 配送状況

| 構成 | 送信枠 | 受信 | 送信見送り | 欠落 | 遅着 |
|---|---:|---:|---:|---:|---:|
| Fast DDS | 41200 | 41199 | 1 | 0 | 0 |
| Zenoh | 41200 | 41198 | 2 | 0 | 10 |
| Cyclone DDS | 41200 | 41197 | 3 | 0 | 4 |
| Native | 41200 | 41199 | 1 | 0 | 1 |
| Adaptive AUTOSAR | 41200 | 41197 | 3 | 0 | 2 |
| ROS 2 Fast DDS | 41200 | 41197 | 3 | 0 | 0 |
| ROS 2 Cyclone DDS | 41200 | 41200 | 0 | 0 | 7 |
| ROS 2 Zenoh | 41200 | 41198 | 2 | 0 | 12 |
| Cyclone DDS Fixed | 600 | 600 | 0 | 0 | 0 |
| Native Fixed | 600 | 600 | 0 | 0 | 0 |
| Native Loan | 600 | 600 | 0 | 0 | 0 |

### 同方式の ROS 2 比較がない構成

Native と AUTOSAR は絶対値と前回比のみ。固定長画像は割り当てと画像の書き込みを含むため、通常の画像配信とは直接比較しない。

| 構成 | 条件 | p50 µs | p99 µs | CPU % | PSS MiB |
|---|---:|---:|---:|---:|---:|
| Adaptive AUTOSAR | IPC Image | 980.2 | 1270.0 | 3.26 | 10.52 |
| Adaptive AUTOSAR | IPC String | 43.0 | 102.6 | 7.08 | 9.60 |
| Adaptive AUTOSAR | 同一プロセス Image | 940.1 | 1522.3 | 3.17 | 8.12 |
| Adaptive AUTOSAR | 同一プロセス String | 40.0 | 106.2 | 6.67 | 7.22 |
| Cyclone DDS Fixed | IPC Image | 974.1 | 1379.2 | 3.95 | 11.63 |
| Native | IPC Image | 380.2 | 634.2 | 3.11 | 3.51 |
| Native | IPC String | 30.6 | 69.2 | 4.25 | 2.76 |
| Native | 同一プロセス Image | 27.9 | 122.1 | 0.24 | 2.66 |
| Native | 同一プロセス String | 17.1 | 46.4 | 2.55 | 2.22 |
| Native Fixed | IPC Image | 261.2 | 397.3 | 2.82 | 3.03 |
| Native Loan | IPC Image | 241.3 | 366.5 | 2.74 | 2.74 |

## 過去の実測との比較

[最適化前](../same-host/summary.md)、直前、今回の3時点を比較した。最適化前は5回。直前は [Cyclone DDS・Zenoh とその ROS 2 版](../matched-2026-12-31/README.md)、[その他の構成と固定長](../tuning-2026-12-31/summary.md)の各3回。測定時刻や試行数が異なり、ROS 2 側にも変動がある。最適化前からはコンパイルオプションも変わっており、実装だけの効果は切り分けられない。

| 構成 | 条件 | 比較対象 | p50 µs | p99 µs | CPU % | PSS MiB |
|---|---|---|---:|---:|---:|---:|
| Adaptive AUTOSAR | IPC Image | 最適化前 | 704.0 | 1268.1 | 2.53 | 11.32 |
| Adaptive AUTOSAR | IPC Image | 直前 | 857.3 | 1236.9 | 3.09 | 10.63 |
| Adaptive AUTOSAR | IPC Image | 今回 | 980.2 | 1270.0 | 3.26 | 10.52 |
| Adaptive AUTOSAR | IPC String | 最適化前 | 26.2 | 100.1 | 4.99 | 10.41 |
| Adaptive AUTOSAR | IPC String | 直前 | 43.3 | 116.4 | 7.38 | 9.70 |
| Adaptive AUTOSAR | IPC String | 今回 | 43.0 | 102.6 | 7.08 | 9.60 |
| Adaptive AUTOSAR | 同一プロセス Image | 最適化前 | 633.0 | 1260.8 | 2.60 | 8.86 |
| Adaptive AUTOSAR | 同一プロセス Image | 直前 | 965.1 | 1396.7 | 3.30 | 8.07 |
| Adaptive AUTOSAR | 同一プロセス Image | 今回 | 940.1 | 1522.3 | 3.17 | 8.12 |
| Adaptive AUTOSAR | 同一プロセス String | 最適化前 | 26.8 | 123.5 | 5.15 | 7.96 |
| Adaptive AUTOSAR | 同一プロセス String | 直前 | 43.4 | 146.9 | 7.54 | 7.18 |
| Adaptive AUTOSAR | 同一プロセス String | 今回 | 40.0 | 106.2 | 6.67 | 7.22 |
| Cyclone DDS | IPC Image | 最適化前 | 660.5 | 1102.0 | 3.04 | 12.15 |
| Cyclone DDS | IPC Image | 直前 | 964.4 | 1125.4 | 3.93 | 11.21 |
| Cyclone DDS | IPC Image | 今回 | 915.3 | 1180.1 | 3.63 | 11.21 |
| Cyclone DDS | IPC String | 最適化前 | 39.3 | 145.2 | 6.70 | 8.46 |
| Cyclone DDS | IPC String | 直前 | 58.1 | 146.2 | 8.60 | 7.51 |
| Cyclone DDS | IPC String | 今回 | 58.5 | 154.8 | 8.65 | 7.50 |
| Cyclone DDS | 同一プロセス Image | 最適化前 | 483.9 | 1102.4 | 1.96 | 8.82 |
| Cyclone DDS | 同一プロセス Image | 直前 | 845.2 | 1386.4 | 2.91 | 7.80 |
| Cyclone DDS | 同一プロセス Image | 今回 | 932.1 | 1178.5 | 3.06 | 7.72 |
| Cyclone DDS | 同一プロセス String | 最適化前 | 15.5 | 69.0 | 2.88 | 6.91 |
| Cyclone DDS | 同一プロセス String | 直前 | 21.9 | 53.6 | 3.26 | 5.94 |
| Cyclone DDS | 同一プロセス String | 今回 | 23.0 | 68.9 | 3.57 | 5.98 |
| Fast DDS | IPC Image | 最適化前 | 365.9 | 591.0 | 1.52 | 22.83 |
| Fast DDS | IPC Image | 直前 | 355.8 | 503.5 | 1.33 | 22.91 |
| Fast DDS | IPC Image | 今回 | 370.4 | 535.1 | 1.47 | 22.98 |
| Fast DDS | IPC String | 最適化前 | 33.1 | 142.5 | 4.98 | 21.74 |
| Fast DDS | IPC String | 直前 | 48.5 | 155.1 | 6.10 | 21.92 |
| Fast DDS | IPC String | 今回 | 52.0 | 131.8 | 6.42 | 21.85 |
| Fast DDS | 同一プロセス Image | 最適化前 | 201.6 | 345.6 | 0.85 | 18.07 |
| Fast DDS | 同一プロセス Image | 直前 | 182.6 | 314.2 | 0.74 | 18.44 |
| Fast DDS | 同一プロセス Image | 今回 | 199.6 | 322.7 | 0.78 | 18.44 |
| Fast DDS | 同一プロセス String | 最適化前 | 18.1 | 95.4 | 3.30 | 17.23 |
| Fast DDS | 同一プロセス String | 直前 | 26.6 | 95.6 | 4.00 | 17.69 |
| Fast DDS | 同一プロセス String | 今回 | 26.2 | 85.7 | 3.94 | 17.56 |
| Cyclone DDS Fixed | IPC Image | 最適化前 | 861.6 | 1549.7 | 3.58 | 12.50 |
| Cyclone DDS Fixed | IPC Image | 直前 | 1011.5 | 1303.7 | 3.91 | 11.55 |
| Cyclone DDS Fixed | IPC Image | 今回 | 974.1 | 1379.2 | 3.95 | 11.63 |
| Native | IPC Image | 最適化前 | 489.9 | 1083.1 | 1.94 | 3.66 |
| Native | IPC Image | 直前 | 346.3 | 552.6 | 2.89 | 3.51 |
| Native | IPC Image | 今回 | 380.2 | 634.2 | 3.11 | 3.51 |
| Native | IPC String | 最適化前 | 19.3 | 63.6 | 3.10 | 3.24 |
| Native | IPC String | 直前 | 29.2 | 80.0 | 4.08 | 2.76 |
| Native | IPC String | 今回 | 30.6 | 69.2 | 4.25 | 2.76 |
| Native | 同一プロセス Image | 最適化前 | 29.2 | 114.3 | 0.26 | 3.12 |
| Native | 同一プロセス Image | 直前 | 33.2 | 137.7 | 0.25 | 2.66 |
| Native | 同一プロセス Image | 今回 | 27.9 | 122.1 | 0.24 | 2.66 |
| Native | 同一プロセス String | 最適化前 | 10.8 | 38.1 | 2.22 | 2.69 |
| Native | 同一プロセス String | 直前 | 17.3 | 32.5 | 2.78 | 2.22 |
| Native | 同一プロセス String | 今回 | 17.1 | 46.4 | 2.55 | 2.22 |
| Native Fixed | IPC Image | 最適化前 | 441.6 | 681.0 | 1.84 | 3.19 |
| Native Fixed | IPC Image | 直前 | 271.8 | 371.6 | 2.53 | 3.03 |
| Native Fixed | IPC Image | 今回 | 261.2 | 397.3 | 2.82 | 3.03 |
| Native Loan | IPC Image | 最適化前 | 630.7 | 984.8 | 2.40 | 2.90 |
| Native Loan | IPC Image | 直前 | 205.1 | 376.4 | 2.30 | 2.74 |
| Native Loan | IPC Image | 今回 | 241.3 | 366.5 | 2.74 | 2.74 |
| ROS 2 Cyclone DDS | IPC Image | 最適化前 | 799.2 | 1410.4 | 3.84 | 18.08 |
| ROS 2 Cyclone DDS | IPC Image | 直前 | 1260.0 | 1741.9 | 5.53 | 18.10 |
| ROS 2 Cyclone DDS | IPC Image | 今回 | 1195.0 | 1460.8 | 5.40 | 18.09 |
| ROS 2 Cyclone DDS | IPC String | 最適化前 | 36.5 | 136.9 | 5.62 | 15.42 |
| ROS 2 Cyclone DDS | IPC String | 直前 | 60.6 | 169.3 | 7.65 | 15.45 |
| ROS 2 Cyclone DDS | IPC String | 今回 | 59.8 | 137.3 | 7.73 | 15.38 |
| ROS 2 Cyclone DDS | 同一プロセス Image | 最適化前 | 565.9 | 1093.5 | 2.55 | 12.83 |
| ROS 2 Cyclone DDS | 同一プロセス Image | 直前 | 712.4 | 990.3 | 2.85 | 12.91 |
| ROS 2 Cyclone DDS | 同一プロセス Image | 今回 | 751.7 | 1110.0 | 2.99 | 12.83 |
| ROS 2 Cyclone DDS | 同一プロセス String | 最適化前 | 17.2 | 90.4 | 3.38 | 11.95 |
| ROS 2 Cyclone DDS | 同一プロセス String | 直前 | 27.8 | 67.3 | 4.47 | 11.92 |
| ROS 2 Cyclone DDS | 同一プロセス String | 今回 | 27.2 | 84.3 | 4.49 | 12.00 |
| ROS 2 Fast DDS | IPC Image | 最適化前 | 474.5 | 691.5 | 1.97 | 33.32 |
| ROS 2 Fast DDS | IPC Image | 直前 | 461.8 | 632.5 | 1.95 | 33.31 |
| ROS 2 Fast DDS | IPC Image | 今回 | 427.4 | 626.6 | 1.85 | 33.35 |
| ROS 2 Fast DDS | IPC String | 最適化前 | 36.3 | 131.6 | 5.88 | 31.52 |
| ROS 2 Fast DDS | IPC String | 直前 | 60.7 | 175.2 | 8.82 | 31.55 |
| ROS 2 Fast DDS | IPC String | 今回 | 63.8 | 177.5 | 9.33 | 31.56 |
| ROS 2 Fast DDS | 同一プロセス Image | 最適化前 | 281.0 | 426.1 | 1.16 | 24.44 |
| ROS 2 Fast DDS | 同一プロセス Image | 直前 | 267.0 | 402.2 | 1.07 | 24.52 |
| ROS 2 Fast DDS | 同一プロセス Image | 今回 | 224.0 | 372.8 | 1.00 | 24.48 |
| ROS 2 Fast DDS | 同一プロセス String | 最適化前 | 25.3 | 112.8 | 5.15 | 23.09 |
| ROS 2 Fast DDS | 同一プロセス String | 直前 | 39.9 | 191.6 | 7.16 | 23.21 |
| ROS 2 Fast DDS | 同一プロセス String | 今回 | 38.8 | 87.4 | 6.57 | 23.12 |
| ROS 2 Zenoh | IPC Image | 最適化前 | 1351.4 | 2365.3 | 3.50 | 49.32 |
| ROS 2 Zenoh | IPC Image | 直前 | 1175.1 | 2125.6 | 3.54 | 49.33 |
| ROS 2 Zenoh | IPC Image | 今回 | 1233.6 | 2245.5 | 3.71 | 49.33 |
| ROS 2 Zenoh | IPC String | 最適化前 | 149.8 | 402.9 | 11.23 | 20.04 |
| ROS 2 Zenoh | IPC String | 直前 | 245.3 | 519.4 | 15.25 | 20.11 |
| ROS 2 Zenoh | IPC String | 今回 | 246.1 | 494.7 | 15.25 | 20.07 |
| ROS 2 Zenoh | 同一プロセス Image | 最適化前 | 234.5 | 418.5 | 1.01 | 43.00 |
| ROS 2 Zenoh | 同一プロセス Image | 直前 | 213.2 | 378.0 | 0.97 | 43.17 |
| ROS 2 Zenoh | 同一プロセス Image | 今回 | 222.9 | 368.9 | 0.94 | 43.10 |
| ROS 2 Zenoh | 同一プロセス String | 最適化前 | 21.2 | 85.1 | 3.68 | 15.10 |
| ROS 2 Zenoh | 同一プロセス String | 直前 | 33.4 | 101.9 | 4.82 | 15.13 |
| ROS 2 Zenoh | 同一プロセス String | 今回 | 35.4 | 97.9 | 5.57 | 15.15 |
| Zenoh | IPC Image | 最適化前 | 1249.4 | 2678.9 | 3.21 | 42.12 |
| Zenoh | IPC Image | 直前 | 1318.2 | 2151.5 | 3.36 | 42.45 |
| Zenoh | IPC Image | 今回 | 1155.0 | 2281.6 | 3.26 | 15.99 |
| Zenoh | IPC String | 最適化前 | 149.6 | 466.7 | 10.96 | 39.73 |
| Zenoh | IPC String | 直前 | 61.8 | 485.9 | 8.12 | 13.11 |
| Zenoh | IPC String | 今回 | 254.5 | 506.9 | 14.79 | 13.08 |
| Zenoh | 同一プロセス Image | 最適化前 | 158.8 | 321.3 | 0.68 | 38.50 |
| Zenoh | 同一プロセス Image | 直前 | 189.9 | 326.6 | 0.81 | 38.51 |
| Zenoh | 同一プロセス Image | 今回 | 166.6 | 307.7 | 0.66 | 12.37 |
| Zenoh | 同一プロセス String | 最適化前 | 13.7 | 60.2 | 2.59 | 38.21 |
| Zenoh | 同一プロセス String | 直前 | 20.5 | 55.4 | 3.31 | 11.55 |
| Zenoh | 同一プロセス String | 今回 | 19.7 | 55.4 | 3.14 | 11.57 |

### 本体サイズの変化（バイト）

| 方式 | 最適化前 | 直前 | 今回 |
|---|---:|---:|---:|
| Adaptive AUTOSAR | 2,926,016 | 1,625,432 | 1,625,432 |
| Cyclone DDS | 2,539,176 | 1,296,504 | 1,296,504 |
| Fast DDS | 1,146,024 | 562,224 | 562,224 |
| Native | 953,936 | 488,560 | 488,560 |
| ROS 2 Cyclone DDS | 2,657,992 | 2,657,992 | 2,657,992 |
| ROS 2 Fast DDS | 2,657,992 | 2,657,992 | 2,657,992 |
| ROS 2 Zenoh | 2,657,992 | 2,657,992 | 2,657,992 |
| Zenoh | 1,225,840 | 645,312 | 657,680 |
## 環境と注意点

- Intel Core i7-14700K、論理 CPU 0–15、ROS_DOMAIN_ID=42。LWRCL は ALL、Release、LWRCL_COMPACT_RELEASE=ON。通常通信は publish の直前から受信コールバック開始までを測った。1秒ウォームアップ後に4秒間、64バイト String を1 kHz、640×480 mono8 Image を30 Hzで送った。
- 送信者と受信者は各1。Best Effort、深さ10。AUTOSAR はマニフェスト設定。測定順を入れ替え、同一バックエンドの LWRCL と ROS 2 を隣り合わせた。旧版と同じ方法でアプリ・ルーターの合計 CPU を集計した。
- Cyclone DDS は LWRCL 側 11.1.0、ROS 2 側 0.10.5。Fast DDS は LWRCL 側 3.6.3、ROS 2 側 Fast RTPS 2.14.8。実行環境全体の差を含む。5試行では最悪遅延やあらゆる負荷での優位性は保証できない。

## 最終計測前の追加検証

[直前の改善](../matched-2026-12-31/README.md)で課題が残った条件について、実装と評価を別の担当に分けて検証した。直前の実装、候補、同じバックエンドの ROS 2 を同時期に実行順を入れ替えて測った。3回の中央値であり、前掲の最終計測（各5回）には混ぜていない。

- A は Cyclone DDS で購読ごとに1個、上限1 MiB のデータバッファを再利用した。
- B は Zenoh で共有メモリを使える接続がないと判定した場合に、可変長データの共有メモリ確保を省いた。
- C は B に加え、Zenoh が最後の参照を解放した後、送信側で同じサイズのバッファを再利用した。再利用時にパディングを含む全体をゼロ初期化した。

[候補 A・B の36試行](candidate-4-trials.csv) · [比率](candidate-4-ratios.csv) · [候補 C の18試行](candidate-5-trials.csv) · [比率](candidate-5-ratios.csv)

| 案 | 方式 | 条件 | 比較対象 | p50 µs | p99 µs | CPU % | PSS MiB | 外部込みCPU % |
|---|---|---|---|---:|---:|---:|---:|---:|
| A | Cyclone DDS | 同一プロセス Image | 直前 | 392.1 | 600.7 | 1.38 | 7.81 | 1.38 |
| A | Cyclone DDS | 同一プロセス Image | 候補 | 618.1 | 1345.9 | 2.38 | 7.77 | 2.38 |
| A | Cyclone DDS | 同一プロセス Image | ROS 2 | 185.1 | 416.8 | 0.95 | 12.97 | 0.95 |
| A | Cyclone DDS | IPC String | 直前 | 57.3 | 135.4 | 8.33 | 7.49 | 8.33 |
| A | Cyclone DDS | IPC String | 候補 | 56.2 | 161.2 | 7.88 | 7.52 | 7.88 |
| A | Cyclone DDS | IPC String | ROS 2 | 58.0 | 158.6 | 7.33 | 15.41 | 7.33 |
| B | Zenoh | IPC Image | 直前 | 1204.2 | 2102.0 | 3.42 | 42.04 | 6.15 |
| B | Zenoh | IPC Image | 候補 | 1813.7 | 2641.0 | 3.89 | 15.35 | 8.39 |
| B | Zenoh | IPC Image | ROS 2 | 1238.8 | 2556.6 | 3.52 | 49.21 | 6.55 |
| B | Zenoh | 同一プロセス Image | 直前 | 121.0 | 323.8 | 0.58 | 38.37 | 0.59 |
| B | Zenoh | 同一プロセス Image | 候補 | 453.4 | 918.5 | 1.86 | 12.19 | 1.87 |
| B | Zenoh | 同一プロセス Image | ROS 2 | 176.2 | 289.7 | 0.71 | 43.09 | 0.72 |
| C | Zenoh | IPC Image | 直前 | 1580.0 | 3111.9 | 4.83 | 41.34 | 7.69 |
| C | Zenoh | IPC Image | 候補 | 1300.9 | 2428.1 | 3.98 | 15.99 | 6.84 |
| C | Zenoh | IPC Image | ROS 2 | 1224.1 | 2189.3 | 3.65 | 48.95 | 6.46 |
| C | Zenoh | 同一プロセス Image | 直前 | 204.1 | 326.9 | 0.84 | 38.35 | 0.85 |
| C | Zenoh | 同一プロセス Image | 候補 | 193.8 | 319.1 | 0.74 | 12.39 | 0.75 |
| C | Zenoh | 同一プロセス Image | ROS 2 | 239.8 | 351.3 | 1.02 | 43.09 | 1.03 |

### 採用判断

C を採用した。A は同一プロセスの画像で p99 が 601 µs から 1,346 µs に増え、B 単独でも同条件で中央値が悪化した。C は Zenoh の画像 IPC で直前の実装に比べ p50 を17.7%、p99 を22.0%、CPU を17.5%、PSS を61.3%削減した。本体は12,368バイト増加した。再利用は送信側ごとに64 KiB～1 MiBのバッファ1個までとし、データの寿命とゼロ初期化の保証を維持した。Zenoh 関連の16テストに合格し、並行アクセスのテストも50回反復した。

### 最終計測の読み方

- 5回の最終計測では Zenoh 画像 IPC の PSS は直前の42.45 MiBから15.99 MiBに低下した。一方、p99 は直前の2,151.5 µsから2,281.6 µsに増え、ROS 2 の2,245.5 µsも上回った。上の3回の比較とは測定時刻が異なる。
- ROS 2 に対し Cyclone DDS の同一プロセス画像では p50・p99・CPU、IPC String では p99・CPU が高かった。Zenoh の IPC String では p50・p99 が高く、同一プロセス String のルーター込み PSS も ROS 2 を約4%上回った。
- 最適化前の各5回と比べると LWRCL の通常20条件で p50 が低下したのは4件、p99 は10件、CPU は4件、PSS は16件。ROS 2 自身も12条件中 p50 が低下したのは4件、CPU は3件だった。測定時刻による変動も含むため、小差は慎重に解釈する必要がある。
- Zenoh の共有メモリ監視スレッドがスケジューリング優先度を設定できない警告（OS error 1）が出た。測定はそのまま継続した。通常通信の送信予定329,600件のうち15件を見送り、36件が遅着した。固定長画像は1,800件すべてが遅着なく届いた。いずれも送信後の欠落・重複はなかった。
