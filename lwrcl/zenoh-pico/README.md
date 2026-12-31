# LWRCL for Zephyr — STM32F7 / H7 / N6

`lwrcl-zephyr` は、rclcpp 形式で書いた C++ プログラムを Zephyr 向けの
LWRCL ライブラリとリンクし、STM32 用ファームウェアを生成する。
[既存のアプリケーション](../../apps/lwrcl_example/src) もソースを変更せずに選択できる。

## 初回セットアップとビルド

Ubuntu 24.04 x86-64 で確認。Linux x86-64 / AArch64 用の SDK 取得に対応する。
初回はネットワーク接続と約 6 GB 以上の空き容量を用意する。
取得したリポジトリのルートから実行する。

```bash
sudo apt update
sudo apt install git curl wget ca-certificates xz-utils build-essential cmake \
  python3 python3-venv bison flex file libmagic1
./lwrcl/zenoh-pico/lwrcl-zephyr setup
./lwrcl/zenoh-pico/lwrcl-zephyr list
./lwrcl/zenoh-pico/lwrcl-zephyr build f767zi executor 192.168.1.10
```

`192.168.1.10` は Zenoh ルーターの LAN 側 IPv4 アドレスに置き換える。
既定のアプリのビルドには ROS 2 のインストールも仮想環境の手動有効化も不要。
別の端末でも同じチェックアウトから `build` や `flash` を実行できる。
パスに空白を含まない場所を使う。

| コマンド | 動作 |
|---|---|
| `setup` | IDL サブモジュール、SDK、依存ライブラリ、ホスト用 IDL コンパイラを準備 |
| `list` | ボード名と組み込みアプリの一覧を表示 |
| `build BOARD APP ROUTER_IP` | ビルドし、ELF の保存先を表示 |
| `flash BOARD APP ROUTER_IP` | ビルドして接続中のボードに書き込む |

## 環境と保存先

既定の保存先は Git 管理対象外の `lwrcl/zenoh-pico/build/`。
SDK、Python 仮想環境、ダウンロード、コンパイラの作業ファイルもここに置く。
Git で共有するのはコードとセットアップ手順。別の PC では `setup` を実行する。

| build/ 配下 | 内容 |
|---|---|
| `f767zi/zephyr/`、`f746zg/zephyr/`、`h743zi/zephyr/`、`n6570_dk/zephyr/` | ボードごとの最新の zephyr.elf、zephyr.bin |
| `workspace/` | Zephyr 4.2.0、STM32 HAL、CMSIS |
| `zephyr-sdk-0.17.2/` | ARM ツールチェーンとホストツール。取得時に sdk.sha256 と照合 |
| `venv/` | west、Ninja、Python 依存パッケージ |
| `host/` | Cyclone DDS 11.1.0 の idlc と C++ バックエンド |
| `zenoh-pico/`、`cyclonedds-cxx/` | Zenoh-Pico 1.9.0 と cyclonedds-cxx 11.1.0 |

既存の環境を使う場合は `ZEPHYR_SDK_INSTALL_DIR`、`ZEPHYR_WORKSPACE`、
`PICO`、`CYCLONE_CXX`、`CYCLONE_PREFIX` でそれぞれの絶対パスを指定できる。
上書きする変数はセットアップ時とビルド時で揃える。既存 workspace を指定すると、
その manifest に基づき `west update` が STM32 HAL と CMSIS を更新する。

<a id="direct-ethernet"></a>

## USB Ethernet で NUCLEO-F746ZG と PC を直結する場合

DHCP サーバーがない場合は PC の直結用ポートを `192.168.76.1/24` に設定し、
`LWRCL_DIRECT=1` でボード側に `192.168.76.2/24` を設定します。
このサブネットが既存の LAN と重複しないことを確認してください。
ST-Link の USB 端子を PC に、RJ45 を PC の USB Ethernet アダプターに接続します。
PC に ROS 2 Jazzy と `ros-jazzy-rmw-zenoh-cpp` が必要です。F746ZG のビルドと書き込みには
STM32CubeIDE、CubeMX、CubeProgrammer は不要です。Zephyr の STM32 HAL と SDK の OpenOCD を使用します。
以下は Linux の NetworkManager で一時的な接続を作成する例です。同名の接続がすでにある場合は
`nmcli con up` から再開してください。

```bash
nmcli device status
read -r -p "直結した USB Ethernet のデバイス名: " IFACE
nmcli con add save no type ethernet ifname "$IFACE" con-name lwrcl-f746zg-direct \
  ipv4.method manual ipv4.addresses 192.168.76.1/24 ipv4.never-default yes \
  ipv6.method disabled connection.autoconnect no
nmcli con up lwrcl-f746zg-direct
source /opt/ros/jazzy/setup.bash
ZENOH_CONFIG_OVERRIDE='listen/endpoints=["tcp/127.0.0.1:7447","tcp/192.168.76.1:7447"];scouting/multicast/enabled=false' \
  ros2 run rmw_zenoh_cpp rmw_zenohd
```

別端末でリポジトリ直下から実行します。

```bash
LWRCL_DIRECT=1 ./lwrcl/zenoh-pico/lwrcl-zephyr flash f746zg executor 192.168.76.1
```

OpenOCD に USB アクセス権がない場合は `flash` を `build` に変え、
`lwrcl/zenoh-pico/build/f746zg/zephyr/zephyr.bin` を ST-Link の
`NODE_F746ZG` ドライブへコピーしても書き込めます。
起動時に Ethernet のリンク確立が遅れると Zenoh 接続を最大 10 回再試行します。
下記の手順 3、4 で送受信を確認できます。直結を終了する際はルーターを停止して
`nmcli con delete lwrcl-f746zg-direct` を実行します。
通常の DHCP 接続に戻すには `LWRCL_DIRECT` を指定せずに再ビルド・書き込みします。

### このPCでのビルド結果（2026-12-31）

Ubuntu 24.04.5 LTS（x86-64、Core i7-14700K）で Zephyr 4.2.0、Zephyr SDK 0.17.2、
Zenoh-Pico 1.9.0、Cyclone DDS C++ 11.1.0 を使用しました。
表はリンク時の各領域の使用量（バイト）です。RAM 列に DTCM は含めていません。
実行時の最大使用量は未測定です。N6 はコードも RAM に配置します。

| ボード | アプリ | Flash | RAM | DTCM |
|---|---|---:|---:|---:|
| `f746zg` | `executor` | 449,356 | 154,128 | 12,544 |
| `f746zg` | `pub` | 445,852 | 154,128 | 12,544 |
| `f746zg` | `sub` | 442,160 | 152,080 | 12,544 |
| `f746zg` | `namespace` | 451,036 | 154,128 | 12,544 |
| `f746zg` | `timer_control` | 448,532 | 154,128 | 12,544 |
| `f746zg` | `spin` | 453,948 | 154,128 | 12,544 |
| `f746zg` | `timer` | 453,436 | 154,128 | 12,544 |
| `f746zg` | `echo` | 444,340 | 154,128 | 12,544 |
| `f767zi` | `executor` | 453,232 | 154,320 | 12,544 |
| `h743zi` | `executor` | 456,936 | 154,320 | 0 |
| `n6570_dk` | `executor` | — | 512,264 | — |

F746ZG は直結、ほかの3機種は DHCP でビルドしました。リポジトリ直下から次の手順で再計測できます。
各ビルドの末尾にある `Memory region` の `Used Size` を確認してください。

```bash
set -e
cli=./lwrcl/zenoh-pico/lwrcl-zephyr
for app in pub sub namespace timer_control spin timer echo executor; do
  LWRCL_DIRECT=1 "$cli" build f746zg "$app" 192.168.76.1
done
for board in f767zi h743zi n6570_dk; do
  "$cli" build "$board" executor 192.168.1.10
done
```

### F746ZG 実機での過去の通信結果

今回の再計測時には ST-Link を検出できず、書き込みと実機通信は未確認です。
以下は以前に `executor` を ST-Link V2.1 の `NODE_F746ZG` ドライブ経由で書き込んだ際の結果です。

- PC から `ping -c 2 192.168.76.2` で 2 件に応答し、`ss -tn` で TCP 7447 の接続を確認しました。
- ROS 2 のノード一覧に `/my_publisher` と `/my_subscriber` が現れ、PC で `Hello, world!` の連番を 2 回の試験でそれぞれ 7 件、6 件受信しました。
- PC から試験ごとに異なる文字列を 3 回ずつ送信し、ボードのシリアル出力で全 6 件を確認しました。

`executor` はボード内でも送受信します。PC からボードへの確認では、PC だけが送る固有の文字列を使ってください。
書き込み後に `NODE_F746ZG` が読み取り専用になった場合は、書き込み完了を待ち、ドライブをアンマウントして再マウントしてください。
`Zenoh open failed` が続く場合は、PC の IPv4、ルーターの待受先、TCP 7447 の受信許可を確認してボードをリセットします。

## DHCP を使う LAN での実行と通信確認

1. PC とボードを DHCPv4 が使える同じ LAN に接続する。PC で次を起動し、
   ボードから TCP 7447 に接続できるようにする。micro-ROS Agent と DDS ブリッジは不要。

   ```bash
   source /opt/ros/jazzy/setup.bash
   export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0
   ros2 run rmw_zenoh_cpp rmw_zenohd
   ```

2. ST-Link を接続する。F7 と H7 は SDK の OpenOCD、N6 は STM32CubeProgrammer を使う。
   下の `192.168.1.10` をルーターを起動した PC の LAN 側 IPv4 アドレスに置き換える。
   `flash` は対象ボードのファームウェアを書き換える。接続に失敗した場合はルーターを確認してリセットする。

   ```bash
   ./lwrcl/zenoh-pico/lwrcl-zephyr flash f767zi executor 192.168.1.10
   ```

3. ST-Link の仮想 COM ポートを 115200 8N1 で開く。ログの例は以下の通り。

   ```text
   [my_publisher] Publishing: 'Hello, world! 0'
   [my_subscriber] I heard: 'Hello, world! 0'
   ```

4. 別端末で ROS 2 から確認する。最後の 2 コマンドは別々に実行する。

   ```bash
   source /opt/ros/jazzy/setup.bash
   export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0
   ros2 node list
   ros2 topic echo /topic std_msgs/msg/String
   ros2 topic pub --once /topic std_msgs/msg/String "{data: 'from_ros'}"
   ```

   ボード側で `I heard: 'from_ros'` が表示されれば PC からの受信も確認できる。
   ビルド時の `ROS_DOMAIN_ID` は PC と合わせる。ポート変更は `ZENOH_PORT` を指定する。

`build` と `flash` では型番の指定が必須です。`f7`、`h7`、`n6` は使えません。下表の短縮型番または Zephyr ボード名を指定してください。

| 短縮型番 | Zephyr ボード | 書き込み |
|---|---|---|
| `f767zi` | `nucleo_f767zi` | ST-Link |
| `f746zg` | `nucleo_f746zg` | ST-Link |
| `h743zi` | `nucleo_h743zi` | ST-Link |
| `n6570_dk` | `stm32n6570_dk//sb` | USB シリアルブート、電源断で消える RAM 実行 |

NUCLEO-F746ZG では、RJ45 を DHCP が使えるネットワークに、ST-Link の USB を開発 PC に接続する。
F746ZG には `f746zg` を指定する。
次の IP アドレスは Zenoh ルーターのアドレスに置き換える。

```bash
./lwrcl/zenoh-pico/lwrcl-zephyr build f746zg executor 192.168.1.10
./lwrcl/zenoh-pico/lwrcl-zephyr flash f746zg executor 192.168.1.10
```

N6 のシリアルブート用ビルドでは RAM に収めるため、IPv4 の TCP クライアントを使い、
Zenoh の UDP、探索、ピアモード、Query と Queryable を無効にし、送受信バッファを各20個に設定しています。
今回の `executor` は RAM 領域の 97.90% を使用し、残りは 11,000 バイトです。
この領域を newlib のヒープにも使うため、アプリ変更時には空き容量を確認してください。

N6 は [Zephyr のボード手順](https://docs.zephyrproject.org/4.2.0/boards/st/stm32n6570_dk/doc/index.html)
に従い、STM32CubeProgrammer 2.18.0 以降の `STM32_SigningTool_CLI` をビルド前に
PATH に追加する。BOOT0=1、BOOT1=0 で USB と ST-Link を接続する。
署名ツールがなくても ELF は生成されるが、そのままでは起動できない。
Zephyr 4.2 の N6 ボード設定はエントロピーデバイスを提供しないため、試験用乱数を使う。
運用にはハードウェア乱数対応が必要。

## 組み込みアプリの選択

| 引数 | 変更せずに使用するソース | 動作 |
|---|---|---|
| `executor` | example_class_pubsub_executor.cpp | 2 ノードで /topic を送受信 |
| `pub` | example_class_pub.cpp | /topic を配信 |
| `sub` | example_class_sub.cpp | /topic を購読 |
| `namespace` | example_namespace.cpp | /my_namespace/chatter の名前解決 |
| `timer_control` | example_timer_control.cpp | タイマーの停止と再開、/timer_output を配信 |
| `spin` | example_spin.cpp | Image を /TESTTopic1 に送信、/TESTTopic2 から受信 |
| `timer` | example_timer.cpp | Image を /TESTTopic2 に送信、/TESTTopic1 から受信 |
| `echo` | このディレクトリの main.cpp | /stm32_in を受信し /stm32_out に再配信 |

2 枚で試す場合は `f767zi pub` と `h743zi sub` を同じルーターに接続する。
Image の例は小さなテストデータ用。

## 自分の rclcpp プログラムを使う

アプリ名の代わりに `main(int argc, char **argv)` を含む C++ ファイルを指定する。
ノード名、トピック名、名前空間、購読深度はプログラムの指定を使う。
`TYPE` は送受信する全メッセージ型をカンマ区切りで指定する。既定は `std_msgs/msg/String`。

```bash
TYPE=std_msgs/msg/String,geometry_msgs/msg/Twist \
  ./lwrcl/zenoh-pico/lwrcl-zephyr build h743zi ./my_node.cpp 192.168.1.10
```

CMake の `lwrcl` ターゲットが共通の `rclcpp/rclcpp.hpp`、トピック作成処理、
コールバック変換、QoS、タイマー、時刻演算、Rate を使用する。バックエンドは
Zenoh-Pico と Cyclone DDS C++ の CDR 部分。独自型を使う場合は `IDL_ROOT` に
`pkg/msg/Type.idl`、`ROS_SHARE` に対応する `pkg/msg/Type.json` を置く。
標準 IDL の String、Image、Twist、UInt8MultiArray は Jazzy から取得した
`jazzy_hashes.json` の RIHS01 を使う。`ROS_SHARE` を指定すると全型でそのディレクトリの
JSON を使う。IDL を変更した場合は対応する JSON も更新する。両者の一致は自動検証しない。

- シングルスレッド実行専用。ユーザーからの API 呼び出しも同じスレッドで行う。
  Zenoh の受信スレッドはバイト列をキューに渡し、復元とコールバックは spin で実行する。
- CDR ヘッダー込みで最大 2048 バイト。KEEP_LAST と VOLATILE に対応し、
  購読ごとに深度を超えた古いメッセージを破棄する。メモリ不足時は新着を破棄する。
  動的メモリを使うため、深度とメッセージサイズはボードの RAM に合わせる。
- サービス、パラメーター、シミュレーション時刻、WaitSet、貸出メッセージ、
  マルチスレッド Executor には未対応。信頼できる LAN で使用する。

## Linux での往復テスト

2026-12-31 にこのPCで ROS 2 Jazzy と `rmw_zenoh_cpp` を使い、4件すべてに合格しました。
String（「テスト」）、Twist、UInt8MultiArray（0〜255 の256バイト）は送受信内容が一致しました。
既存の Executor アプリではタイマー配信、ローカル配送、ROS 2 との双方向通信を確認しました。

`setup` 後に、端末1でローカル専用ルーターを起動します。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
ZENOH_CONFIG_OVERRIDE='listen/endpoints=["tcp/127.0.0.1:7447"];scouting/multicast/enabled=false' \
  ros2 run rmw_zenoh_cpp rmw_zenohd
```

端末2でリポジトリ直下から実行します。`Passed:` が4件表示されたら、端末1で Ctrl+C を押して終了します。

```bash
source /opt/ros/jazzy/setup.bash
ROS_DOMAIN_ID=42 ./lwrcl/zenoh-pico/test_host.sh
```
