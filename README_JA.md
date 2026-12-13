[![FastDDS CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-fastdds.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-fastdds.yml)
[![CycloneDDS CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-cyclonedds.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-cyclonedds.yml)
[![Zenoh CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-zenoh.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-zenoh.yml)
[![vsomeip CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-vsomeip.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-vsomeip.yml)
[![macOS CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-macos.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-macos.yml)
[![Adaptive AUTOSAR CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-adaptive-autosar.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-adaptive-autosar.yml)

**[English](README.md)**

# LWRCL (LightWeight Rclcpp Compatible Library)

lwrcl は、ROS 2 の rclcpp と同じ API で書ける軽量な通信ライブラリです。ROS 2 をインストールせずに、`rclcpp::Node`、Publisher / Subscription、Service、Timer、Parameter などを使ったコードをビルド・実行できます。

通信バックエンドはビルド時に次の 6 種類から選べます。

- **DDS**：CycloneDDS、FastDDS、RTI Connext DDS
- **Zenoh**：ROS 2 の `rmw_zenoh_cpp` と通信できます
- **SOME/IP**：vsomeip
- **Adaptive AUTOSAR**：`ara::com`

DDS バックエンドと Zenoh バックエンドは、ROS 2 のノードとそのまま通信できます。

## 目次

- [特徴](#特徴)
- [バックエンドと対応プラットフォーム](#バックエンドと対応プラットフォーム)
- [クイックスタート](#クイックスタート)
- [ビルドとインストール](#ビルドとインストール)
- [API の使い方](#api-の使い方)
- [サンプルアプリケーション](#サンプルアプリケーション)
- [テスト](#テスト)
- [バックエンドごとの違い](#バックエンドごとの違い)
- [バックエンド別の設定](#バックエンド別の設定)
- [パフォーマンス](#パフォーマンス)
- [機能対応表](#機能対応表)
- [リポジトリ構成](#リポジトリ構成)

---

## 特徴

- **rclcpp 互換 API**：`rclcpp` 名前空間をそのまま使えるため、既存の ROS 2 コードを少ない変更で移植できます。`RCLCPP_INFO` などのログマクロも使えます。
- **ROS 2 と相互通信**：DDS / Zenoh バックエンドは、同じ Domain 上の ROS 2 ノードと直接通信できます。
- **軽量**：ラッパー本体（`liblwrcl.so`）はストリップ後 約 240〜270 KB で、ROS 2 Jazzy の `librclcpp.so`（2.53 MB）の約 1/10 です。依存は通信ライブラリと yaml-cpp だけです。
- **低レイテンシ**：同じ通信ライブラリを使う ROS 2 Jazzy と比べて、片道レイテンシの中央値は 2〜4 倍程度小さくなります（[パフォーマンス](#パフォーマンス)）。
- **マルチプラットフォーム**：Linux、macOS、QNX 8.0、Android（NDK）、Yocto（meta-lwrcl）に対応しています。
- **シミュレーション時間**：`use_sim_time` と `/clock` で、Gazebo や `ros2 bag play --clock` の時刻に合わせて動かせます。
- **tf2 / tf2_ros 同梱**：座標変換を追加の依存なしで使えます。

---

## バックエンドと対応プラットフォーム

| バックエンド | 通信方式 | ROS 2 との直接通信 | 対応プラットフォーム | インストール先 |
|---|---|---|---|---|
| **CycloneDDS** | DDS/RTPS（iceoryx による共有メモリ可） | ✅ | Linux / macOS / QNX / Yocto | `/opt/cyclonedds-libs` |
| **FastDDS** | DDS/RTPS（共有メモリ・DataSharing 可） | ✅ | Linux / macOS / QNX / Android / Yocto | `/opt/fast-dds-libs` |
| **RTI Connext DDS** | DDS/RTPS（商用、ライセンス必要） | ✅ | Linux x86_64（7.3.0 で確認） | `/opt/rtidds-libs` |
| **Zenoh** | Zenoh（`rmw_zenoh_cpp` と互換） | ✅（`rmw_zenoh_cpp` と） | Linux / macOS / Android / Yocto | `/opt/zenoh-libs` |
| **vsomeip** | SOME/IP | ❌（ブリッジが必要） | Linux / macOS / QNX | `/opt/vsomeip-libs` |
| **Adaptive AUTOSAR** | `ara::com`（DDS / iceoryx / SOME/IP を実行時に選択） | ❌（マッピングかブリッジが必要） | Linux / macOS / QNX | `/opt/autosar-ap-libs` |

複数のバックエンドを同時にインストールできます。バックエンドごとにインストール先が分かれているので、アプリをビルドするときに使うものを選びます。

---

## クイックスタート

Ubuntu 上で CycloneDDS バックエンドを使う場合の最短手順です。

```bash
git clone --recursive https://github.com/tatsuyai713/lwrcl.git
cd lwrcl
./scripts/install_cyclonedds.sh          # CycloneDDS（と iceoryx）を /opt にインストール
./build_all.sh cyclonedds install        # ライブラリ → データ型 → lwrcl → サンプルを順にビルド
```

2 つの端末でサンプルを動かします。

```bash
./apps/install-cyclonedds/bin/example_class_sub
./apps/install-cyclonedds/bin/example_class_pub
```

Subscriber 側に `I heard: 'Hello, world! ...'` と表示されれば成功です。

> ROS 2 の `setup.bash` を `~/.bashrc` で読み込んでいる場合は、ビルド前にその行を無効にしてください。ROS 2 の環境変数がビルドに干渉することがあります。

---

## ビルドとインストール

### 必要なもの

- CMake 3.16.3 以上と、C++17 に対応したコンパイラ
- Linux（Ubuntu 22.04 / 24.04 推奨）、macOS（Homebrew）、QNX 8.0 SDP、Android NDK のいずれか
- 使うバックエンドの通信ライブラリ（次節のスクリプトでインストールできます）
- yaml-cpp（サブモジュールとして同梱）

### ビルドの流れ

ビルドは次の 4 段階です。必ずこの順に実行してください。各段階はバックエンドごとのインストール先（`/opt/<backend>-libs`）にインストールし、次の段階はそこを参照します。

| 順番 | スクリプト | 内容 |
|---|---|---|
| 1 | `build_libraries.sh <backend> install` | yaml-cpp などのサポートライブラリ |
| 2 | `build_data_types.sh <backend> install` | ROS 2 互換のメッセージ型（`std_msgs`、`sensor_msgs`、`geometry_msgs`、`rosgraph_msgs` など） |
| 3 | `build_lwrcl.sh <backend> install` | lwrcl 本体と tf2 / tf2_ros |
| 4 | `build_apps.sh <backend> [install]` | サンプルアプリ（`apps/install-<backend>/` にインストール） |

`./build_all.sh <backend> install` を使うと、1〜4 をまとめて実行します。

- `<backend>` には `cyclonedds`、`fastdds`、`rtidds`、`zenoh`、`vsomeip`、`adaptive-autosar` のいずれかを指定します。
- 第 2 引数を `clean` にすると、ビルドディレクトリを削除します。ビルドディレクトリはバックエンドごとに分かれているので、バックエンドを切り替えるときに clean する必要はありません。
- lwrcl を更新したときは、データ型から入れ直してください（`build_data_types.sh` → `build_lwrcl.sh` → `build_apps.sh`）。データ型が古いままだと、`build_lwrcl.sh` が「rosgraph_msgs is not installed」と表示して止まります。

### バックエンドのインストール

使うバックエンドの通信ライブラリを先にインストールします。どれも `/opt` 配下に入ります。

**CycloneDDS**

```bash
./scripts/install_cyclonedds.sh
```

iceoryx（共有メモリ通信）があるかを自動で調べ、無ければインストールしてから、共有メモリを有効にして CycloneDDS をビルドします。共有メモリが不要な場合は `--skip-iceoryx` または `--disable-shm` を付けてください。

**FastDDS**

```bash
./scripts/install_fast_dds.sh             # Arch Linux では install_fast_dds_archlinux.sh
./scripts/install_fast_dds_gen.sh         # 型生成ツール fastddsgen
```

**Zenoh**

```bash
./scripts/install_zenoh.sh
```

ビルドには Rust（`cargo` / `rustc`）と、型生成用に CycloneDDS の `idlc` が必要です（先に `install_cyclonedds.sh` を実行してください）。Zenoh バックエンドは DDS の実行時ライブラリを使いません。

**vsomeip**

```bash
./scripts/install_cyclonedds.sh           # 型生成用の idlc のため
./scripts/install_vsomeip.sh
```

vsomeip バックエンドは Boost を使います。CycloneDDS はビルド時の型生成（`idlc`）にだけ使い、実行時には依存しません。

**RTI Connext DDS**

RTI Connext DDS 本体を別途インストールし、対象アーキテクチャの環境スクリプトを読み込んでからビルドします。ライセンスファイルは明示してください。指定しないと、カレントディレクトリや `NDDSHOME` にある別のライセンスが使われることがあります。

```bash
source "$HOME/rti_connext_dds-7.3.0/resource/scripts/rtisetenv_x64Linux4gcc7.3.0.bash"
export RTI_LICENSE_FILE=/path/to/rti_license.dat
./build_all.sh rtidds install
```

RTI の SDK とライセンスは lwrcl には含まれていません。

**Adaptive AUTOSAR**

Adaptive AUTOSAR のランタイム（例：[Adaptive-AUTOSAR](https://github.com/tatsuyai713/Adaptive-AUTOSAR)）を `/opt/autosar-ap` に、CycloneDDS を `/opt/cyclonedds` にインストールしてからビルドします。

```bash
./build_all.sh adaptive-autosar install
```

コード生成と実行時の設定は [Adaptive AUTOSAR](#adaptive-autosar) を参照してください。

### macOS

Homebrew でビルドツールを入れてから、Linux と同じ手順でビルドします。Apple Silicon と Intel Mac のどちらでも動きます。

```bash
brew install git openssl@3 automake autoconf libtool bison flex
./scripts/install_boost_macos.sh          # Boost 1.85（vsomeip 用）
./scripts/install_cmake_macos.sh          # CMake 3.31.6 に固定（CMake 4 の policy エラーを回避）

./scripts/install_cyclonedds.sh
./build_all.sh cyclonedds install
```

実行時にライブラリが見つからない場合は、`DYLD_LIBRARY_PATH` を設定してください。

```bash
export DYLD_LIBRARY_PATH=/opt/iceoryx/lib:/opt/cyclonedds/lib:/opt/cyclonedds-libs/lib:${DYLD_LIBRARY_PATH:-}
```

### QNX 8.0

QNX SDP の環境を読み込んでから、QNX 用のスクリプトでビルドします。対象のバックエンドは `fastdds`、`cyclonedds`、`vsomeip`、`adaptive-autosar` です。

```bash
source ~/qnx800/qnxsdp-env.sh
export AUTOSAR_QNX_ARCH=aarch64le         # 省略時は aarch64le

./build_libraries_qnx.sh  <backend> install
./build_data_types_qnx.sh <backend> install
./build_lwrcl_qnx.sh      <backend> install
./build_apps_qnx.sh       <backend> install
```

Adaptive AUTOSAR の場合は、先に Adaptive-AUTOSAR リポジトリで QNX 用のミドルウェアとランタイムをビルドします。

```bash
cd ../Adaptive-AUTOSAR
./qnx/scripts/build_libraries_qnx.sh all install
./qnx/scripts/build_autosar_ap_qnx.sh install
```

インストール先は `/opt/qnx/<backend>-libs` です（例：`/opt/qnx/fast-dds-libs`）。ビルドしたアプリは `deploy_qnx.sh <executable>` でターゲットに転送できます。

### Android（NDK）

zenoh と FastDDS のバックエンドを Android 向けにクロスビルドし、C++ から使えます。

```bash
./build_all_android.sh zenoh              # arm64-v8a（既定）
./build_all_android.sh fastdds
./build_all_android.sh zenoh x86_64       # エミュレータ向け
```

- NDK は `ANDROID_HOME` や `~/Android/Sdk` などから自動で見つけます。`ANDROID_NDK_HOME` で指定することもできます。API レベルは `--api <level>` で指定します（既定 31）。
- インストール先は `/opt/android/<backend>/<ABI>` です（`ANDROID_ROOT` で変更可）。初回だけ、`/opt/android` を自分の所有にするために sudo のパスワードを聞かれます。
- ホスト側に型生成ツールが必要です。zenoh には CycloneDDS の `idlc` と Rust、FastDDS には `fastddsgen` を使います。

| バックエンド | ホスト側に必要なもの |
|---|---|
| zenoh | NDK、Rust（`rustup` と `cargo`）、`idlc`（`/opt/cyclonedds`、または `IDLC_PREFIX` で指定） |
| fastdds | NDK、git、CMake、`fastddsgen`（`/opt/fast-dds-gen`、または `FASTDDS_GEN_PREFIX` で指定） |

Android での開発方法は 2 つあります。

- **adb で実行するネイティブ実行ファイル**：実行ファイルには `$ORIGIN` 基準の RUNPATH が入っているので、`LD_LIBRARY_PATH` は不要です。

  ```bash
  ./deploy_android.sh zenoh run example_class_pubsub_executor      # 実行ファイルと .so を転送して実行
  ZENOH_ROUTER=tcp/192.168.1.10:7447 ./deploy_android.sh zenoh run example_class_sub
  ./apps/advanced/build_and_run_advanced_android.sh zenoh run state_machine_controller
  ```

- **C++ だけで書く Android アプリ**：`apps/android/LwrclNativeSample` は NativeActivity を使う Android Studio プロジェクトです（Java / Kotlin は不要）。詳しくは [apps/android/LwrclNativeSample/README.md](apps/android/LwrclNativeSample/README.md) を参照してください。

Android では `RCLCPP_*` のログが logcat にも出力されます（タグはノード名）。

個別に実行する場合は、QNX と同じ構成のスクリプト（`build_libraries_android.sh`、`build_data_types_android.sh`、`build_lwrcl_android.sh`、`build_apps_android.sh`、`deploy_android.sh`）を使います。

### Yocto

`yocto/meta-lwrcl` は Yocto 6.0（wrynose）向けのレイヤです。CycloneDDS（iceoryx 付き）・FastDDS・Zenoh の各バックエンドと、そのミドルウェアのレシピを、インストールスクリプトと同じバージョンで提供します。

```bash
kas build yocto/kas/lwrcl-qemuarm64.yml
```

詳しくは [yocto/README_JA.md](yocto/README_JA.md) を参照してください。

---

## API の使い方

`#include "rclcpp/rclcpp.hpp"` で、rclcpp と同じ名前で使えます。メッセージのフィールドは ROS 2 と同じく、メンバー変数として直接読み書きします（`msg.data` など）。

### ノード

```cpp
#include "rclcpp/rclcpp.hpp"

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("my_node");
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
```

### Publisher / Subscription

```cpp
auto pub = node->create_publisher<std_msgs::msg::String>("topic", 10);
std_msgs::msg::String msg;
msg.data = "Hello";
pub->publish(msg);

auto sub = node->create_subscription<std_msgs::msg::String>(
    "topic", 10,
    [](std_msgs::msg::String::SharedPtr msg) { std::cout << msg->data << std::endl; });
```

### Service / Client

```cpp
using AddTwoInts = example_interfaces::srv::AddTwoInts;

auto service = node->create_service<AddTwoInts>(
    "add_two_ints",
    [](const std::shared_ptr<AddTwoInts::Request> req, std::shared_ptr<AddTwoInts::Response> res) {
      res->sum = req->a + req->b;
    });

auto client = node->create_client<AddTwoInts>("add_two_ints");
```

### Timer

```cpp
// ノードのクロック（ROS 時刻）で動くタイマー。シミュレーション時間にも従う
auto timer = node->create_timer(std::chrono::seconds(1), []() { /* ... */ });

// 常に実時間（steady clock）で動くタイマー
auto wall_timer = node->create_wall_timer(std::chrono::milliseconds(100), []() { /* ... */ });
```

### QoS

```cpp
auto pub = node->create_publisher<std_msgs::msg::String>("topic", rclcpp::SensorDataQoS());

rclcpp::QoS qos(10);
qos.reliability(rclcpp::QoS::ReliabilityPolicy::RELIABLE);
qos.durability(rclcpp::QoS::DurabilityPolicy::TRANSIENT_LOCAL);
auto pub2 = node->create_publisher<std_msgs::msg::String>("topic", qos);
```

`SensorDataQoS`、`ClockQoS`、`ServicesQoS`、`ParametersQoS` などのプリセットがあります。実際に通信へ反映される範囲はバックエンドによって異なります（[QoS](#qos-の反映範囲)）。

### Parameter

```cpp
int value = node->declare_parameter("my_param", 42);
node->get_parameter("my_param", value);
node->set_parameter(rclcpp::Parameter("my_param", 7));
```

パラメータは次の方法で外から与えられます。上にあるものほど優先されます。

1. コードの `NodeOptions().parameter_overrides({...})`
2. コマンドラインの `--ros-args -p name:=value`
3. `--params-file <file.yaml>`（ROS 2 と同じ形式。`/**` で全ノード共通の値を書けます）

### シミュレーション時間（use_sim_time）

`use_sim_time` パラメータを `true` にしたノードは、`/clock`（`rosgraph_msgs/msg/Clock`）の時刻で動きます。Gazebo や `ros2 bag play --clock` と組み合わせて使えます。全バックエンドで使えます。

```bash
./my_node --ros-args -p use_sim_time:=true
```

```cpp
auto node = rclcpp::Node::make_shared("my_node",
    rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));
node->set_parameter(rclcpp::Parameter("use_sim_time", false));   // 実行中にシステム時刻へ戻す
```

- `node->now()` は、最初の `/clock` を受信するまで 0 を返します。
- `create_timer()` のタイマーと `rclcpp::Rate(hz, node->get_clock())` は `/clock` に従います。シミュレーションが速くなれば速く、一時停止すれば止まります。`create_wall_timer()` と `WallRate` は実時間のままです。
- `/clock` は専用スレッドで受信します（rclcpp の clock thread と同じ）。ノードが `rate.sleep()` で待っていても、spin していなくても時刻は進みます。
- Adaptive AUTOSAR では、生成されるトピックマッピングに `/clock` が含まれている必要があります。同梱のサンプルが `/clock` を使っているので、既定のビルドでは含まれます。

### ログ

```cpp
RCLCPP_INFO(node->get_logger(), "Hello %s", "world");
RCLCPP_WARN(node->get_logger(), "Warning");
RCLCPP_ERROR(node->get_logger(), "Error: %d", code);
```

### Executor

```cpp
rclcpp::executors::MultiThreadedExecutor executor;
executor.add_node(node);
executor.spin();
```

`SingleThreadedExecutor`、`spin_some()`、`WaitSet` も使えます。

---

## サンプルアプリケーション

`apps/lwrcl_example/` にある基本サンプルです。`./build_apps.sh <backend> install` で `apps/install-<backend>/bin/` にインストールされます。

| サンプル | 内容 |
|---|---|
| `example_class_pub` / `example_class_sub` | クラスで書いた Publisher / Subscriber |
| `example_class_pubsub_executor` | Executor を使った Pub/Sub |
| `example_spin` | `spin` / `spin_some` |
| `example_timer` | Timer |
| `example_timer_control` | Timer の停止・再開（FastDDS） |
| `example_waitset` | WaitSet |
| `example_service_server` / `example_service_client` | Service / Client |
| `example_namespace` | Namespace（FastDDS） |
| `example_qos_presets` | QoS プリセット（FastDDS） |
| `example_zero_copy_pub` / `example_zero_copy_sub` | Loaned Message（DDS 系と Adaptive AUTOSAR） |
| `example_sim_clock_pub` | `/clock` にシミュレーション時間を publish（`example_sim_clock_pub 10` で 10 倍速） |
| `example_sim_time` | シミュレーション時間で動く Timer（`--ros-args -p use_sim_time:=true`） |

ほかに、`apps/` には次のサンプルがあります。
- 画像転送（`ROSTypeImagePubSub*`、`h265_image_transport`）
- 独自メッセージ型（`CustomROSTypeDataPublisher`、`ros_msg_example`、`ros_msg_mixed_example`）
- 応用例（`advanced`）

`.msg` から型を生成する方法は `ros_msg_example` を参照してください。

---

## テスト

バックエンドごとに gtest のテストを実行できます。

```bash
./test/run_tests_cyclonedds.sh all
./test/run_tests_fastdds.sh all
./test/run_tests_zenoh.sh all
./test/run_tests_vsomeip.sh all
./test/run_tests_adaptive_autosar.sh all
```

インストール先を変えている場合は、`LWRCL_PREFIX=<prefix>` を付けて実行します。

サンプルを使った簡単な動作確認もできます。ビルド済みのものを使う場合は `--no-build` を付けます。

```bash
./run_smoke_local.sh --backend cyclonedds
./run_smoke_local.sh --backend fastdds --no-build
```

---

## バックエンドごとの違い

どのバックエンドでもアプリのコードは同じですが、通信の中身は異なります。バックエンドを変えると、リンクするライブラリだけでなく、相手の見つけ方（Discovery）、シリアライズ、QoS の効き方、配備に必要なファイル、ゼロコピーの条件も変わります。

### アーキテクチャ

| 項目 | FastDDS | CycloneDDS | RTI Connext DDS | Zenoh | vsomeip | Adaptive AUTOSAR |
|---|---|---|---|---|---|---|
| 通信モデル | DDS/RTPS | DDS/RTPS | DDS/RTPS | Zenoh pub/sub・query | SOME/IP event / method | `ara::com` service / event |
| 使用する API | eProsima Fast DDS | OMG DDS C++（`dds::`） | RTI Modern C++ | `zenoh-cpp` | COVESA `vsomeip` | `ara::com` proxy / skeleton |
| Topic の実装 | DDS Topic | DDS Topic | DDS Topic | キー式 `<domain>/<topic>/<type>/<hash>` | トピック名から求めた service ID と event | 生成した service instance と event |
| Service の実装 | request / response 用 Topic | request / response 用 Topic | request / response 用 Topic | Zenoh queryable | SOME/IP method | 生成した event を request / response に使用 |
| Discovery | DDS | DDS | DDS | Zenoh（scouting / ルーター）と liveliness | SOME/IP-SD | `ara::com`（binding による） |

### 型生成とシリアライズ

| バックエンド | 型生成 | シリアライズ |
|---|---|---|
| FastDDS | `fastddsgen -typeros2` | Fast CDR |
| CycloneDDS | `idlc -l cxx` | CycloneDDS CDR |
| RTI Connext DDS | `rtiddsgen -language C++11 -unboundedSupport` | RTI TypeSupport |
| Zenoh / vsomeip | `idlc -l cxx` | CycloneDDS から切り出した単体の CDR ライブラリ（`lwrcl_cdr`） |
| Adaptive AUTOSAR | `idlc` とトピックマッピングの生成 | 選択した `ara::com` binding |

生成した型は、どのバックエンドでも ROS 2 と同じ書き方に揃えています。
- フィールドは public なメンバー変数です。
- `SharedPtr` / `ConstSharedPtr` が使えます。
- `snake_case` のヘッダ名で include できます。
- Service には `Request` / `Response` があります。

生成した型やライブラリはバックエンドごとに互換性がないので、1 つのアプリに別のバックエンドのヘッダやライブラリを混ぜないでください。

### QoS の反映範囲

| QoS | FastDDS | CycloneDDS / RTI | Zenoh | vsomeip | Adaptive AUTOSAR |
|---|---|---|---|---|---|
| History / depth | ✅ | ✅ | ✅ | 受信バッファの上限として使用 | 受信バッファに反映（通信は binding による） |
| Reliability | ✅ | ✅ | ✅（輻輳時にブロックするか破棄するか） | 反映しない | binding / 配備設定による |
| Durability | ✅ | ✅ | ✅（`TRANSIENT_LOCAL` は advanced publisher のキャッシュ） | 反映しない | binding / 配備設定による |
| Deadline / Lifespan / Liveliness | ✅ | API で値を保持するのみ | API で値を保持するのみ | API で値を保持するのみ | 配備設定による |

### Loaned Message とゼロコピー

`borrow_loaned_message()` と `take_loaned_message()` は全バックエンドにあります。ただし `can_loan_messages()` は API が使えることを示すだけで、通信全体がゼロコピーになることは保証しません。

| バックエンド | 送信側 | 受信側 | 条件 |
|---|---|---|---|
| FastDDS | `DataWriter::loan_sample()`（失敗時はヒープ） | DataReader の loan | Fast DDS の transport・メモリ設定・型による |
| CycloneDDS | writer loan（失敗時はヒープ） | `dds::sub::LoanedSamples<T>` | 共有メモリでのゼロコピーには iceoryx と固定長の型が必要 |
| RTI Connext DDS | 固定長の型は `DataWriter::get_loan()`（失敗時はヒープ） | `LoanedSamples<T>` | 固定長の型は `SHMEM_REF` として生成。`string` / `sequence` を含む型は通常の転送 |
| Zenoh / vsomeip | CDR にシリアライズして送信 | 受信データを中間コピーなしで参照してデシリアライズ | API 互換のみ（ゼロコピーではない） |
| Adaptive AUTOSAR | binding が対応していれば `Allocate()`、無ければヒープ | `ara::com::SamplePtr<T>` | binding による |

RTI の共有メモリ転送とゼロコピーは別物です。可変長の型でも共有メモリで送れますが、シリアライズとコピーが入ります。ROS 2 と同じ `std::string` / `std::vector` の API を保つため、FlatData 型への置き換えは行っていません。

---

## バックエンド別の設定

### 実行時の設定ファイル

| バックエンド | 主な設定 |
|---|---|
| FastDDS | `/opt/fast-dds-libs/etc/fastdds.xml` を自動で読み込みます（`FASTDDS_DEFAULT_PROFILES_FILE` で上書き）。同一ホストでは共有メモリ / DataSharing、別ホストとは UDP で通信します。 |
| CycloneDDS | `/opt/cyclonedds-libs/etc/cyclonedds-lwrcl.xml` を自動で読み込みます（`CYCLONEDDS_URI` で上書き）。共有メモリを使う場合は先に `iox-roudi` を起動します。 |
| RTI Connext DDS | RTI の QoS プロファイル、`NDDSHOME`、`CONNEXTDDS_ARCH`、`RTI_LICENSE_FILE` |
| Zenoh | `ZENOH_SESSION_CONFIG_URI`（設定ファイル）、`ZENOH_ROUTER`（例：`tcp/127.0.0.1:7447`） |
| vsomeip | `VSOMEIP_CONFIGURATION`（JSON）と routing manager |
| Adaptive AUTOSAR | 生成した ARXML / マッピング、`ARA_COM_EVENT_BINDING` |

### CycloneDDS の共有メモリ（iceoryx）

`install_cyclonedds.sh` は既定で、共有メモリを有効にして CycloneDDS をビルドします（Linux・macOS・QNX）。Yocto の `cyclonedds` レシピも同様です。共有メモリを使うときは、実行前に RouDi を起動します。

```bash
export LD_LIBRARY_PATH=/opt/iceoryx/lib:/opt/cyclonedds/lib:/opt/cyclonedds-libs/lib:${LD_LIBRARY_PATH}
iox-roudi
```

- lwrcl が `cyclonedds-lwrcl.xml` を読み込むのは RouDi が動いているときだけです。RouDi が無いときは、RouDi を待たずにメッセージを表示し、共有メモリを使わずに CycloneDDS を起動します。
- `TRANSIENT_LOCAL` のトピック（`/tf_static` など）は共有メモリを使いません。iceoryx の PSMX は後から参加した subscriber 向けの履歴を持たないため、lwrcl はこれらをネットワーク経由で送ります。
- ゼロコピーを確かめるときは、`fixedsized_msgs` のような固定長の型を使ってください。`string` や可変長配列を含む通常の ROS メッセージでは、ゼロコピーになりません。
- `test_shm_zero_copy` は、writer が共有メモリから loan できること、および通常の `publish()` と subscription コールバックのまま、共有メモリ経路で届くことを確認します（`./test/run_tests_cyclonedds.sh all`）。
- ACL を厳密に適用したい場合は、iceoryx を入れ直します。

  ```bash
  ./scripts/install_iceoryx.sh --force --strict-acl
  ./scripts/install_cyclonedds.sh --skip-iceoryx --enable-shm
  ```

- コンテナで使う場合は、`/dev/shm` を ACL 付きの tmpfs にします（ホストのカーネルが tmpfs の POSIX ACL に対応している必要があります）。

  ```bash
  docker run --tmpfs /dev/shm:rw,nosuid,nodev,noexec,size=4g,mode=1777,acl <image>
  ```

### Zenoh

- `rmw_zenoh_cpp`（ROS 2 Jazzy）と同じ方式で通信します。互換にしているのは、キー式、`@ros2_lv` liveliness トークン、CDR、Attachment、REP-2016 の `RIHS01` 型ハッシュです。ROS 2 側の `rmw_zenohd` ルーターに `ZENOH_ROUTER` で接続できます。
- 型ハッシュは、`idlc` が生成コードに埋め込む型情報から実行時に計算します。独自のメッセージや Service でも ROS 2 と同じハッシュになるので、ハッシュ表の管理は要りません。型情報が無い型ではゼロハッシュを使います（警告を出します。lwrcl 同士なら通信できます）。手動で指定するには `lwrcl::zenoh_compat::register_type_hash()` を使います。
- Zenoh のセッションはプロセスごとに 1 つで、全ノードが共有します。
- `TRANSIENT_LOCAL` には timestamping が必要なので、既定で有効にしています（`ZENOH_SESSION_CONFIG_URI` で独自の設定を使う場合を除く）。
- 輻輳時にブロックするのは `RELIABLE` かつ `KEEP_ALL` の Publisher だけで、それ以外は破棄します。
- Service のコールバックは Service ごとのワーカースレッドで実行され、そのノードの他のコールバックとは同時に実行されません。

### vsomeip

トピック名から service ID と event ID を決め、SOME/IP の event として送ります。同じホストで動かす場合も routing manager が必要です。設定ファイルは `VSOMEIP_CONFIGURATION` で指定します（テスト用の例：`test/vsomeip-test.json`）。

### Adaptive AUTOSAR

`build_apps.sh adaptive-autosar` は、アプリのソースから `create_publisher`、`create_subscription`、`create_service`、`create_client` の呼び出しを探します。その結果からトピックマッピング、manifest、proxy / skeleton ヘッダを生成します。トピックや Service を変更したときは、アプリを再ビルドしてこれらを作り直してください。

生成に使うコマンドは Adaptive-AUTOSAR 側で `/opt/autosar-ap/bin` にインストールされます（`autosar-generate-comm-manifest`、`autosar-generate-proxy-skeleton`）。生成物は `/opt/autosar-ap-libs/share/lwrcl/autosar/` に入ります。

**通信方式の切り替え**

同じ実行ファイルのまま、実行時に通信方式を切り替えられます。

```bash
# DDS（参照実装では routing manager が必要）
export ARA_COM_EVENT_BINDING=dds
export VSOMEIP_CONFIGURATION=/opt/autosar-ap/configuration/vsomeip-rpi.json
/opt/autosar-ap/bin/autosar_vsomeip_routing_manager &

# iceoryx（共有メモリ）
export ARA_COM_EVENT_BINDING=iceoryx
iox-roudi &

# SOME/IP
export ARA_COM_EVENT_BINDING=vsomeip
export VSOMEIP_CONFIGURATION=/opt/autosar-ap/configuration/vsomeip-rpi.json
/opt/autosar-ap/bin/autosar_vsomeip_routing_manager &

# その後、アプリを起動
apps/install-adaptive-autosar/bin/example_class_sub &
apps/install-adaptive-autosar/bin/example_class_pub
```

iceoryx を使う場合、trivially copyable な型は iceoryx の経路で送ります。それ以外の型は、通常の型付き送信に自動で切り替わります。

**主な環境変数**

| 環境変数 | 用途 |
|---|---|
| `ARA_COM_EVENT_BINDING` | 実行時の通信方式（`dds` / `iceoryx` / `vsomeip` / `auto`） |
| `ARA_COM_BINDING_MANIFEST` | `ARA_COM_EVENT_BINDING` が無いときに使う manifest |
| `ARA_COM_TOPIC_MAPPING` | 実行時に使うトピックマッピング YAML |
| `ARA_COM_REQUIRE_TOPIC_MAPPING=1` | マッピングに無いトピックをエラーにする |
| `ARA_COM_DISABLE_TOPIC_MAPPING=1` | マッピングを使わず、DDS のトピック名をそのまま使う |
| `ARA_COM_ICEORYX_RUNTIME_NAME` / `ARA_COM_ICEORYX_RUNTIME_PREFIX` | iceoryx のアプリ名（既定は PID 付きで自動生成） |
| `AUTOSAR_APP_SOURCE_ROOT` | ビルド時に走査するアプリのソースディレクトリ |
| `AUTOSAR_EVENT_BINDING` | 生成する manifest の既定 `event_binding`（既定 `auto`） |
| `AUTOSAR_GENERATE_BINDING_PROFILES=1` | 通信方式ごとの manifest（DDS / iceoryx / vsomeip）も生成する |
| `AUTOSAR_COMM_MANIFEST_GENERATOR` / `AUTOSAR_PROXY_SKELETON_GENERATOR` / `AUTOSAR_ARXML_GENERATOR` | 生成コマンドの差し替え |

---

## パフォーマンス

### 計測条件

- **ホスト**：Intel Core i7-14700K（28 スレッド）、Ubuntu 24.04.5 LTS、kernel 7.0.0-44、`scaling_governor=powersave`、デスクトップセッション稼働中（2026-12-11 計測）
- **レイテンシ**：同一プロセス内の C++ ピンポンノード（`std_msgs::msg::String`、1 ms 周期、10,000 サンプル、ウォームアップ 2,000）。P コア / E コア間の移動を避けるため、`taskset -c 0-15` で P コアに固定しています。
- **値**：往復時間 ÷ 2（片道）です。10 回計測し、上下の外れ値を除いた中央 5 回を平均しました。
- **CycloneDDS**：共有メモリを使わない UDP 設定です。

チューニングしたアイドル状態のホストより絶対値は大きくなるので、ホスト間ではなく列同士で比べてください。

### レイテンシ（片道）

| 指標 | lwrcl + CycloneDDS | lwrcl + FastDDS | lwrcl + Zenoh | lwrcl + AUTOSAR (iceoryx) | ROS 2 + CycloneDDS | ROS 2 + FastDDS | ROS 2 + Zenoh |
|---|---:|---:|---:|---:|---:|---:|---:|
| p50 | 16.5 µs | 10.5 µs | **9.6 µs** | 43.8 µs | 37.1 µs | 45.0 µs | 44.0 µs |
| p90 | 31.5 µs | 34.3 µs | **19.6 µs** | 81.3 µs | 62.8 µs | 79.3 µs | 75.9 µs |
| p99 | 74.3 µs | 104.3 µs | **44.4 µs** | 164.8 µs | 114.7 µs | 178.3 µs | 149.0 µs |
| 最小 | 2.1 µs | 3.5 µs | **1.2 µs** | 6.6 µs | 4.7 µs | 6.0 µs | 6.1 µs |

ROS 2 は Jazzy（それぞれ `rmw_cyclonedds_cpp`、`rmw_fastrtps_cpp`、`rmw_zenoh_cpp`）です。

- 同じ通信ライブラリどうしで比べると、lwrcl は全パーセンタイルで ROS 2 より低レイテンシです。p50 で Zenoh は約 4.6 倍、FastDDS は約 4.3 倍、CycloneDDS は約 2.2 倍小さくなっています。
- Adaptive AUTOSAR（iceoryx）は、このホストでは計測ごとのばらつきが大きくなりました（1 回ごとの p50 は約 14〜48 µs）。

レイテンシが小さいのは、主に次の作りによるものです。
- ノード内の全 Subscription を 1 つの WaitSet にまとめ、メッセージ 1 件ごとに spin スレッドが 1 回だけ起きます。
- コールバックは Executor を介さず、spin スレッドから直接呼び出します。
- 同じノードのコールバック同士は、ノード単位の mutex で同時に実行されないようにしています。

### サイズ

| コンポーネント | lwrcl + CycloneDDS | lwrcl + FastDDS | lwrcl + Zenoh | ROS 2 + CycloneDDS | ROS 2 + FastDDS | ROS 2 + Zenoh |
|---|---:|---:|---:|---:|---:|---:|
| ラッパー層（`liblwrcl.so` / `librclcpp.so`） | 256 KB | 268 KB | 248 KB | 2.53 MB | 2.53 MB | 2.98 MB\* |
| 通信ランタイム | 2.84 MB | 12.88 MB | 14.41 MB | 2.84 MB | 12.88 MB | 14.41 MB |
| **合計** | **3.1 MB** | 13.1 MB | 14.7 MB | 5.4 MB | 15.4 MB | 17.4 MB |

\* `librclcpp.so`（2.53 MB）と `librmw_zenoh_cpp.so`（449 KB）の合計。サイズはすべてストリップ後です。

<details>
<summary>ライブラリ・バイナリ別のサイズ</summary>

| ファイル | Release | ストリップ後 |
|---|---:|---:|
| `liblwrcl.so`（CycloneDDS） | 330 KB | 256 KB |
| `liblwrcl.so`（FastDDS） | 344 KB | 268 KB |
| `liblwrcl.so`（Zenoh） | 314 KB | 248 KB |
| `liblwrcl.so`（Adaptive AUTOSAR） | 298 KB | 236 KB |
| `libddsc.so` / `libddscxx.so`（CycloneDDS） | 1.88 MB / 1.56 MB | 1.67 MB / 1.17 MB |
| `libfastdds.so` / `libfastcdr.so`（FastDDS） | 15.61 MB / 131 KB | 12.78 MB / 99 KB |
| `libzenohc.so`（Zenoh） | 17.24 MB | 14.41 MB |
| ベンチマーク実行ファイル（CycloneDDS / FastDDS / Zenoh） | 351 / 227 / 241 KB | 234 / 162 / 174 KB |

</details>

### メモリ使用量

FastDDS バックエンドの単一ノード（`lat_lwrcl_fastdds`）の動作中の値：

| 指標 | 値 |
|---|---:|
| VmRSS（実際に使っている物理メモリ） | 約 20.4 MB |
| VmSize（仮想メモリ） | 約 327 MB |

VmSize が大きいのは、DDS が共有メモリ領域を予約するためです。

### 通信ライブラリ単体の性能（CycloneDDS）

lwrcl を通さない CycloneDDS v11.1.0 + iceoryx（`ddsperf -L -D 5`）の値です。

| メッセージサイズ | レイテンシ p50 / p99 | スループット |
|---|---:|---:|
| 12 バイト | 5.2 µs / 15.2 µs | 約 220 万 msg/s（211 Mb/s） |
| 32 バイト | 2.3 µs / 5.8 µs | 約 258 万 msg/s（661 Mb/s） |
| 256 バイト | 2.5 µs / 17.3 µs | 約 238 万 msg/s（4.88 Gb/s） |

### ビルド時間とコード量

lwrcl 本体のクリーンビルド（Debug、`$(nproc)` 並列）は、CycloneDDS 約 7.8 秒、FastDDS 約 8.4 秒、Zenoh 約 7.6 秒です。

C/C++ のソース行数は次のとおりです。各バックエンドに、共通部分（`common/`）の約 2,830 行が加わります。

| バックエンド | 固有部分 | 共通部分を含む合計 |
|---|---:|---:|
| CycloneDDS | 約 3,500 | 約 6,330 |
| FastDDS | 約 5,290 | 約 8,120 |
| RTI Connext DDS | 約 3,420 | 約 6,250 |
| Zenoh | 約 3,930 | 約 6,760 |
| vsomeip | 約 2,970 | 約 5,800 |
| Adaptive AUTOSAR | 約 3,400 | 約 6,230 |

### 再現方法

```bash
./benchmarks/latency/build_lwrcl.sh
./benchmarks/latency/build_ros2.sh
./benchmarks/latency/run_all.sh 10        # 10 回計測。既定で CPU 0-15 に固定（BENCH_CPUS で変更）
```

詳しくは [benchmarks/latency/README.md](benchmarks/latency/README.md) を参照してください。

---

## 機能対応表

| 機能 | lwrcl | rclcpp |
|---|:---:|:---:|
| Node / Namespace | ✅ | ✅ |
| Publisher / Subscription | ✅ | ✅ |
| Service / Client | ✅ | ✅ |
| Timer（`create_timer` / `create_wall_timer`） | ✅ | ✅ |
| Executor（Single / Multi-threaded）、WaitSet | ✅ | ✅ |
| QoS（History、Reliability、Durability） | ✅（反映範囲はバックエンドによる） | ✅ |
| QoS（Deadline、Lifespan、Liveliness） | ⚠️ バックエンドによる | ✅ |
| QoS プリセット（`SensorDataQoS`、`ClockQoS` など） | ✅ | ✅ |
| Parameter（declare / get / set） | ✅ | ✅ |
| パラメータファイル（YAML）、`--ros-args -p` | ✅ | ✅ |
| Time / Duration / Clock / Rate | ✅ | ✅ |
| シミュレーション時間（`use_sim_time`、`/clock`） | ✅ | ✅ |
| ログ（`RCLCPP_DEBUG` 〜 `RCLCPP_ERROR`） | ✅ | ✅ |
| シリアライズ / デシリアライズ | ✅ | ✅ |
| Loaned Message（ゼロコピー） | ⚠️ バックエンド・型・転送方式による | ✅ |
| プロセス内通信 | ✅（通信ライブラリによる） | ✅ |
| tf2 / tf2_ros | ✅ | ✅ |
| Lifecycle Node | ❌ | ✅ |
| Action | ❌ | ✅ |
| Component | ❌ | ✅ |
| Topic Statistics | ❌ | ✅ |

---

## リポジトリ構成

```
lwrcl/
├── lwrcl/                       # ライブラリ本体
│   ├── common/                  # 全バックエンド共通（Clock、Timer、QoS、Parameter、rclcpp 互換ヘッダ）
│   ├── fastdds/ cyclonedds/ rtidds/ zenoh/ vsomeip/ adaptive-autosar/
│   │                            # バックエンドごとの実装（fastdds には Dart 用 FFI の lwrcl_ffi も）
│   ├── tf2/ tf2_ros/            # 座標変換
│   └── CMakeLists.txt
├── data_types/src/              # ROS 2 互換のメッセージ型（サブモジュール）
│   ├── ros-data-types-cyclonedds/      # CycloneDDS / Zenoh / vsomeip / Adaptive AUTOSAR 用
│   ├── ros-data-types-for-fastdds/
│   └── ros-data-types-for-rtidds/
├── libraries/src/               # yaml-cpp（サブモジュール）など
├── apps/                        # サンプルアプリ（apps/android は Android Studio プロジェクト）
├── test/                        # gtest とバックエンド別の実行スクリプト
├── benchmarks/latency/          # レイテンシ計測
├── scripts/                     # 通信ライブラリのインストールなどの補助スクリプト
├── packages/lwrcl_dart/         # Dart / Flutter 用 FFI バインディング（実験的）
├── build_all.sh  build_libraries.sh  build_data_types.sh  build_lwrcl.sh  build_apps.sh
├── *_qnx.sh  *_android.sh       # QNX / Android 用のビルド・配備スクリプト
└── run_smoke_local.sh
```

---

## Dart / Flutter（実験的）

`packages/lwrcl_dart/` に Dart FFI バインディングがあります（FastDDS バックエンド）。FFI は既定でビルドしません。使う場合は次のようにビルドします。

```bash
BUILD_FFI=ON ./build_lwrcl.sh fastdds install
```

---

## 関連プロジェクト

- [Fast-DDS](https://github.com/eProsima/Fast-DDS)：eProsima の DDS 実装
- [CycloneDDS](https://github.com/eclipse-cyclonedds/cyclonedds)：Eclipse の DDS 実装
- [Zenoh](https://github.com/eclipse-zenoh/zenoh-cpp)：Eclipse Zenoh の C++ API
- [vsomeip](https://github.com/COVESA/vsomeip)：COVESA の SOME/IP 実装
- [Adaptive-AUTOSAR](https://github.com/tatsuyai713/Adaptive-AUTOSAR)：`ara::com` ランタイム
- [yaml-cpp](https://github.com/jbeder/yaml-cpp)：YAML パーサー
- [geometry2](https://github.com/ros2/geometry2)：tf2 / tf2_ros の元プロジェクト

## ライセンス

Apache License 2.0。詳しくは [LICENSE](LICENSE) を参照してください。
