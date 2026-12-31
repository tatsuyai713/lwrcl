**[English](README.md)**

# LWRCL (LightWeight Rclcpp Compatible Library)

LWRCL は **ROS 2 をインストールせずに、rclcpp 形式の C++17 アプリを動かすための通信ライブラリ**です。たとえば、センサーの値を送るノードと制御ノードを同じ Linux 機器で動かしたり、別の機器の ROS 2 ノードと通信したりできます。

アプリでは `rclcpp::Node`、`create_publisher()`、`create_subscription()`、`RCLCPP_INFO` などを使います。既存のコードを移植する場合は、[対応 API](#機能対応表) を確認して LWRCL のヘッダーとライブラリで再ビルドしてください。

[最初のサンプル](#クイックスタート) · [5段階の機能比較](#機能対応表) · [性能測定](#パフォーマンス) · [C++ の使用例](#api-の使い方)

## 特徴

ビルド時に **どこと通信するか** と **どの機能を使うか** を別々に指定します。

| やりたいこと | 選ぶバックエンド | 注意点 |
|---|---|---|
| 同じ Linux 機器で小さく動かす | `native` | 同一プロセスでは参照を共有し、別プロセスでは UDS または共有メモリを使用。ROS 2 との直接通信はできません |
| ROS 2 の DDS ノードと通信する | `cyclonedds`、`fastdds`、`rtidds` | Domain ID、メッセージ型、トピック名、QoS を相手に合わせます |
| ROS 2 の Zenoh ノードと通信する | `zenoh` | 相手は `rmw_zenoh_cpp`。ルーターの設定を確認してください |
| 車載システムと接続する | `vsomeip`、`adaptive-autosar` | サービス ID や配備設定に合わせます |

**プロファイル**は、基本通信なら `light`、YAML 設定なら `basic`、グラフ探索や Action が必要なら `all` を選びます。省略時は `all` です。

### 性能の目安

2026-12-31 に ALL、`LWRCL_COMPACT_RELEASE=ON` で各条件を5回測定しました。ROS 2 Jazzy と同じバックエンドで比較した12条件のうち、LWRCL の方が低かったのは p50 が **10件**、p99 が **8件**、CPU が **10件**、PSS が **12件** です。5項目がすべて半分以下で送信見送り・欠落がなかったのは **0件** です。

下表は同一プロセスで64バイトの String を1 kHzで送信した結果です。p50 は片道遅延の中央値、p99 は受信したメッセージの99%が届くまでの時間です。CPU は論理1コアを100%とし、PSS は共有ページを按分したメモリ量です。

| 構成 | 片道 p50 | 片道 p99 | CPU | PSS |
|---|---:|---:|---:|---:|
| ROS 2 Jazzy Cyclone DDS | 27.2 µs | 84.3 µs | 4.49% | 12.00 MiB |
| LWRCL Cyclone DDS | 23.0 µs | 68.9 µs | 3.57% | 5.98 MiB |
| ROS 2 Jazzy Fast DDS | 38.8 µs | 87.4 µs | 6.57% | 23.12 MiB |
| LWRCL Fast DDS | 26.2 µs | 85.7 µs | 3.94% | 17.56 MiB |
| ROS 2 Jazzy Zenoh | 35.4 µs | 97.9 µs | 5.57% | 15.15 MiB |
| LWRCL Zenoh | 19.7 µs | 55.4 µs | 3.14% | 11.57 MiB |

表はアプリ単体の値です。[全12条件・ライブラリサイズ・固定長画像](#パフォーマンス) · [前回比とルーター込みの負荷](benchmarks/latency/results/final-2026-12-31/README.md) · [5段階の通常ビルド](#機能対応表)

## クイックスタート

Ubuntu 22.04 / 24.04 で、1 つのプロセス内の送信ノードと受信ノードを動かします。Git、CMake 3.16.3 以上、C++17 コンパイラを用意し、ROS 2 の `setup.bash` を読み込んでいない端末で実行してください。依存ライブラリを `/opt` にインストールします。

```bash
git clone --recursive https://github.com/tatsuyai713/lwrcl.git
cd lwrcl
./scripts/install_cyclonedds.sh
./build_all.sh cyclonedds install
export LD_LIBRARY_PATH="/opt/cyclonedds-libs/lib:/opt/cyclonedds/lib:/opt/iceoryx/lib:${LD_LIBRARY_PATH:-}"
./apps/install-cyclonedds/bin/example_class_pubsub_executor
```

`I heard: 'Hello, world! 0'` のように、番号が増えていけば送受信に成功しています。`Ctrl+C` で終了します。[サンプルのソース](apps/lwrcl_example/src/example_class_pubsub_executor.cpp) では、1 つの Executor に 2 つのノードを登録しています。

別プロセスで試す場合は、同じ環境設定の端末を 2 つ開き、片方で `./apps/install-cyclonedds/bin/example_class_sub`、もう片方で `./apps/install-cyclonedds/bin/example_class_pub` を実行してください。

## 目次

- [クイックスタート](#クイックスタート) · [プロファイルの選び方](#lwrcl-本体の機能を選ぶ) · [rclcpp との機能・サイズ比較](#機能対応表)
- [対応環境](#バックエンドと対応プラットフォーム) · [ビルドとインストール](#ビルドとインストール) · [Zephyr / STM32](#zephyr--stm32)
- [API の使い方](#api-の使い方) · [サンプル](#サンプルアプリケーション) · [テスト](#テスト)
- [バックエンドの違い](#バックエンドごとの違い) · [設定](#バックエンド別の設定) · [パフォーマンス](#パフォーマンス) · [リポジトリ構成](#リポジトリ構成)

## LWRCL 本体の機能を選ぶ

[ビルド手順](#ビルドの流れ) のステップ 3 で `--profile` を指定します。表の下に進むほど機能が増えます。省略時は `all` です。通信バックエンドと TF2 / TF2 ROS のビルドはこの選択で変わりません。

| プロファイル | この段階で使えるようになる機能 |
|---|---|
| `light` | Node、Pub/Sub、Service/Client、Timer、Rate、QoS、ログ、ローカルパラメータ、SingleThreadedExecutor、MultiThreadedExecutor |
| `basic` | YAML パラメータファイルと ROS 引数の `-p` / `--param` |
| `standard` | ROS 時刻の手動上書きと時刻ジャンプのコールバック |
| `extended` | `use_sim_time` による `/clock` 購読 |
| `all` | グラフ探索、Action・Lifecycle・Component、リモートパラメータサービスとイベント |

クイックスタートの後、同じ Cyclone DDS 環境で LIGHT をインストールし、使用したソースを保存する例です。

```bash
./build_lwrcl.sh cyclonedds install --profile light --src
```

環境変数 `LWRCL_PROFILE` または CMake の `-DLWRCL_PROFILE=light` でも選択できます。ライブラリだけをコンパイルする場合は構成済みのビルドディレクトリで `cmake --build <build-dir> --target lwrcl` を実行します。Native のターゲットは `lwrcl_native` です。

`--src` は Python 3 と GCC / Clang の依存関係出力を使い、本体が読み込んだリポジトリ内のソース、ヘッダー、`.inc` と生成した `common/include/lwrcl_profile.hpp` を `lwrcl/build-<backend>-<profile>/src/` に保存します。`all` の場合は `lwrcl/build-<backend>/src/` です。毎回この出力先を置き換えます。ファイル単位の確認用で、無効な条件分岐はファイル内に残ります。外部依存、アプリ専用ヘッダー、TF、ビルド手順は含みません。

インストール先は各構成で共通です。複数構成を併用するときは、依存ライブラリと型を含めて `LWRCL_PREFIX` を分けてください。構成変更後はアプリも再ビルドします。サンプル一式には `all` を推奨します。Native と Zenoh は軽量構成でも通信設定に yaml-cpp を使います。

## 機能対応表

LWRCL の5列は[ビルド時に選ぶプロファイル](#lwrcl-本体の機能を選ぶ)です。右端は ROS 2 Jazzy の rclcpp と関連パッケージです。**✅** は対応、**❌** は対象外または未対応、**⚠️** はバックエンドなどの条件によって異なります。

| 機能 | LIGHT | BASIC | STANDARD | EXTENDED | ALL | rclcpp |
| --- | :---: | :---: | :---: | :---: | :---: | :---: |
| Node / Namespace | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| Publisher / Subscription | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| Service / Client | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| Timer（`create_timer` / `create_wall_timer`） | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| SingleThreadedExecutor / WaitSet | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| MultiThreadedExecutor | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| QoS（History、Reliability、Durability） | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ✅ |
| QoS（Deadline、Lifespan、Liveliness） | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ✅ |
| QoS プリセット | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| ローカルパラメータ（declare / get / set） | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| パラメータのコールバックと記述子 | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| YAML ファイル、`--ros-args -p` | ❌ | ✅ | ✅ | ✅ | ✅ | ✅ |
| パラメータサービス、クライアント、イベント | ❌ | ❌ | ❌ | ❌ | ⚠️ | ✅ |
| Time / Duration / Clock / Rate | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| 時刻ジャンプのコールバック | ❌ | ❌ | ✅ | ✅ | ✅ | ✅ |
| シミュレーション時刻（`use_sim_time`、`/clock`） | ❌ | ❌ | ❌ | ✅ | ✅ | ✅ |
| コールバックグループ | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ✅ |
| グラフの問い合わせ | ❌ | ❌ | ❌ | ❌ | ⚠️ | ✅ |
| ログ（`RCLCPP_*`、`--log-level`） | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| シリアライズ / デシリアライズ | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| Loaned Message（ゼロコピー） | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ✅ |
| プロセス内通信 | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| Lifecycle Node | ❌ | ❌ | ❌ | ❌ | ⚠️ | ✅ |
| Action | ❌ | ❌ | ❌ | ❌ | ⚠️ | ✅ |
| Component | ❌ | ❌ | ❌ | ❌ | ⚠️ | ✅ |
| Topic Statistics | ❌ | ❌ | ❌ | ❌ | ❌ | ✅ |

- Lifecycle・Action・Component とリモートパラメータは `all` で利用できます。従来の Zenoh・Native に加え、Fast DDS、Cyclone DDS、vsomeip で LWRCL 同士の通信とコンポーネントの動的ロードを確認しました。RTI DDS 7.7.0 でも各機能を確認しました。評価ライセンスの制約は[テスト](#テスト)を参照してください。Adaptive AUTOSAR は通信先のマニフェスト登録が必要です。
- Fast DDS の Action 型は生成ヘッダーを読み込んだ後に `LWRCL_FASTDDS_REGISTER_ACTION(example_interfaces::action::Fibonacci);` のように登録します。vsomeip の同じサービスのサーバーとクライアントは別ノードで実行します。
- グラフ探索は `all` 限定です。ほかの構成ではノードのグラフ問い合わせは空の一覧または 0 を返します。Zenoh は ROS 2 のグラフを参照します。Native は同じ IPC ディレクトリ、その他の Linux・macOS 版は既定で同じホスト・ユーザー・バックエンド・ドメインの LWRCL プロセスが対象です。他ホストや外部の ROS 2 ノードは自動検出しません。[探索範囲と設定](docs/api_specification.md#graph-discovery)
- QoS の反映範囲とゼロコピーの可否は通信方式や型によります。Native はプロセス内で参照を共有します。
- Reentrant グループの並列実行には対応バックエンドとマルチスレッド Executor が必要です。Native のパラメータサービスは Native IPC 内に限られます。コンポーネントは静的構成と動的ロードに対応し、コンテナ管理サービスは未対応です。
- TF2 / TF2 ROS はプロファイルの対象外です。ビルドの有無は従来どおりバックエンドによります。

**本体の共有ライブラリのファイルサイズ（KiB）**

| ファイル | LIGHT | BASIC | STANDARD | EXTENDED | ALL | rclcpp |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| ビルド・配布時 | 387.9 | 542.2 | 562.2 | 729.4 | 1,454.4 | 2,595.7 |
| `strip --strip-unneeded` | 285.9 | 437.3 | 453.4 | 577.8 | 1,119.2 | 2,595.7 |

Linux x86-64 で、LWRCL は Fast DDS、GCC 13.3 の Release ビルド（`light` は `-Os`、ほかは `-O3`）、rclcpp は Jazzy 28.1.24 の配布パッケージを使用しました。実測対象は `liblwrcl.so` と `librclcpp.so` のみです。依存ライブラリとアプリ側のテンプレート実装は含みません。配布パッケージとはビルド条件が異なります。

**Fast DDS でのプロファイル別実測値**

Fast DDS で同一プロセス内の 64 バイト String を 1 kHz で配信しました。バックエンド比較とは別に各プロファイルを5回測定し、合計100,000枠のうち送信を見送った枠は7件、送信後の欠落は0件でした。各プロファイルの p50 の範囲には重なりがあります。[試行別 CSV](benchmarks/latency/results/same-host/profiles.csv)

| プロファイル | p50 µs | p50 範囲 µs | p99 µs | CPU % | PSS MiB | 受信数 / 予定数 |
|---|---:|---:|---:|---:|---:|---:|
| LIGHT | 20.4 | 20.0–24.0 | 75.0 | 3.48 | 16.3 | 20,000 / 20,000 |
| BASIC | 22.0 | 16.1–24.8 | 85.8 | 3.59 | 16.6 | 19,994 / 20,000 |
| STANDARD | 22.3 | 19.2–22.5 | 74.4 | 3.60 | 16.7 | 19,999 / 20,000 |
| EXTENDED | 21.4 | 15.1–25.3 | 87.8 | 3.60 | 16.8 | 20,000 / 20,000 |
| ALL | 22.7 | 22.2–23.9 | 86.4 | 3.74 | 17.3 | 20,000 / 20,000 |

rclcpp 適合試験（`test/src/test_rclcpp_conformance.cpp`）は、同じソースを rclcpp と LWRCL の両方でビルドします。詳しくは [docs/api_specification.md](docs/api_specification.md#8-rclcpp-conformance) を参照してください。

---

## バックエンドと対応プラットフォーム

| バックエンド | 通信方式 | ROS 2 との直接通信 | 対応プラットフォーム | インストール先 |
|---|---|---|---|---|
| **Native** | IPC (UDS / SHM) | ❌ | Linux / Yocto | `/opt/native-libs` |
| **CycloneDDS** | DDS/RTPS（iceoryx による共有メモリ可） | ✅ | Linux / macOS / QNX / Yocto | `/opt/cyclonedds-libs` |
| **FastDDS** | DDS/RTPS（共有メモリ・DataSharing 可） | ✅ | Linux / macOS / QNX / Android / Yocto | `/opt/fast-dds-libs` |
| **RTI Connext DDS** | DDS/RTPS（商用、ライセンス必要） | ✅ | Linux x86_64（7.3.0、7.7.0 で確認） | `/opt/rtidds-libs` |
| **Zenoh** | Zenoh（`rmw_zenoh_cpp` と互換） | ✅（`rmw_zenoh_cpp` と） | Linux / macOS / Android / Yocto | `/opt/zenoh-libs` |
| **[Zenoh-Pico](lwrcl/zenoh-pico/README.md)** | Zenoh TCP + Cyclone DDS CDR | ✅ (`rmw_zenoh_cpp`) | Zephyr / STM32F7, H7, N6 | `lwrcl/zenoh-pico/build/` |
| **vsomeip** | SOME/IP | ❌（ブリッジが必要） | Linux / macOS / QNX | `/opt/vsomeip-libs` |
| **Adaptive AUTOSAR** | `ara::com`（DDS / iceoryx / SOME/IP を実行時に選択） | ❌（マッピングかブリッジが必要） | Linux / macOS / QNX | `/opt/autosar-ap-libs` |

複数のバックエンドを同時にインストールできます。バックエンドごとにインストール先が分かれているので、アプリをビルドするときに使うものを選びます。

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

- `<backend>` には `native`、`cyclonedds`、`fastdds`、`rtidds`、`zenoh`、`vsomeip`、`adaptive-autosar` のいずれかを指定します。
- 第 2 引数を `clean` にすると、ビルドディレクトリを削除します。ビルドディレクトリはバックエンドごとに分かれているので、バックエンドを切り替えるときに clean する必要はありません。
- lwrcl を更新したときは、データ型から入れ直してください（`build_data_types.sh` → `build_lwrcl.sh` → `build_apps.sh`）。データ型が古いままだと、`build_lwrcl.sh` が「rosgraph_msgs is not installed」と表示して止まります。

### バックエンドのインストール

使うバックエンドの通信ライブラリを先にインストールします。どれも `/opt` 配下に入ります。

**Native**

Linuxでは `libyaml-cpp-dev` と、ビルド時にC++用プラグイン付きの `idlc` が必要です。既存のツールがあれば `IDLC_PREFIX` を指定します。実行環境にDDSは不要です。Nativeでは単体CDR、IDL生成型、`liblwrcl_native.so`、基本サンプルをビルドします。tf2とFFIは含みません。

```bash
./scripts/install_cyclonedds.sh --disable-shm --skip-iceoryx  # only if idlc is missing
./build_all.sh native install
export LD_LIBRARY_PATH=/opt/native-libs/lib
apps/install-native/bin/example_class_pubsub_executor
```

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
source "$HOME/rti_connext_dds-7.7.0/resource/scripts/rtisetenv_x64Linux4gcc8.5.0.bash"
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

[QNX 8.0 x86_64 のビルドと QEMU での動作確認](qnx/README.md)

QNX 8.0 の x86_64 ゲストで 4 バックエンドのサンプル延べ 86 本とツール延べ 13 本を 29 グループに分けて確認しました。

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
ANDROID_NDK_HOME=/opt/android-ndk-r23c ANDROID_ROOT="$HOME/sdk/api19" \
  ./build_all_android.sh zenoh armeabi-v7a --api 19
ANDROID_ROOT="$HOME/sdk/api24" ./build_all_android.sh zenoh armeabi-v7a --api 24
```

Zenoh の ARMv7 版は API 19 以上、64 ビット版は API 21 以上を指定します。
同じ ABI の SDK を複数残す場合は、API ごとに `ANDROID_ROOT` を変えてください。
API 19–23 では既定で TCP を使い、IPv4 インターフェースを ioctl で列挙します。
API 19–20 では NDK r23c を使ってください。ローダーがモジュール情報を提供しない場合はスタックトレースが制限されます。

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

### Zephyr / STM32

[LWRCL for Zephyr | STM32F7 / H7 / N6 + Zenoh-Pico](lwrcl/zenoh-pico/README.md) — Linux で既存の rclcpp アプリをビルドできます。IP アドレスは Zenoh ルーターに合わせてください。

```bash
./lwrcl/zenoh-pico/lwrcl-zephyr setup
./lwrcl/zenoh-pico/lwrcl-zephyr build f767zi executor 192.168.1.10
./lwrcl/zenoh-pico/lwrcl-zephyr build f746zg executor 192.168.1.10
```

型番は `f746zg`、`f767zi`、`h743zi`、`n6570_dk` から選択します。NUCLEO-F746ZG は USB Ethernet 直結で ROS 2 Jazzy との双方向通信を実機確認済みです。 [直結設定と実機の検証結果](lwrcl/zenoh-pico/README.md#direct-ethernet)

### Yocto

`yocto/meta-lwrcl` は Yocto 6.0（wrynose）向けのレイヤです。CycloneDDS（iceoryx 付き）・FastDDS・Native IPC・Zenoh の各バックエンドと、そのミドルウェアのレシピを、インストールスクリプトと同じバージョンで提供します。

```bash
kas build yocto/kas/lwrcl-qemuarm64.yml
```

詳しくは [yocto/README_JA.md](yocto/README_JA.md) を参照してください。

---

## API の使い方

`#include "rclcpp/rclcpp.hpp"` で、rclcpp と同じ名前で使えます。メッセージのフィールドは ROS 2 と同じく、メンバー変数として直接読み書きします（`msg.data` など）。

### ノード

この例は LIGHT で動きます。1 つのノードが 500 ミリ秒ごとに `greeting` に文字列を送信し、受信すると `Hello` をログに出します。

```cpp
#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  using String = std_msgs::msg::String;
  auto node = rclcpp::Node::make_shared("greeting_node");
  auto pub = node->create_publisher<String>("greeting", 10);
  auto sub = node->create_subscription<String>(
    "greeting", 10, [](std::shared_ptr<String> msg) {
      RCLCPP_INFO(rclcpp::get_logger("listener"), "%s", msg->data.c_str());
    });
  auto timer = node->create_wall_timer(std::chrono::milliseconds(500), [pub] {
    String msg;
    msg.data = "Hello";
    pub->publish(msg);
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
```

クイックスタートの Cyclone DDS 環境で試すには、上のコードを `greeting.cpp` に保存し、同じ端末で次を実行します。

```bash
prefix=/opt/cyclonedds-libs
dds=/opt/cyclonedds
g++ -std=c++17 greeting.cpp -o greeting -pthread \
  -I"$prefix/include" -I"$dds/include" -I"$dds/include/ddscxx" \
  -L"$prefix/lib" -L"$dds/lib" \
  -llwrcl -lstd_msgs -lrcl_interfaces -lbuiltin_interfaces -lrosgraph_msgs -lddscxx -lddsc
./greeting
```

### Publisher / Subscription

同じトピック名と型を送受信側に指定します。`10` はキューの深さです。`spin()` がコールバックを処理する間、`pub`、`sub`、`timer` を保持してください。ビルド設定は[サンプルの CMakeLists.txt](apps/lwrcl_example/CMakeLists.txt) を参照してください。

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

全バックエンドの `light` から、型付きの API（`declare_parameter<T>`、`declare_parameters`）、`ParameterDescriptor` の検査（読み取り専用、範囲）、パラメータ設定のコールバックが rclcpp と同じに動きます。詳しくは [docs/api_specification.md](docs/api_specification.md#41-node) を参照してください。

全構成で最新の `rcl_interfaces` が必要です。型定義が古い場合は先に `./build_data_types.sh <backend> install` を実行してください。`all` のパラメータサービスとイベントは、Zenoh・Native では既定で有効です。DDS 系と vsomeip では、必要なノードだけで次のように有効にします。

```cpp
rclcpp::NodeOptions options;
options.start_parameter_services(true).start_parameter_event_publisher(true);
auto node = std::make_shared<rclcpp::Node>("controller", options);
```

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

rclcpp のすべての派生形（`_ONCE`、`_EXPRESSION`、`_FUNCTION`、`_SKIPFIRST`、`_THROTTLE`、`_STREAM` など）を使えます。既定のレベルは INFO なので、レベルを下げるまで `RCLCPP_DEBUG` は何も出しません。

```bash
./my_node --ros-args --log-level debug          # すべてのロガー
./my_node --ros-args --log-level my_node:=debug # 1 つのロガー
LWRCL_LOG_LEVEL=debug ./my_node                 # 環境変数で既定のレベルを指定
```

コードでは `Logger::set_level()` で変えます。printf 形式の引数は trivially copyable な型に限ります。`std::string` は `.c_str()` で渡します。

共通ランタイムのログは既定で標準出力に書き込みます。`RCUTILS_LOGGING_USE_STDOUT=0` で標準エラー出力に切り替わります。色は端末でのみ自動的に付きます。`RCUTILS_COLORIZED_OUTPUT=0` で無効に、`1` で常に有効にできます。

### Executor

```cpp
rclcpp::executors::MultiThreadedExecutor executor;
executor.add_node(node);
executor.spin();
```

`SingleThreadedExecutor`、`spin_some()`、`WaitSet` も使えます。

Native と Zenoh の Executor は `add_callback_group()` と `remove_callback_group()` に対応しています。マルチスレッド実行では Reentrant グループのコールバックを並列に処理できます。他のバックエンドもグループ指定を受け付けますが、ノード単位で逐次実行する場合があります。

Fast DDS、Cyclone DDS、RTI、vSomeIP の共通 Executor は、`cancel()` で実行中の `spin()` が終了した後、再度 `spin()` を呼び出せます。クラスの内部レイアウトが変わったため、更新時はアプリとライブラリを一緒に再ビルドしてください。

`all` のグラフ問い合わせ（`count_publishers`、`count_subscribers`、`get_topic_names_and_types`、`get_node_names`）は、Zenoh では ROS 2 のグラフ、Native では同じ IPC ディレクトリの LWRCL ノード、DDS 系・vsomeip・Adaptive AUTOSAR では同じバックエンド・ドメイン・探索ディレクトリの LWRCL ノードを対象にします。詳しくは [docs/api_specification.md](docs/api_specification.md#49-executors) を参照してください。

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

[![FastDDS CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-fastdds.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-fastdds.yml)
[![Native CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-native.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-native.yml)
[![CycloneDDS CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-cyclonedds.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-cyclonedds.yml)
[![Zenoh CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-zenoh.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-zenoh.yml)
[![vsomeip CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-vsomeip.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-vsomeip.yml)
[![macOS CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-macos.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-macos.yml)
[![Adaptive AUTOSAR CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-adaptive-autosar.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-adaptive-autosar.yml)

型のインストール後、使用するバックエンドに合わせて次のいずれかを実行すると、全 5 段階の公開 API と `--src` の出力を確認できます。RTI DDS では先に SDK の環境スクリプトを読み込んでください。

```bash
./test/check_profiles.sh fastdds
./test/check_profiles.sh rtidds
```

RTI Connext DDS 7.7.0 では全 5 段階が通りました。検証に使った評価ライセンスは DataReader と DataWriter が各 12 個までです。リモートパラメータサービスとイベントは個別に動作しましたが、同時に使う `ServicesAndEvents` はこの上限を超えて失敗しました。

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

| 項目 | Native | FastDDS | CycloneDDS | RTI Connext DDS | Zenoh | vsomeip | Adaptive AUTOSAR |
|---|---|---|---|---|---|---|---|
| 通信モデル | 同一ホスト | DDS/RTPS | DDS/RTPS | DDS/RTPS | Zenoh pub/sub・query | SOME/IP event / method | `ara::com` service / event |
| 使用する API | Linux UDS / SHM | eProsima Fast DDS | OMG DDS C++（`dds::`） | RTI Modern C++ | `zenoh-cpp` | COVESA `vsomeip` | `ara::com` proxy / skeleton |
| Topic の実装 | トピック名と型 | DDS Topic | DDS Topic | DDS Topic | キー式 `<domain>/<topic>/<type>/<hash>` | トピック名から求めた service ID と event | 生成した service instance と event |
| Service の実装 | 要求・応答用トピック | request / response 用 Topic | request / response 用 Topic | request / response 用 Topic | Zenoh queryable | SOME/IP method | 生成した event を request / response に使用 |
| Discovery | IPCディレクトリ | DDS | DDS | DDS | Zenoh（scouting / ルーター）と liveliness | SOME/IP-SD | `ara::com`（binding による） |

### 型生成とシリアライズ

| バックエンド | 型生成 | シリアライズ |
|---|---|---|
| Native | `idlc -l cxx` | 単体CDR、対応する固定長型は共有メモリ上で直接参照 |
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

### Fast DDS サービス更新時の注意

Fast DDS ではサーバーを先に更新してください。クライアントは送信元の GUID とシーケンス番号で応答を照合するため、複数のクライアントで同じサービスを使えます。遅延応答の順序も問いません。旧サーバーからの識別情報のない応答は破棄されます。タイムアウト後に `client->prune_pending_requests()` を呼ぶと、そのクライアントの未完了の要求が**すべて**解放されます。

### シリアライズ済みバッファの扱い

`SerializedMessage` の内部レイアウトが変わりました。更新時にはライブラリと利用側のアプリを一緒に再ビルドしてください。

- `get_rcl_serialized_message()` で取得した参照から変更できるのは、バッファ内のデータと容量内の `buffer_length` です。容量の変更には `reserve()` を使います。
- `set_buffer()` で外部のメモリを借用する場合、利用中は元のメモリを解放しないでください。別のメッセージに所有権を渡すには `release_rcl_serialized_message()` を使います。借用中のデータはこのときコピーされます。

### QoS の反映範囲

| QoS | Native | FastDDS | CycloneDDS / RTI | Zenoh | vsomeip | Adaptive AUTOSAR |
|---|---|---|---|---|---|---|
| History / depth | 受信キューに反映 | ✅ | ✅ | ✅ | 受信バッファの上限として使用 | 受信バッファに反映（通信は binding による） |
| Reliability | Best effort | ✅ | ✅ | ✅（輻輳時にブロックするか破棄するか） | 反映しない | binding / 配備設定による |
| Durability | Volatile | ✅ | ✅ | ✅（`TRANSIENT_LOCAL` は advanced publisher のキャッシュ） | 反映しない | binding / 配備設定による |
| Deadline / Lifespan / Liveliness | 未対応 | ✅ | ✅ | API で値を保持するのみ | API で値を保持するのみ | 配備設定による |

`SystemDefaultsQoS().depth()` は RMW の既定値を表す 0 を返します。LWRCL の通信側では `KEEP_LAST` の深さ 0 を 10 件として扱います。`KEEP_ALL` と `TRANSIENT_LOCAL` を併用した場合、プロセス内通信と Zenoh の advanced publisher は後から参加する購読者向けに直近 100 件まで保持します。

FastDDS と CycloneDDS では、有限の Deadline、Liveliness Lease、送信側の Lifespan は秒部が 0〜2,147,483,647、ナノ秒部が 0〜999,999,999 の範囲に限られます。範囲外の値で通信オブジェクトを作成すると `std::invalid_argument` が発生します。

### Loaned Message とゼロコピー

`borrow_loaned_message()` と `take_loaned_message()` は全バックエンドにあります。ただし `can_loan_messages()` は API が使えることを示すだけで、通信全体がゼロコピーになることは保証しません。

| バックエンド | 送信側 | 受信側 | 条件 |
|---|---|---|---|
| Native | 対応する型を共有メモリに直接構築 | 読み取り専用の参照を共有 | 自己完結した固定長IDL型、同一ABI、SHM経路 |
| FastDDS | `DataWriter::loan_sample()`（失敗時はヒープ） | DataReader の loan | Fast DDS の transport・メモリ設定・型による |
| CycloneDDS | writer loan（失敗時はヒープ） | `dds::sub::LoanedSamples<T>` | 共有メモリでのゼロコピーには iceoryx と固定長の型が必要 |
| RTI Connext DDS | 固定長の型は `DataWriter::get_loan()`（失敗時はヒープ） | `LoanedSamples<T>` | 固定長の型は `SHMEM_REF` として生成。`string` / `sequence` を含む型は通常の転送 |
| Zenoh | 通常送信はサイズと接続先に応じて共有メモリかヒープへ直接シリアライズ。対応する固定長の型は共有メモリの明示的な貸出も可能 | 整列した連続領域は直接読み取り、分割・非整列データは組み直してデシリアライズ。`const rclcpp::MessageInfo &` を受け取るコールバックでは、同じホストのピアが共有メモリで送ったサンプルの `delivery_path` が `lwrcl::DeliveryPath::SharedMemory` になる | zenoh-c を `shared-memory` 付きでビルドしたとき（`install_zenoh.sh` の既定）。lwrcl の既定セッション設定では、ロック可能メモリが無制限（`ulimit -l`、`docker run --ulimit memlock=-1`）のときだけ共有メモリを有効にする。制限があると Zenoh は相手の領域をロックできず、そのサンプルを捨てるため。通信路上は CDR のままなので rmw_zenoh_cpp と相互接続できる。シリアライズのコピーは 1 回残る |
| vsomeip | CDR にシリアライズして送信 | 受信データを中間コピーなしで参照してデシリアライズ | API 互換のみ。vsomeip に共有メモリ転送がないため `can_loan_messages()` は `false` |
| Adaptive AUTOSAR | binding が対応していれば `Allocate()`、無ければヒープ | `ara::com::SamplePtr<T>` | binding による |

RTI の共有メモリ転送とゼロコピーは別物です。可変長の型でも共有メモリで送れますが、シリアライズとコピーが入ります。ROS 2 と同じ `std::string` / `std::vector` の API を保つため、FlatData 型への置き換えは行っていません。

---

## バックエンド別の設定

### 実行時の設定ファイル

| バックエンド | 主な設定 |
|---|---|
| Native | 既定は自動選択。IPCディレクトリは `LWRCL_IPC_DIR`、トピック別の設定は [`LWRCL_NATIVE_CONFIG`](docs/common_core_ja.md) で指定します。 |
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

- 通常の送信で CDR が 4 KiB 未満なら共有メモリを自動確保しません。4 KiB 以上の可変長データでは、接続先がすべて共有メモリ非対応と確認できたときにヒープを使います。接続情報の再確認は各 Publisher で最短250 ms間隔です。接続情報が得られない場合は従来どおり共有メモリ確保を試みます。
- 64 KiB〜1 MiB のヒープ送信では、Publisher ごとに同じサイズのバッファを1個まで保持できます。最後の参照が解放されてから再利用し、書き込み前に全領域をゼロ初期化します。公開ヘッダーの変更後は利用側も再ビルドしてください。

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

[最終結果と前回比](benchmarks/latency/results/final-2026-12-31/README.md) · [通常通信の集計と試行範囲](benchmarks/latency/results/final-2026-12-31/summary.md) · [固定長](benchmarks/latency/results/final-2026-12-31/fixed.md) · [生データ](benchmarks/latency/results/final-2026-12-31/delivery.csv) · [再現手順](benchmarks/latency/README.md#optimized-matrix)

### ROS 2 Jazzy と LWRCL の実測比較

同じ条件の ROS 2 と LWRCL を隣り合う列に並べ、低い方を太字で示します。Intel Core i7-14700K の論理CPU 0–15で各条件5回、1秒ウォームアップ後4秒間測定しました。各試行の統計量の中央値です。通常通信は publish 直前から受信コールバック開始まで。送受信者各1、Best Effort、深さ10で、64バイトの String を1 kHz、640×480 mono8 Image を30 Hzで送信しました。IPC は同じPCの別プロセス間通信です。

CPU と PSS はアプリ合計です。[Zenoh ルーターと RouDi の負荷](benchmarks/latency/results/final-2026-12-31/summary.md#external-processes)は別集計です。Cyclone DDS のバージョンは LWRCL 側が11.1.0、ROS 2 側が0.10.5、Fast DDS はそれぞれ3.6.3と2.14.8です。

Zenoh の画像 IPC ではPSS が42.45 MiBから15.99 MiBに、p50 が1,318 µsから1,155 µsに低下し、p99 は2,152 µsから2,282 µsに増えました。送信バッファの再利用により本体は12,368バイト増えました。直前は3回、今回は5回の中央値です。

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

### 依存関係とファイルサイズ

strip 後の本体を比較しました。[依存ライブラリ込みの集計](benchmarks/latency/results/final-2026-12-31/summary.md#observed-files)も参照してください。

| 方式 | LWRCL KiB | ROS 2 KiB | ROS 2 比 |
|---|---:|---:|---:|
| Cyclone DDS | 1,266.1 | 2,595.7 | 48.78% |
| Fast DDS | 549.0 | 2,595.7 | 21.15% |
| Zenoh | 642.3 | 2,595.7 | 24.74% |

### 対応する ROS 2 試験がない構成

Native と AUTOSAR は絶対値のみです。AUTOSAR は iceoryx とマニフェストの設定を使用します。Fixed と Loan は画像メモリの確保・貸出と書き込みも含む別試験です。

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

### 送受信の内訳

| 構成 | 予定 | 受信 | 送信見送り | 欠落 | 遅着 |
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

[修正案の比較](benchmarks/latency/results/final-2026-12-31/README.md) · [最適化前の5回測定](benchmarks/latency/results/same-host/summary.md)

### ビルド時間とコード量

ランタイム本体だけを Release、ALL、LWRCL_COMPACT_RELEASE=ON、並列数2で各3回クリーンビルドしました。CMake 構成、IDL 生成、依存ライブラリとアプリのビルドは含みません。LTO のリンクは含みます。[測定CSV](benchmarks/latency/results/final-2026-12-31/build.csv)

| 構成 | 中央値（秒） | 範囲（秒） |
|---|---:|---:|
| Native | 5.48 | 5.46–5.88 |
| Cyclone DDS | 9.20 | 9.14–9.63 |
| Fast DDS | 6.19 | 5.91–6.25 |
| Zenoh | 7.01 | 6.84–7.07 |
| Adaptive AUTOSAR | 10.72 | 10.57–10.80 |

共通部分は22,124行です。C/C++ のソース、ヘッダー、.inc ファイルで、コメントと空行を含む物理行数を数えました。

| 方式 | 固有の行数 | 共通部分を含む行数 |
|---|---:|---:|
| Native | 712 | 22,836 |
| Cyclone DDS | 2,325 | 24,449 |
| Fast DDS | 4,035 | 26,159 |
| Zenoh | 5,364 | 27,488 |
| Adaptive AUTOSAR | 2,364 | 24,488 |
| RTI Connext DDS | 2,103 | 24,227 |
| vsomeip | 2,161 | 24,285 |

---

## リポジトリ構成

```
lwrcl/
├── lwrcl/                       # ライブラリ本体
│   ├── common/                  # 全バックエンド共通（Clock、Timer、QoS、Parameter、rclcpp 互換ヘッダ）
│   ├── native/ fastdds/ cyclonedds/ rtidds/ zenoh/ zenoh-pico/ vsomeip/ adaptive-autosar/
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
