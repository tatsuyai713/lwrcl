# QNX 8.0 のビルドと実行テスト

Linux で QNX SDP 8.0、Python 3、CMake、GNU make、readelf、QEMU x86_64、KVM が使えることを確認してください。
実行テストはローカルの QNX ゲストで行います。物理ディスク、外部 NIC、SSH 接続先は使用しません。
ゲスト内の RAM ディスクに書き込み可能な `/var` を作り、プロセス間通信には `lo0` を使います。

## 環境

リポジトリ直下で実行します。ルートディレクトリを変える場合は、依存ライブラリのインストール先も合わせてください。

```bash
source ~/qnx800/qnxsdp-env.sh
export QNX_ARCH=x86_64 BUILD_TYPE=Release BUILD_JOBS=6
export QNX_ROOT="$PWD/build-qnx/sys"
export TMPDIR="$PWD/build-qnx/scratch"
mkdir -p "$TMPDIR" "$QNX_ROOT"
export TMP="$TMPDIR" TEMP="$TMPDIR"
export IDLC_PREFIX=/opt/cyclonedds HOST_ICEORYX_PREFIX=/opt/iceoryx
export PATH="$IDLC_PREFIX/bin:/opt/fast-dds-gen/bin:$PATH"
```

| バックエンド | QNX_ROOT 内の依存ライブラリ | Linux 側の生成ツール |
|---|---|---|
| cyclonedds | cyclonedds、iceoryx | idlc、idlcxx |
| fastdds | fast-dds/x86_64/usr | fastddsgen、Java |
| vsomeip | vsomeip（CDR を含む）、third_party（Boost） | idlc、idlcxx |
| adaptive-autosar | autosar-ap/x86_64、cyclonedds、iceoryx、vsomeip | idlc、idlcxx、Adaptive AUTOSAR のコード生成ツール |

Cyclone DDS の依存ライブラリをビルドする例です。ホストに Cyclone DDS 11.1 と C++ 用 IDL プラグインを用意してください。

```bash
bash scripts/install_iceoryx_qnx.sh install --arch x86_64 --skip-system-deps \
  --prefix "$QNX_ROOT/iceoryx" --build-dir "$PWD/build-qnx/iceoryx" --jobs 6
bash scripts/install_cyclonedds_qnx.sh install --arch x86_64 --skip-system-deps \
  --prefix "$QNX_ROOT/cyclonedds" --build-dir "$PWD/build-qnx/cyclone" \
  --disable-shm --without-host-idlc --jobs 6
```

Fast DDS は `scripts/install_fast_dds_qnx.sh` に `--target-variant x86_64o` と
`--prefix "$QNX_ROOT/fast-dds"` を渡します。依存ライブラリのビルド用に新しい専用の
`--build-dir` を指定してください。インストーラーはそのディレクトリを初期化します。

vSomeIP 3.6.1 単体では Boost から LWRCL まで libc++ で揃えます。
Adaptive AUTOSAR の x86_64 ランタイムが libstdc++ で構築されている場合は、
その依存先と混ぜず、vSomeIP 単体用に別の `QNX_ROOT` を使用してください。
今回の環境では `$PWD/build-qnx/sys/vs-libc` を使いました。

## ビルドと確認

```bash
backend=cyclonedds
export QNX_APPS_INSTALL="$QNX_ROOT/$backend-apps"
for stage in libraries data_types lwrcl apps; do
  bash "build_${stage}_qnx.sh" "$backend" install || break
done
python3 qnx/check.py "$backend"
```

前回と異なるアーキテクチャや ABI に切り替えるときは各ステージの `clean` を先に実行してください。
QNX の通常のビルドは `aarch64le` が既定です。この QEMU テストは `x86_64` 専用です。

テストはグループごとに QNX を起動し、終了マーカー、所定の送受信ログ、コアダンプの有無を確認します。
失敗時は終了コード 1 を返します。`build-qnx/check/<backend>/` にグループ別のログと最後の起動イメージが残ります。
`python3 qnx/check.py "$backend" --group pubsub` で送受信だけを再確認できます。

- `discovery` は Fast DDS の domain_participant_counter で別プロセスの参加を確認します。
- `tf` は静的変換の送信後にリスナーを起動し、X 方向 1 m の変換を確認します。
- `pubsub`、`service`、`messages` は別プロセスでの送受信、サービス応答、独自メッセージを確認します。
- `executor` はタイマー、WaitSet、シミュレーション時刻、画像の送受信を確認します。
- `advanced` は各サンプルの起動を、`fastdds` は Fast DDS 専用サンプルの起動を確認します。
- `image` は vSomeIP 以外で画像の受信を確認します。共有メモリやゼロコピー経路の使用は判定しません。
  Fast DDS の画像テストではゲスト内の UDP 受信バッファを 4 MiB に設定し、`qemu/fastdds.xml` を読み込みます。

QNX ゲスト外の ROS 2 通信、実機のネットワーク、長時間運転は検証の範囲外です。

## 検証結果

QNX SDP 8.0 で Linux からクロスビルドし、QEMU / KVM の QNX 8.0.0 x86_64 ゲストで以下を確認しました。
同じソースを複数のバックエンドでビルドした場合は、それぞれ 1 本として数えています。

| バックエンド | サンプル | ツール | 成功グループ数 |
|---|---:|---:|---:|
| Cyclone DDS | 21 | 3 | 7 |
| Fast DDS | 25 | 4 | 9 |
| vSomeIP | 19 | 3 | 6 |
| Adaptive AUTOSAR | 21 | 3 | 7 |
| 合計 | 86 | 13 | 29 |

各バックエンドで `static_transform_publisher` の起動後に `tf2_echo` と `tf2_monitor` を起動し、
`map` から `base` への X 方向 1 m の変換を確認しました。vSomeIP は TCP でローカルルーティングを行い、
一番新しい値を field として保持します。Adaptive AUTOSAR は DDS バインディングで
`/tf_static` に Transient Local を適用しました。

Fast DDS の画像試験では、既定の UDP 受信バッファで受信できない場合がありました。
ゲストの受信バッファと DDS トランスポートを調整後、再試験 2 回でそれぞれ 640×480 の画像を 68 件受信しました。
この試験では貸し出しが使えず、通常のコピー経路で配送されました。
