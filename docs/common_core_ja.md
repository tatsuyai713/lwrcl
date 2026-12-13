# 共通コアとNative IPC

Linuxで `native` を指定すると、送受信、Service/Client、シミュレーション時刻の `/clock` 購読をすべてNativeで処理します。DDS参加者は作成しません。購読者がいない場合、設定が不正な場合、IPCが失敗した場合も他の通信方式に切り替えません。通常の `rclcpp` コードに通信経路の判定を書く必要はありません。

## サンプルを実行する

ビルドホストにはC++17、CMake、Python 3、yaml-cppの開発パッケージ、C++用プラグイン付きの `idlc` が必要です。`idlc` はIDLからの型生成にだけ使います。既定の場所は `/opt/cyclonedds/bin/idlc` です。既存の生成ツールがあれば `IDLC_PREFIX` を指定できます。`build_libraries.sh native` は単体のCDRシリアライザーをビルドします。

```sh
# idlcが未導入の場合のみ
./scripts/install_cyclonedds.sh --disable-shm --skip-iceoryx

export LWRCL_PREFIX="$HOME/.local/lwrcl-native"
./build_all.sh native install
export LD_LIBRARY_PATH="$LWRCL_PREFIX/lib"
apps/install-native/bin/example_class_sub
# 同じ環境の別端末で実行
apps/install-native/bin/example_class_pub
```

標準のインストール先は `/opt/native-libs` です。実行環境にはアプリ、`liblwrcl_native.so`、Native用に生成したメッセージライブラリ、yaml-cppとシステムの依存ライブラリを配置します。DDS用の同名メッセージライブラリを混ぜないでください。Native専用のヘッダーとライブラリを使い、アプリだけ再ビルドする場合は `./build_apps.sh native` を実行します。

```cmake
set(native_prefix "/opt/native-libs")
target_include_directories(my_app BEFORE PRIVATE "${native_prefix}/include")
target_link_directories(my_app PRIVATE "${native_prefix}/lib")
target_compile_definitions(my_app PRIVATE LWRCL_NATIVE_IPC=1)
target_link_libraries(my_app PRIVATE lwrcl_native std_msgs builtin_interfaces lwrcl_cdr yaml-cpp)
```

## どこで通信経路が決まるか

同じプロセス、ドメイン、共有Contextの購読者には、直接メッセージ参照を渡します。それ以外の同一マシン上の購読者に送信するときは、[select_route](../lwrcl/common/include/transport/routing.hpp) がメッセージごとに判定します。[Domain::send](../lwrcl/common/include/transport/uds.hpp) が送信を担当します。

| 条件 | 自動選択時の経路 |
| --- | --- |
| 同じContext内 | 参照共有 |
| 共有可能なFDがある | UDSでFDを渡す |
| ペイロードが4,096バイト以下かつ全体が32 KiB以下 | UDSのデータグラムに同梱 |
| それ以外 | 読み取り専用のmemfdに格納し、UDSでFDを渡す |

大きさはシリアライズ後のペイロードを基準にします。SHMでも制御情報とFDはUDSで送ります。複数の購読者へ同じFDを渡せます。送信相手が同じContext内にしかいない場合はIPC用のシリアライズを省略します。

UDSで受け取ったIDLメッセージは受信バッファ上のCDRから直接復元します。トピック名などの長さによってCDRの開始位置が境界に揃わない場合だけ、同じバッファ内で位置を揃えます。コールバックに渡したメッセージは次の受信後も保持できます。

受信経路は必要に応じてコールバックの第2引数 `const rclcpp::MessageInfo &info` の `delivery_path` から確認できます。送信時刻、受信キュー投入時刻、Publisherごとの連番も取得できます。

同じContextで購読者が1つの場合、Publisherがその購読者を弱参照で保持し、購読者の追加時に一覧を更新します。キューの先頭1件はSubscription内に保持し、2件目から追加の領域を確保します。連続送信の通知はまとめますが、コールバックはExecutorのスレッドで1件ずつ実行します。キューの上限はQoSの履歴と深さで決まります。

プロセス間通信では、Publisherは購読者がいない場合も含めて宛先一覧を保持します。送信前にLinuxのinotifyでIPCディレクトリの変更を確認し、変更があれば一覧を更新します。複数のPublisherで変更通知を共有し、それぞれの一覧を無効化します。監視できない場合や通知の欠落を検出した場合は、送信ごとにディレクトリを走査します。通信経路は変わりません。購読者数の明示的な問い合わせでは、ソケットの生存を確認します。

## デプロイ時に固定する場合

通常は設定不要です。必要な場合だけ次の内容をファイルに保存し、両側で `export LWRCL_NATIVE_CONFIG=/path/to/config.yaml` を設定してから起動します。

```yaml
lwrcl:
  ipc_directory: /tmp/camera-demo
  topics:
    /camera/image:
      transport: shm
    /status:
      transport: uds
    /internal:
      transport: inprocess
    /sensor:
      transport: auto
```

- `uds` はヘッダー込みで32 KiBを超えると例外になります。`shm` 固定で空のペイロードを指定すると例外になります。`inprocess` はプロセス外に公開しません。
- 設定ファイルがなければ `LWRCL_IPC_DIR`、未指定なら `/tmp/lwrcl-<UID>` を使用します。rclcppモードはディレクトリ名末尾に `-<ドメインID>` を付けます。トピックは名前空間を解決した絶対名で指定します。
- 同じユーザー、同じ型定義、同じビルドとABIを使う信頼済みプロセス向けです。短い絶対パスの専用ディレクトリを使ってください。所有者以外に権限があるディレクトリは拒否します。設定はContext作成時に読み込みます。

## 画像のIDL型を選ぶ

固定解像度では `fixedsized_msgs` の固定長型を使います。例えば [FixedImageVgaMono8.idl](../data_types/src/ros-data-types-cyclonedds/src/fixedsized_msgs/msg/FixedImageVgaMono8.idl) は307,200バイトの画素配列を持ちます。送受信で同じ型を選びます。通常の `sensor_msgs::msg::Image` も使用できますが、固定長型とは異なるトピック型です。

```cpp
#include <algorithm>
#include "rclcpp/rclcpp.hpp"
#include "fixedsized_msgs/msg/fixed_image_vga_mono8.hpp"

using Image = fixedsized_msgs::msg::FixedImageVgaMono8;

void send_frame(const rclcpp::Publisher<Image>::SharedPtr &pub)
{
  auto frame = pub->borrow_loaned_message();
  auto &msg = frame.get();
  msg.width = msg.step = 640;
  msg.height = 480;
  msg.encoding.size = 5;
  std::copy_n("mono8", 5, msg.encoding.data.begin());
  // カメラから msg.data に書き込む
  pub->publish(std::move(frame));
}
```

Publisherは初期化時に `node->create_publisher<Image>("/camera/image", rclcpp::SensorDataQoS())` で作成して保持します。通常の `publish(msg)` も使用できます。

- Native用のIDL生成型が自己完結・固定長で、C++のレイアウト条件も満たす場合、貸し出し時にmemfd上に直接構築できます。送信時に書き込みを禁止し、受信側で読み取り専用にマップします。発行後に貸し出し中の参照を使ってはいけません。
- 受信側は `Image::ConstSharedPtr` または `const Image &` で参照を共有できます。変更可能なコールバックや書き込み可能な受信ローンには個別のコピーを渡します。共有ポインターで送信した後は別の参照からも変更しないでください。
- 大きな固定長IDLの通常発行でも、SHM経路では送信側でmemfdに1回コピーし、受信側は貸し出しと同じ形式を参照できます。対象は上記の型条件に加え、オブジェクトが4,096バイトを超え、単純コピー構築が可能で、コンパイラが `__builtin_clear_padding` を提供する場合です。`std::unique_ptr` の所有権を渡す `publish(std::move(msg))` はパディングを消去したデータを直接memfdへ書き込みます。共有ポインターで渡された場合はmemfd側のコピーだけを処理し、呼び出し元のメッセージを変更しません。その他の通常発行ではCDRを使います。
- 可変長のImageではSHMにCDRを直接書き込み、受信時は封印されたマッピングから直接デシリアライズします。送受信の中間バッファは不要ですが、IDLの可変長配列とCDRの間のコピーは残ります。
- 固定長マッピングには、送受信側で同じIDL定義と互換性のあるC++ ABIが必要です。ライブラリとアプリは同じバージョンのヘッダーでビルドしてください。
- 同一プロセス内で固定数のオブジェクトを再利用する場合は `memory/message_pool.hpp` の `MessagePool<T>` を使用できます。最後の参照が外れるとスロットを返却します。内容は再初期化されません。プロセス間のmemfdは個別に封印し、最後の参照がなくなるとOSが解放します。受信時の解放処理がコールバック開始を遅らせないように、Executorは1回の処理につき最後の共有メモリ領域をコールバック終了まで保持します。

## 実装の範囲

各バックエンドはPub/Sub、Service/Client、Timerの登録処理とExecutorのスナップショット処理を共有します。DDS系3実装ではポーリングWaitSetも共通です。ネイティブ通信はLinuxのepollとeventfdを使います。NativeのNodeは共通の時計、タイマー、パラメーター、Executorを使い、通信はNative専用です。

- `auto` は送信前に1回だけ経路を決めます。失敗時の再送先はありません。DDSや `fallback` の設定は拒否します。リモート購読者がいなければプロセス間送信を行いません。
- 購読側の `KEEP_LAST` は上限を超えると最古のメッセージを破棄し、`KEEP_ALL` は無制限です。ネイティブIPCは非ブロッキングのベストエフォートで、DDSの信頼性や永続性を提供しません。送信側の `dropped_packets()` と受信側の `rejected_packets()` を確認できます。
- RPCは1サービスにつき1サーバーで、サーバーとクライアントの両方をspinします。未完了リクエストはクライアントごとに最大32件です。タイムアウト後は `prune_pending_requests()` で全未完了リクエストを破棄できます。
- 低レベルの `transport/native.hpp` は標準の数値、文字列、バイト列、BufferHandleをDDSなしで扱えます。IDL生成型では `transport/idl.hpp` を追加します。LinuxのDMA-BUF読み取りとAndroidのAHardwareBuffer読み取り・ハンドル転送は独立したアダプターです。固定長IDLの画素配列を外部メモリに自動接続する機能はありません。

## テスト

```sh
cmake -S test -B /tmp/lwrcl-core -DLWRCL_CORE_ONLY=ON
cmake --build /tmp/lwrcl-core -j4
ctest --test-dir /tmp/lwrcl-core --output-on-failure
```

NativeのIDLテストと、既存のrclcppテストを実行するには、GoogleTestとstraceを導入して次を実行します。`check_native.sh` は実際の依存ライブラリとソケット種別も検査します。

```sh
NATIVE_TESTS=ON ./build_lwrcl.sh native install
ctest --test-dir lwrcl/build-native --output-on-failure
./benchmarks/latency/build_delivery.sh native
./benchmarks/latency/build_delivery.sh native --fixed-ipc
./test/check_native.sh "${LWRCL_PREFIX:-/opt/native-libs}"
```
