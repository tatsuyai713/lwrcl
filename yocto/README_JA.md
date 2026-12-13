# Yocto で lwrcl を使う（meta-lwrcl）

[English](README.md)

`meta-lwrcl` は、lwrcl と、lwrcl が使うミドルウェアをビルドする Yocto レイヤです。対応バックエンドは次の 4 つです。

| レシピ | バックエンド | インストール先 |
|---|---|---|
| `lwrcl-cyclonedds` | Cyclone DDS 11.1.0 + iceoryx 2.0.8（共有メモリによるゼロコピー） | `/opt/cyclonedds-libs` |
| `lwrcl-fastdds` | Fast DDS 3.6.3 | `/opt/fast-dds-libs` |
| `lwrcl-zenoh` | zenoh-c / zenoh-cpp 1.10.1 | `/opt/zenoh-libs`（zenoh 本体は `/opt/zenoh`） |
| `lwrcl-native-ipc` | Native IPC（UDS・共有メモリ） | `/opt/native-libs` |

ミドルウェアのバージョンは lwrcl のインストールスクリプト（`scripts/install_*.sh`）と同じです。Yocto のイメージでも、Linux・macOS・QNX と同じ構成で動きます。

## 対応する Yocto リリース

**Yocto 6.0（wrynose）** に対応しています（`LAYERSERIES_COMPAT = "wrynose"`）。必要なのは openembedded-core だけで（`LAYERDEPENDS = "core"`）、meta-openembedded は不要です。

ビルドと動作確認は、[pollen-robotics/microduck_yocto](https://github.com/pollen-robotics/microduck_yocto) と同じ openembedded-core・bitbake のコミットで行っています。

| リポジトリ | ブランチ | コミット |
|---|---|---|
| openembedded-core | wrynose | `ae5a301091f5b0574ea7444aab40b309b6d9f3f2` |
| bitbake | 2.18 | `6e260eb6ab1631607ea414d9ff8ede1155faa5d9` |

poky には wrynose ブランチが無いため、openembedded-core と bitbake を別々に取得します。

## kas ですぐに試す

```bash
pip install kas
kas build yocto/kas/lwrcl-qemuarm64.yml
```

`qemuarm64`・`nodistro` 向けに、4 つの lwrcl レシピをビルドします。

## 既存のビルド環境に追加する

```bash
bitbake-layers add-layer /path/to/lwrcl/yocto/meta-lwrcl
```

そのうえで、イメージにパッケージを追加します。たとえば `local.conf` に次のように書きます。

```
IMAGE_INSTALL:append = " lwrcl-cyclonedds iceoryx-roudi"
```

lwrcl のレシピは、レイヤが置かれている lwrcl のチェックアウト（`yocto/meta-lwrcl` から見たリポジトリのルート）を `externalsrc` でビルドします。別のチェックアウトをビルドするときは `LWRCL_SRC_DIR` を設定してください。

## レシピ一覧

| レシピ | ビルドするもの |
|---|---|
| `lwrcl-cyclonedds`、`lwrcl-fastdds`、`lwrcl-zenoh` | `libraries/`（yaml-cpp、tf2 など）、`data_types/`（ROS のメッセージ型）、`lwrcl/` の 3 段階。`build_all.sh` と同じ手順です |
| `lwrcl-native-ipc` | yaml-cpp、IDL 生成型、単体 CDR、`liblwrcl_native.so`。アプリは Native 配下のメッセージライブラリと `-llwrcl_native` をリンクします。 |
| `cyclonedds`、`cyclonedds-cxx` | Cyclone DDS の C と C++。ターゲット向けには iceoryx の PSMX プラグイン（`psmx_iox`）も入ります。native 版は `idlc` と C++ の生成器を提供します |
| `iceoryx`、`cpptoml` | iceoryx 2.0.8。`iceoryx-roudi` パッケージに `iox-roudi` と、その systemd ユニット・SysV init スクリプトが入ります |
| `fastdds`、`fastcdr`、`foonathan-memory`、`fastdds-tinyxml2` | Fast DDS 3.6.3 と、インストールスクリプトが使う依存ライブラリ |
| `fastddsgen-native`、`temurin-jdk-bin-native` | fastddsgen 4.3.1（Gradle を使わず `javac` でビルド）と、それをビルドホストで動かす JDK |
| `zenoh-c`、`zenoh-cpp`、`lwrcl-cdr` | zenoh-c・zenoh-cpp 1.10.1 と、zenoh のメッセージのシリアライズに使う単独の CDR ライブラリ |

`do_fetch` 以外ではダウンロードしません。zenoh-c の crate は `zenoh-c-crates.inc` に列挙し、cpptoml は専用のレシピにし、Fast DDS の同梱ライブラリは git のサブモジュールから取得します。

## Cyclone DDS の共有メモリ（iceoryx）

`lwrcl-cyclonedds` は、iceoryx の PSMX を有効にする `/opt/cyclonedds-libs/etc/cyclonedds-lwrcl.xml` をインストールします。lwrcl がこの設定を使うのは、RouDi が動いているときだけです。

- `iox-roudi` が動いているとき：publisher は共有メモリから loan し、`fixedsized_msgs` のような固定長の型はゼロコピーで届きます。
- `iox-roudi` が動いていないとき：lwrcl はメッセージを表示し、共有メモリを使わずに（ネットワーク経由で）Cyclone DDS を起動します。

`iceoryx-roudi` は、`DISTRO_FEATURES` に応じて systemd か SysV init で、起動時に `iox-roudi` を立ち上げます。これまでどおり `CYCLONEDDS_URI` で設定を上書きできます。

- RouDi は組み込みの設定で、`/dev/shm` に約 216MB を確保します。tmpfs の大きさは既定で RAM の半分なので、ターゲットには約 512MB 以上の RAM か、大きめの `/dev/shm` が必要です（qemuarm64 なら `runqemu ... qemuparams="-m 1024"`）。足りないと RouDi は `SIGBUS` で止まります。`/etc/iceoryx/roudi_config.toml` で小さいメモリプールも設定できます（`iceoryx-doc` パッケージの `roudi_config_example.toml` を参照）。
- `TRANSIENT_LOCAL` のトピック（`/tf_static` など）はネットワーク経由で送ります。iceoryx の PSMX は、後から参加した subscriber 向けの履歴を持たないためです。

## GHCR のビルド済みイメージ

qemuarm64 のビルド結果を GitHub Container Registry で公開しているので、自分でビルドしなくても使えます。

| イメージ | 中身 |
|---|---|
| `ghcr.io/tatsuyai713/lwrcl-yocto` | 実行用ルートファイルシステム（linux/arm64）。4 つのバックエンドと `iox-roudi` 入り |
| `ghcr.io/tatsuyai713/lwrcl-yocto-sdk` | SDK を `/opt/lwrcl-sdk` にインストールし、環境を読み込み済みの Ubuntu 24.04（linux/amd64、約 5GB） |

タグは `latest` と、ビルドしたコミットを表す `wrynose-<commit>` です。

```bash
# ターゲットのイメージを動かす（x86_64 のホストでは qemu-user の binfmt が必要。qemu-user-static パッケージなど）
docker run --rm -it --platform linux/arm64 --shm-size=512m ghcr.io/tatsuyai713/lwrcl-yocto

# SDK のイメージでクロスコンパイルする（コンパイルのコマンドは後述）
docker run --rm -it -v $PWD:/work ghcr.io/tatsuyai713/lwrcl-yocto-sdk
```

イメージは CI ではなく開発者のマシンでビルドしています。Yocto のビルドには、GitHub のホストランナーより多くのディスクと時間が必要なためです。新しくビルドしたら、ビルドディレクトリから両方を公開します。

```bash
TAG=wrynose-$(git -C <lwrcl> rev-parse --short HEAD)
zstd -dc tmp/deploy/images/qemuarm64/lwrcl-image-qemuarm64.rootfs.tar.zst \
  | docker import --platform linux/arm64 --change 'CMD ["/bin/sh"]' - ghcr.io/tatsuyai713/lwrcl-yocto:$TAG
```

SDK のイメージは、`tmp/deploy/sdk/` のインストーラーを `sdk.sh` という名前でコピーし、[docker/Dockerfile.sdk](docker/Dockerfile.sdk) でビルドします。

```bash
mkdir ctx && cp tmp/deploy/sdk/oecore-*-toolchain-*.sh ctx/sdk.sh
docker build -f <lwrcl>/yocto/docker/Dockerfile.sdk -t ghcr.io/tatsuyai713/lwrcl-yocto-sdk:$TAG ctx
```

どちらのイメージにも `latest` のタグも付け、`docker push` します。

## コンテナと開発環境

`lwrcl-image` は、4 つのバックエンドと `iox-roudi` を入れた小さなイメージです。

```bash
kas build yocto/kas/lwrcl-qemuarm64.yml    # または bitbake lwrcl-image
```

ディスクイメージに加えて、ルートファイルシステムを `tmp/deploy/images/<machine>/lwrcl-image-<machine>.rootfs.tar.zst`として出力します。docker や podman で、ターゲットのアーキテクチャのイメージとして取り込めます。

```bash
zstd -dc lwrcl-image-qemuarm64.rootfs.tar.zst | docker import --platform linux/arm64 - lwrcl:yocto
docker run --rm -it --platform linux/arm64 --shm-size=512m lwrcl:yocto /bin/sh
```

x86_64 のホストで動かすには、qemu-user の binfmt（`qemu-user-static`）が必要です。コンテナでは `iox-roudi` は自動では起動しません。共有メモリを使うときは、アプリケーションより先に起動してください。

ホストで lwrcl アプリケーションをビルドするには、SDK（クロスコンパイラ、CMake、Ninja、全バックエンドの lwrcl のヘッダとライブラリを含む sysroot）を作ります。インストーラは約 450MB、インストール後は約 3.5GB です。SDK の環境設定スクリプトが `CXX`・`CMAKE_TOOLCHAIN_FILE`・sysroot を設定します。CycloneDDS バックエンドの例です。

```bash
bitbake lwrcl-image -c populate_sdk
./tmp/deploy/sdk/oecore-*-toolchain-*.sh -d /opt/lwrcl-sdk -y
source /opt/lwrcl-sdk/environment-setup-*
P=$OECORE_TARGET_SYSROOT/opt/cyclonedds-libs
$CXX -std=c++17 main.cpp -I$P/include -I$OECORE_TARGET_SYSROOT/usr/include/ddscxx \
    -L$P/lib -llwrcl -lstd_msgs -lbuiltin_interfaces -lddscxx -lddsc \
    -Wl,-rpath-link,$P/lib -Wl,-rpath,/opt/cyclonedds-libs/lib -o app
```

Native IPC で String を使う場合は、同じ SDK 環境で次のようにビルドします。

```bash
P=$OECORE_TARGET_SYSROOT/opt/native-libs
$CXX -std=c++17 -pthread main.cpp -I$P/include -L$P/lib \
    -llwrcl_native -lstd_msgs -lbuiltin_interfaces -lyaml-cpp -llwrcl_cdr \
    -Wl,-rpath-link,$P/lib -Wl,-rpath,/opt/native-libs/lib -o app
```

別のビルドディレクトリや CI のコンテナでビルド結果を再利用するときは、`DL_DIR`（ソース、約 10GB）と `SSTATE_DIR`（ビルド結果、SDK を含めて約 7.5GB）を共有します。`tmp/`（20〜45GB）は不要で、BitBake が shared state から復元します。

## アプリケーションのビルド

ターゲット上では、ほかの Linux と同じく `/opt/<backend>-libs` にリンクします。レシピでビルドするときは、lwrcl のレシピに依存させ、sysroot のパスを使います。lwrcl は CMake のパッケージ設定をインストールしないので、インクルードとライブラリのディレクトリは自分で指定してください。

```
DEPENDS += "lwrcl-cyclonedds"
LWRCL = "${STAGING_DIR_HOST}/opt/cyclonedds-libs"
CXXFLAGS += "-I${LWRCL}/include -I${STAGING_INCDIR}/ddscxx"
LDFLAGS += "-L${LWRCL}/lib -Wl,-rpath-link,${LWRCL}/lib -Wl,-rpath,/opt/cyclonedds-libs/lib"
RDEPENDS:${PN} += "lwrcl-cyclonedds"
```

ライブラリには `/opt/<backend>-libs/lib` への RUNPATH が入っているので、ターゲットで `LD_LIBRARY_PATH` を設定する必要はありません。
