# bcore-gui — bCore4 コントローラ GUI（PC / Wio Terminal 両対応）

`bcore` を使った Slint 製コントローラ GUI のサンプル。**同じ1つのアプリ**を 2 つの
プラットフォームでビルドできる:

- **desktop**（PC / host）… 既定 Slint バックエンド、キーボード操作、BLE は btleplug。
- **wio**（Wio Terminal / ATSAMD51 + RTL8720DN）… software-renderer で LCD 描画、物理
  ボタン操作、BLE は RTL8720DN を SERCOM0 UART 上の eRPC で BLE central として駆動。

UI(`ui/app.slint`) と操作ロジック(`bcore::ui_model`) は両者で共有し、プラットフォーム
固有部分（レンダラ・BLE スタック・並行モデル・入力）だけが `src/bin/{desktop,wio}.rs`
に分かれている。

> 組込み版は固定ターゲット `thumbv7em-none-eabihf` へのクロスコンパイルが必要なため、
> cargo の `--example` ターゲットにはできず、このディレクトリを独立クレートにしている。

## desktop（PC）

```sh
cd examples/gui
cargo run --bin desktop
```

X11/Wayland のウィンドウが開く。Linux では btleplug が BlueZ を DBus 経由で使うため
`libdbus-1-dev` が必要。BLE スキャンに権限が要る場合は `sudo` か
`cap_net_admin,cap_net_raw` を付与。

## wio（Wio Terminal）

```sh
cd examples/gui
cargo wio          # = build --release --bin wio --features embedded --target thumbv7em-none-eabihf
```

`cargo wio` / `cargo wio-flash` は `.cargo/config.toml` のエイリアス。

### 書き込み（UF2 ブートローダ / hf2）

Wio Terminal の SAMD51 は SWD が露出していないため、**UF2 ブートローダ**経由で焼く。

1. Wio のリセットボタンを**素早く2回押す**（UF2 ブートローダが起動）。
2. ブートローダ起動中に `cargo wio-flash`（ビルド → hf2 で書き込み → verify → 起動）。
   既存の elf を直接焼くなら `hf2 elf .target/thumbv7em-none-eabihf/release/wio`。

### ログの確認

書き込み後、Wio は USB-CDC として `/dev/ttyACM*` に現れる。

```sh
tio /dev/ttyACM3
# もしくは
stty -F /dev/ttyACM3 raw -echo; cat /dev/ttyACM3
```

### その他の組込み bin（bring-up 用）

`cargo build --bin <name> --features embedded --target thumbv7em-none-eabihf` で個別ビルド。

- `probe` … eRPC リンクのブリングアップ（`ble_init`/`ble_start`/`le_gap_init` 送信 →
  Reply を `bcore::erpc::server` で解析して USB-CDC にログ）。
- `uitest` … Slint UI 描画の単体テスト。
- `wifitest` … RTL8720DN との無線疎通テスト。

`TIMEOUT (no reply)` が出る場合は、UART 配線/ボーレート/RTL ファーム（eRPC server,
seeed-ambd-firmware）側の状態を疑う。

## Wio 版の進行状況

- **M1（済）**: eRPC リンクのブリングアップ（transport/codec/ble/server 層を実シリコンで検証）。
- M2: `le_scan_start` + コールバック受信。`T_LE_SCAN_INFO` の生バイトをダンプして構造体
  レイアウトを実測で確定し、bCore のアドレスを得る。
- M3: `le_connect` → discovery → `attr_write` で bCore を制御。
- M4: Slint GUI（`wio` bin）。
