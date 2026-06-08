# Wio Terminal で bCore4 を制御する — Rust 製 BLE クライアント `bcore-rs`

超小型 BLE ロボットコア **bCore4**（最大 2 モーター・4 サーボ・4 ポート出力）を、**Wio Terminal から操作できる**ようにしました。あわせて、その土台となる Rust クライアントクレートと、PC デスクトップ用のコントローラアプリも用意しています。

この記事では、作った3つのもの——

1. **`bcore` クレート** … ホスト(PC) と組込み(MCU) の両方で使える Rust クライアントライブラリ
2. **PC デスクトップアプリ** … btleplug で bCore4 を制御する Slint GUI
3. **Wio Terminal ファーム** … Wio Terminal を BLE セントラルにして bCore4 を制御する組込みファーム

——を、構成と作り方の観点で紹介します。リポジトリは <https://github.com/task-jp/bcore-rs>（MIT、bCore は ymmtynk の製品で本クレートは非公式クライアントです）。

## 全体構成

bCore4 を「どこから制御するか」が2系統あり、共通の土台（`bcore` クレート）の上に PC アプリと Wio ファームが乗ります。

```
            bCore4 (BLE ペリフェラル)
                  ▲ BLE
        ┌─────────┴───────────┐
   PC (btleplug)        Wio Terminal (RTL8720DN)
   desktop アプリ        wio ファーム
        └──────── bcore クレート ────────┘
              (protocol / device / erpc)
```

## 1. 土台: `bcore` クレート

`bcore` はフィーチャフラグで3層に分かれており、用途に応じて必要な層だけを使います。

| 層 | フィーチャ | std | 役割 |
|---|---|---|---|
| `protocol` | 常時（`no_std`） | 不要 | UUID 定数とバイト列のエンコード/デコード。純粋関数のみ。 |
| `device` | `std`（デフォルト） | 必要 | btleplug 通信。スキャン・接続・read/write。 |
| `erpc` | `wio`（`no_std`） | 不要 | Wio Terminal(RTL8720DN) を BLE セントラルとして駆動する eRPC 基盤。 |

`protocol` 層は std にも BLE スタックにも依存しない純粋なバイト列処理なので、PC でも MCU でも同じものを使えます。たとえばモーターのバイト仕様は次の通りで、これを `protocol` 層が一手に引き受けます。

| 機能 | バイト仕様 |
|---|---|
| モーター | `0x80`=停止 / `0x81..=0xFF`=正転 / `0x00..=0x7F`=反転 |
| サーボ | `0x00..=0xFF`（中央 `0x80`） |
| ポート | bit0..=bit3 が各ポート On/Off |

PC から使う場合は `device` 層（`std`）が btleplug をラップします。

```rust
use std::time::Duration;

#[tokio::main]
async fn main() -> bcore::Result<()> {
    // 全 Bluetooth アダプタを 3 秒スキャンし、最初に見つかった bCore へ接続
    let dev = bcore::connect_first(Duration::from_secs(3)).await?;
    dev.set_motor(0, 0.5).await?;   // モーター0 正転50%
    dev.set_servo(0, 0.0).await?;   // サーボ0 中央
    println!("battery: {} mV", dev.battery_mv().await?);
    dev.disconnect().await?;
    Ok(())
}
```

`protocol` 層だけを `no_std` で取り出すこともできます。

```sh
cargo build --no-default-features --target thumbv6m-none-eabi
```

## 2. PC デスクトップアプリ

PC 版は `device` 層（btleplug）と Slint で作ったコントローラです。CONNECT / CONTROL / HELP の3画面で、スキャン→接続→モーター・サーボ・ポートの操作ができます。

```sh
cd examples/gui
cargo run --bin desktop
```

| 画面 | 内容 |
|---|---|
| CONNECT | 周囲の bCore をスキャンして一覧表示、選んで接続 |
| CONTROL | 各チャンネル（サーボ/LED/モーター）の値・ON/OFF を操作 |
| HELP | 操作ガイド |

BLE ワーカースレッド（tokio）と UI スレッド（Slint）を分け、UI→BLE はコマンドチャンネル、BLE→UI は `slint::invoke_from_event_loop` でプロパティ反映する構成です。

## 3. Wio Terminal から bCore4 を制御する

**Wio Terminal が BLE セントラルとなり、bCore4 を直接制御します。**

### なぜ eRPC なのか

Wio Terminal はマイコン **ATSAMD51**（Cortex-M4F）に加えて、無線モジュール **RTL8720DN**（Realtek、WiFi/BLE を担当）を積んでいます。BLE のスタックは RTL8720DN 側にあり、ATSAMD51 からは **UART(SERCOM0) 上の eRPC**（seeed-ambd-firmware のプロトコル）で RTL8720DN の BLE API を呼び出します。

```
ATSAMD51 (アプリ/UI)  ──UART(eRPC)──►  RTL8720DN (BLE スタック)  ──BLE──►  bCore4
```

`bcore` の `erpc` 層（`wio` フィーチャ・`no_std`）が、この eRPC のワイヤフォーマットを担当します。

| サブモジュール | 役割 |
|---|---|
| `transport` | フレーミング `[u16 size][u16 crc][body]`（CRC-16 多項式 0x1021 / seed 0xEF4A） |
| `codec` | eRPC basic codec のエンコード/デコード |
| `ble` | BLE セントラル呼び出し（init/scan/connect/GATT 書き込み）のエンコーダ |
| `server` | RTL からのコールバック（スキャン結果・通知）の解析 |

ワイヤフォーマットと変換ロジックはユニットテストでバイト単位に検証しているため、実機が無くてもプロトコル部分は `cargo test` で確認できます。

### 制御フロー

ファームは RTL8720DN をリセットしたあと、次の手順で bCore4 を制御します。

```
ble_init → ble_start → le_gap_init
   → le_scan_start で bCore を検出（広告の名前/サービスUUIDで判定）
   → le_connect → GATT discovery
   → attr_write でモーター/サーボ/ポートを書き込み
```

LCD には Slint の UI を software-renderer で描画し、Wio Terminal の物理ボタン（A/B/C + 5方向スイッチ）で PC 版と同じ画面・同じ操作を行います。

### ビルドと書き込み

ATSAMD51 は UF2 ブートローダ経由で焼きます。`thumbv7em-none-eabihf` へのクロスビルドと hf2 書き込みは Cargo エイリアスにまとめてあります。

```sh
cd examples/gui
cargo wio          # ビルド（thumbv7em-none-eabihf へクロスコンパイル）
cargo wio-flash    # リセット2回押しで UF2 起動 → hf2 で書き込み → 起動
```

## 4. PC 版と Wio 版で共有しているもの

PC アプリ（`desktop`）と Wio ファーム（`wio`）は、別プラットフォームでありながら **UI と操作ロジックを共有**しています。

- **UI**: `ui/app.slint` の1ファイル。host は既定レンダラ、MCU は software-renderer と、`build.rs` がビルド先ターゲットでコンパイル設定を切り替えます。
- **ロジック**: `bcore::ui_model`（`no_std`・追加依存ゼロ）。チャンネルの段階値・クランプ範囲・色・状態遷移を1か所に集約しています。slint にも std にも依存させないため、色は `(u8, u8, u8)`、値の整形は `core::fmt::Write` へ書く形にしています。

これにより、`desktop` と `wio` は「共有 UI ＋ 共有ロジック ＋ プラットフォーム固有の薄い殻」という3層になり、片方を直したらもう片方も直す、という二重メンテが不要になっています。

## まとめ

bCore4 を制御する手段として、

- **再利用可能な土台**として `bcore` クレート（`protocol` / `device` / `erpc` の3層）、
- **PC から**の制御に btleplug ベースのデスクトップアプリ、
- **Wio Terminal を BLE セントラルにして bCore4 を制御するファーム**（RTL8720DN を eRPC で駆動）、

を作りました。PC 版と Wio 版は UI とロジックを共有しているため、機能追加は両方に一度で反映されます。

ソースは <https://github.com/task-jp/bcore-rs> にあります（MIT）。
