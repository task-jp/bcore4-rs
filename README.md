# bcore-rs

bCore シリーズ（初代 / bCore2 / bCoreMX / bCore3 / bCore4）——超小型 BLE ロボットコアデバイス——を制御する Rust ライブラリ。crate 名は `bcore`。

最大 2 モーター・4 サーボ・4 ポート出力を、モーター `0x80`=停止などの仕様どおりに扱えます。プロトコル仕様: <https://github.com/ymmtynk/bCore/wiki/2.1._bCoreServiceCharacteristic>

## スクリーンショット

`examples/gui/` の bCore4 コントローラ GUI（PC・Wio Terminal 両対応の Slint アプリ。UI とロジックを共有）。PC 版は `cd examples/gui && cargo run --bin desktop` で起動。

| CONNECT | CONTROL | HELP |
|---|---|---|
| ![CONNECT 画面](docs/screenshot-connect.png) | ![CONTROL 画面](docs/screenshot-control.png) | ![HELP 画面](docs/screenshot-help.png) |

## 2 つの使い方

| 用途 | フィーチャ | 中身 |
|---|---|---|
| **ホスト** (PC/Mac/Linux) | `std`（デフォルト） | btleplug + tokio によるスキャン・接続・制御 |
| **組込み** (RP2040/Pico 等) | `default-features = false` | `protocol` モジュールのみ（`no_std`） |

```toml
# ホスト用
bcore = "0.1"
# 組込み(no_std)用 — プロトコル層のみ
bcore = { version = "0.1", default-features = false }
```

`no_std` ビルドは RP2040(`thumbv6m-none-eabi`)・RP2350(`riscv32imac-unknown-none-elf`) でクロスビルド確認済み。Pico W では `protocol` の UUID 定数・エンコード/デコードを、`trouble-host` + `cyw43` など別の BLE スタックと組み合わせて使います。

## 構成

| ファイル | 役割 | std |
|---|---|---|
| `src/protocol.rs` | UUID・バイト列のエンコード/デコード（純粋・`no_std`・テスト済み） | 不要 |
| `src/device.rs`   | btleplug 通信。全アダプタ横断スキャン、25ms 間隔自動確保 | 必要 |
| `src/error.rs`    | 共通エラー型 | 必要 |
| `examples/`       | `probe`(read-only確認) / `control`(動作) / `multi`(複数台) / `list_all`(全BLE列挙) / `find_bcore`(サービスUUID探索) / `gui/`(PC・Wio 両対応 GUI) | 必要 |

## 使い方（ホスト）

```rust
use std::time::Duration;

#[tokio::main]
async fn main() -> bcore::Result<()> {
    // 全アダプタを 3 秒スキャンして最初に見つかった bCore へ接続
    let dev = bcore::connect_first(Duration::from_secs(3)).await?;
    println!("connected to {}", dev.name());

    dev.set_motor(0, 0.5).await?;   // モーター0 正転50%
    dev.set_servo(0, 0.0).await?;   // サーボ0 中央
    dev.set_port(0x01).await?;      // ポート0 On
    println!("battery: {} mV", dev.battery_mv().await?);

    dev.stop().await?;              // 全停止
    dev.disconnect().await?;
    Ok(())
}
```

### デバイス/アダプタの選択（複数対応）

スキャンは**全 Bluetooth アダプタ**を対象に行い（内蔵 + USB ドングル等、不調なアダプタは自動スキップ）、見つかった **すべての bCore** を返します。各 `connect()` は独立した `Bcore` を返すので、**複数台を同時接続して並行制御**できます。

```rust
// 全アダプタから全 bCore を発見
for d in bcore::scan(Duration::from_secs(3)).await? {
    println!("{} [{}] via {}", d.name, d.address, d.adapter);
}

// 名前 / アドレスで特定の 1 台へ
let a = bcore::connect_by_name("0123456789AB", Duration::from_secs(3)).await?;
let b = bcore::connect_by_address("AA:BB:CC:DD:EE:FF", Duration::from_secs(3)).await?;

// 2 台を並行に動かす
tokio::try_join!(a.set_motor(0, 0.5), b.set_motor(0, -0.5))?;
```

複数台を読むデモは `cargo run --example multi`。

### 一括設定とフォールバック

```rust
use bcore::BurstCommand;

let cmd = BurstCommand {
    motors: [0x81, 0x7F],     // M0 微正転 / M1 微反転（raw 値）
    port: 0b0001,             // ポート0 On
    servos: [0x80; 4],        // 全サーボ中央
};
// apply: Burst 対応機(FW F2.10+/bCore4)は1通信、旧FWは個別書き込みに自動フォールバック
dev.apply(&cmd).await?;
```

## 値の対応

| 機能 | API | バイト仕様 |
|---|---|---|
| モーター | `set_motor(ch, -1.0..=1.0)` / `set_motor_raw(ch, u8)` | `0x80`=停止 / `0x81..=0xFF`=正転 / `0x00..=0x7F`=反転 |
| サーボ | `set_servo(ch, -1.0..=1.0)` / `set_servo_raw(ch, u8)` | `0x00..=0xFF`（中央 `0x80`、停止位置はサーボ依存） |
| ポート | `set_port(bitmask)` | bit0..=bit3 が各ポート On/Off |
| 一括 | `burst(&BurstCommand)` / `apply(&BurstCommand)` | 7byte `[m0,m1,port,s0,s1,s2,s3]` |
| バッテリ | `battery_mv()` | リトルエンディアン 2byte、単位 mV |
| 機能 | `functions()` | 有効チャンネルの bit マスク |
| デバイス情報 | `device_info()` | DIS(0x180A): モデル/シリアル/FW・HW リビジョン/製造者 |

## ビルド・テスト

```sh
cargo test                                                  # protocol ユニットテスト（HW不要）
cargo run --example probe                                   # 実機 bCore に接続して read-only 確認
cargo build --no-default-features --target thumbv6m-none-eabi   # RP2040 向け no_std ビルド
```

### Linux での注意

btleplug は BlueZ を DBus 経由で利用します。ビルドには `libdbus-1-dev` が必要。BLE スキャンには権限が要る場合があり、`sudo` 実行か `cap_net_admin,cap_net_raw` 付与で対応します。

## このプロジェクトについて

bCore シリーズ（[ymmtynk](https://github.com/ymmtynk/bCore) による製品）をホスト側から制御するための **非公式** Rust クライアントです。同一 GATT 仕様ファミリの初代 / bCore2 / bCoreMX / bCore3 / bCore4 を制御できます（bCore4 専用ではありません）。本家への貢献ではなく独立実装で、製品名・GATT 仕様は ymmtynk に帰属します（仕様出典は上記 wiki）。

## ライセンス

MIT License © 2026 Tasuku Suzuki 詳細は [LICENSE](LICENSE) を参照。
