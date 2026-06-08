//! bCore / bCore4 を BLE 経由で制御する Rust クライアントライブラリ。
//!
//! bCore は超小型の BLE ロボットコアデバイスで、最大 2 モーター・4 サーボ・
//! 4 ポート出力を備える。
//!
//! # 2 つの使い方
//!
//! - **ホスト（PC / Mac / Linux）**: `std` フィーチャ（デフォルト）で
//!   [`Bcore`] を使い、btleplug 経由でスキャン・接続・制御する。
//! - **組込み（RP2040/Pico 等の `no_std`）**: `default-features = false` で
//!   [`protocol`] モジュールだけを使い、UUID 定数とバイト列のエンコード/デコードを
//!   別の BLE スタック（trouble-host + cyw43 等）と組み合わせる。
//!
//! ```toml
//! # ホスト用（デフォルト）
//! bcore = "0.1"
//! # 組込み(no_std)用 — プロトコル層のみ
//! bcore = { version = "0.1", default-features = false }
//! ```
//!
//! 仕様: <https://github.com/ymmtynk/bCore/wiki/2.1._bCoreServiceCharacteristic>
//!
//! # 例（ホスト / `std`）
//! ```no_run
//! use std::time::Duration;
//!
//! #[tokio::main]
//! async fn main() -> bcore::Result<()> {
//!     // 全アダプタを 3 秒スキャンし、最初に見つかった bCore へ接続。
//!     let dev = bcore::connect_first(Duration::from_secs(3)).await?;
//!     println!("connected to {}", dev.name());
//!
//!     dev.set_motor(0, 0.5).await?; // モーター0 正転50%
//!     dev.set_servo(0, 0.0).await?; // サーボ0 中央
//!     println!("battery: {} mV", dev.battery_mv().await?);
//!
//!     dev.stop().await?;
//!     dev.disconnect().await?;
//!     Ok(())
//! }
//! ```

#![cfg_attr(not(feature = "std"), no_std)]

pub mod protocol;

/// GUI 共有のチャンネル状態モデル（`no_std`、追加依存なし）。
/// examples/gui の desktop(PC) / wio(Wio Terminal) 両 bin が状態モデルと操作ロジックを共有する層。
pub mod ui_model;

/// Wio Terminal(RTL8720DN) 向け eRPC BLE クライアント基盤（`no_std`、`wio` フィーチャ）。
#[cfg(feature = "wio")]
pub mod erpc;

#[cfg(feature = "std")]
mod device;
#[cfg(feature = "std")]
mod error;

#[cfg(feature = "std")]
pub use device::{
    connect_by_address, connect_by_name, connect_first, list_adapters, scan, Bcore, DeviceInfo,
    DiscoveredDevice,
};
#[cfg(feature = "std")]
pub use error::{Error, Result};

pub use protocol::{BurstCommand, Functions, ProtocolError};
