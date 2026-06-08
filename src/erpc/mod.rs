//! Wio Terminal の RTL8720DN を BLE **central** として駆動する eRPC クライアント
//! （`no_std`）。
//!
//! Wio Terminal では無線は RTL8720DN が担当し、ATSAMD51 とは UART 上の eRPC
//! （Seeed の seeed-ambd-firmware）で通信する。本モジュールはその eRPC の
//! ワイヤフォーマットを Rust で実装し、bCore4 をスキャン・接続・GATT 書き込み
//! するための土台を提供する。
//!
//! # 層
//! - [`transport`]: フレーミング（`[u16 size][u16 crc][body]`）と CRC-16(seed 0xEF4A)
//! - [`codec`]: eRPC basic codec（8byte ヘッダ + スカラ/binary）
//! - [`ble`]: BLE central 呼び出しの service/function ID とフレームエンコーダ（host→firmware）
//! - [`server`]: 受信フレームの分類（Reply / コールバック）とコールバック応答生成（firmware→host）
//!
//! # 物理層（実機配線）
//! - UART: SERCOM0, RX=pin84/PAD2, TX=pin85/PAD0, **614400 8N1**
//! - 起動時に `RTL8720D_CHIP_PU` を LOW(100ms)→HIGH(100ms) でリセット
//!
//! # central シーケンス
//! `ble_init`(2.1) → `ble_start`(2.2) → `le_gap_init`(5.1) → scan 設定 →
//! `le_scan_start`/`le_scan_timer_start`(8.3/8.4) → （scan 結果はコールバック 13.2）→
//! `le_connect`(9.12) → （接続はコールバック 13.1）→ `ble_client_init`(11.1)/
//! `ble_add_client`(11.2)/`client_init`(11.3) → discovery(11.4/11.8、結果は 13.3) →
//! `attr_write`(11.14, write_type=Command) で bCore へ書き込み。
//!
//! # 実機・外部 SDK が必要な残作業（本モジュールでは未実装）
//! 1. **物理 UART I/O**: embedded-hal の serial に [`transport::write_frame`]/
//!    [`transport::read_frame`] をつなぐ薄いドライバ。
//! 2. **コールバック本体の解釈**: scan 結果(`T_LE_SCAN_INFO`)・discovery 結果・
//!    通知は Realtek AmebaD BLE SDK の生 struct を memcpy したもので、正確な
//!    バイト配置は閉源 SDK ヘッダ依存。実機/SDK で確定が必要。
//!    （フレームの分類と応答までは [`server`] で実装済み。残るのは [`server::Incoming::Callback`]
//!    の `body` を struct へ読み解く部分。）
//!
//! 受信フレームの分類（Reply / コールバック振り分け）とコールバックへの応答生成は
//! [`server`] に実装済み（応答を返さないと firmware の呼び出し側スレッドがブロックする）。
//! [`transport`]/[`codec`]/[`ble`]/[`server`] はいずれも仕様が確定しており、ユニット
//! テストでワイヤバイトを検証済み（ホスト上、実機不要）。

pub mod ble;
pub mod codec;
pub mod server;
pub mod transport;
