//! クレート共通のエラー型。

use crate::protocol::ProtocolError;

/// bCore 操作中に発生しうるエラー。
#[derive(Debug, thiserror::Error)]
pub enum Error {
    /// BLE スタック（btleplug）由来のエラー。
    #[error("BLE error: {0}")]
    Ble(#[from] btleplug::Error),

    /// プロトコル（チャンネル範囲・応答長など）のエラー。
    #[error("protocol error: {0}")]
    Protocol(#[from] ProtocolError),

    /// 利用可能な Bluetooth アダプタが見つからない。
    #[error("no Bluetooth adapter found")]
    NoAdapter,

    /// 指定したキャラクタリスティックがデバイス上に存在しない。
    /// 古いファームウェアで未対応の機能を使おうとした場合などに発生する。
    #[error("characteristic {0} not found on device (firmware may not support it)")]
    CharacteristicNotFound(uuid::Uuid),

    /// 指定条件の bCore デバイスがスキャンで見つからなかった。
    #[error("bCore device not found")]
    DeviceNotFound,
}

/// このクレート共通の `Result`。
pub type Result<T> = std::result::Result<T, Error>;
