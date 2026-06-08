//! btleplug を用いた bCore との BLE 通信層。
//!
//! スキャンで bCore を見つけて接続し、プロトコル層が生成したバイト列を
//! 各キャラクタリスティックへ読み書きする。仕様で要求される「操作間 25ms 以上」
//! の間隔は [`Bcore`] 内で自動的に確保する。
//!
//! スキャンは**システム上の全 Bluetooth アダプタ**を対象に行う。アダプタが
//! 複数ある環境（内蔵 + USB ドングル等）でも、どれかで bCore が見つかれば
//! それを使う。個別アダプタが不調でスキャン開始に失敗しても、その 1 台だけ
//! スキップして処理を続ける。

use std::collections::{HashMap, HashSet};
use std::time::Duration;

use btleplug::api::{Central, Manager as _, Peripheral as _, ScanFilter, WriteType};
use btleplug::platform::{Adapter, Manager, Peripheral};
use tokio::sync::Mutex;
use tokio::time::Instant;
use uuid::Uuid;

use crate::error::{Error, Result};
use crate::protocol::{self, BurstCommand, Functions, MOTOR_CHANNELS, SERVO_CHANNELS};

/// 接続試行回数（BlueZ の一時的な `le-connection-abort-by-local` 対策）。
const CONNECT_RETRIES: u32 = 4;

/// Device Information Service（0x180A）から読み出したデバイス情報。
/// 該当キャラクタリスティックが無い項目は `None`。
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct DeviceInfo {
    /// Model Number（例: "bCore"）。
    pub model: Option<String>,
    /// Serial Number（12 桁シリアル ID）。
    pub serial: Option<String>,
    /// Firmware Revision（例: "F2.10"）。
    pub firmware: Option<String>,
    /// Hardware Revision（例: "H1.00"）。
    pub hardware: Option<String>,
    /// Manufacturer Name。
    pub manufacturer: Option<String>,
}

/// スキャンで発見された bCore デバイス（未接続）。
pub struct DiscoveredDevice {
    peripheral: Peripheral,
    /// アドバタイズ名（例: `bCore_0123456789AB`）。
    pub name: String,
    /// BLE アドレス（プラットフォーム依存の表現）。
    pub address: String,
    /// このデバイスを発見したアダプタの識別文字列（例: `hci1 (..)`）。
    pub adapter: String,
}

impl DiscoveredDevice {
    /// このデバイスへ接続し、操作可能な [`Bcore`] を返す。
    ///
    /// BlueZ では接続直後にスキャンと競合して `le-connection-abort-by-local` が
    /// 返ることがあるため、数回リトライする。
    pub async fn connect(self) -> Result<Bcore> {
        let p = self.peripheral;
        if !p.is_connected().await? {
            let mut last = None;
            for attempt in 0..CONNECT_RETRIES {
                match p.connect().await {
                    Ok(()) => {
                        last = None;
                        break;
                    }
                    Err(e) => {
                        // 一時的な中断はリトライ。最後の試行のエラーは伝播する。
                        last = Some(e);
                        if attempt + 1 < CONNECT_RETRIES {
                            tokio::time::sleep(Duration::from_millis(300)).await;
                        }
                    }
                }
            }
            if let Some(e) = last {
                return Err(e.into());
            }
        }
        p.discover_services().await?;
        let chars = p
            .characteristics()
            .into_iter()
            .map(|c| (c.uuid, c))
            .collect();
        Ok(Bcore {
            peripheral: p,
            name: self.name,
            chars,
            last_op: Mutex::new(None),
        })
    }
}

/// システム上の全 Bluetooth アダプタを返す。
pub async fn list_adapters() -> Result<Vec<Adapter>> {
    let manager = Manager::new().await?;
    Ok(manager.adapters().await?)
}

/// `timeout` の間、全アダプタを対象にスキャンし、見つかった bCore 一覧を返す。
///
/// デバイス名の接頭辞（[`protocol::DEVICE_NAME_PREFIX`]）でフィルタし、
/// アドレスで重複を除去する。スキャン開始に失敗したアダプタは無視する。
pub async fn scan(timeout: Duration) -> Result<Vec<DiscoveredDevice>> {
    let adapters = list_adapters().await?;
    if adapters.is_empty() {
        return Err(Error::NoAdapter);
    }

    // 全アダプタでスキャンを開始（失敗したものは黙ってスキップ）。
    let mut scanning = Vec::new();
    for adapter in &adapters {
        if adapter.start_scan(ScanFilter::default()).await.is_ok() {
            scanning.push(adapter);
        }
    }
    if scanning.is_empty() {
        return Err(Error::NoAdapter);
    }

    tokio::time::sleep(timeout).await;

    let mut found = Vec::new();
    let mut seen = HashSet::new();
    for adapter in scanning {
        let _ = adapter.stop_scan().await;
        let label = adapter
            .adapter_info()
            .await
            .unwrap_or_else(|_| "unknown".into());
        let peripherals = match adapter.peripherals().await {
            Ok(p) => p,
            Err(_) => continue,
        };
        for p in peripherals {
            let Ok(Some(props)) = p.properties().await else {
                continue;
            };
            let name = props.local_name.unwrap_or_default();
            if !name.starts_with(protocol::DEVICE_NAME_PREFIX) {
                continue;
            }
            let address = props.address.to_string();
            if seen.insert(address.clone()) {
                found.push(DiscoveredDevice {
                    name,
                    address,
                    adapter: label.clone(),
                    peripheral: p,
                });
            }
        }
    }
    Ok(found)
}

/// `timeout` 以内に最初に見つかった bCore に接続して返すヘルパー。
pub async fn connect_first(timeout: Duration) -> Result<Bcore> {
    scan(timeout)
        .await?
        .into_iter()
        .next()
        .ok_or(Error::DeviceNotFound)?
        .connect()
        .await
}

/// 名前に `needle` を含む bCore を探して接続する（例: シリアル末尾で指定）。
pub async fn connect_by_name(needle: &str, timeout: Duration) -> Result<Bcore> {
    scan(timeout)
        .await?
        .into_iter()
        .find(|d| d.name.contains(needle))
        .ok_or(Error::DeviceNotFound)?
        .connect()
        .await
}

/// BLE アドレスが一致する bCore を探して接続する（大文字小文字は無視）。
pub async fn connect_by_address(address: &str, timeout: Duration) -> Result<Bcore> {
    scan(timeout)
        .await?
        .into_iter()
        .find(|d| d.address.eq_ignore_ascii_case(address))
        .ok_or(Error::DeviceNotFound)?
        .connect()
        .await
}

/// 接続済みの bCore デバイス。
///
/// すべての書き込み／読み込みは内部で最小間隔（[`protocol::MIN_INTERVAL_MS`]）を
/// 空けてから実行される。
pub struct Bcore {
    peripheral: Peripheral,
    name: String,
    chars: HashMap<Uuid, btleplug::api::Characteristic>,
    /// 直近の操作時刻。間隔制御に使う（未操作なら `None`）。
    last_op: Mutex<Option<Instant>>,
}

impl Bcore {
    /// 接続先のデバイス名。
    pub fn name(&self) -> &str {
        &self.name
    }

    /// 接続状態を返す。
    pub async fn is_connected(&self) -> Result<bool> {
        Ok(self.peripheral.is_connected().await?)
    }

    /// Burst Command（一括設定）に対応しているか（FW F2.10 以降）。
    pub fn supports_burst(&self) -> bool {
        self.chars.contains_key(&protocol::CHR_BURST)
    }

    /// モーターを連続値で回す（`-1.0`=全力反転, `0.0`=停止, `+1.0`=全力正転）。
    pub async fn set_motor(&self, channel: u8, speed: f32) -> Result<()> {
        self.set_motor_raw(channel, protocol::motor_byte_from_f32(speed))
            .await
    }

    /// モーターを生のバイト値で回す（`0x80`=停止 / `0x81..=0xFF`正転 / `0x00..=0x7F`反転）。
    pub async fn set_motor_raw(&self, channel: u8, value: u8) -> Result<()> {
        let payload = protocol::encode_motor(channel, value)?;
        self.write_chr(protocol::CHR_MOTOR, &payload).await
    }

    /// サーボを連続値で動かす（`-1.0`..=`+1.0`、`0.0`=中央）。
    pub async fn set_servo(&self, channel: u8, position: f32) -> Result<()> {
        self.set_servo_raw(channel, protocol::servo_byte_from_f32(position))
            .await
    }

    /// サーボを生のバイト値で動かす（`0x00..=0xFF`）。
    pub async fn set_servo_raw(&self, channel: u8, position: u8) -> Result<()> {
        let payload = protocol::encode_servo(channel, position)?;
        self.write_chr(protocol::CHR_SERVO, &payload).await
    }

    /// ポート出力を bit マスクで設定する（bit0..=bit3 が各ポートに対応）。
    pub async fn set_port(&self, bitmask: u8) -> Result<()> {
        let payload = protocol::encode_port(bitmask);
        self.write_chr(protocol::CHR_PORT, &payload).await
    }

    /// 全モーター・ポート・サーボを 1 回の通信で設定する（FW F2.10 以降 / bCore4 対応）。
    ///
    /// Burst 非対応のデバイスでは [`Error::CharacteristicNotFound`] になる。
    /// 対応・非対応を気にせず使いたい場合は [`Bcore::apply`] を使う。
    pub async fn burst(&self, command: &BurstCommand) -> Result<()> {
        let payload = command.encode();
        self.write_chr(protocol::CHR_BURST, &payload).await
    }

    /// [`BurstCommand`] が表す状態をデバイスへ適用する。
    ///
    /// Burst 対応機なら 1 回の通信で送り、非対応機（旧 FW）なら各チャンネルへ
    /// 個別に書き込んで同じ状態を実現する。
    pub async fn apply(&self, command: &BurstCommand) -> Result<()> {
        if self.supports_burst() {
            return self.burst(command).await;
        }
        for (ch, &value) in command.motors.iter().enumerate() {
            self.set_motor_raw(ch as u8, value).await?;
        }
        self.set_port(command.port).await?;
        for (ch, &pos) in command.servos.iter().enumerate() {
            self.set_servo_raw(ch as u8, pos).await?;
        }
        Ok(())
    }

    /// 全モーター停止・全ポート Off・全サーボ中央へ戻す安全停止。
    pub async fn stop(&self) -> Result<()> {
        self.apply(&BurstCommand::default()).await
    }

    /// 電源電圧を取得する（単位 mV）。
    pub async fn battery_mv(&self) -> Result<u16> {
        let data = self.read_chr(protocol::CHR_BATTERY).await?;
        Ok(protocol::decode_battery_mv(&data)?)
    }

    /// モジュールがサポートする機能（有効チャンネルの bit マスク）を取得する。
    pub async fn functions(&self) -> Result<Functions> {
        let data = self.read_chr(protocol::CHR_FUNCTIONS).await?;
        Ok(protocol::decode_functions(&data)?)
    }

    /// Device Information Service（モデル/シリアル/FW・HW リビジョン/製造者）を読む。
    /// 存在しない項目は `None` になる。
    pub async fn device_info(&self) -> Result<DeviceInfo> {
        Ok(DeviceInfo {
            model: self.read_string_opt(protocol::CHR_MODEL_NUMBER).await?,
            serial: self.read_string_opt(protocol::CHR_SERIAL_NUMBER).await?,
            firmware: self.read_string_opt(protocol::CHR_FIRMWARE_REVISION).await?,
            hardware: self.read_string_opt(protocol::CHR_HARDWARE_REVISION).await?,
            manufacturer: self.read_string_opt(protocol::CHR_MANUFACTURER_NAME).await?,
        })
    }

    /// デバイスから切断する。
    pub async fn disconnect(&self) -> Result<()> {
        Ok(self.peripheral.disconnect().await?)
    }

    /// UUID からキャッシュ済みのキャラクタリスティックを取得する。
    fn characteristic(&self, uuid: Uuid) -> Result<&btleplug::api::Characteristic> {
        self.chars
            .get(&uuid)
            .ok_or(Error::CharacteristicNotFound(uuid))
    }

    /// 仕様で要求される最小間隔を確保する。
    async fn pace(&self) {
        let mut guard = self.last_op.lock().await;
        if let Some(prev) = *guard {
            let min = Duration::from_millis(protocol::MIN_INTERVAL_MS);
            let elapsed = prev.elapsed();
            if elapsed < min {
                tokio::time::sleep(min - elapsed).await;
            }
        }
        *guard = Some(Instant::now());
    }

    async fn write_chr(&self, uuid: Uuid, data: &[u8]) -> Result<()> {
        let chr = self.characteristic(uuid)?.clone();
        self.pace().await;
        self.peripheral
            .write(&chr, data, WriteType::WithoutResponse)
            .await?;
        Ok(())
    }

    async fn read_chr(&self, uuid: Uuid) -> Result<Vec<u8>> {
        let chr = self.characteristic(uuid)?.clone();
        self.pace().await;
        Ok(self.peripheral.read(&chr).await?)
    }

    /// 文字列キャラクタリスティックを読む。存在しなければ `None`。
    /// 末尾の NUL は除去し、UTF-8 として lossy 変換する。
    async fn read_string_opt(&self, uuid: Uuid) -> Result<Option<String>> {
        let Some(chr) = self.chars.get(&uuid).cloned() else {
            return Ok(None);
        };
        self.pace().await;
        let data = self.peripheral.read(&chr).await?;
        let s = String::from_utf8_lossy(&data)
            .trim_end_matches('\0')
            .to_string();
        Ok(Some(s))
    }
}

// 個別書き込みフォールバックがチャンネル数定数と矛盾しないことを保証する。
const _: () = assert!(MOTOR_CHANNELS == 2 && SERVO_CHANNELS == 4);
