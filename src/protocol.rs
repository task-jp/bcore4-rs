//! bCore BLE GATT プロトコル層（ハードウェア非依存・`no_std` 対応）。
//!
//! ここでは UUID 定数と、各キャラクタリスティックへ書き込む／から読み出す
//! バイト列のエンコード・デコードだけを扱う。BLE スタックにも `std` にも依存
//! しないため、ユニットテストで仕様適合を確認でき、かつ RP2040(Pico 等) の
//! `no_std` 環境で別の BLE スタック（trouble-host + cyw43 等）と組み合わせて
//! そのまま再利用できる。
//!
//! 浮動小数の丸めは `std` の `f32::round` ではなく `libm` を使うことで
//! `no_std` でも同一に動作する。
//!
//! 仕様の出典:
//! <https://github.com/ymmtynk/bCore/wiki/2.1._bCoreServiceCharacteristic>

use uuid::{uuid, Uuid};

/// BLE アドバタイズ上のデバイス名の接頭辞（例: `bCore_0123456789AB`）。
pub const DEVICE_NAME_PREFIX: &str = "bCore";

/// Device Information Service（標準 SIG, 0x180A）。
pub const DEVICE_INFO_SERVICE: Uuid = uuid!("0000180A-0000-1000-8000-00805F9B34FB");

/// Model Number String（"bCore"）。
pub const CHR_MODEL_NUMBER: Uuid = uuid!("00002A24-0000-1000-8000-00805F9B34FB");
/// Serial Number String（12 桁シリアル ID）。
pub const CHR_SERIAL_NUMBER: Uuid = uuid!("00002A25-0000-1000-8000-00805F9B34FB");
/// Firmware Revision String（"Fx.xx"）。
pub const CHR_FIRMWARE_REVISION: Uuid = uuid!("00002A26-0000-1000-8000-00805F9B34FB");
/// Hardware Revision String（"Hx.xx"）。
pub const CHR_HARDWARE_REVISION: Uuid = uuid!("00002A27-0000-1000-8000-00805F9B34FB");
/// Manufacturer Name String。
pub const CHR_MANUFACTURER_NAME: Uuid = uuid!("00002A29-0000-1000-8000-00805F9B34FB");

/// bCore 独自サービスの UUID。
pub const BCORE_SERVICE: Uuid = uuid!("389CAAF0-843F-4D3B-959D-C954CCE14655");

/// バッテリ電圧取得（read, 2byte, リトルエンディアン, 単位 mV）。
pub const CHR_BATTERY: Uuid = uuid!("389CAAF1-843F-4D3B-959D-C954CCE14655");

/// モーター PWM 設定（write without response, 2byte: `[ch, value]`）。
pub const CHR_MOTOR: Uuid = uuid!("389CAAF2-843F-4D3B-959D-C954CCE14655");

/// ポート出力 On/Off 設定（write without response, 1byte: bit マスク）。
pub const CHR_PORT: Uuid = uuid!("389CAAF3-843F-4D3B-959D-C954CCE14655");

/// サーボ位置設定（write without response, 2byte: `[ch, position]`）。
pub const CHR_SERVO: Uuid = uuid!("389CAAF4-843F-4D3B-959D-C954CCE14655");

/// 一括設定コマンド（write without response, 7byte）。FW F2.10 以降（bCore4 対応）。
pub const CHR_BURST: Uuid = uuid!("389CAAF5-843F-4D3B-959D-C954CCE14655");

/// 機能ビットマップ取得（read, 2byte）。
pub const CHR_FUNCTIONS: Uuid = uuid!("389CAAFF-843F-4D3B-959D-C954CCE14655");

/// モーター停止を表すバイト値。
pub const MOTOR_STOP: u8 = 0x80;

/// モーター・サーボのチャンネル数（bCore シリーズ最大構成）。
pub const MOTOR_CHANNELS: usize = 2;
pub const SERVO_CHANNELS: usize = 4;

/// 仕様で要求される、各キャラクタリスティック操作の最小間隔（25ms）。
pub const MIN_INTERVAL_MS: u64 = 25;

/// 入力値が許容範囲外、または応答が短すぎた場合のエラー。
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum ProtocolError {
    #[error("motor channel {0} out of range (valid: 0..{MOTOR_CHANNELS})")]
    MotorChannel(u8),
    #[error("servo channel {0} out of range (valid: 0..{SERVO_CHANNELS})")]
    ServoChannel(u8),
    #[error("read payload too short: expected {expected} bytes, got {actual}")]
    ShortRead { expected: usize, actual: usize },
}

/// `std`/`no_std` どちらでも同じ挙動の f32 クランプ（`f32::clamp` は core/std で
/// 提供状況が揺れるため自前で持つ）。
#[inline]
fn clampf(x: f32, lo: f32, hi: f32) -> f32 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

/// 連続値の速度指令（`-1.0`=全力反転, `0.0`=停止, `+1.0`=全力正転）を
/// bCore のモーターバイト（`0x80`=停止）へ変換する。
///
/// 仕様: `0x80` 停止 / `0x81..=0xFF` 正転 / `0x00..=0x7F` 反転。
/// `0x80` を中心に、正転側 +127 段・反転側 -128 段へ写像する。
pub fn motor_byte_from_f32(speed: f32) -> u8 {
    let clamped = clampf(speed, -1.0, 1.0);
    let scaled = if clamped >= 0.0 {
        libm::roundf(clamped * 127.0)
    } else {
        libm::roundf(clamped * 128.0)
    } as i16;
    (MOTOR_STOP as i16 + scaled).clamp(0, 255) as u8
}

/// 連続値のサーボ指令（`-1.0`..=`+1.0`）を `0x00..=0xFF` に写像する。
/// `0.0` は中央 `0x80`。実際の停止位置はサーボの仕様に依存する。
pub fn servo_byte_from_f32(position: f32) -> u8 {
    let unit = (clampf(position, -1.0, 1.0) + 1.0) / 2.0; // 0.0..=1.0
    clampf(libm::roundf(unit * 255.0), 0.0, 255.0) as u8
}

/// Set Motor PWM のペイロードを組み立てる（`[ch, value]`）。
pub fn encode_motor(channel: u8, value: u8) -> Result<[u8; 2], ProtocolError> {
    if (channel as usize) >= MOTOR_CHANNELS {
        return Err(ProtocolError::MotorChannel(channel));
    }
    Ok([channel, value])
}

/// Set Servo Position のペイロードを組み立てる（`[ch, position]`）。
pub fn encode_servo(channel: u8, position: u8) -> Result<[u8; 2], ProtocolError> {
    if (channel as usize) >= SERVO_CHANNELS {
        return Err(ProtocolError::ServoChannel(channel));
    }
    Ok([channel, position])
}

/// Set Port Out のペイロードを組み立てる（1byte の bit マスク）。
/// bit0..=bit3 が各ポートの On/Off に対応する（対応数はモジュール依存）。
pub fn encode_port(bitmask: u8) -> [u8; 1] {
    [bitmask]
}

/// 全機能を一度に指定する Burst Command（7byte）の状態。
///
/// 仕様の並び: `[motor0, motor1, port, servo0, servo1, servo2, servo3]`。
/// モジュールに存在しない機能のバイトはデバイス側で無視される。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BurstCommand {
    pub motors: [u8; MOTOR_CHANNELS],
    pub port: u8,
    pub servos: [u8; SERVO_CHANNELS],
}

impl Default for BurstCommand {
    /// 全モーター停止・全ポート Off・全サーボ中央(0x80) の安全な初期状態。
    fn default() -> Self {
        Self {
            motors: [MOTOR_STOP; MOTOR_CHANNELS],
            port: 0,
            servos: [0x80; SERVO_CHANNELS],
        }
    }
}

impl BurstCommand {
    /// 7byte のペイロードへエンコードする。
    pub fn encode(&self) -> [u8; 7] {
        [
            self.motors[0],
            self.motors[1],
            self.port,
            self.servos[0],
            self.servos[1],
            self.servos[2],
            self.servos[3],
        ]
    }
}

/// Get Battery Voltage の応答（リトルエンディアン 2byte）をミリボルトへデコードする。
pub fn decode_battery_mv(data: &[u8]) -> Result<u16, ProtocolError> {
    match data {
        [low, high, ..] => Ok(u16::from_le_bytes([*low, *high])),
        _ => Err(ProtocolError::ShortRead {
            expected: 2,
            actual: data.len(),
        }),
    }
}

/// Get Functions の応答（2byte）をデコードした結果。
///
/// 各フィールドは「有効チャンネルの bit マスク」。
/// 例: `motors=0x03`（Ch0,Ch1 有効）, `servos=0x0F`（Ch0..3 有効）, `ports=0x01`。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Functions {
    /// data[0] の下位 4bit。
    pub motors: u8,
    /// data[1] の下位 4bit。
    pub servos: u8,
    /// data[1] の上位 4bit。
    pub ports: u8,
}

/// Get Functions の応答をデコードする。
pub fn decode_functions(data: &[u8]) -> Result<Functions, ProtocolError> {
    match data {
        [b0, b1, ..] => Ok(Functions {
            motors: b0 & 0x0F,
            servos: b1 & 0x0F,
            ports: (b1 >> 4) & 0x0F,
        }),
        _ => Err(ProtocolError::ShortRead {
            expected: 2,
            actual: data.len(),
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn motor_byte_maps_endpoints_and_center() {
        assert_eq!(motor_byte_from_f32(0.0), 0x80);
        assert_eq!(motor_byte_from_f32(1.0), 0xFF);
        assert_eq!(motor_byte_from_f32(-1.0), 0x00);
        // クランプ
        assert_eq!(motor_byte_from_f32(2.0), 0xFF);
        assert_eq!(motor_byte_from_f32(-5.0), 0x00);
        // 正転側は 0x80 より大きく、反転側は小さい
        assert!(motor_byte_from_f32(0.5) > 0x80);
        assert!(motor_byte_from_f32(-0.5) < 0x80);
    }

    #[test]
    fn motor_byte_is_monotonic() {
        let mut prev = motor_byte_from_f32(-1.0);
        let mut s = -1.0_f32;
        while s <= 1.0 {
            let cur = motor_byte_from_f32(s);
            assert!(cur >= prev, "not monotonic at {s}: {prev} -> {cur}");
            prev = cur;
            s += 0.05;
        }
    }

    #[test]
    fn servo_byte_maps_range() {
        assert_eq!(servo_byte_from_f32(-1.0), 0x00);
        assert_eq!(servo_byte_from_f32(1.0), 0xFF);
        assert_eq!(servo_byte_from_f32(0.0), 0x80); // 128 = 0x80
        assert_eq!(servo_byte_from_f32(5.0), 0xFF); // クランプ
        assert_eq!(servo_byte_from_f32(-5.0), 0x00); // クランプ
    }

    #[test]
    fn encode_motor_validates_channel() {
        assert_eq!(encode_motor(0, 0x90).unwrap(), [0, 0x90]);
        assert_eq!(encode_motor(1, MOTOR_STOP).unwrap(), [1, 0x80]);
        assert_eq!(encode_motor(2, 0x90), Err(ProtocolError::MotorChannel(2)));
    }

    #[test]
    fn encode_servo_validates_channel() {
        assert_eq!(encode_servo(3, 0xFF).unwrap(), [3, 0xFF]);
        assert_eq!(encode_servo(4, 0x00), Err(ProtocolError::ServoChannel(4)));
    }

    #[test]
    fn encode_port_passthrough() {
        assert_eq!(encode_port(0b1010), [0x0A]);
    }

    #[test]
    fn burst_default_is_safe_and_encodes_in_order() {
        let cmd = BurstCommand::default();
        assert_eq!(cmd.encode(), [0x80, 0x80, 0x00, 0x80, 0x80, 0x80, 0x80]);

        let cmd = BurstCommand {
            motors: [0x81, 0x7F],
            port: 0x05,
            servos: [0x00, 0x40, 0xC0, 0xFF],
        };
        assert_eq!(cmd.encode(), [0x81, 0x7F, 0x05, 0x00, 0x40, 0xC0, 0xFF]);
    }

    #[test]
    fn battery_decodes_little_endian() {
        // data[0]=low, data[1]=high。0x1234 = 4660 mV。
        assert_eq!(decode_battery_mv(&[0x34, 0x12]).unwrap(), 4660);
        assert_eq!(decode_battery_mv(&[0xE8, 0x03]).unwrap(), 1000);
        // 余分なバイトは無視
        assert_eq!(decode_battery_mv(&[0x34, 0x12, 0xFF]).unwrap(), 4660);
        assert_eq!(
            decode_battery_mv(&[0x00]),
            Err(ProtocolError::ShortRead {
                expected: 2,
                actual: 1
            })
        );
    }

    #[test]
    fn functions_decodes_per_spec_example() {
        // 仕様例: data[0]=0x03, data[1]=0x1F
        let f = decode_functions(&[0x03, 0x1F]).unwrap();
        assert_eq!(f.motors, 0x03);
        assert_eq!(f.servos, 0x0F);
        assert_eq!(f.ports, 0x01);
    }
}
