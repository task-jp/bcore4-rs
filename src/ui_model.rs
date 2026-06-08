//! GUI 共有のチャンネル状態モデル（`ui` フィーチャ）。
//!
//! examples/gui の desktop(std) / wio(no_std) 両 bin は、見た目（`app.slint`）に加えて
//! 「10 チャンネルの状態モデルと操作ロジック」も共有する。ここはその UI フレームワーク
//! 非依存・`no_std` の純粋ロジックを置く場所。**slint にも std にも依存しない**:
//!
//! - 色は [`Kind::rgb`] が `(u8, u8, u8)` を返し、各 GUI 側で `slint::Color` に変換する。
//! - 値の表示は [`ChannelState::write_value`] が [`core::fmt::Write`] へ書き、各 GUI 側で
//!   `String` / `slint::SharedString` に受ける（どちらも `core::fmt::Write`）。
//!
//! こうすることで、モーター/サーボ/ポートの段階値・クランプ範囲・既定構成・状態遷移
//! （選択移動・値増減・ON/OFF）の唯一の定義をここ 1 か所に保つ。

use core::fmt::{self, Write};

/// CONTROL 画面のチャンネル種別。
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    /// DC モーター（`-100..100`%、`0x80` 停止の正逆）。
    Motor,
    /// サーボ（`0..180`°、中央 90°）。
    Servo,
    /// ポート出力（公式表記 LED、digital ON/OFF）。
    Port,
}

impl Kind {
    /// 種別ラベル（公式コネクタ図準拠。ポート出力は LED）。
    pub const fn label(self) -> &'static str {
        match self {
            Kind::Motor => "Motor",
            Kind::Servo => "Servo",
            Kind::Port => "LED",
        }
    }

    /// カテゴリ色 RGB（公式コネクタ図準拠: サーボ=黄 / LED=緑 / モーター=水色）。
    pub const fn rgb(self) -> (u8, u8, u8) {
        match self {
            Kind::Servo => (0xF2, 0xC2, 0x00),
            Kind::Port => (0x7C, 0xB3, 0x42),
            Kind::Motor => (0x29, 0xB6, 0xD8),
        }
    }

    /// 値の 1 ステップ。
    pub const fn value_step(self) -> i32 {
        match self {
            Kind::Motor => 5,
            Kind::Servo => 10,
            Kind::Port => 10,
        }
    }

    /// OFF 時にアクチュエータへ送る中立値（motor/port は停止、servo は中央）。
    pub const fn off_default(self) -> i32 {
        match self {
            Kind::Motor => 0,
            Kind::Servo => 90,
            Kind::Port => 0,
        }
    }

    /// 値を種別ごとの有効範囲へクランプする。
    pub fn clamp(self, v: i32) -> i32 {
        match self {
            Kind::Motor => v.clamp(-100, 100),
            Kind::Servo => v.clamp(0, 180),
            Kind::Port => v.clamp(0, 100),
        }
    }
}

/// チャンネル 1 個の状態（Rust 側が真の状態を持つ）。
#[derive(Clone, Copy, Debug)]
pub struct ChannelState {
    /// 表示名（公式名: 例 `Srv1` / `LED1` / `Mot1`）。
    pub name: &'static str,
    /// 種別。
    pub kind: Kind,
    /// bCore 側の種別内チャンネル番号（motor/servo/port それぞれ 0..）。
    pub ch: u8,
    /// ON/OFF。
    pub on: bool,
    /// 現在値（種別ごとの範囲。Port は値を持たず ON/OFF のみ）。
    pub val: i32,
}

impl ChannelState {
    /// 実機へ送る値（ON なら現在値、OFF なら中立値）。
    pub fn output_value(&self) -> i32 {
        if self.on {
            self.val
        } else {
            self.kind.off_default()
        }
    }

    /// ゲージ用に値を `-100..100` へ正規化（ポートは値が無いので 0）。
    pub fn gauge(&self) -> i32 {
        match self.kind {
            Kind::Motor => self.val,
            Kind::Servo => (self.val - 90) * 100 / 90,
            Kind::Port => 0,
        }
    }

    /// 値表示を [`core::fmt::Write`] へ書く（`"+70%"` / `"90deg"` / `"ON"`/`"OFF"`）。
    pub fn write_value(&self, f: &mut impl Write) -> fmt::Result {
        match self.kind {
            Kind::Motor => write!(f, "{}{}%", if self.val > 0 { "+" } else { "" }, self.val),
            Kind::Servo => write!(f, "{}deg", self.val),
            // ポートは digital。値ではなく ON/OFF を表示。
            Kind::Port => f.write_str(if self.on { "ON" } else { "OFF" }),
        }
    }

    /// 値を `dir`（+1 / -1）方向に 1 ステップ動かす（ポートは値を持たないので不変）。
    /// 値が変化したら `true` を返す（UI 再描画・送信の要否判定に使う）。
    pub fn nudge(&mut self, dir: i32) -> bool {
        if matches!(self.kind, Kind::Port) {
            return false;
        }
        self.val = self.kind.clamp(self.val + dir * self.kind.value_step());
        true
    }

    /// ON/OFF をトグルする。モーターを 0% から ON にしたときは既定速度 70% を入れる
    /// （DC モーターは低速だと起動トルク不足で回らないため、回り始める 70% を既定に）。
    pub fn toggle(&mut self) {
        self.on = !self.on;
        if self.on && matches!(self.kind, Kind::Motor) && self.val == 0 {
            self.val = 70;
        }
    }
}

/// CONTROL 画面のチャンネル数。
pub const CHANNEL_COUNT: usize = 10;

/// bCore4 公式名・並び順（コネクタ図）の既定チャンネル構成。
///
/// `Srv1 Srv2 LED1-4 Srv3 Srv4 Mot1 Mot2`。サーボは既定 ON（接続時に中央 90° で保持）、
/// LED/モーターは既定 OFF。`ch` は種別内チャンネル番号。
pub const fn default_channels() -> [ChannelState; CHANNEL_COUNT] {
    [
        ChannelState { name: "Srv1", kind: Kind::Servo, ch: 0, on: true, val: 90 },
        ChannelState { name: "Srv2", kind: Kind::Servo, ch: 1, on: true, val: 90 },
        ChannelState { name: "LED1", kind: Kind::Port, ch: 0, on: false, val: 0 },
        ChannelState { name: "LED2", kind: Kind::Port, ch: 1, on: false, val: 0 },
        ChannelState { name: "LED3", kind: Kind::Port, ch: 2, on: false, val: 0 },
        ChannelState { name: "LED4", kind: Kind::Port, ch: 3, on: false, val: 0 },
        ChannelState { name: "Srv3", kind: Kind::Servo, ch: 2, on: true, val: 90 },
        ChannelState { name: "Srv4", kind: Kind::Servo, ch: 3, on: true, val: 90 },
        ChannelState { name: "Mot1", kind: Kind::Motor, ch: 0, on: false, val: 0 },
        ChannelState { name: "Mot2", kind: Kind::Motor, ch: 1, on: false, val: 0 },
    ]
}

/// すべてのポートチャンネルの ON 状態から 1byte ビットマスクを作る。
pub fn ports_mask(chans: &[ChannelState]) -> u8 {
    let mut mask = 0u8;
    for c in chans {
        if matches!(c.kind, Kind::Port) && c.on {
            mask |= 1 << c.ch;
        }
    }
    mask
}

/// 選択インデックスを巡回で 1 つ前へ（`n` は要素数）。
pub fn cycle_prev(sel: usize, n: usize) -> usize {
    (sel + n - 1) % n
}

/// 選択インデックスを巡回で 1 つ次へ（`n` は要素数）。
pub fn cycle_next(sel: usize, n: usize) -> usize {
    (sel + 1) % n
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_layout_matches_official_order() {
        let ch = default_channels();
        assert_eq!(ch.len(), CHANNEL_COUNT);
        // サーボは既定 ON・90°、LED/モーターは OFF・0。
        assert!(ch[0].on && ch[0].val == 90 && matches!(ch[0].kind, Kind::Servo));
        assert!(!ch[2].on && matches!(ch[2].kind, Kind::Port));
        assert!(!ch[8].on && matches!(ch[8].kind, Kind::Motor));
    }

    #[test]
    fn nudge_clamps_and_skips_ports() {
        let mut m = ChannelState { name: "M", kind: Kind::Motor, ch: 0, on: true, val: 98 };
        assert!(m.nudge(1));
        assert_eq!(m.val, 100); // 98 + 5 → clamp 100
        let mut p = ChannelState { name: "P", kind: Kind::Port, ch: 0, on: true, val: 0 };
        assert!(!p.nudge(1)); // ポートは不変
        assert_eq!(p.val, 0);
    }

    #[test]
    fn toggle_gives_motor_a_startable_speed() {
        let mut m = ChannelState { name: "M", kind: Kind::Motor, ch: 0, on: false, val: 0 };
        m.toggle();
        assert!(m.on && m.val == 70); // 0% から ON は 70%
        m.toggle();
        assert!(!m.on && m.val == 70); // OFF にしても値は保持
    }

    #[test]
    fn ports_mask_sets_bits_for_on_ports() {
        let mut ch = default_channels();
        ch[2].on = true; // LED1 (ch 0)
        ch[5].on = true; // LED4 (ch 3)
        assert_eq!(ports_mask(&ch), 0b1001);
    }

    #[test]
    fn output_value_uses_neutral_when_off() {
        let s = ChannelState { name: "S", kind: Kind::Servo, ch: 0, on: false, val: 30 };
        assert_eq!(s.output_value(), 90); // OFF サーボは中央
        let on = ChannelState { name: "S", kind: Kind::Servo, ch: 0, on: true, val: 30 };
        assert_eq!(on.output_value(), 30);
    }

    #[test]
    fn write_value_formats_per_kind() {
        let mut s = FixedStr::new();
        let m = ChannelState { name: "M", kind: Kind::Motor, ch: 0, on: true, val: 70 };
        m.write_value(&mut s).unwrap();
        assert_eq!(s.as_str(), "+70%");
    }

    // テスト用の最小 `core::fmt::Write`（no_std テストでも alloc 不要）。
    struct FixedStr {
        buf: [u8; 16],
        len: usize,
    }
    impl FixedStr {
        fn new() -> Self {
            FixedStr { buf: [0; 16], len: 0 }
        }
        fn as_str(&self) -> &str {
            core::str::from_utf8(&self.buf[..self.len]).unwrap()
        }
    }
    impl Write for FixedStr {
        fn write_str(&mut self, s: &str) -> fmt::Result {
            let b = s.as_bytes();
            if self.len + b.len() > self.buf.len() {
                return Err(fmt::Error);
            }
            self.buf[self.len..self.len + b.len()].copy_from_slice(b);
            self.len += b.len();
            Ok(())
        }
    }
}
