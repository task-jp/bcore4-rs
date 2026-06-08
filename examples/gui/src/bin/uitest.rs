//! 最小動作確認: Wio Terminal の LCD 表示 + 3ボタン(A/B/C) + 5方向スイッチ。
//!
//! BLE は使わず、display と入力ピンだけを使う。各入力をポーリングし、押されている
//! 入力の枠を緑に塗って画面に表示する（目視で表示・ボタン・十字キーを確認できる）。
//!
//! ボタン対応（BSP `buttons.rs` のマッピングより）:
//!   A=button3(TopLeft) / B=button2(TopMiddle) / C=button1(TopRight)
//!   Up=switch_u / Down=switch_x / Left=switch_b / Right=switch_y / Click=switch_z
//! ※button1(C) は EIC 割り込みが joystick-up と Ch10 競合で BSP では無効だが、
//!   ここはポーリングなので問題なく読める。
#![no_std]
#![no_main]

use panic_halt as _;
use wio_terminal as wio;

use embedded_graphics::{
    mono_font::{ascii::FONT_10X20, MonoTextStyle},
    pixelcolor::Rgb565,
    prelude::*,
    primitives::{PrimitiveStyleBuilder, Rectangle},
    text::Text,
};
use wio::entry;
use wio::hal::clock::GenericClockController;
use wio::hal::delay::Delay;
use wio::pac::{CorePeripherals, Peripherals};
use wio::prelude::*;

const BOX_W: u32 = 70;
const BOX_H: u32 = 44;
const N: usize = 8;

#[entry]
fn main() -> ! {
    let mut peripherals = Peripherals::take().unwrap();
    let core = CorePeripherals::take().unwrap();

    let mut clocks = GenericClockController::with_external_32kosc(
        peripherals.gclk,
        &mut peripherals.mclk,
        &mut peripherals.osc32kctrl,
        &mut peripherals.oscctrl,
        &mut peripherals.nvmctrl,
    );
    let mut delay = Delay::new(core.SYST, &mut clocks);
    let sets = wio::Pins::new(peripherals.port).split();

    // LCD(ILI9341, SERCOM7, 58MHz, Landscape 320x240)。
    let (mut display, _backlight) = sets
        .display
        .init(
            &mut clocks,
            peripherals.sercom7,
            &mut peripherals.mclk,
            58.MHz(),
            &mut delay,
        )
        .unwrap();

    // 入力ピンを pull-up input にして読む（押下=Low）。
    let btn_a = sets.buttons.button3.into_pull_up_input(); // TopLeft
    let btn_b = sets.buttons.button2.into_pull_up_input(); // TopMiddle
    let btn_c = sets.buttons.button1.into_pull_up_input(); // TopRight
    let sw_up = sets.buttons.switch_u.into_pull_up_input();
    let sw_down = sets.buttons.switch_x.into_pull_up_input();
    let sw_left = sets.buttons.switch_b.into_pull_up_input();
    let sw_right = sets.buttons.switch_y.into_pull_up_input();
    let sw_click = sets.buttons.switch_z.into_pull_up_input();

    // 各入力の表示位置（x, y）とラベル。
    let labels: [&str; N] = ["A", "B", "C", "UP", "DOWN", "LEFT", "RIGHT", "CLICK"];
    let positions: [(i32, i32); N] = [
        (8, 44),
        (86, 44),
        (164, 44),
        (8, 104),
        (86, 104),
        (164, 104),
        (242, 104),
        (8, 164),
    ];

    display.clear(Rgb565::BLACK).ok();
    Text::new(
        "UI TEST: press A/B/C and 5-way",
        Point::new(8, 22),
        MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE),
    )
    .draw(&mut display)
    .ok();

    // 初期描画（全 OFF）。prev を反転値にして初回に必ず描かせる。
    let mut prev = [true; N];
    let mut states = [false; N];

    loop {
        states[0] = btn_a.is_low().unwrap_or(false);
        states[1] = btn_b.is_low().unwrap_or(false);
        states[2] = btn_c.is_low().unwrap_or(false);
        states[3] = sw_up.is_low().unwrap_or(false);
        states[4] = sw_down.is_low().unwrap_or(false);
        states[5] = sw_left.is_low().unwrap_or(false);
        states[6] = sw_right.is_low().unwrap_or(false);
        states[7] = sw_click.is_low().unwrap_or(false);

        for i in 0..N {
            if states[i] != prev[i] {
                draw_box(&mut display, positions[i], labels[i], states[i]);
                prev[i] = states[i];
            }
        }
        delay.delay_ms(20u32);
    }
}

/// 入力 1 個の枠＋ラベルを描く。押下中は緑、非押下は暗灰。
fn draw_box<D>(d: &mut D, pos: (i32, i32), label: &str, on: bool)
where
    D: DrawTarget<Color = Rgb565>,
{
    let fill = if on {
        Rgb565::GREEN
    } else {
        Rgb565::new(6, 12, 6)
    };
    let style = PrimitiveStyleBuilder::new()
        .fill_color(fill)
        .stroke_color(Rgb565::WHITE)
        .stroke_width(1)
        .build();
    Rectangle::new(Point::new(pos.0, pos.1), Size::new(BOX_W, BOX_H))
        .into_styled(style)
        .draw(d)
        .ok();
    let text_color = if on { Rgb565::BLACK } else { Rgb565::WHITE };
    Text::new(
        label,
        Point::new(pos.0 + 6, pos.1 + 28),
        MonoTextStyle::new(&FONT_10X20, text_color),
    )
    .draw(d)
    .ok();
}
