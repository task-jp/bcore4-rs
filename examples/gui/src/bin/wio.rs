//! Wio Terminal の Slint GUI（Phase A: 最小 UI を LCD に描画）。
//!
//! Slint 公式は Wio を MCU サポートしていないため、自前の `Platform` を実装する:
//!  - software-renderer をライン単位で動かし、各ラインを ILI9341(embedded-graphics
//!    DrawTarget)へ `fill_contiguous` で流す（フルフレームバッファを持たず RAM 節約）。
//!  - Slint は alloc 必須なので embedded-alloc でグローバルヒープを用意する。
//!
//! Phase B で 3 画面コントローラ UI と入力（A/B/C・5方向）を、Phase C で BLE 制御を足す。
#![no_std]
#![no_main]

extern crate alloc;

use alloc::boxed::Box;
use alloc::rc::Rc;
use core::mem::MaybeUninit;
use core::ops::Range;
use core::sync::atomic::{AtomicU32, Ordering};

use panic_halt as _;
use wio_terminal as wio;

use embedded_alloc::LlffHeap as Heap;

use embedded_graphics::pixelcolor::raw::RawU16;
use embedded_graphics::pixelcolor::Rgb565;
use embedded_graphics::prelude::*;
use embedded_graphics::primitives::Rectangle;

use slint::platform::software_renderer::{
    LineBufferProvider, MinimalSoftwareWindow, RepaintBufferType, Rgb565Pixel,
};
use slint::platform::{Platform, WindowAdapter};
use slint::PhysicalSize;

use wio::entry;
use wio::hal::clock::GenericClockController;
use wio::hal::delay::Delay;
use wio::hal::sercom::{uart, IoSet2, Sercom0};
use wio::pac::{CorePeripherals, Peripherals};
use wio::prelude::*;

#[path = "../ble_central.rs"]
mod ble_central;
use ble_central::BleCentral;

// チャンネルの状態モデルと操作ロジックは desktop 版と共有（bcore::ui_model）。
use bcore::ui_model::{self, ChannelState, Kind};

slint::include_modules!();

#[global_allocator]
static HEAP: Heap = Heap::empty();

/// 起動からの経過ミリ秒（描画ループで加算）。Slint のタイマ/アニメに使う。
static MILLIS: AtomicU32 = AtomicU32::new(0);

/// Slint の Platform 実装。ウィンドウとタイマだけを提供し、描画はメインループで回す。
struct WioPlatform {
    window: Rc<MinimalSoftwareWindow>,
}

impl Platform for WioPlatform {
    fn create_window_adapter(&self) -> Result<Rc<dyn WindowAdapter>, slint::PlatformError> {
        Ok(self.window.clone())
    }

    fn duration_since_start(&self) -> core::time::Duration {
        core::time::Duration::from_millis(MILLIS.load(Ordering::Relaxed) as u64)
    }
}

/// software-renderer の 1 ライン分を ILI9341 へ流す LineBufferProvider。
struct DisplayWrapper<'a, D> {
    display: &'a mut D,
    line_buffer: &'a mut [Rgb565Pixel],
}

impl<D: DrawTarget<Color = Rgb565>> LineBufferProvider for &mut DisplayWrapper<'_, D> {
    type TargetPixel = Rgb565Pixel;

    fn process_line(
        &mut self,
        line: usize,
        range: Range<usize>,
        render_fn: impl FnOnce(&mut [Rgb565Pixel]),
    ) {
        let buf = &mut self.line_buffer[range.clone()];
        render_fn(buf);
        // Slint の Rgb565Pixel(u16) を embedded-graphics の Rgb565 に変換して 1 行描画。
        let _ = self.display.fill_contiguous(
            &Rectangle::new(
                Point::new(range.start as i32, line as i32),
                Size::new(range.len() as u32, 1),
            ),
            buf.iter().map(|p| Rgb565::from(RawU16::new(p.0))),
        );
    }
}

/// 1 チャンネルの現在状態を実機へ送る（ON なら値、OFF なら中立）。
fn send_channel(ble: &mut BleCentral, c: &ChannelState, delay: &mut Delay) {
    let v = c.output_value();
    match c.kind {
        Kind::Motor => ble.set_motor(c.ch, v, delay),
        Kind::Servo => ble.set_servo(c.ch, v, delay),
        // ポートはビットマスク一括送信（send_ports）を使うのでここには来ない。
        Kind::Port => {}
    }
}

/// 周囲を scan し、見つかった bCore を CONNECT 画面の一覧へ反映する。返り値は件数。
fn scan_and_show(
    ble: &mut BleCentral,
    ui: &AppWindow,
    found: &mut [ble_central::FoundDevice],
    delay: &mut Delay,
) -> usize {
    let n = ble.scan(delay, found);
    let items: alloc::vec::Vec<DeviceItem> = found[..n]
        .iter()
        .map(|d| DeviceItem {
            name: d.name_str().into(),
            rssi: slint::format!("{}dBm", d.rssi),
        })
        .collect();
    ui.set_devices(slint::ModelRc::new(slint::VecModel::from(items)));
    ui.set_dev_sel(0);
    n
}

/// すべてのポートチャンネルの ON 状態から 1byte ビットマスクを作り実機へ送る。
fn send_ports(ble: &mut BleCentral, chans: &[ChannelState], delay: &mut Delay) {
    ble.set_ports(ui_model::ports_mask(chans), delay);
}

/// 全チャンネルの現在状態を実機へ送る（接続直後の同期用。既定 ON のサーボを動かす）。
fn send_all(ble: &mut BleCentral, chans: &[ChannelState], delay: &mut Delay) {
    for c in chans {
        if matches!(c.kind, Kind::Motor | Kind::Servo) {
            send_channel(ble, c, delay);
        }
    }
    send_ports(ble, chans, delay);
}

/// CONNECT 画面の選択デバイス情報パネルを更新する。
fn show_dev_info(
    ui: &AppWindow,
    found: &[ble_central::FoundDevice],
    n: usize,
    sel: usize,
    status: &str,
) {
    if n > 0 && sel < n {
        ui.set_dev_name(found[sel].name_str().into());
        ui.set_dev_rssi(slint::format!("{}dBm", found[sel].rssi));
    } else {
        ui.set_dev_name("(no device)".into());
        ui.set_dev_rssi("".into());
    }
    ui.set_dev_status(status.into());
}

/// ブザーピンを短く矩形波で鳴らす（キー押下のクリック音、~8ms）。
fn click<P>(buzzer: &mut P, delay: &mut Delay)
where
    P: embedded_hal::digital::OutputPin,
{
    for _ in 0..18 {
        let _ = buzzer.set_high();
        delay.delay_us(220u16);
        let _ = buzzer.set_low();
        delay.delay_us(220u16);
    }
}

/// ui_model のカテゴリ色 RGB を slint の `Color` へ変換する。
fn tint(k: Kind) -> slint::Color {
    let (r, g, b) = k.rgb();
    slint::Color::from_rgb_u8(r, g, b)
}

/// ui_model の値整形（`core::fmt::Write`）を slint の `SharedString` へ受ける。
fn value_text(c: &ChannelState) -> slint::SharedString {
    let mut s = slint::SharedString::new();
    let _ = c.write_value(&mut s);
    s
}

/// チャンネル状態を Slint のモデル/プロパティへ反映する。
fn refresh_control(ui: &AppWindow, chans: &[ChannelState], sel: usize) {
    let items: alloc::vec::Vec<ChannelItem> = chans
        .iter()
        .map(|c| ChannelItem {
            name: c.name.into(),
            state: if c.on { "ON".into() } else { "OFF".into() },
            value: value_text(c),
            tint: tint(c.kind),
        })
        .collect();
    ui.set_channels(slint::ModelRc::new(slint::VecModel::from(items)));
    ui.set_ch_sel(sel as i32);
    let c = &chans[sel];
    ui.set_ch_title(slint::format!("{} {}", c.name, c.kind.label()));
    ui.set_ch_state(if c.on { "ON".into() } else { "OFF".into() });
    ui.set_ch_valuetext(value_text(c));
    ui.set_ch_value(c.gauge());
    ui.set_ch_tint(tint(c.kind));
}

#[entry]
fn main() -> ! {
    // --- グローバルヒープ初期化（Slint の alloc 用）---
    {
        const HEAP_SIZE: usize = 64 * 1024;
        static mut HEAP_MEM: [MaybeUninit<u8>; HEAP_SIZE] = [MaybeUninit::uninit(); HEAP_SIZE];
        unsafe { HEAP.init(core::ptr::addr_of_mut!(HEAP_MEM) as usize, HEAP_SIZE) }
    }

    let mut peripherals = Peripherals::take().unwrap();
    let mut core = CorePeripherals::take().unwrap();

    let mut clocks = GenericClockController::with_external_32kosc(
        peripherals.gclk,
        &mut peripherals.mclk,
        &mut peripherals.osc32kctrl,
        &mut peripherals.oscctrl,
        &mut peripherals.nvmctrl,
    );
    let mut delay = Delay::new(core.SYST, &mut clocks);

    // 長押し自動リピートを実時間で測るため DWT サイクルカウンタを有効化（120MHz）。
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();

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
    display.clear(Rgb565::BLACK).ok();

    // --- Slint プラットフォーム設定 ---
    let window = MinimalSoftwareWindow::new(RepaintBufferType::ReusedBuffer);
    slint::platform::set_platform(Box::new(WioPlatform {
        window: window.clone(),
    }))
    .unwrap();

    let ui = AppWindow::new().unwrap();
    ui.show().unwrap();
    window.set_size(PhysicalSize::new(320, 240));

    // --- 入力（A/B/C・5方向スイッチ）をポーリング（押下=Low）---
    let btn_a = sets.buttons.button3.into_pull_up_input(); // TopLeft
    let btn_b = sets.buttons.button2.into_pull_up_input(); // TopMiddle
    let btn_c = sets.buttons.button1.into_pull_up_input(); // TopRight
    let sw_up = sets.buttons.switch_u.into_pull_up_input();
    let sw_down = sets.buttons.switch_x.into_pull_up_input();
    let sw_left = sets.buttons.switch_b.into_pull_up_input();
    let sw_right = sets.buttons.switch_y.into_pull_up_input();
    let sw_click = sets.buttons.switch_z.into_pull_up_input();

    // 圧電ブザー(PD11)を GPIO 出力として使い、キー押下時にクリック音を鳴らす
    // （PWM の Channel 指定を避け、矩形波をソフトで叩く）。
    let mut buzzer = sets.buzzer.ctr.into_push_pull_output();

    // --- 状態（Rust が保持）---
    // チャンネル既定構成は desktop 版と共有（bcore::ui_model）。
    let mut chans = ui_model::default_channels();
    let n_ch = chans.len();
    let mut ch_sel = 0usize;
    let mut screen = 0i32; // 起動時は CONNECT 画面（未接続）。
    let mut dev_sel = 0usize;

    ui.set_screen(screen);
    ui.set_connected(false);
    ui.set_battery("--".into());
    ui.set_scanning(true); // 起動直後に初回スキャンする。
    refresh_control(&ui, &chans, ch_sel);

    let mut line_buffer = [Rgb565Pixel(0); 320];

    // ブロッキングな scan/connect の前に画面を即時描画するためのマクロ。
    macro_rules! render_now {
        () => {
            window.draw_if_needed(|renderer| {
                let mut wrapper = DisplayWrapper {
                    display: &mut display,
                    line_buffer: &mut line_buffer,
                };
                renderer.render_by_line(&mut wrapper);
            });
        };
    }

    // 起動 UI を一度描画してから BLE を初期化する（初期化中も画面が見える）。
    render_now!();

    // --- RTL8720DN UART(SERCOM0) + BLE central 初期化 ---
    let gclk0 = clocks.gclk0();
    let sercom0_freq = clocks.sercom0_core(&gclk0).unwrap().freq();
    let pads = uart::Pads::<Sercom0, IoSet2>::default()
        .rx(sets.wifi.miso)
        .tx(sets.wifi.mosi);
    let uart_cfg = uart::Config::new(&peripherals.mclk, peripherals.sercom0, pads, sercom0_freq)
        .baud(
            wio::WIFI_UART_BAUD.Hz(),
            uart::BaudMode::Fractional(uart::Oversampling::Bits16),
        );
    // RTL8720DN リセット（CHIP_PU: LOW 100ms → HIGH 200ms）。
    let mut wifi_pwr: wio::aliases::WifiPwr = sets.wifi.pwr.into();
    wifi_pwr.set_low().ok();
    delay.delay_ms(100u32);
    wifi_pwr.set_high().ok();
    delay.delay_ms(200u32);
    let mut uart = uart_cfg.enable();
    uart.enable_interrupts(uart::Flags::RXC);
    let (rx, tx) = uart.split();
    ble_central::install_rx(rx, &mut core.NVIC);
    delay.delay_ms(1500u32); // RTL ファーム起動待ち。
    let mut ble = BleCentral::new(tx, &mut delay);

    // 起動時に一度スキャンしてデバイス一覧を埋める。
    let mut found = [ble_central::FoundDevice::EMPTY; 8];
    let mut n_found = scan_and_show(&mut ble, &ui, &mut found, &mut delay);
    ui.set_scanning(false);
    show_dev_info(&ui, &found, n_found, 0, if n_found > 0 { "Ready" } else { "no bCore" });

    let mut prev = [false; 8];
    let mut press_cycle = [0u32; 8]; // 各キーを押し始めた時刻（DWT サイクル）
    let mut last_fire = [0u32; 8]; // 各キーが最後に発火した時刻（DWT サイクル）
    let mut batt_tick: u32 = 0; // バッテリ読出の間隔カウンタ
    let mut batt_fail: u32 = 0; // 連続読出失敗回数（切断検出に使う）

    loop {
        let cur = [
            btn_a.is_low().unwrap_or(false),
            btn_b.is_low().unwrap_or(false),
            btn_c.is_low().unwrap_or(false),
            sw_up.is_low().unwrap_or(false),
            sw_down.is_low().unwrap_or(false),
            sw_left.is_low().unwrap_or(false),
            sw_right.is_low().unwrap_or(false),
            sw_click.is_low().unwrap_or(false),
        ];
        // エッジ＋長押し自動リピートで「発火」を決める（実時間 DWT 基準）。
        // A/B/C(0-2)・センター(7) はエッジのみ。上下左右(3-6)は長押しリピート対応。
        // 120MHz: 0.5s=60M cycles 待ってから 0.1s=12M cycles 毎にリピート。
        const INITIAL_CYCLES: u32 = 60_000_000; // 0.5s @120MHz（効き始め）
        const REPEAT_CYCLES: u32 = 7_200_000; // 0.06s（リピート間隔）
        let now = cortex_m::peripheral::DWT::cycle_count();
        let mut fire = [false; 8];
        let mut any_edge = false;
        for i in 0..8 {
            if cur[i] {
                if !prev[i] {
                    // 押し始め（エッジ）。
                    fire[i] = true;
                    press_cycle[i] = now;
                    last_fire[i] = now;
                    any_edge = true;
                } else if (3..=6).contains(&i) {
                    // 上下左右の長押しリピート。
                    let held = now.wrapping_sub(press_cycle[i]);
                    let since = now.wrapping_sub(last_fire[i]);
                    if held >= INITIAL_CYCLES && since >= REPEAT_CYCLES {
                        fire[i] = true;
                        last_fire[i] = now;
                    }
                }
            }
        }
        // クリック音は押し始め（エッジ）のみ。連続リピート中は鳴らさない（速度優先）。
        if any_edge {
            click(&mut buzzer, &mut delay);
        }
        let pressed = |i: usize| fire[i];

        // A/B/C で画面切替（CONTROL は接続中のみ開ける）。
        if pressed(0) {
            screen = 0;
            ui.set_screen(0);
        }
        if pressed(1) && ble.connected {
            screen = 1;
            ui.set_screen(1);
        }
        if pressed(2) {
            screen = 2;
            ui.set_screen(2);
        }

        if screen == 0 {
            // CONNECT: 上下で選択 / 右で再スキャン / センターで接続・切断。
            if pressed(3) && n_found > 0 {
                dev_sel = (dev_sel + n_found - 1) % n_found;
                ui.set_dev_sel(dev_sel as i32);
                show_dev_info(&ui, &found, n_found, dev_sel, "Ready");
            }
            if pressed(4) && n_found > 0 {
                dev_sel = (dev_sel + 1) % n_found;
                ui.set_dev_sel(dev_sel as i32);
                show_dev_info(&ui, &found, n_found, dev_sel, "Ready");
            }
            if pressed(6) {
                ui.set_scanning(true);
                ui.set_dev_status("scanning...".into());
                render_now!();
                n_found = scan_and_show(&mut ble, &ui, &mut found, &mut delay);
                dev_sel = 0;
                ui.set_scanning(false);
                show_dev_info(&ui, &found, n_found, 0, if n_found > 0 { "Ready" } else { "no bCore" });
            }
            if pressed(7) {
                // センターで接続/切断。接続は数秒ブロックするので先に表示更新。
                if ble.connected {
                    ble.disconnect(&mut delay);
                    ui.set_connected(false);
                    ui.set_battery("--".into());
                    show_dev_info(&ui, &found, n_found, dev_sel, "Ready");
                } else if n_found > 0 {
                    ui.set_scanning(true);
                    show_dev_info(&ui, &found, n_found, dev_sel, "connecting...");
                    render_now!();
                    let d = found[dev_sel];
                    let ok = ble.connect_addr(&d.addr, d.addr_type, &mut delay);
                    ui.set_scanning(false);
                    ui.set_connected(ok);
                    if ok {
                        show_dev_info(&ui, &found, n_found, dev_sel, "connected");
                        send_all(&mut ble, &chans, &mut delay); // 既定 ON のサーボ等を反映。
                        screen = 1; // 接続できたら CONTROL 画面へ。
                        ui.set_screen(1);
                        batt_tick = 180; // 接続直後にバッテリを読む。
                    } else {
                        // 接続失敗（電源OFF等）。再スキャンして消えた機器を一覧から消す。
                        ui.set_scanning(true);
                        ui.set_dev_status("rescanning...".into());
                        render_now!();
                        n_found = scan_and_show(&mut ble, &ui, &mut found, &mut delay);
                        dev_sel = 0;
                        ui.set_scanning(false);
                        show_dev_info(&ui, &found, n_found, 0, if n_found > 0 { "Ready" } else { "no bCore" });
                    }
                }
            }
        } else if screen == 1 {
            // CONTROL: 上下で ch 選択、左右で値、センターで ON/OFF。
            let mut changed = false; // UI 再描画が必要
            let mut actuate = false; // 実機へ送信が必要（値/トグル変更）
            if pressed(3) {
                ch_sel = ui_model::cycle_prev(ch_sel, n_ch);
                changed = true;
            }
            if pressed(4) {
                ch_sel = ui_model::cycle_next(ch_sel, n_ch);
                changed = true;
            }
            // 左右で値変更（ポートは digital なので値は持たない＝nudge は false を返す）。
            if pressed(5) && chans[ch_sel].nudge(-1) {
                changed = true;
                actuate = true;
            }
            if pressed(6) && chans[ch_sel].nudge(1) {
                changed = true;
                actuate = true;
            }
            if pressed(7) {
                chans[ch_sel].toggle();
                changed = true;
                actuate = true;
            }
            if changed {
                refresh_control(&ui, &chans, ch_sel);
            }
            if actuate && ble.connected {
                // ポートは全 ON 状態を 1byte ビットマスクで一括送信、他は個別送信。
                match chans[ch_sel].kind {
                    Kind::Port => send_ports(&mut ble, &chans, &mut delay),
                    _ => send_channel(&mut ble, &chans[ch_sel], &mut delay),
                }
            }
        }

        prev = cur;

        // 撃ちっぱなし書込みの応答や通知フレームを毎回捌く（溜めて溢れさせない）。
        if ble.connected {
            ble.poll();
        }

        // バッテリ周期読出（接続中、~3秒毎）。続けて失敗したら切断とみなし CONNECT へ。
        if ble.connected {
            batt_tick += 1;
            if batt_tick >= 180 {
                batt_tick = 0;
                match ble.read_battery_mv(&mut delay) {
                    Some(mv) => {
                        batt_fail = 0;
                        ui.set_battery(slint::format!("{}.{:02}V", mv / 1000, (mv % 1000) / 10));
                    }
                    None => {
                        batt_fail += 1;
                        if batt_fail >= 2 {
                            ble.disconnect(&mut delay);
                            ui.set_connected(false);
                            ui.set_battery("--".into());
                            screen = 0;
                            ui.set_screen(0);
                            // 切断検出。再スキャンして消えた機器を一覧から消す。
                            ui.set_scanning(true);
                            ui.set_dev_status("rescanning...".into());
                            render_now!();
                            n_found = scan_and_show(&mut ble, &ui, &mut found, &mut delay);
                            dev_sel = 0;
                            ui.set_scanning(false);
                            show_dev_info(
                                &ui,
                                &found,
                                n_found,
                                0,
                                if n_found > 0 { "Ready" } else { "disconnected" },
                            );
                            batt_fail = 0;
                        }
                    }
                }
            }
        }

        slint::platform::update_timers_and_animations();
        window.draw_if_needed(|renderer| {
            let mut wrapper = DisplayWrapper {
                display: &mut display,
                line_buffer: &mut line_buffer,
            };
            renderer.render_by_line(&mut wrapper);
        });

        // 方向キー長押し中はループを速く回す（リピートの時間分解能を上げる）。
        let held_dir = cur[3] || cur[4] || cur[5] || cur[6];
        let step_ms = if held_dir { 2 } else { 16 };
        delay.delay_ms(step_ms);
        MILLIS.fetch_add(step_ms, Ordering::Relaxed);
    }
}
