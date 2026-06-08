//! bCore4 コントローラ GUI の **PC(desktop) 版**。
//!
//! 同じアプリの Wio Terminal 版は `src/bin/wio.rs`。両者は UI(`ui/app.slint`) と
//! 操作ロジック(`bcore::ui_model`) を共有し、プラットフォーム固有部分（レンダラ・BLE
//! スタック・並行モデル・入力）だけが各 bin に分かれている。
//!
//! desktop は既定 Slint バックエンド（winit）で、操作は **キーボード**（A/B/C + 矢印 +
//! Enter/Space）。BLE は bcore の std 層（btleplug）。UI スレッド（Slint）と BLE ワーカー
//! スレッド（tokio）を分け、UI→BLE はコマンドチャンネル、BLE→UI は
//! `slint::invoke_from_event_loop` でプロパティ反映。
//!
//! 実行: `cargo run --bin desktop`（このクレート内）

use std::cell::RefCell;
use std::rc::Rc;
use std::sync::mpsc::{self, RecvTimeoutError, Sender};
use std::thread;
use std::time::Duration;

use bcore::ui_model::{self, ChannelState, Kind};
use bcore::{scan, Bcore, DiscoveredDevice};
use slint::{Color, Model, ModelRc, SharedString, VecModel, Weak};

// 共用の `ui/app.slint` は build.rs が（host は既定レンダラ、MCU は software-renderer で）
// コンパイルする。wio.rs と同じ取り込み方式に統一。
slint::include_modules!();

/// UI スレッドが持つ状態（画面/選択/件数は Slint プロパティを真実の源にする）。
/// チャンネルの状態モデルと操作ロジックは `bcore::ui_model` を共有する（wio 版と同一）。
struct AppState {
    chans: [ChannelState; ui_model::CHANNEL_COUNT],
    ch_sel: usize,
}

/// UI → BLE ワーカーへのコマンド。
enum Cmd {
    Scan,
    // ChannelState は Copy + Send なのでそのままワーカースレッドへ渡せる。
    Connect {
        index: usize,
        snapshot: Vec<ChannelState>,
    },
    Disconnect,
    Servo(u8, i32), // ch, deg(0..180)
    Motor(u8, i32), // ch, pct(-100..100)
    Ports(u8),      // bitmask
}

/// ui_model のカテゴリ色 RGB を slint の `Color` へ変換する。
fn tint(k: Kind) -> Color {
    let (r, g, b) = k.rgb();
    Color::from_rgb_u8(r, g, b)
}

/// ui_model の値整形（`core::fmt::Write`）を slint の `SharedString` へ受ける。
fn value_text(c: &ChannelState) -> SharedString {
    let mut s = String::new();
    let _ = c.write_value(&mut s);
    s.into()
}

/// CONTROL 画面のチャンネル一覧 + 選択中詳細を UI に反映する。
fn refresh_control(ui: &AppWindow, st: &AppState) {
    let items: Vec<ChannelItem> = st
        .chans
        .iter()
        .map(|c| ChannelItem {
            name: c.name.into(),
            state: if c.on { "ON".into() } else { "OFF".into() },
            value: value_text(c),
            tint: tint(c.kind),
        })
        .collect();
    ui.set_channels(ModelRc::new(VecModel::from(items)));
    ui.set_ch_sel(st.ch_sel as i32);
    let c = &st.chans[st.ch_sel];
    ui.set_ch_title(format!("{} {}", c.name, c.kind.label()).into());
    ui.set_ch_state(if c.on { "ON".into() } else { "OFF".into() });
    ui.set_ch_valuetext(value_text(c));
    ui.set_ch_value(c.gauge());
    ui.set_ch_tint(tint(c.kind));
}

/// 選択中チャンネルの状態を BLE ワーカーへ送る（ON なら値、OFF なら中立）。
fn send_selected(st: &AppState, tx: &Sender<Cmd>) {
    let c = st.chans[st.ch_sel];
    let v = c.output_value();
    let _ = match c.kind {
        Kind::Motor => tx.send(Cmd::Motor(c.ch, v)),
        Kind::Servo => tx.send(Cmd::Servo(c.ch, v)),
        Kind::Port => tx.send(Cmd::Ports(ui_model::ports_mask(&st.chans))),
    };
}

fn main() {
    let ui = AppWindow::new().unwrap();

    // チャンネル既定構成は wio 版と共有（サーボ既定 ON、LED/モーター OFF、実機準拠の並び）。
    let chans = ui_model::default_channels();
    let state = Rc::new(RefCell::new(AppState { chans, ch_sel: 0 }));

    // BLE ワーカースレッド。
    let (tx, rx) = mpsc::channel::<Cmd>();
    let ui_weak = ui.as_weak();
    thread::spawn(move || ble_worker(rx, ui_weak));

    // 初期 UI。
    ui.set_screen(0);
    ui.set_connected(false);
    ui.set_battery("--".into());
    ui.set_scanning(true);
    ui.set_dev_status("scanning...".into());
    ui.set_dev_name("(scanning)".into());
    ui.set_dev_rssi("".into());
    refresh_control(&ui, &state.borrow());
    let _ = tx.send(Cmd::Scan); // 起動時スキャン。

    // キーボード入力（action 番号は Wio のボタンと同じ 0-7）。
    let st = state.clone();
    let uw = ui.as_weak();
    ui.on_action(move |action| {
        let ui = uw.unwrap();
        let mut st = st.borrow_mut();
        let a = action as usize;
        let scr = ui.get_screen();
        match a {
            0 => ui.set_screen(0),
            1 => {
                if ui.get_connected() {
                    ui.set_screen(1);
                }
            }
            2 => ui.set_screen(2),
            _ if scr == 0 => {
                let count = ui.get_devices().row_count() as i32;
                match a {
                    3 if count > 0 => {
                        let sel = (ui.get_dev_sel() + count - 1) % count;
                        ui.set_dev_sel(sel);
                    }
                    4 if count > 0 => {
                        let sel = (ui.get_dev_sel() + 1) % count;
                        ui.set_dev_sel(sel);
                    }
                    6 => {
                        ui.set_scanning(true);
                        ui.set_dev_status("scanning...".into());
                        let _ = tx.send(Cmd::Scan);
                    }
                    7 => {
                        if ui.get_connected() {
                            let _ = tx.send(Cmd::Disconnect);
                        } else if count > 0 {
                            ui.set_dev_status("connecting...".into());
                            let _ = tx.send(Cmd::Connect {
                                index: ui.get_dev_sel().max(0) as usize,
                                snapshot: st.chans.to_vec(),
                            });
                        }
                    }
                    _ => {}
                }
            }
            _ if scr == 1 => {
                let n = st.chans.len();
                match a {
                    3 => {
                        st.ch_sel = ui_model::cycle_prev(st.ch_sel, n);
                        refresh_control(&ui, &st);
                    }
                    4 => {
                        st.ch_sel = ui_model::cycle_next(st.ch_sel, n);
                        refresh_control(&ui, &st);
                    }
                    5 => {
                        let sel = st.ch_sel;
                        if st.chans[sel].nudge(-1) {
                            refresh_control(&ui, &st);
                            send_selected(&st, &tx);
                        }
                    }
                    6 => {
                        let sel = st.ch_sel;
                        if st.chans[sel].nudge(1) {
                            refresh_control(&ui, &st);
                            send_selected(&st, &tx);
                        }
                    }
                    7 => {
                        let sel = st.ch_sel;
                        st.chans[sel].toggle();
                        refresh_control(&ui, &st);
                        send_selected(&st, &tx);
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    });

    ui.run().unwrap();
}

// ===== BLE ワーカースレッド（tokio） =====

fn ble_worker(rx: mpsc::Receiver<Cmd>, ui: Weak<AppWindow>) {
    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .unwrap();
    // 直近スキャンの DiscoveredDevice を保持し、それに直接接続する（接続時に再スキャン
    // しないので取りこぼしによる DeviceNotFound が起きない）。切断時に再スキャンして
    // 一覧を最新化するため、切断後に古い Peripheral を使い回すこともない。
    let mut devices: Vec<DiscoveredDevice> = Vec::new();
    let mut bcore: Option<Bcore> = None;

    loop {
        match rx.recv_timeout(Duration::from_secs(3)) {
            Ok(Cmd::Scan) => {
                // BlueZ/ドングルはコールドスタート時、最初の数回の短いスキャンでは
                // デバイスを surface しきれないことがある（bluetoothd のキャッシュが
                // 温まるまで数ラウンドかかる）。見つかるまで自動でリトライし、温まって
                // いれば 1 回で返す（早期終了）。手動で再スキャンを連打する必要をなくす。
                devices = scan_until_found(&rt, SCAN_ATTEMPTS);
                push_devices(&ui, &devices);
            }
            Ok(Cmd::Connect { index, snapshot }) => {
                if index < devices.len() {
                    let dev = devices.remove(index);
                    match rt.block_on(dev.connect()) {
                        Ok(bc) => {
                            // 既定 ON のサーボ等を適用。
                            for s in &snapshot {
                                let v = s.output_value();
                                match s.kind {
                                    Kind::Servo => {
                                        let _ = rt
                                            .block_on(bc.set_servo(s.ch, (v as f32 - 90.0) / 90.0));
                                    }
                                    Kind::Motor => {
                                        let _ = rt.block_on(bc.set_motor(s.ch, v as f32 / 100.0));
                                    }
                                    Kind::Port => {}
                                }
                            }
                            let _ = rt.block_on(bc.set_port(ui_model::ports_mask(&snapshot)));
                            bcore = Some(bc);
                            set_connected(&ui, true, true);
                        }
                        Err(e) => {
                            eprintln!("[desktop] connect failed: {e:?}");
                            set_connected(&ui, false, false);
                            devices = rescan(&rt);
                            push_devices(&ui, &devices);
                        }
                    }
                }
            }
            Ok(Cmd::Disconnect) => {
                if let Some(bc) = bcore.take() {
                    let _ = rt.block_on(bc.disconnect());
                }
                set_connected(&ui, false, false);
                // 次回接続用に一覧を最新化（古い Peripheral を使い回さない）。
                devices = rescan(&rt);
                push_devices(&ui, &devices);
            }
            Ok(Cmd::Servo(ch, deg)) => {
                if let Some(bc) = &bcore {
                    let _ = rt.block_on(bc.set_servo(ch, (deg as f32 - 90.0) / 90.0));
                }
            }
            Ok(Cmd::Motor(ch, pct)) => {
                if let Some(bc) = &bcore {
                    let _ = rt.block_on(bc.set_motor(ch, pct as f32 / 100.0));
                }
            }
            Ok(Cmd::Ports(mask)) => {
                if let Some(bc) = &bcore {
                    let _ = rt.block_on(bc.set_port(mask));
                }
            }
            Err(RecvTimeoutError::Timeout) => {
                // 接続中は周期的にバッテリを読み、失敗したら切断とみなす。
                if let Some(bc) = &bcore {
                    match rt.block_on(bc.battery_mv()) {
                        Ok(mv) => push_battery(&ui, Some(mv)),
                        Err(_) => {
                            bcore = None;
                            push_battery(&ui, None);
                            set_connected(&ui, false, false);
                            devices = rescan(&rt);
                            push_devices(&ui, &devices);
                        }
                    }
                }
            }
            Err(RecvTimeoutError::Disconnected) => break,
        }
    }
}

/// 起動時・手動スキャンのリトライ回数。コールドスタートで bluetoothd の探索が
/// 温まるまで数ラウンドかかるため、見つかるまで最大この回数だけ繰り返す。
const SCAN_ATTEMPTS: u8 = 4;

/// 1 台以上見つかるまで `rescan` を最大 `attempts` 回繰り返す（早期終了）。
/// 温まっていれば初回（3 秒）で返り、コールド時のみ自動で繰り返す。
fn scan_until_found(rt: &tokio::runtime::Runtime, attempts: u8) -> Vec<DiscoveredDevice> {
    for attempt in 1..=attempts {
        let found = rescan(rt);
        if !found.is_empty() {
            return found;
        }
        eprintln!("[desktop] scan attempt {attempt}/{attempts}: none yet");
    }
    Vec::new()
}

/// 新規スキャンして DiscoveredDevice 一覧を返す（起動時・切断時の再取得用）。
fn rescan(rt: &tokio::runtime::Runtime) -> Vec<DiscoveredDevice> {
    eprintln!("[desktop] scan start (3s)...");
    match rt.block_on(scan(Duration::from_secs(3))) {
        Ok(found) => {
            eprintln!("[desktop] scan done: {} device(s)", found.len());
            for d in &found {
                eprintln!("  - {} [{}] via {}", d.name, d.address, d.adapter);
            }
            found
        }
        Err(e) => {
            eprintln!("[desktop] scan failed: {e:?}");
            Vec::new()
        }
    }
}

/// 発見デバイスを UI の一覧へ反映する（UI スレッドで実行）。
fn push_devices(ui: &Weak<AppWindow>, devices: &[DiscoveredDevice]) {
    let list: Vec<(String, String)> = devices
        .iter()
        .map(|d| (d.name.clone(), d.address.clone()))
        .collect();
    let ui = ui.clone();
    let _ = slint::invoke_from_event_loop(move || {
        if let Some(ui) = ui.upgrade() {
            let n = list.len();
            let items: Vec<DeviceItem> = list
                .iter()
                .map(|(name, _addr)| DeviceItem {
                    name: name.as_str().into(),
                    rssi: "".into(),
                })
                .collect();
            ui.set_devices(ModelRc::new(VecModel::from(items)));
            ui.set_dev_sel(0);
            ui.set_scanning(false);
            ui.set_dev_status(if n > 0 { "Ready" } else { "no bCore" }.into());
            ui.set_dev_name(
                list.first().map(|(n, _)| n.as_str()).unwrap_or("(none)").into(),
            );
            ui.set_dev_rssi(list.first().map(|(_, a)| a.as_str()).unwrap_or("").into());
        }
    });
}

/// 接続状態を UI へ反映する。`go_control` なら CONTROL 画面へ遷移。
fn set_connected(ui: &Weak<AppWindow>, connected: bool, go_control: bool) {
    let ui = ui.clone();
    let _ = slint::invoke_from_event_loop(move || {
        if let Some(ui) = ui.upgrade() {
            ui.set_connected(connected);
            if connected && go_control {
                ui.set_screen(1);
                ui.set_dev_status("connected".into());
            } else if !connected {
                ui.set_screen(0);
                ui.set_battery("--".into());
                ui.set_dev_status("disconnected".into());
            }
        }
    });
}

fn push_battery(ui: &Weak<AppWindow>, mv: Option<u16>) {
    let ui = ui.clone();
    let _ = slint::invoke_from_event_loop(move || {
        if let Some(ui) = ui.upgrade() {
            match mv {
                Some(mv) => ui.set_battery(format!("{}.{:02}V", mv / 1000, (mv % 1000) / 10).into()),
                None => ui.set_battery("--".into()),
            }
        }
    });
}
