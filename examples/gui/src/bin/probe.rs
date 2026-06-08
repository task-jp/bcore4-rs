//! Wio Terminal ネイティブファーム — RTL8720DN を BLE central として駆動する。
//!
//! ATSAMD51 から RTL8720DN へ SERCOM0 UART(614400 8N1) 上の eRPC で BLE を制御する。
//!
//! ## トランスポート
//! 受信は **SERCOM0_2(RXC) 割り込み**で 1 バイトずつリングバッファに取り込む
//! （ポーリングでは取りこぼして受信できなかった）。送信はポーリング(TX は問題なし)。
//! 受信リングから [`bcore::erpc::server::read_message`] でフレームを取り出し、
//! Reply / Callback に振り分ける。
//!
//! ## 検証段階
//! `DIAG_GETVERSION=true` の間は System/GetVersion(service=1,req=1) を送って生応答を
//! ダンプする（トランスポート確認）。false で BLE 初期化シーケンスを実行する。
#![no_std]
#![no_main]
#![allow(static_mut_refs)]

use core::sync::atomic::{AtomicUsize, Ordering};

use panic_halt as _;
use wio_terminal as wio;

use cortex_m::peripheral::NVIC;

use wio::entry;
use wio::hal::clock::GenericClockController;
use wio::hal::delay::Delay;
use wio::hal::sercom::{uart, IoSet2, Sercom0};
use wio::hal::usb::UsbBus;
use wio::pac::{interrupt, CorePeripherals, Peripherals};
use wio::prelude::*;

use embedded_hal_nb::serial::{Read, Write};

use usb_device::bus::UsbBusAllocator;
use usb_device::prelude::*;
use usbd_serial::{SerialPort, USB_CLASS_CDC};

use bcore::erpc::ble::{self, ErpcError, Sequence};
use bcore::erpc::server::{self, Incoming};
use bcore::erpc::transport::FrameError;

/// true: System/GetVersion を送って生応答ダンプ（トランスポート検証）。
/// false: BLE 初期化シーケンス。
const DIAG_GETVERSION: bool = false;

type WifiPads = uart::Pads<Sercom0, IoSet2, wio::aliases::WifiRx, wio::aliases::WifiTx>;
type WifiUart = uart::Uart<uart::Config<WifiPads>, uart::Duplex>;
type WifiUartRx = uart::Uart<uart::Config<WifiPads>, uart::RxDuplex>;
type WifiUartTx = uart::Uart<uart::Config<WifiPads>, uart::TxDuplex>;

// ---- 受信リングバッファ（SPSC: ISR が生産、メインが消費）----
const RING: usize = 2048;
static mut RX_RING: [u8; RING] = [0u8; RING];
static RX_HEAD: AtomicUsize = AtomicUsize::new(0); // ISR が書く
static RX_TAIL: AtomicUsize = AtomicUsize::new(0); // メインが書く
/// RX 半分は ISR が所有する。
static mut UART_RX: Option<WifiUartRx> = None;

#[interrupt]
fn SERCOM0_2() {
    // RXC 割り込み: 受信したバイトを全部リングへ。
    unsafe {
        if let Some(rx) = UART_RX.as_mut() {
            while let Ok(b) = Read::read(rx) {
                let head = RX_HEAD.load(Ordering::Relaxed);
                let next = (head + 1) % RING;
                if next != RX_TAIL.load(Ordering::Acquire) {
                    RX_RING[head] = b;
                    RX_HEAD.store(next, Ordering::Release);
                }
                // リング満杯なら捨てる（ここでは溢れない想定）。
            }
        }
    }
}

/// リングから 1 バイト取り出す。
fn ring_pop() -> Option<u8> {
    let tail = RX_TAIL.load(Ordering::Relaxed);
    if tail == RX_HEAD.load(Ordering::Acquire) {
        return None;
    }
    let b = unsafe { RX_RING[tail] };
    RX_TAIL.store((tail + 1) % RING, Ordering::Release);
    Some(b)
}

#[entry]
fn main() -> ! {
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
    let sets = wio::Pins::new(peripherals.port).split();

    let mut user_led = sets.user_led.into_push_pull_output();
    user_led.set_low().ok();

    // --- USB-CDC（ポーリング駆動ログ）---
    let bus_allocator = unsafe {
        USB_ALLOCATOR = Some(sets.usb.usb_allocator(
            peripherals.usb,
            &mut clocks,
            &mut peripherals.mclk,
        ));
        USB_ALLOCATOR.as_ref().unwrap()
    };
    unsafe {
        USB_SERIAL = Some(SerialPort::new(bus_allocator));
        USB_BUS = Some(
            UsbDeviceBuilder::new(bus_allocator, UsbVidPid(0x16c0, 0x27dd))
                .strings(&[StringDescriptors::new(LangID::EN)
                    .manufacturer("bcore")
                    .product("bcore-gui")
                    .serial_number("BLE")])
                .expect("usb strings")
                .device_class(USB_CLASS_CDC)
                .build(),
        );
    }

    delay_pump(&mut delay, 2500);
    log("\r\n=== bcore-gui (wio): RTL8720DN BLE central (interrupt RX) ===\r\n");

    // --- SERCOM0 UART 構成 ---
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
    delay_pump(&mut delay, 100);
    wifi_pwr.set_high().ok();
    delay_pump(&mut delay, 200);

    let mut uart: WifiUart = uart_cfg.enable();
    uart.enable_interrupts(uart::Flags::RXC);
    let (rx, tx) = uart.split();
    unsafe {
        UART_RX = Some(rx);
        core.NVIC.set_priority(interrupt::SERCOM0_2, 1);
        NVIC::unmask(interrupt::SERCOM0_2);
    }
    let mut tx: WifiUartTx = tx;
    log("UART up (RXC IRQ armed); waiting for RTL boot...\r\n");
    delay_pump(&mut delay, 1500); // RTL ファーム起動待ち。

    if DIAG_GETVERSION {
        diag_getversion(&mut tx, &mut delay);
    }

    // --- BLE 初期化 → scan で bCore 検出 → le_connect → コールバックダンプ ---
    let mut seq = Sequence::new();
    user_led.set_high().ok();
    run_ble_init(&mut tx, &mut seq, &mut delay);
    scan_find_connect(&mut tx, &mut seq, &mut delay);
}

/// scan して bCore を見つけ、le_connect し、接続後のコールバックをダンプする。
fn scan_find_connect(tx: &mut WifiUartTx, seq: &mut Sequence, delay: &mut Delay) -> ! {
    log("--- le_scan_start ---\r\n");
    transact(tx, "le_scan_start", |s, o| ble::encode_le_scan_start(s, o), seq, delay);
    log("--- scanning for bCore ---\r\n");

    // bCore の scan-info コールバックを探し、bd_addr / addr_type を得る。
    let (addr, addr_type) = match find_bcore(tx, delay) {
        Some(v) => v,
        None => {
            log("bCore NOT found (timeout)\r\n");
            loop {
                pump_usb();
                delay.delay_us(200u8);
            }
        }
    };
    log("bCore found! addr=");
    for i in (0..6).rev() {
        log_hex(addr[i]);
        if i > 0 {
            log(":");
        }
    }
    log(" type=");
    log_u32(addr_type as u32);
    log("\r\n");

    transact(tx, "le_scan_stop", |s, o| ble::encode_le_scan_stop(s, o), seq, delay);

    // le_connect（init_phys=1=1M, remote_bd, remote_bd_type, local_bd_type=0, scan_timeout=1000）
    let mut out = [0u8; 64];
    let n = ble::encode_le_connect(seq.next_seq(), 1, &addr, addr_type as i32, 0, 1000, &mut out)
        .unwrap();
    tx_write(tx, &out[..n]);
    log("le_connect sent\r\n");
    match read_reply(tx, delay) {
        Some(l) => {
            log("le_connect reply OK body=");
            log_u32(l as u32);
            log("B\r\n");
        }
        None => log("le_connect: TIMEOUT\r\n"),
    }

    // 接続確立コールバックをダンプ（conn_id / 接続状態の実測用）。
    log("--- connection callbacks ---\r\n");
    dump_until_idle(tx, delay, 60_000);
    delay_pump(delay, 2000); // 接続確立を待つ（公式 BLEClient と同様）。

    // 接続したアドレスから conn_id を取得（0 決め打ちは discovery 空振りの原因）。
    let mut o = [0u8; 64];
    let n = ble::encode_le_get_conn_id(seq.next_seq(), &addr, addr_type, &mut o).unwrap();
    tx_write(tx, &o[..n]);
    let mut cidbuf = [0u8; 16];
    let conn_id = match read_reply_into(tx, delay, &mut cidbuf) {
        Some(l) => {
            log("get_conn_id reply=");
            for &b in &cidbuf[..l] {
                log_hex(b);
                log(" ");
            }
            log("\r\n");
            cidbuf[0] // 応答先頭が out パラメータ conn_id。
        }
        None => {
            log("get_conn_id: TIMEOUT\r\n");
            0
        }
    };
    log("conn_id=");
    log_u32(conn_id as u32);
    log("\r\n");

    // --- GATT client 初期化 → discovery ---

    let n = ble::encode_ble_client_init(seq.next_seq(), 1, &mut o).unwrap();
    tx_write(tx, &o[..n]);
    log("client_init: ");
    log_reply(tx, delay);

    let n = ble::encode_ble_add_client(seq.next_seq(), 0, 1, &mut o).unwrap();
    tx_write(tx, &o[..n]);
    let mut rb = [0u8; 32];
    let client_id = match read_reply_into(tx, delay, &mut rb) {
        Some(l) if l >= 1 => {
            log("add_client OK, client_id=");
            log_u32(rb[0] as u32);
            log("\r\n");
            rb[0]
        }
        _ => {
            log("add_client: no reply, assume client_id=0\r\n");
            0
        }
    };

    // 公式は prim_srv_disc → SRV_DONE 待ち → char disc だが、GATT クライアントは
    // discovery を 1 つしか同時に走らせられず、完了待ちをしないと次がビジーで無応答に
    // なる。全特性ハンドルが欲しいだけなので char_disc(1..0xffff) を単独で実行する。
    // 全特性 discovery（app_id=0 でコールバック転送が効く）。各特性の
    // 宣言ハンドル + properties + 値ハンドル + UUID が gattc コールバックで返る。
    let n = ble::encode_all_char_discovery(seq.next_seq(), conn_id, client_id, 1, 0xffff, &mut o)
        .unwrap();
    tx_write(tx, &o[..n]);
    log("char_disc cause=");
    let mut cb = [0u8; 16];
    match read_reply_into(tx, delay, &mut cb) {
        Some(l) => {
            for &b in &cb[..l] {
                log_hex(b);
                log(" ");
            }
            log("\r\n");
        }
        None => log("TIMEOUT\r\n"),
    }

    // char discovery 結果から bCore サーボ特性(389CAAF4)の値ハンドルを抽出する。
    // （モーター出力には何も繋がっていないので、繋がっているサーボ Srv1=ch0 を動かす）。
    // BLE 上の 128bit UUID はリトルエンディアン。
    const SERVO_UUID_LE: [u8; 16] = [
        0x55, 0x46, 0xe1, 0xcc, 0x54, 0xc9, 0x9d, 0x95, 0x3b, 0x4d, 0x3f, 0x84, 0xf4, 0xaa, 0x9c,
        0x38,
    ];
    let servo_handle = find_char_handle(tx, delay, &SERVO_UUID_LE);
    match servo_handle {
        Some(h) => {
            log("servo value handle=0x");
            log_hex((h >> 8) as u8);
            log_hex(h as u8);
            log("\r\n");
            control_servo(tx, seq, delay, conn_id, client_id, h);
        }
        None => log("servo handle NOT found\r\n"),
    }

    // 後始末: 切断して bCore を広告状態に戻す。
    let mut o = [0u8; 32];
    if let Ok(n) = ble::encode_le_disconnect(seq.next_seq(), conn_id, &mut o) {
        tx_write(tx, &o[..n]);
        log("disconnected\r\n");
    }
    log("=== DONE ===\r\n");
    let mut on = false;
    loop {
        on = !on;
        pump_usb();
        delay_pump(delay, 500);
        let _ = on;
    }
}

/// char discovery コールバックを読み、指定 UUID の特性の**値ハンドル**を返す。
/// gattc コールバック本体に `... <value_handle:u16><uuid:16> ...` が並ぶので、
/// UUID の直前 2byte を値ハンドルとして取り出す。
fn find_char_handle(tx: &mut WifiUartTx, delay: &mut Delay, uuid_le: &[u8; 16]) -> Option<u16> {
    use bcore::erpc::transport;
    let mut scratch = [0u8; 512];
    let mut len = 0usize;
    let mut idle: u32 = 0;
    loop {
        match transport::read_frame(&scratch[..len]) {
            Ok((codec_msg, consumed)) => {
                if let Ok(Incoming::Callback { header, body }) = server::classify(codec_msg) {
                    reply_callback(tx, &header);
                    // 本体内で UUID を探し、直前 2byte を値ハンドルとする。
                    if body.len() >= 18 {
                        for i in 2..=body.len() - 16 {
                            if &body[i..i + 16] == uuid_le {
                                let handle = u16::from_le_bytes([body[i - 2], body[i - 1]]);
                                return Some(handle);
                            }
                        }
                    }
                }
                shift(&mut scratch, &mut len, consumed);
                idle = 0;
            }
            Err(_) => {
                if let Some(b) = ring_pop() {
                    if len < scratch.len() {
                        scratch[len] = b;
                        len += 1;
                    } else {
                        len = 0;
                    }
                    idle = 0;
                } else {
                    pump_usb();
                    delay.delay_us(50u8);
                    idle += 1;
                    if idle > 1_500_000 {
                        return None;
                    }
                }
            }
        }
    }
}

/// サーボ ch0(Srv1) を attr_write で左右にスイープして、目視で動きを確認できるようにする。
fn control_servo(
    tx: &mut WifiUartTx,
    seq: &mut Sequence,
    delay: &mut Delay,
    conn_id: u8,
    client_id: u8,
    handle: u16,
) {
    // サーボ位置: 0x00=端 / 0x80=中央 / 0xFF=反対端。payload=[channel=0, position]。
    // 書込みは Command(応答なし)。
    let write_servo = |tx: &mut WifiUartTx, seq: &mut Sequence, delay: &mut Delay, pos: u8| {
        let mut wb = [0u8; 64];
        let payload = [0x00u8, pos];
        if let Ok(n) = ble::encode_attr_write(
            seq.next_seq(),
            conn_id,
            client_id,
            ble::WriteType::Command,
            handle,
            &payload,
            &mut wb,
        ) {
            tx_write(tx, &wb[..n]);
            log("servo pos=0x");
            log_hex(pos);
            log(": ");
            log_reply(tx, delay);
        }
    };

    // 端→中央→反対端→中央 を繰り返し、サーボアームを大きく振る。
    for i in 0..8u32 {
        log("sweep ");
        log_u32(i);
        log("\r\n");
        write_servo(tx, seq, delay, 0x10); // ほぼ端
        delay_pump(delay, 900);
        write_servo(tx, seq, delay, 0xf0); // 反対端
        delay_pump(delay, 900);
    }
    write_servo(tx, seq, delay, 0x80); // 中央に戻す
}

/// 呼び出しの Reply を待ち、OK/TIMEOUT をログする。
fn log_reply(tx: &mut WifiUartTx, delay: &mut Delay) {
    match read_reply(tx, delay) {
        Some(l) => {
            log("OK body=");
            log_u32(l as u32);
            log("B\r\n");
        }
        None => log("TIMEOUT\r\n"),
    }
}

/// Reply を待ち、本体を out にコピーして長さを返す。コールバックには応答する。
fn read_reply_into(tx: &mut WifiUartTx, delay: &mut Delay, out: &mut [u8]) -> Option<usize> {
    let mut scratch = [0u8; 512];
    let mut len = 0usize;
    let mut idle: u32 = 0;
    loop {
        match server::read_message(&scratch[..len]) {
            Ok((Incoming::Reply { body, .. }, _)) => {
                let n = body.len().min(out.len());
                out[..n].copy_from_slice(&body[..n]);
                return Some(n);
            }
            Ok((Incoming::Callback { header, .. }, consumed)) => {
                reply_callback(tx, &header);
                shift(&mut scratch, &mut len, consumed);
                continue;
            }
            Ok((Incoming::Other { .. }, consumed)) => {
                shift(&mut scratch, &mut len, consumed);
                continue;
            }
            Err(ErpcError::Frame(FrameError::Incomplete)) => {}
            Err(_) => {
                if len > 0 {
                    shift(&mut scratch, &mut len, 1);
                }
            }
        }
        if let Some(b) = ring_pop() {
            if len < scratch.len() {
                scratch[len] = b;
                len += 1;
            }
            idle = 0;
        } else {
            pump_usb();
            delay.delay_us(50u8);
            idle += 1;
            if idle > 40_000 {
                return None;
            }
        }
    }
}

/// 受信フレームをダンプしつつ、無受信が `max_idle` 続いたら戻る（接続後の実測用）。
fn dump_until_idle(tx: &mut WifiUartTx, delay: &mut Delay, max_idle: u32) {
    use bcore::erpc::transport;
    let mut scratch = [0u8; 512];
    let mut len = 0usize;
    let mut idle: u32 = 0;
    loop {
        match transport::read_frame(&scratch[..len]) {
            Ok((codec_msg, consumed)) => {
                log("C[");
                log_u32(codec_msg.len() as u32);
                log("] ");
                for &b in codec_msg {
                    log_hex(b);
                    log(" ");
                }
                log("\r\n");
                if let Ok(Incoming::Callback { header, .. }) = server::classify(codec_msg) {
                    reply_callback(tx, &header);
                }
                shift(&mut scratch, &mut len, consumed);
                idle = 0;
                delay_pump(delay, 60);
            }
            Err(_) => {
                if let Some(b) = ring_pop() {
                    if len < scratch.len() {
                        scratch[len] = b;
                        len += 1;
                    } else {
                        len = 0;
                    }
                    idle = 0;
                } else {
                    pump_usb();
                    delay.delay_us(20u8);
                    idle += 1;
                    if idle > max_idle {
                        return;
                    }
                }
            }
        }
    }
}

/// scan-info コールバックを読み、adv_data に "bCore_" を含むものの bd_addr/addr_type を返す。
fn find_bcore(tx: &mut WifiUartTx, delay: &mut Delay) -> Option<([u8; 6], u8)> {
    use bcore::erpc::transport;
    let mut scratch = [0u8; 512];
    let mut len = 0usize;
    let mut idle: u32 = 0;
    loop {
        match transport::read_frame(&scratch[..len]) {
            Ok((codec_msg, consumed)) => {
                if let Ok(Incoming::Callback { header, body }) = server::classify(codec_msg) {
                    reply_callback(tx, &header);
                    // CB_GAP_CALLBACK(func 2) の scan-info を解析。
                    if header.request == ble::func::CB_GAP_CALLBACK && body.len() >= 15 {
                        let dlen = body[14] as usize;
                        let end = (15 + dlen).min(body.len());
                        let adv = &body[15..end];
                        if contains_bcore(adv) {
                            let mut addr = [0u8; 6];
                            addr.copy_from_slice(&body[5..11]);
                            return Some((addr, body[11]));
                        }
                    }
                }
                shift(&mut scratch, &mut len, consumed);
            }
            Err(_) => {
                if let Some(b) = ring_pop() {
                    if len < scratch.len() {
                        scratch[len] = b;
                        len += 1;
                    } else {
                        len = 0;
                    }
                    idle = 0;
                } else {
                    pump_usb();
                    delay.delay_us(100u8);
                    idle += 1;
                    if idle > 2_000_000 {
                        return None;
                    }
                }
            }
        }
    }
}

/// adv_data に "bCore_"(62 43 6f 72 65 5f) を含むか。
fn contains_bcore(adv: &[u8]) -> bool {
    const PAT: &[u8; 6] = b"bCore_";
    adv.windows(PAT.len()).any(|w| w == PAT)
}

/// コールバック（service 13）に成功応答を返す。
fn reply_callback(tx: &mut WifiUartTx, header: &bcore::erpc::codec::MsgHeader) {
    let mut rep = [0u8; 32];
    if let Ok(n) = server::encode_callback_result(header, server::APP_RESULT_SUCCESS, &mut rep) {
        tx_write(tx, &rep[..n]);
    }
}

/// System/GetVersion を送って生応答を 16 進ダンプ（トランスポート検証）。
fn diag_getversion(tx: &mut WifiUartTx, delay: &mut Delay) -> ! {
    use bcore::erpc::codec::{MsgHeader, MsgType, Writer};
    use bcore::erpc::transport;
    let hdr = MsgHeader {
        msg_type: MsgType::Invocation,
        service: 1,
        request: 1,
        sequence: 0,
    };
    let mut body = [0u8; 16];
    let blen = Writer::new(&mut body, &hdr).map(|w| w.position()).unwrap_or(0);
    let mut frame = [0u8; 32];
    let n = transport::write_frame(&body[..blen], &mut frame).unwrap_or(0);

    log("DIAG: sending GetVersion: ");
    for &b in &frame[..n] {
        log_hex(b);
        log(" ");
    }
    log("\r\nRX:\r\n");
    tx_write(tx, &frame[..n]);

    let mut cnt: u32 = 0;
    let mut since_send: u32 = 0;
    loop {
        if let Some(b) = ring_pop() {
            log_hex(b);
            log(" ");
            cnt += 1;
            if cnt % 16 == 0 {
                log("\r\n");
            }
            since_send = 0;
        } else {
            pump_usb();
            delay.delay_us(50u8);
            since_send += 1;
            if since_send > 40_000 {
                since_send = 0;
                log("\r\n[resend]\r\n");
                tx_write(tx, &frame[..n]);
            }
        }
    }
}

/// BLE 初期化シーケンス（ble_init→ble_start→le_gap_init）を 1 周。
fn run_ble_init(tx: &mut WifiUartTx, seq: &mut Sequence, delay: &mut Delay) {
    log("--- ble init seq ---\r\n");
    transact(tx, "ble_init", |s, o| ble::encode_ble_init(s, o), seq, delay);
    transact(tx, "ble_start", |s, o| ble::encode_ble_start(s, o), seq, delay);
    transact(tx, "le_gap_init", |s, o| ble::encode_le_gap_init(s, 1, o), seq, delay);
}

/// 呼び出しを送って Reply を受け取るまでリングを読む。
fn transact(
    tx: &mut WifiUartTx,
    name: &str,
    encode: impl FnOnce(u32, &mut [u8]) -> Result<usize, ErpcError>,
    seq: &mut Sequence,
    delay: &mut Delay,
) {
    let mut out = [0u8; 128];
    let n = match encode(seq.next_seq(), &mut out) {
        Ok(n) => n,
        Err(_) => {
            log(name);
            log(": encode error\r\n");
            return;
        }
    };
    tx_write(tx, &out[..n]);
    log(name);
    match read_reply(tx, delay) {
        Some(len) => {
            log(": reply OK, body=");
            log_u32(len as u32);
            log("B\r\n");
        }
        None => log(": TIMEOUT\r\n"),
    }
}

/// リングから 1 フレーム読んで Reply を待つ。コールバックには応答を返す。
fn read_reply(tx: &mut WifiUartTx, delay: &mut Delay) -> Option<usize> {
    let mut scratch = [0u8; 512];
    let mut len = 0usize;
    let mut idle: u32 = 0;
    loop {
        match server::read_message(&scratch[..len]) {
            Ok((Incoming::Reply { body, .. }, _)) => return Some(body.len()),
            Ok((Incoming::Callback { header, .. }, consumed)) => {
                let mut rep = [0u8; 32];
                if let Ok(n) =
                    server::encode_callback_result(&header, server::APP_RESULT_SUCCESS, &mut rep)
                {
                    tx_write(tx, &rep[..n]);
                }
                shift(&mut scratch, &mut len, consumed);
                continue;
            }
            Ok((Incoming::Other { .. }, consumed)) => {
                shift(&mut scratch, &mut len, consumed);
                continue;
            }
            Err(ErpcError::Frame(FrameError::Incomplete)) => {}
            Err(_) => {
                if len > 0 {
                    shift(&mut scratch, &mut len, 1);
                }
            }
        }
        if let Some(b) = ring_pop() {
            if len < scratch.len() {
                scratch[len] = b;
                len += 1;
            }
            idle = 0;
        } else {
            pump_usb();
            delay.delay_us(50u8);
            idle += 1;
            if idle > 40_000 {
                return None;
            }
        }
    }
}

fn shift(buf: &mut [u8], len: &mut usize, n: usize) {
    buf.copy_within(n..*len, 0);
    *len -= n;
}

/// フレームを TX へ送出（ポーリング）。
fn tx_write(tx: &mut WifiUartTx, data: &[u8]) {
    for &b in data {
        let _ = nb::block!(Write::write(tx, b));
    }
    let _ = nb::block!(Write::flush(tx));
}

// ---- USB-CDC ログ ----
static mut USB_ALLOCATOR: Option<UsbBusAllocator<UsbBus>> = None;
static mut USB_BUS: Option<UsbDevice<UsbBus>> = None;
static mut USB_SERIAL: Option<SerialPort<UsbBus>> = None;

fn pump_usb() {
    unsafe {
        if let (Some(dev), Some(serial)) = (USB_BUS.as_mut(), USB_SERIAL.as_mut()) {
            dev.poll(&mut [serial]);
        }
    }
}

fn log(s: &str) {
    let bytes = s.as_bytes();
    let mut off = 0;
    let mut guard = 0u32;
    while off < bytes.len() {
        pump_usb();
        let wrote = unsafe {
            match USB_SERIAL.as_mut() {
                Some(serial) => serial.write(&bytes[off..]).unwrap_or(0),
                None => return,
            }
        };
        if wrote > 0 {
            off += wrote;
            guard = 0;
        } else {
            guard += 1;
            if guard > 100_000 {
                break;
            }
        }
    }
    pump_usb();
}

fn log_u32(v: u32) {
    let mut buf = [0u8; 10];
    let mut i = buf.len();
    let mut n = v;
    loop {
        i -= 1;
        buf[i] = b'0' + (n % 10) as u8;
        n /= 10;
        if n == 0 {
            break;
        }
    }
    if let Ok(s) = core::str::from_utf8(&buf[i..]) {
        log(s);
    }
}

fn log_hex(b: u8) {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let buf = [HEX[(b >> 4) as usize], HEX[(b & 0x0F) as usize]];
    if let Ok(s) = core::str::from_utf8(&buf) {
        log(s);
    }
}

fn delay_pump(delay: &mut Delay, ms: u32) {
    for _ in 0..ms {
        delay.delay_us(1000u16);
        pump_usb();
    }
}
