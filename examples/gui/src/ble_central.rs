//! Wio から RTL8720DN を BLE central として駆動する eRPC ドライバ（GUI 共用）。
//!
//! `main.rs` と同じワイヤ手順（scan→le_connect→le_get_conn_id→client 初期化→
//! attr_write）を、ログ無し・再利用可能な [`BleCentral`] API にまとめたもの。
//! bCore4 の GATT 値ハンドルは実測済みの固定値（discovery 省略で接続を速くする）。
//!
//! 受信は SERCOM0_2(RXC) 割り込み + SPSC リングバッファ。送信はポーリング。
//! gui.rs から `#[path = "../ble_central.rs"] mod ble_central;` で取り込む。

use core::sync::atomic::{AtomicUsize, Ordering};

use cortex_m::peripheral::NVIC;
use wio_terminal as wio;

use wio::hal::delay::Delay;
use wio::hal::sercom::{uart, IoSet2, Sercom0};
use wio::pac::interrupt;
use wio::prelude::*;

use embedded_hal_nb::serial::{Read, Write};

use bcore::erpc::ble::{self, ErpcError, Sequence};
use bcore::erpc::server::{self, Incoming};
use bcore::erpc::transport::{self, FrameError};
use bcore::protocol;

pub type WifiPads = uart::Pads<Sercom0, IoSet2, wio::aliases::WifiRx, wio::aliases::WifiTx>;
pub type WifiUartRx = uart::Uart<uart::Config<WifiPads>, uart::RxDuplex>;
pub type WifiUartTx = uart::Uart<uart::Config<WifiPads>, uart::TxDuplex>;

// ---- 受信リングバッファ（SPSC: ISR が生産、メインが消費）----
const RING: usize = 2048;
static mut RX_RING: [u8; RING] = [0u8; RING];
static RX_HEAD: AtomicUsize = AtomicUsize::new(0);
static RX_TAIL: AtomicUsize = AtomicUsize::new(0);
static mut UART_RX: Option<WifiUartRx> = None;

#[interrupt]
fn SERCOM0_2() {
    unsafe {
        if let Some(rx) = (*core::ptr::addr_of_mut!(UART_RX)).as_mut() {
            while let Ok(b) = Read::read(rx) {
                let head = RX_HEAD.load(Ordering::Relaxed);
                let next = (head + 1) % RING;
                if next != RX_TAIL.load(Ordering::Acquire) {
                    (*core::ptr::addr_of_mut!(RX_RING))[head] = b;
                    RX_HEAD.store(next, Ordering::Release);
                }
            }
        }
    }
}

fn ring_pop() -> Option<u8> {
    let tail = RX_TAIL.load(Ordering::Relaxed);
    if tail == RX_HEAD.load(Ordering::Acquire) {
        return None;
    }
    let b = unsafe { (*core::ptr::addr_of!(RX_RING))[tail] };
    RX_TAIL.store((tail + 1) % RING, Ordering::Release);
    Some(b)
}

/// 受信半分(RX)を ISR に渡し、SERCOM0_2 割り込みを有効化する。
pub fn install_rx(rx: WifiUartRx, nvic: &mut NVIC) {
    unsafe {
        UART_RX = Some(rx);
        nvic.set_priority(interrupt::SERCOM0_2, 1);
        NVIC::unmask(interrupt::SERCOM0_2);
    }
}

// bCore4 の GATT 値ハンドル（実測済み・固定。char discovery 不要）。
const H_BATTERY: u16 = 0x001b; // Read
const H_MOTOR: u16 = 0x001e;
const H_PORT: u16 = 0x0021; // 1byte ビットマスク（4 ポート digital）
const H_SERVO: u16 = 0x0024;

/// scan で見つかった bCore 1 台分（名前は最大 24 byte の固定長）。
#[derive(Clone, Copy)]
pub struct FoundDevice {
    pub addr: [u8; 6],
    pub addr_type: u8,
    pub rssi: i8,
    pub name: [u8; 24],
    pub name_len: u8,
}

impl FoundDevice {
    pub const EMPTY: FoundDevice = FoundDevice {
        addr: [0; 6],
        addr_type: 0,
        rssi: 0,
        name: [0; 24],
        name_len: 0,
    };

    pub fn name_str(&self) -> &str {
        core::str::from_utf8(&self.name[..self.name_len as usize]).unwrap_or("?")
    }
}

/// RTL8720DN を BLE central として駆動するハンドル。
pub struct BleCentral {
    tx: WifiUartTx,
    seq: Sequence,
    conn_id: u8,
    client_id: u8,
    pub connected: bool,
    // poll()/read_battery が跨いで使う受信ストリームの部分フレーム保持。
    rx: [u8; 512],
    rx_len: usize,
}

impl BleCentral {
    /// TX を受け取り、BLE スタックを初期化（ble_init→ble_start→le_gap_init）する。
    pub fn new(tx: WifiUartTx, delay: &mut Delay) -> Self {
        let mut me = BleCentral {
            tx,
            seq: Sequence::new(),
            conn_id: 0,
            client_id: 0,
            connected: false,
            rx: [0u8; 512],
            rx_len: 0,
        };
        me.transact(|s, o| ble::encode_ble_init(s, o), delay);
        me.transact(|s, o| ble::encode_ble_start(s, o), delay);
        me.transact(|s, o| ble::encode_le_gap_init(s, 1, o), delay);
        // GATT クライアントは起動時に一度だけ初期化する（app_id=0 でないと discovery/
        // 通知が転送されない）。接続毎に再 init すると稼働中の接続を壊して切断される。
        me.transact(|s, o| ble::encode_ble_client_init(s, 1, o), delay);
        let mut out = [0u8; 64];
        let n = ble::encode_ble_add_client(me.seq.next_seq(), 0, 1, &mut out).unwrap();
        tx_write(&mut me.tx, &out[..n]);
        let mut rb = [0u8; 16];
        me.client_id = match read_reply_into(&mut me.tx, delay, &mut rb) {
            Some(l) if l >= 1 => rb[0],
            _ => 0,
        };
        me
    }

    /// 周囲を ~3 秒 scan し、見つかった bCore を `out` に重複なく詰める。返り値は件数。
    pub fn scan(&mut self, delay: &mut Delay, out: &mut [FoundDevice]) -> usize {
        self.transact(|s, o| ble::encode_le_scan_start(s, o), delay);
        let mut scratch = [0u8; 512];
        let mut len = 0usize;
        let mut count = 0usize;
        let mut idle: u32 = 0;
        loop {
            match transport::read_frame(&scratch[..len]) {
                Ok((codec_msg, consumed)) => {
                    if let Ok(Incoming::Callback { header, body }) = server::classify(codec_msg) {
                        reply_callback(&mut self.tx, &header);
                        if header.request == ble::func::CB_GAP_CALLBACK && body.len() >= 15 {
                            let dlen = body[14] as usize;
                            let end = (15 + dlen).min(body.len());
                            let adv = &body[15..end];
                            if let Some(nm) = ble::find_ad_local_name(adv) {
                                if nm.starts_with(b"bCore_") {
                                    let mut addr = [0u8; 6];
                                    addr.copy_from_slice(&body[5..11]);
                                    if count < out.len()
                                        && !out[..count].iter().any(|d| d.addr == addr)
                                    {
                                        let mut name = [0u8; 24];
                                        let nl = nm.len().min(name.len());
                                        name[..nl].copy_from_slice(&nm[..nl]);
                                        out[count] = FoundDevice {
                                            addr,
                                            addr_type: body[11],
                                            rssi: body[13] as i8,
                                            name,
                                            name_len: nl as u8,
                                        };
                                        count += 1;
                                    }
                                }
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
                    } else {
                        delay.delay_us(100u8);
                        idle += 1;
                        if idle > 30_000 {
                            break; // 無受信が ~3 秒続いたら走査終了。
                        }
                    }
                }
            }
        }
        self.transact(|s, o| ble::encode_le_scan_stop(s, o), delay);
        count
    }

    /// 指定アドレスへ接続し GATT クライアントを用意する。成功で true。
    pub fn connect_addr(&mut self, addr: &[u8; 6], addr_type: u8, delay: &mut Delay) -> bool {
        let mut out = [0u8; 64];
        let n = ble::encode_le_connect(self.seq.next_seq(), 1, addr, addr_type as i32, 0, 1000, &mut out)
            .unwrap();
        tx_write(&mut self.tx, &out[..n]);
        let _ = read_reply(&mut self.tx, delay);

        // 接続確立を待ち、間のコールバックを捌く（公式 BLEClient と同様 ~2s）。
        drain(&mut self.tx, delay, 60_000);
        delay_ms(delay, 2000);

        // 接続したアドレスから conn_id を取得。reply=[conn_id][bool]。
        // bool=0 は接続未確立（相手が居ない/電源OFF）なので接続失敗を返す。
        let n = ble::encode_le_get_conn_id(self.seq.next_seq(), addr, addr_type, &mut out).unwrap();
        tx_write(&mut self.tx, &out[..n]);
        let mut rb = [0u8; 16];
        let established = match read_reply_into(&mut self.tx, delay, &mut rb) {
            Some(l) if l >= 2 => {
                self.conn_id = rb[0];
                rb[1] != 0
            }
            _ => false,
        };
        if !established {
            self.rx_len = 0;
            self.connected = false;
            return false;
        }

        // GATT クライアント(client_id)は new() で初期化済み。ここでは再 init しない。
        self.rx_len = 0; // poll() 用ストリームを初期化。
        self.connected = true;
        true
    }

    /// 切断して bCore を広告状態に戻す。
    pub fn disconnect(&mut self, delay: &mut Delay) {
        if !self.connected {
            return;
        }
        let mut out = [0u8; 32];
        if let Ok(n) = ble::encode_le_disconnect(self.seq.next_seq(), self.conn_id, &mut out) {
            tx_write(&mut self.tx, &out[..n]);
            let _ = read_reply(&mut self.tx, delay);
        }
        self.connected = false;
        self.rx_len = 0;
    }

    /// モーター ch を -100..100% で駆動。
    pub fn set_motor(&mut self, ch: u8, pct: i32, delay: &mut Delay) {
        let byte = protocol::motor_byte_from_f32(pct as f32 / 100.0);
        self.write_attr(H_MOTOR, &[ch, byte], delay);
    }

    /// サーボ ch を 0..180 度で駆動（90=中央）。
    pub fn set_servo(&mut self, ch: u8, deg: i32, delay: &mut Delay) {
        let byte = protocol::servo_byte_from_f32((deg as f32 - 90.0) / 90.0);
        self.write_attr(H_SERVO, &[ch, byte], delay);
    }

    /// 4 ポートを 1byte ビットマスクで一括設定（bit0=port0..）。digital on/off。
    pub fn set_ports(&mut self, bitmask: u8, delay: &mut Delay) {
        self.write_attr(H_PORT, &[bitmask], delay);
    }

    /// バッテリ電圧を mV で読み出す。読めなければ None（接続喪失の検出にも使う）。
    pub fn read_battery_mv(&mut self, delay: &mut Delay) -> Option<u16> {
        if !self.connected {
            return None;
        }
        let mut out = [0u8; 32];
        let n = ble::encode_attr_read(self.seq.next_seq(), self.conn_id, self.client_id, H_BATTERY, &mut out)
            .unwrap();
        tx_write(&mut self.tx, &out[..n]);

        // 読み結果は gattc コールバック(func 3)。cause 等の非コールバックは読み飛ばす。
        // poll() が残した部分フレームを引き継ぎ、終了時に保存する。
        let mut scratch = [0u8; 512];
        let mut len = self.rx_len;
        scratch[..len].copy_from_slice(&self.rx[..len]);
        let mut idle: u32 = 0;
        let result = loop {
            match transport::read_frame(&scratch[..len]) {
                Ok((codec_msg, consumed)) => {
                    let mut found = None;
                    if let Ok(Incoming::Callback { header, body }) = server::classify(codec_msg) {
                        reply_callback(&mut self.tx, &header);
                        if header.request == ble::func::CB_GATTC_CALLBACK {
                            found = ble::parse_read_u16(body, H_BATTERY);
                        }
                    }
                    shift(&mut scratch, &mut len, consumed);
                    if found.is_some() {
                        break found;
                    }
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
                        delay.delay_us(100u8);
                        idle += 1;
                        if idle > 10_000 {
                            break None; // ~1 秒で諦め。
                        }
                    }
                }
            }
        };
        self.rx_len = len.min(self.rx.len());
        self.rx[..self.rx_len].copy_from_slice(&scratch[..self.rx_len]);
        result
    }

    fn write_attr(&mut self, handle: u16, data: &[u8], _delay: &mut Delay) {
        if !self.connected {
            return;
        }
        let mut wb = [0u8; 64];
        if let Ok(n) = ble::encode_attr_write(
            self.seq.next_seq(),
            self.conn_id,
            self.client_id,
            ble::WriteType::Command,
            handle,
            data,
            &mut wb,
        ) {
            // Command(応答不要)書込み。応答(cause)を待つと遅延/欠落でストールするため
            // 撃ちっぱなしにする。溜まった応答フレームは poll() がまとめて捨てる。
            tx_write(&mut self.tx, &wb[..n]);
        }
    }

    /// 受信リングに溜まった完了フレーム（撃ちっぱなし書込みの応答や通知）を
    /// 非ブロッキングで捌く。部分フレームは self.rx に保持して次回へ繰り越す。
    /// 制御ループから毎回呼ぶ。
    pub fn poll(&mut self) {
        let mut scratch = [0u8; 512];
        let mut len = self.rx_len;
        scratch[..len].copy_from_slice(&self.rx[..len]);
        loop {
            match transport::read_frame(&scratch[..len]) {
                Ok((codec_msg, consumed)) => {
                    if let Ok(Incoming::Callback { header, .. }) = server::classify(codec_msg) {
                        reply_callback(&mut self.tx, &header);
                    }
                    shift(&mut scratch, &mut len, consumed);
                }
                Err(_) => {
                    if let Some(b) = ring_pop() {
                        if len < scratch.len() {
                            scratch[len] = b;
                            len += 1;
                        } else {
                            len = 0; // 溢れたら再同期。
                        }
                    } else {
                        break; // リング空。部分フレームは保持。
                    }
                }
            }
        }
        self.rx_len = len.min(self.rx.len());
        self.rx[..self.rx_len].copy_from_slice(&scratch[..self.rx_len]);
    }

    /// 呼び出しを送り Reply を待つ（戻り値は捨てる）。コールバックには応答する。
    fn transact(
        &mut self,
        encode: impl FnOnce(u32, &mut [u8]) -> Result<usize, ErpcError>,
        delay: &mut Delay,
    ) {
        let mut out = [0u8; 128];
        if let Ok(n) = encode(self.seq.next_seq(), &mut out) {
            tx_write(&mut self.tx, &out[..n]);
            let _ = read_reply(&mut self.tx, delay);
        }
    }

}

// ===== 受信ヘルパー（free 関数。リングは静的）=====

fn tx_write(tx: &mut WifiUartTx, data: &[u8]) {
    for &b in data {
        let _ = nb::block!(Write::write(tx, b));
    }
    let _ = nb::block!(Write::flush(tx));
}

fn shift(buf: &mut [u8], len: &mut usize, n: usize) {
    buf.copy_within(n..*len, 0);
    *len -= n;
}

fn reply_callback(tx: &mut WifiUartTx, header: &bcore::erpc::codec::MsgHeader) {
    let mut rep = [0u8; 32];
    if let Ok(n) = server::encode_callback_result(header, server::APP_RESULT_SUCCESS, &mut rep) {
        tx_write(tx, &rep[..n]);
    }
}

/// Reply を待ち、本体長を返す。コールバックには応答する。
fn read_reply(tx: &mut WifiUartTx, delay: &mut Delay) -> Option<usize> {
    let mut rb = [0u8; 16];
    read_reply_into(tx, delay, &mut rb)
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
            delay.delay_us(50u8);
            idle += 1;
            if idle > 40_000 {
                return None;
            }
        }
    }
}

/// 受信コールバックを `max_idle` 無受信まで読んで応答し続ける（接続確立待ち）。
fn drain(tx: &mut WifiUartTx, delay: &mut Delay, max_idle: u32) {
    let mut scratch = [0u8; 512];
    let mut len = 0usize;
    let mut idle: u32 = 0;
    loop {
        match transport::read_frame(&scratch[..len]) {
            Ok((codec_msg, consumed)) => {
                if let Ok(Incoming::Callback { header, .. }) = server::classify(codec_msg) {
                    reply_callback(tx, &header);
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

fn delay_ms(delay: &mut Delay, ms: u32) {
    for _ in 0..ms {
        delay.delay_us(1000u16);
    }
}
