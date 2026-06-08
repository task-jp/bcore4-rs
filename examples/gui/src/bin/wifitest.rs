//! 物理リンク確定用の診断バイナリ。
//!
//! BSP（`wio_terminal`）の既知良好な `Wifi` 実装を使って RTL8720DN へ
//! `GetVersion`/`GetMacAddress` の eRPC を発行し、結果を USB-CDC にログする。
//!
//! - 応答が返れば → SERCOM0/eRPC/ボーレート/RTL ファームは正常。`bcore` 側の
//!   BLE フレーム実装を疑う。
//! - `calling GetVersion...` の後で止まれば（`blocking_rpc` は無応答でハングする）
//!   → BSP でも RTL と話せない＝物理層/RTL ファーム側の問題。
#![no_std]
#![no_main]
#![allow(static_mut_refs)]

use panic_halt as _;
use wio_terminal as wio;

use cortex_m::interrupt::free as disable_interrupts;

use wio::hal::clock::GenericClockController;
use wio::hal::delay::Delay;
use wio::hal::usb::UsbBus;
use wio::pac::{CorePeripherals, Peripherals};
use wio::prelude::*;
use wio::wifi_prelude::*;
use wio::wifi_rpcs as rpc;
use wio::{entry, wifi_singleton};

use usb_device::bus::UsbBusAllocator;
use usb_device::prelude::*;
use usbd_serial::{SerialPort, USB_CLASS_CDC};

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

    // USB-CDC（ポーリング駆動ログ）。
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
                    .product("wifitest")
                    .serial_number("DIAG")])
                .expect("usb strings")
                .device_class(USB_CLASS_CDC)
                .build(),
        );
    }

    delay_pump(&mut delay, 4000); // host がポートを開く猶予。
    log("\r\n=== wifitest: BSP Wifi GetVersion ===\r\n");

    // BSP の Wifi を初期化（SERCOM0 を割り込み駆動で構成、RTL リセット込み）。
    let nvic = &mut core.NVIC;
    disable_interrupts(|cs| unsafe {
        wifi_init(
            cs,
            sets.wifi,
            peripherals.sercom0,
            &mut clocks,
            &mut peripherals.mclk,
            &mut delay,
        );
        if let Some(wifi) = WIFI.as_mut() {
            wifi.enable(cs, nvic);
        }
    });
    log("wifi init done.\r\n");
    user_led.set_high().ok();
    // RTL ファーム(seeed-ambd)がリセット後ブートする時間を与える。
    delay_pump(&mut delay, 3000);
    log("calling GetVersion (blocks here if no reply)...\r\n");
    delay_pump(&mut delay, 300); // 上のログを確実に送出してから blocking に入る。

    let res = unsafe { WIFI.as_mut().unwrap().blocking_rpc(rpc::GetVersion {}) };
    match res {
        Ok(v) => {
            log("GetVersion OK: ");
            log(v.as_str());
            log("\r\n");
        }
        Err(_) => log("GetVersion returned ERR\r\n"),
    }

    let res2 = unsafe { WIFI.as_mut().unwrap().blocking_rpc(rpc::GetMacAddress {}) };
    match res2 {
        Ok(m) => {
            log("GetMacAddress OK (len=");
            log_u32(m.len() as u32);
            log(")\r\n");
        }
        Err(_) => log("GetMacAddress ERR\r\n"),
    }

    log("=== wifitest done ===\r\n");
    let mut on = false;
    loop {
        on = !on;
        if on {
            user_led.set_high().ok();
        } else {
            user_led.set_low().ok();
        }
        log("alive\r\n");
        delay_pump(&mut delay, 1000);
    }
}

wifi_singleton!(WIFI);

// ---- USB-CDC ログ（ポーリング駆動）----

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

fn delay_pump(delay: &mut Delay, ms: u32) {
    for _ in 0..ms {
        delay.delay_us(1000u16);
        pump_usb();
    }
}
