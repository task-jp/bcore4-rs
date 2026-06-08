//! 安全確認用: スキャン → 接続 → バッテリ電圧と機能を読むだけ。
//! モーター・サーボ・ポートには一切書き込まない（何も動かない）。
//!
//! 実行: `cargo run --example probe`

use std::time::Duration;

#[tokio::main]
async fn main() -> bcore::Result<()> {
    println!("scanning for bCore devices (5s)...");
    let devices = bcore::scan(Duration::from_secs(5)).await?;
    if devices.is_empty() {
        println!("no bCore found. power on the device and keep it nearby.");
        return Ok(());
    }
    for d in &devices {
        println!("  found: {} [{}] via {}", d.name, d.address, d.adapter);
    }

    let dev = devices.into_iter().next().unwrap().connect().await?;
    println!("connected to {}", dev.name());

    match dev.device_info().await {
        Ok(info) => println!(
            "info: model={:?} serial={:?} fw={:?} hw={:?} mfr={:?}",
            info.model, info.serial, info.firmware, info.hardware, info.manufacturer
        ),
        Err(e) => println!("device info read failed: {e}"),
    }

    match dev.functions().await {
        Ok(f) => println!(
            "functions: motors=0b{:04b} servos=0b{:04b} ports=0b{:04b}",
            f.motors, f.servos, f.ports
        ),
        Err(e) => println!("functions read failed: {e}"),
    }
    match dev.battery_mv().await {
        Ok(mv) => println!("battery: {mv} mV ({:.2} V)", mv as f32 / 1000.0),
        Err(e) => println!("battery read failed: {e}"),
    }

    dev.disconnect().await?;
    println!("disconnected. (nothing was actuated)");
    Ok(())
}
