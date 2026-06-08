//! bCore をスキャン・接続して一通り動かすデモ。
//!
//! 実行: `cargo run --example control`
//!
//! Linux では BlueZ + DBus が、Bluetooth スキャンには権限（root もしくは
//! `cap_net_admin`/`cap_net_raw` 付与）が必要な場合がある。

use std::time::Duration;

use bcore::BurstCommand;

#[tokio::main]
async fn main() -> bcore::Result<()> {
    println!("scanning for bCore devices (3s)...");
    let devices = bcore::scan(Duration::from_secs(3)).await?;
    if devices.is_empty() {
        println!("no bCore found. power on the device and try again.");
        return Ok(());
    }
    for d in &devices {
        println!("  found: {} [{}]", d.name, d.address);
    }

    // 最初のデバイスに接続。
    let dev = devices.into_iter().next().unwrap().connect().await?;
    println!("connected to {}", dev.name());

    // サポート機能とバッテリ電圧を読む。
    match dev.functions().await {
        Ok(f) => println!(
            "functions: motors=0b{:04b} servos=0b{:04b} ports=0b{:04b}",
            f.motors, f.servos, f.ports
        ),
        Err(e) => println!("functions read failed: {e}"),
    }
    match dev.battery_mv().await {
        Ok(mv) => println!("battery: {mv} mV"),
        Err(e) => println!("battery read failed: {e}"),
    }

    // モーター 0 を 50% 正転、サーボ 0 を中央 → 左 → 右。
    println!("motor0 forward 50%");
    dev.set_motor(0, 0.5).await?;

    for pos in [0.0_f32, -1.0, 1.0, 0.0] {
        println!("servo0 -> {pos:+.1}");
        dev.set_servo(0, pos).await?;
        tokio::time::sleep(Duration::from_millis(500)).await;
    }

    // Burst で全 ch をまとめて指定する例。
    let cmd = BurstCommand {
        motors: [bcore::protocol::motor_byte_from_f32(0.0); 2],
        port: 0x01, // ポート 0 を On
        servos: [bcore::protocol::servo_byte_from_f32(0.0); 4],
    };
    println!("burst: stop motors, port0 on, servos center");
    dev.burst(&cmd).await?;
    tokio::time::sleep(Duration::from_millis(500)).await;

    // 安全停止して切断。
    println!("stop & disconnect");
    dev.stop().await?;
    dev.disconnect().await?;
    Ok(())
}
