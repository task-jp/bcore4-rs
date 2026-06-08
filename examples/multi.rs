//! 複数の bCore を同時に扱うデモ（読み取りのみ・無害）。
//!
//! 全アダプタをスキャンして見つかった bCore すべてに並行接続し、
//! 各機からバッテリ電圧を読む。何も動かさない。
//!
//! 実行: `cargo run --example multi`

use std::time::Duration;

#[tokio::main]
async fn main() -> bcore::Result<()> {
    println!("scanning all adapters (5s)...");
    let devices = bcore::scan(Duration::from_secs(5)).await?;
    if devices.is_empty() {
        println!("no bCore found.");
        return Ok(());
    }
    println!("found {} device(s)", devices.len());

    // 全デバイスへ並行に接続。
    let mut handles = Vec::new();
    for d in devices {
        handles.push(tokio::spawn(async move {
            let label = format!("{} [{}] via {}", d.name, d.address, d.adapter);
            match d.connect().await {
                Ok(dev) => {
                    let batt = dev.battery_mv().await;
                    let funcs = dev.functions().await;
                    let _ = dev.disconnect().await;
                    (label, batt, funcs)
                }
                Err(e) => (label, Err(e), Err(bcore::Error::DeviceNotFound)),
            }
        }));
    }

    for h in handles {
        match h.await {
            Ok((label, batt, funcs)) => {
                let b = batt
                    .map(|mv| format!("{mv} mV"))
                    .unwrap_or_else(|e| format!("battery err: {e}"));
                let f = funcs
                    .map(|f| format!("motors=0b{:04b} servos=0b{:04b}", f.motors, f.servos))
                    .unwrap_or_else(|e| format!("funcs err: {e}"));
                println!("  {label}: {b}, {f}");
            }
            Err(join_err) => println!("  task panicked: {join_err}"),
        }
    }
    Ok(())
}
