//! bCore のサービス UUID(389CAAF0…) で絞ってスキャンする（bDriver2 等の BLE アプリと同じ方式）。
//! 名前が広告に乗っていない（スキャン応答のみ）場合でも、サービス UUID フィルタなら拾える。
//!
//! 実行: `cargo run --example find_bcore`

use std::collections::HashSet;
use std::time::Duration;

use btleplug::api::{Central, CentralEvent, Manager as _, Peripheral as _, ScanFilter};
use btleplug::platform::Manager;
use futures::stream::StreamExt;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let manager = Manager::new().await?;
    let adapters = manager.adapters().await?;
    let filter = ScanFilter {
        services: vec![bcore::protocol::BCORE_SERVICE],
    };
    println!(
        "filtering by bCore service {} on {} adapter(s)",
        bcore::protocol::BCORE_SERVICE,
        adapters.len()
    );

    for adapter in &adapters {
        let info = adapter
            .adapter_info()
            .await
            .unwrap_or_else(|_| "unknown".into());
        print!("=== {info}: ");
        let mut events = match adapter.events().await {
            Ok(e) => e,
            Err(e) => {
                println!("events() failed: {e}");
                continue;
            }
        };
        if let Err(e) = adapter.start_scan(filter.clone()).await {
            println!("start_scan failed: {e}");
            continue;
        }
        println!("scanning 20s (bCore service filter)...");

        let mut seen: HashSet<_> = HashSet::new();
        let deadline = tokio::time::sleep(Duration::from_secs(20));
        tokio::pin!(deadline);
        loop {
            tokio::select! {
                _ = &mut deadline => break,
                ev = events.next() => match ev {
                    Some(CentralEvent::DeviceDiscovered(id))
                    | Some(CentralEvent::DeviceUpdated(id)) => {
                        if seen.insert(id.clone()) {
                            if let Ok(p) = adapter.peripheral(&id).await {
                                if let Ok(Some(pr)) = p.properties().await {
                                    let name = pr.local_name.unwrap_or_else(|| "(no name)".into());
                                    let rssi = pr.rssi.map(|r| r.to_string()).unwrap_or_else(|| "?".into());
                                    println!("  >>> {}  rssi={rssi:>5}  name={name:?}  services={:?}", pr.address, pr.services);
                                }
                            }
                        }
                    }
                    Some(_) => {}
                    None => break,
                }
            }
        }
        let _ = adapter.stop_scan().await;
        println!("  -> {} bCore-service device(s)", seen.len());
    }
    Ok(())
}
