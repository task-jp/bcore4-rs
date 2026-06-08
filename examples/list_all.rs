//! デバッグ用: 全アダプタを**並行**で 40 秒**連続ライブスキャン**し、受信した広告を即表示する。
//! `peripherals()` のキャッシュではなく DeviceDiscovered/Updated イベント（実受信）のみ。
//! この 40 秒の間に bCore4 をドングルに密着させて電源 ON すると、その広告を捕まえられる。
//!
//! 実行: `cargo run --example list_all`

use std::collections::HashSet;
use std::time::Duration;

use btleplug::api::{Central, CentralEvent, Manager as _, Peripheral as _, ScanFilter};
use btleplug::platform::Manager;
use futures::stream::StreamExt;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let manager = Manager::new().await?;
    let adapters = manager.adapters().await?;
    println!("{} adapter(s); live-scanning 40s in parallel...", adapters.len());

    let mut tasks = Vec::new();
    for adapter in adapters {
        tasks.push(tokio::spawn(async move {
            let info = adapter
                .adapter_info()
                .await
                .unwrap_or_else(|_| "unknown".into());
            let mut events = match adapter.events().await {
                Ok(e) => e,
                Err(e) => {
                    println!("[{info}] events() failed: {e}");
                    return;
                }
            };
            if let Err(e) = adapter.start_scan(ScanFilter::default()).await {
                println!("[{info}] start_scan failed: {e}");
                return;
            }
            let mut seen: HashSet<_> = HashSet::new();
            let deadline = tokio::time::sleep(Duration::from_secs(40));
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
                                        let bcore = pr.services.contains(&bcore::protocol::BCORE_SERVICE);
                                        println!(
                                            "[{info}] {}{}  rssi={rssi:>5}  name={name:?}",
                                            if bcore { ">>> bCORE! " } else { "" },
                                            pr.address
                                        );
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
            println!("[{info}] done: {} live device(s)", seen.len());
        }));
    }
    for t in tasks {
        let _ = t.await;
    }
    Ok(())
}
