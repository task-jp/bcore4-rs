//! 共用 UI(`ui/app.slint`) を Rust にコンパイルする。ビルド先ターゲットで分岐:
//!  - 組込み(thumb*): software-renderer 向けにフォントグリフ等を埋め込む。
//!  - host(desktop): 既定レンダラ。
//!
//! また組込みリンク用に `memory.x` を OUT_DIR へ置く（cortex-m-rt の link.x から参照。
//! host ビルドでは未使用だが置いても無害）。

use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    fs::write(out.join("memory.x"), include_bytes!("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=build.rs");

    let target = env::var("TARGET").unwrap_or_default();
    let ui = "ui/app.slint";
    if target.starts_with("thumb") {
        // MCU: software renderer 向けにフォントグリフ等を埋め込む。
        let config = slint_build::CompilerConfiguration::new()
            .embed_resources(slint_build::EmbedResourcesKind::EmbedForSoftwareRenderer);
        slint_build::compile_with_config(ui, config).unwrap();
    } else {
        // host(desktop): 既定レンダラ。
        slint_build::compile(ui).unwrap();
    }
    println!("cargo:rerun-if-changed={ui}");
}
