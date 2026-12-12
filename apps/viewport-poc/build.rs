//! Build script: give the GUI executable an 8 MiB main-thread stack on
//! Windows.  Linux/macOS main threads already get 8 MiB, but the Windows
//! default is 1 MiB, and egui frames with large dialogs (especially in debug
//! builds) can come close to that.  Tests are unaffected: they run on spawned
//! threads sized by `RUST_MIN_STACK`.
fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    let target = std::env::var("TARGET").unwrap_or_default();
    if target.contains("windows") {
        if target.contains("msvc") {
            println!("cargo:rustc-link-arg-bins=/STACK:8388608");
        } else if target.contains("gnu") {
            println!("cargo:rustc-link-arg-bins=-Wl,--stack,8388608");
        }
    }
}
