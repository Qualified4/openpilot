fn main() {
    const RELEASE_CLOCK_FLOOR: u64 = 1796083200; // 2026-12-01T00:00:00Z

    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=SOURCE_DATE_EPOCH");
    let epoch = std::env::var("SOURCE_DATE_EPOCH")
        .ok()
        .and_then(|value| value.parse::<u64>().ok())
        .unwrap_or(RELEASE_CLOCK_FLOOR);
    println!("cargo:rustc-env=UPDATE_BUILD_EPOCH={epoch}");
}
