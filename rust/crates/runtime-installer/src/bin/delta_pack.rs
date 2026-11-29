//! Release tool: `openpilot-runtime-delta-pack ARTIFACTS OUT` writes per-file
//! assets and the indexed descriptor; `--delta-bytes OLD_MANIFEST DESCRIPTOR`
//! prints what a device holding the old package downloads.
fn main() {
    let args: Vec<std::path::PathBuf> = std::env::args_os().skip(1).map(Into::into).collect();
    let result = match args.as_slice() {
        [flag, old, descriptor] if flag.as_os_str() == "--delta-bytes" => {
            openpilot_runtime_installer::pack::delta_bytes(old, descriptor)
                .map(|(files, bytes)| println!("delta_files={files} delta_bytes={bytes}"))
        }
        [artifacts, out] => openpilot_runtime_installer::pack::run(artifacts, out).map(|report| {
            println!(
                "files={} blobs={} packed_bytes={}",
                report.files, report.blobs, report.packed_bytes
            )
        }),
        _ => {
            eprintln!("usage: openpilot-runtime-delta-pack ARTIFACTS OUT | --delta-bytes OLD_MANIFEST DESCRIPTOR");
            std::process::exit(2);
        }
    };
    if let Err(error) = result {
        eprintln!("runtime delta pack: {error}");
        std::process::exit(1);
    }
}
