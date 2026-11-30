//! Release tool:
//! `openpilot-runtime-delta-pack [--store-generation N] ARTIFACTS OUT` writes the
//! per-file assets, `runtime-delta.json` and `delta-assets.txt` (store tag, asset);
//! `--delta-bytes OLD_MANIFEST INDEX` prints what a device holding the old
//! package downloads.
use openpilot_runtime_installer::pack;

fn main() {
    let args: Vec<std::path::PathBuf> = std::env::args_os().skip(1).map(Into::into).collect();
    let pack = |artifacts: &std::path::Path, out: &std::path::Path, generation: u32| {
        let store = pack::BlobStore {
            generation,
            ..pack::BlobStore::CURRENT
        };
        pack::run(artifacts, out, store).map(|report| {
            println!(
                "files={} blobs={} packed_bytes={} store_generation={} fullest_shard={}",
                report.files, report.blobs, report.packed_bytes, generation, report.fullest_shard
            )
        })
    };
    let result = match args.as_slice() {
        [flag, old, index] if flag.as_os_str() == "--delta-bytes" => pack::delta_bytes(old, index)
            .map(|(files, bytes)| println!("delta_files={files} delta_bytes={bytes}")),
        [flag, generation, artifacts, out] if flag.as_os_str() == "--store-generation" => {
            let Some(generation) = generation.to_str().and_then(|g| g.parse().ok()) else {
                eprintln!("runtime delta pack: store generation must be a number");
                std::process::exit(2);
            };
            pack(artifacts, out, generation)
        }
        [artifacts, out] => pack(artifacts, out, pack::BlobStore::CURRENT.generation),
        _ => {
            eprintln!("usage: openpilot-runtime-delta-pack [--store-generation N] ARTIFACTS OUT | --delta-bytes OLD_MANIFEST INDEX");
            std::process::exit(2);
        }
    };
    if let Err(error) = result {
        eprintln!("runtime delta pack: {error}");
        std::process::exit(1);
    }
}
