use crate::{
    manifest::{file_checksum, unlink_if_present, Partition, Paths},
    transport, Error, Observer,
};
use std::{
    fs::{self, OpenOptions},
    io::{Seek, Write},
    path::PathBuf,
};

pub fn download(
    paths: &Paths,
    partition: &Partition,
    observer: &mut dyn Observer,
) -> Result<Option<PathBuf>, Error> {
    let Some(hash) = &partition.compressed_hash else {
        return Ok(None);
    };
    fs::create_dir_all(&paths.cache)?;
    let final_path = paths
        .cache
        .join(format!("{}-{hash}.img.xz", partition.name));
    let partial = paths
        .cache
        .join(format!("{}-{hash}.img.xz.part", partition.name));
    if final_path.is_file() {
        if file_checksum(&final_path)?.eq_ignore_ascii_case(hash) {
            return Ok(Some(final_path));
        }
        observer.log(
            "warning",
            &format!("Discarding invalid cached {} image", partition.name),
        );
        fs::remove_file(&final_path)?;
    }
    let mut offset = if partial.is_file() {
        partial.metadata()?.len()
    } else {
        0
    };
    let mut expected = partition.compressed_size;
    if expected.is_some_and(|size| offset >= size) {
        if Some(offset) == expected && file_checksum(&partial)?.eq_ignore_ascii_case(hash) {
            fs::rename(&partial, &final_path)?;
            return Ok(Some(final_path));
        }
        observer.log(
            "warning",
            &format!("Discarding invalid partial {} image", partition.name),
        );
        fs::remove_file(&partial)?;
        offset = 0;
    }
    observer.log(
        "info",
        &format!("Downloading {} cache from byte {offset}", partition.name),
    );
    observer.progress(&format!("Connecting for {}", partition.name), 0);
    let mut response = transport::get(&partition.url, offset, 10, 60)?;
    if offset != 0 && response.status != 206 {
        observer.log(
            "warning",
            &format!(
                "Server ignored resume for {}; restarting the cached download",
                partition.name
            ),
        );
        offset = 0;
    }
    if expected.is_none() {
        expected = response
            .content_length
            .map(|size| {
                size.parse::<u64>()
                    .map_err(|_| Error::Contract("invalid Content-Length".into()))
                    .and_then(|size| {
                        size.checked_add(offset)
                            .ok_or_else(|| Error::Contract("download length overflow".into()))
                    })
            })
            .transpose()?;
    }
    let mut output = OpenOptions::new()
        .write(true)
        .create(true)
        .append(offset != 0)
        .truncate(offset == 0)
        .open(&partial)?;
    let mut buffer = vec![0; 1024 * 1024];
    let mut last = -1;
    loop {
        let size = transport::body_read(&mut response.body, &mut buffer)?;
        if size == 0 {
            break;
        }
        output.write_all(&buffer[..size])?;
        if let Some(total) = expected.filter(|v| *v != 0) {
            let progress = (output.stream_position()? as f64 / total as f64 * 100.) as i64;
            if progress != last {
                last = progress;
                observer.progress(&format!("Downloading {}", partition.name), progress);
            }
        }
    }
    output.flush()?;
    output.sync_all()?;
    drop(output);
    let actual_size = partial.metadata()?.len();
    if let Some(total) = expected.filter(|size| *size != actual_size) {
        return Err(Error::connection(format!(
            "Incomplete {} download: {actual_size} of {total} bytes",
            partition.name
        )));
    }
    let actual_hash = file_checksum(&partial)?;
    if !actual_hash.eq_ignore_ascii_case(hash) {
        unlink_if_present(&partial)?;
        return Err(Error::connection(format!(
            "Compressed {} cache hash mismatch: {actual_hash}",
            partition.name
        )));
    }
    fs::rename(partial, &final_path)?;
    Ok(Some(final_path))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::manifest::load;
    use std::path::Path;

    struct Quiet;
    impl Observer for Quiet {
        fn log(&mut self, _: &str, _: &str) {}
        fn progress(&mut self, _: &str, _: i64) {}
        fn sleep(&mut self, _: u64) {}
    }

    fn manifests() -> Vec<(&'static str, Vec<Partition>)> {
        let dir =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../openpilot/system/hardware/tici");
        ["agnos.json", "agnos-tici.json"]
            .into_iter()
            .map(|name| (name, load(&dir.join(name)).unwrap()))
            .collect()
    }

    fn hex64(value: &str) -> bool {
        value.len() == 64 && value.bytes().all(|byte| byte.is_ascii_hexdigit())
    }

    #[test]
    fn shipped_manifests_fit_the_flash_and_cache_paths() {
        for (name, partitions) in manifests() {
            for partition in &partitions {
                let what = format!("{name} {}", partition.name);
                assert!(partition.size.is_some_and(|size| size > 0), "{what}");
                assert!(hex64(partition.raw_hash().unwrap()), "{what}");
                assert!(hex64(&partition.hash), "{what}");
                assert!(
                    partition
                        .url
                        .starts_with("https://commadist.azureedge.net/agnosupdate/")
                        || partition.url.starts_with(
                            "https://github.com/ajouatom/agnos-builder/releases/download/"
                        ),
                    "{what}: {}",
                    partition.url
                );
                assert!(partition.url.ends_with(".img.xz"), "{what}");
                if let Some(hash) = &partition.compressed_hash {
                    assert!(hex64(hash), "{what}");
                    assert!(
                        partition.compressed_size.is_some_and(|size| size > 0),
                        "{what}"
                    );
                }
            }
            // The two big images resume from the download cache.
            for big in ["boot", "system"] {
                let partition = partitions.iter().find(|p| p.name == big).unwrap();
                assert!(partition.compressed_hash.is_some(), "{name} {big}");
            }
        }
    }

    #[test]
    fn verified_cache_file_is_used_without_network() {
        let cache = std::env::temp_dir().join(format!("agnos-cache-test-{}", std::process::id()));
        fs::create_dir_all(&cache).unwrap();
        let body = b"compressed image";
        let probe = cache.join("probe");
        fs::write(&probe, body).unwrap();
        let hash = file_checksum(&probe).unwrap();
        let (_, partitions) = manifests().remove(0);
        let mut partition = partitions.into_iter().find(|p| p.name == "boot").unwrap();
        partition.url = "http://127.0.0.1:9/unreachable.img.xz".into();
        partition.compressed_hash = Some(hash.clone());
        partition.compressed_size = Some(body.len() as u64);
        let final_path = cache.join(format!("boot-{hash}.img.xz"));
        fs::rename(&probe, &final_path).unwrap();
        let paths = Paths {
            cache: cache.clone(),
            ..Paths::default()
        };
        let found = download(&paths, &partition, &mut Quiet).unwrap();
        assert_eq!(found.as_deref(), Some(final_path.as_path()));
        fs::remove_dir_all(cache).unwrap();
    }
}
