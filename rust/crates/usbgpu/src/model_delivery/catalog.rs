use super::Error;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::io::Read;

#[derive(Clone, Deserialize, Serialize)]
pub struct Artifact {
    pub url: String,
    pub size: u64,
    pub sha256: String,
}

pub struct Catalog {
    pub value: Value,
    pub pickle: Artifact,
    pub runtime: Artifact,
    pub generic: bool,
}

use crate::model::authority;

fn cameras(value: &Value) -> bool {
    let Some(rows) = value.as_array() else {
        return false;
    };
    rows.len() == 2
        && rows
            .iter()
            .zip([[1928.0, 1208.0], [1344.0, 760.0]])
            .all(|(row, expected)| {
                row.as_array().is_some_and(|row| {
                    row.len() == 2
                        && row
                            .iter()
                            .zip(expected)
                            .all(|(number, expected)| number.as_f64() == Some(expected))
                })
            })
}

/// The selected model's repository identity: `Some(pin)` for a `python_only`
/// model, whose runtime (named by the server or by installed.json) must be the
/// archive pinned in the repository catalog, not merely self-consistent. An
/// unreadable repository catalog is an error, so callers stop before any
/// catalog request, download or archive install.
fn repository_pin(model_sha: &str) -> Result<Option<crate::library::RuntimePin>, Error> {
    crate::library::python_only_runtime_pin(model_sha)
        .map_err(|error| Error::Invalid(format!("repository catalog: {error}")))
}

impl Catalog {
    pub fn parse(bytes: &[u8], model_sha: &str, catalog_url: &str) -> Result<Self, Error> {
        let pin = repository_pin(model_sha)?;
        Self::parse_pinned(bytes, model_sha, catalog_url, pin.as_ref())
    }

    fn parse_pinned(
        bytes: &[u8],
        model_sha: &str,
        catalog_url: &str,
        pin: Option<&crate::library::RuntimePin>,
    ) -> Result<Self, Error> {
        if bytes.len() > 65536 {
            return Err(Error::Invalid("precompiled catalog too large".into()));
        }
        let mut value: Value = serde_json::from_slice(bytes)?;
        if !value.is_object() {
            return Err(Error::Invalid(
                "precompiled catalog must be a JSON object".into(),
            ));
        }
        let generic = value["format"] == "comma-generic-onnx";
        // A `python_only` model must arrive as the generic format with exactly
        // the pinned runtime; checked before anything else in the catalog.
        if let Some(pin) = pin {
            if !generic {
                return Err(Error::Invalid(
                    "python_only model requires the generic precompiled format".into(),
                ));
            }
            if value["runtime"]["sha256"].as_str() != Some(pin.sha256.as_str())
                || value["runtime"]["size"].as_u64() != Some(pin.size)
            {
                return Err(Error::Invalid(
                    "python_only runtime differs from the repository pin".into(),
                ));
            }
        }
        let serialization = match value.get("serialization") {
            None => "oob-v1",
            Some(value) => value
                .as_str()
                .ok_or_else(|| Error::Invalid("unsupported precompiled serialization".into()))?,
        };
        if !matches!(serialization, "oob-v1" | "persistent-buffer-v1")
            || (serialization != "oob-v1" && !generic)
        {
            return Err(Error::Invalid(
                "unsupported precompiled serialization".into(),
            ));
        }
        let protocol = value["protocol"] == true || value["protocol"].as_f64() == Some(1.0);
        if !protocol
            || value[if generic {
                "model_sha256"
            } else {
                "onnx_sha256"
            }] != model_sha
        {
            return Err(Error::Invalid(
                "precompiled model does not match the selected ONNX/protocol".into(),
            ));
        }
        if !matches!(
            value["format"].as_str(),
            Some("comma-generic-onnx" | "comma-run-model")
        ) || value["gpu_arch"] != "gfx1200"
        {
            return Err(Error::Invalid(
                "unsupported precompiled model format/GPU".into(),
            ));
        }
        if value["frame_skip"].as_f64() != Some(4.0) || !cameras(&value["camera_resolutions"]) {
            return Err(Error::Invalid(
                "incompatible precompiled model inputs".into(),
            ));
        }
        let origin =
            url::Url::parse(catalog_url).map_err(|error| Error::Invalid(error.to_string()))?;
        let raw_origin = authority(catalog_url)
            .ok_or_else(|| Error::Invalid("catalog has no HTTPS origin".into()))?;
        for (key, maximum) in [("pickle", 4u64 << 30), ("runtime", 128 << 20)] {
            if !value[key].is_object() {
                return Err(Error::Invalid("artifact must be a JSON object".into()));
            }
            let mut artifact: Artifact = serde_json::from_value(value[key].clone())?;
            if !(1..=maximum).contains(&artifact.size)
                || artifact.sha256.len() != 64
                || !artifact
                    .sha256
                    .bytes()
                    .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte))
            {
                return Err(Error::Invalid("invalid artifact hash/size".into()));
            }
            let resolved = origin
                .join(&artifact.url)
                .map_err(|error| Error::Invalid(error.to_string()))?;
            let raw_artifact = authority(&artifact.url).unwrap_or(raw_origin);
            if resolved.scheme() != "https" || raw_artifact != raw_origin {
                return Err(Error::Invalid(
                    "artifact must use the model server HTTPS origin".into(),
                ));
            }
            artifact.url = format!(
                "{}://{}{}",
                resolved.scheme(),
                raw_artifact,
                &resolved[url::Position::BeforePath..]
            );
            value[key]["url"] = serde_json::json!(artifact.url);
        }
        let pickle: Artifact = serde_json::from_value(value["pickle"].clone())?;
        let runtime = serde_json::from_value(value["runtime"].clone())?;
        if generic && pickle.sha256 != model_sha {
            return Err(Error::Invalid(
                "generic artifact must match selected model hash".into(),
            ));
        }
        Ok(Self {
            value,
            pickle,
            runtime,
            generic,
        })
    }

    pub fn fetch(agent: &ureq::Agent, model_sha: &str, url: &str) -> Result<Self, Error> {
        let pin = repository_pin(model_sha)?;
        let response = agent
            .get(url)
            .header("Accept-Encoding", "identity")
            .header("User-Agent", "carrot-precompiled/1")
            .call()?;
        if response.status().as_u16() >= 400 {
            return Err(Error::HttpStatus {
                code: response.status().as_u16(),
                message: format!("catalog HTTP {}", response.status()),
            });
        }
        let mut data = Vec::new();
        response
            .into_body()
            .into_reader()
            .take(65537)
            .read_to_end(&mut data)?;
        Self::parse_pinned(&data, model_sha, url, pin.as_ref())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    use std::{
        io::{BufRead, BufReader, Write},
        net::TcpListener,
    };

    const RELEASE: &str = "https://github.com/Qualified4/openpilot/releases/download/egpu-ft2-v1";
    const FT2: &str = "5235c4f41e4066fb78a56c827fd819dee16838c5d235396e6f862dd7eb574cf1";

    fn ft2(pickle: &str, runtime: &str) -> Vec<u8> {
        json!({
            "protocol": 1, "format": "comma-generic-onnx",
            "serialization": "persistent-buffer-v1", "gpu_arch": "gfx1200", "frame_skip": 4,
            "camera_resolutions": [[1928, 1208], [1344, 760]], "model_sha256": FT2,
            "pickle": {"url": pickle, "size": 748_018_990u64, "sha256": FT2},
            "runtime": {"url": runtime, "size": 3_001_284,
                "sha256": "f0660608e381557aa51103b8cc4c3058826caac87da707f9c830a2bd6e3cd5bf"},
        })
        .to_string()
        .into_bytes()
    }

    #[test]
    fn a_python_only_download_must_carry_the_repository_runtime_pin() {
        let url = format!("{RELEASE}/precompiled.json");
        let bytes = ft2("big_driving_tinygrad.pkl", "precompiled-runtime.tar.gz");
        crate::library::mark_python_only_for_test(FT2, None);
        let refused = Catalog::parse(&bytes, FT2, &url).err().unwrap();
        assert!(refused.to_string().contains("runtime_sha256"), "{refused}");
        crate::library::mark_python_only_for_test(
            FT2,
            Some((
                "f0660608e381557aa51103b8cc4c3058826caac87da707f9c830a2bd6e3cd5bf",
                3_001_284,
            )),
        );
        assert!(Catalog::parse(&bytes, FT2, &url).is_ok());
        let mut other: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
        other["runtime"]["sha256"] = json!("a".repeat(64));
        let refused = Catalog::parse(other.to_string().as_bytes(), FT2, &url)
            .err()
            .unwrap();
        assert!(refused.to_string().contains("repository pin"), "{refused}");
        let mut resized: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
        resized["runtime"]["size"] = json!(3_001_285);
        assert!(Catalog::parse(resized.to_string().as_bytes(), FT2, &url).is_err());
    }

    #[test]
    fn github_release_artifacts_resolve_on_the_declared_release_origin() {
        // The catalog URL carrot derives from the model URL (`precompiled.json` beside it).
        let model = crate::model::Manifest {
            model_id: "ft2".into(),
            filename: "big_driving_tinygrad.pkl".into(),
            size: 748_018_990,
            sha256: FT2.into(),
            url: format!("{RELEASE}/big_driving_tinygrad.pkl"),
        };
        let url = super::super::precompiled::catalog_url(&model).unwrap();
        assert_eq!(url, format!("{RELEASE}/precompiled.json"));
        let catalog = Catalog::parse(
            &ft2("big_driving_tinygrad.pkl", "precompiled-runtime.tar.gz"),
            FT2,
            &url,
        )
        .unwrap();
        assert!(catalog.generic);
        assert_eq!(
            catalog.pickle.url,
            format!("{RELEASE}/big_driving_tinygrad.pkl")
        );
        assert_eq!(
            catalog.runtime.url,
            format!("{RELEASE}/precompiled-runtime.tar.gz")
        );
        // Absolute URLs on the same release origin pass; the redirect target host does not.
        assert!(Catalog::parse(
            &ft2(
                &format!("{RELEASE}/big_driving_tinygrad.pkl"),
                "precompiled-runtime.tar.gz"
            ),
            FT2,
            &url
        )
        .is_ok());
        for pickle in [
            "https://objects.githubusercontent.com/github-production-release-asset/x",
            "http://github.com/Qualified4/openpilot/releases/download/egpu-ft2-v1/big_driving_tinygrad.pkl",
            "//objects.githubusercontent.com/x",
        ] {
            assert!(
                Catalog::parse(&ft2(pickle, "precompiled-runtime.tar.gz"), FT2, &url).is_err(),
                "{pickle}"
            );
        }
    }

    /// One HTTP/1.1 exchange per connection; returns the request head.
    fn serve(listener: TcpListener, reply: impl Fn(&str) -> Vec<u8> + Send + 'static) {
        std::thread::spawn(move || {
            for stream in listener.incoming() {
                let mut stream = stream.unwrap();
                let mut head = String::new();
                let mut reader = BufReader::new(stream.try_clone().unwrap());
                loop {
                    let mut line = String::new();
                    if reader.read_line(&mut line).unwrap() == 0 || line == "\r\n" {
                        break;
                    }
                    head.push_str(&line);
                }
                stream.write_all(&reply(&head)).unwrap();
            }
        });
    }

    #[test]
    fn a_release_redirect_keeps_the_resume_range_and_the_hash_check() {
        // GitHub answers the release URL with a 302 to its asset host; the
        // download follows it, resumes with Range and still verifies the hash.
        let body = b"0123456789abcdef".to_vec();
        let digest = super::super::sha256_bytes(&body);
        let assets = TcpListener::bind("127.0.0.1:0").unwrap();
        let asset_port = assets.local_addr().unwrap().port();
        let served = body.clone();
        serve(assets, move |head| {
            let lower = head.to_ascii_lowercase();
            let start = lower
                .lines()
                .find_map(|l| l.strip_prefix("range: bytes="))
                .map_or(0, |r| {
                    r.trim_end_matches('-').trim().parse::<usize>().unwrap()
                });
            let part = &served[start..];
            let status = if start == 0 {
                "200 OK".to_string()
            } else {
                format!(
                    "206 Partial Content\r\nContent-Range: bytes {start}-{}/{}",
                    served.len() - 1,
                    served.len()
                )
            };
            let mut reply = format!(
                "HTTP/1.1 {status}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                part.len()
            )
            .into_bytes();
            reply.extend_from_slice(part);
            reply
        });
        let release = TcpListener::bind("127.0.0.1:0").unwrap();
        let release_port = release.local_addr().unwrap().port();
        serve(release, move |_| {
            format!(
                "HTTP/1.1 302 Found\r\nLocation: http://127.0.0.1:{asset_port}/asset\r\nContent-Length: 0\r\nConnection: close\r\n\r\n"
            )
            .into_bytes()
        });
        let url = format!("http://127.0.0.1:{release_port}/big_driving_tinygrad.pkl");
        let dir = tempfile::tempdir().unwrap();
        let target = dir.path().join("model.pkl");
        let agent = super::super::test_http_agent(5);
        let mut observe = |_| Ok(());
        // Resume: 6 bytes already downloaded.
        std::fs::write(dir.path().join("model.pkl.part"), &body[..6]).unwrap();
        super::super::download_fallible(
            &agent,
            &url,
            &target,
            body.len() as u64,
            &digest,
            super::super::DownloadKind::Precompiled,
            &mut observe,
        )
        .unwrap();
        assert_eq!(std::fs::read(&target).unwrap(), body);
        // A redirect to bytes with another hash is refused.
        std::fs::remove_file(&target).unwrap();
        assert!(super::super::download_fallible(
            &agent,
            &url,
            &target,
            body.len() as u64,
            &"0".repeat(64),
            super::super::DownloadKind::Precompiled,
            &mut observe,
        )
        .is_err());
        // The production agent refuses the same plain-HTTP URL and redirect.
        let refused = super::super::download_fallible(
            &super::super::agent(5),
            &url,
            &target,
            body.len() as u64,
            &digest,
            super::super::DownloadKind::Precompiled,
            &mut observe,
        );
        assert!(refused.is_err());
        assert!(!target.exists());
    }

    #[test]
    fn the_production_agent_is_https_only() {
        assert!(super::super::agent(5).config().https_only());
        let error = super::super::agent(5)
            .get("http://127.0.0.1:9/manifest.json")
            .call()
            .expect_err("plain HTTP accepted");
        assert!(
            matches!(error, ureq::Error::RequireHttpsOnly(_)),
            "{error:?}"
        );
    }
}
