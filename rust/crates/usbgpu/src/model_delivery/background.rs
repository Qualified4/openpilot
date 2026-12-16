mod network;
use super::{
    ensure_fallible, fetch_manifest, presence, smoke,
    status::{Phase, Reporter, Values},
    Event,
};
use crate::model::{self, Manifest, Paths};
use openpilot_params::Params;
use std::{
    io::Write,
    path::Path,
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, Instant},
};

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Delivery(#[from] super::Error),
    #[error(transparent)]
    Params(#[from] openpilot_params::Error),
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error(transparent)]
    Clock(#[from] crate::Error),
}

/// `--prepare-for-startup` exit code for "no network yet" (EX_UNAVAILABLE):
/// the launcher starts the internal model without the boot-wide failure flag
/// and leaves delivery to the background `--ensure-if-egpu --retry-network`.
pub const STARTUP_NETWORK_UNAVAILABLE_EXIT: u8 = 69;

/// How a delivery run ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Delivery {
    Delivered,
    /// Stopped on a retryable network class (dns, network, server, clock).
    NetworkUnavailable,
    /// Stopped on a model or install fault, or cancelled.
    Failed,
}

pub struct Config<'a> {
    pub paths: &'a Paths,
    pub params: &'a Params,
    pub devices: &'a Path,
    pub manifest_url: &'a str,
    pub network_wait_seconds: f64,
}

struct DeliveryConfig<'a> {
    paths: &'a Paths,
    manifest_url: &'a str,
    network_wait_seconds: f64,
    startup: bool,
    startup_fast_path: bool,
}

fn active(paths: &Paths) -> Result<Option<Manifest>, Error> {
    let Some(model) = super::State::read(&paths.cache)?.active else {
        return Ok(None);
    };
    let path = paths.cache.join(model.cache_filename());
    if path.is_file() && path.metadata()?.len() == model.size {
        Ok(Some(model))
    } else {
        Ok(None)
    }
}

fn remembered(params: &Params) -> Result<bool, openpilot_params::Error> {
    match params.get_bool("UsbGpuHardwareSeen") {
        Ok(value) => Ok(value),
        Err(openpilot_params::Error::Io(_)) => Ok(false),
        Err(error) => Err(error),
    }
}

fn remember(params: &Params) -> Result<(), openpilot_params::Error> {
    match params.put_bool("UsbGpuHardwareSeen", true) {
        Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
        Err(error) => Err(error),
    }
}

/// One delivery attempt. `known` receives the model as soon as this attempt
/// has identified it (local pin or fetched manifest), so a later failure can
/// name it.
fn update(
    config: &DeliveryConfig<'_>,
    reporter: &mut Reporter,
    retry_network: bool,
    cancelled: &AtomicBool,
    known: &mut Option<Manifest>,
) -> Result<bool, Error> {
    let started = Instant::now();
    let empty = || Values {
        model: None,
        downloaded: None,
        detail: None,
    };
    reporter.update(
        Phase::Checking,
        Values {
            detail: Some("checking model catalog"),
            ..empty()
        },
        true,
        started.elapsed(),
        smoke::wall_time()?,
    )?;
    let packaged = match super::source_manifest(config.manifest_url) {
        Some(model) => {
            *known = Some(model.clone());
            super::packaged::seed(config.paths, &model)?
        }
        None => false,
    };
    if !retry_network
        && !packaged
        && active(config.paths)?.is_none()
        && config.network_wait_seconds > 0.0
    {
        writeln!(
            std::io::stdout().lock(),
            "waiting up to {}s for the big model server",
            config.network_wait_seconds
        )?;
        reporter.update(
            Phase::Checking,
            Values {
                detail: Some("waiting for network"),
                ..empty()
            },
            true,
            started.elapsed(),
            smoke::wall_time()?,
        )?;
        if !network::wait(config.manifest_url, config.network_wait_seconds)? {
            return Err(std::io::Error::new(
                std::io::ErrorKind::TimedOut,
                format!(
                    "big model server unavailable after {}s",
                    config.network_wait_seconds
                ),
            )
            .into());
        }
    }
    let model = fetch_manifest(&super::agent(15), config.manifest_url)?;
    *known = Some(model.clone());
    let (path, changed) = ensure_fallible(
        &super::agent(30),
        &model,
        &config.paths.cache,
        &mut |event| {
            if cancelled.load(Ordering::Acquire) {
                return Err(super::Error::Native(crate::Error::Cancelled));
            }
            let (phase, downloaded, force) = match event {
                Event::Progress { downloaded, total } => {
                    (Phase::Downloading, downloaded, downloaded >= total)
                }
                Event::Verifying => (Phase::Verifying, model.size, true),
            };
            reporter.update(
                phase,
                Values {
                    model: Some(&model),
                    downloaded: Some(downloaded),
                    detail: None,
                },
                force,
                started.elapsed(),
                smoke::wall_time()?,
            )?;
            Ok(())
        },
    )?;
    super::bind_manifest(&config.paths.cache, &model, config.manifest_url)?;
    let active = active(config.paths)?
        .ok_or_else(|| super::Error::Invalid("verified active model unavailable".into()))?;
    let complete = || Values {
        model: Some(&active),
        downloaded: Some(active.size),
        detail: None,
    };
    if active.precompiled_only() {
        let already_installed = if config.startup_fast_path
            && super::source_manifest(config.manifest_url)
                .is_some_and(|known| known.sha256 == active.sha256)
        {
            super::precompiled::listed_generic(&active, &config.paths.cache)?.is_some()
        } else {
            super::precompiled::installed_runtime(
                &active,
                &config.paths.cache,
                &config.paths.assets,
            )?
            .is_some()
        };
        let native = !already_installed
            && config.startup
            && super::precompiled::bundled(
                &active,
                &config.paths.cache,
                &config.paths.assets,
                true,
            )?
            .is_some();
        if native {
            eprintln!("eGPU startup: Python fallback unavailable; using verified local HCQ without network");
        }
        if already_installed || native {
            reporter.update(
                Phase::Compiled,
                complete(),
                true,
                started.elapsed(),
                smoke::wall_time()?,
            )?;
            return Ok(true);
        }
        reporter.update(
            Phase::Installing,
            Values {
                detail: Some("installing verified eGPU runtime package"),
                ..complete()
            },
            true,
            started.elapsed(),
            smoke::wall_time()?,
        )?;
        let target = super::precompiled::ensure_fallible(
            &super::agent(15),
            &super::agent(30),
            &active,
            &config.paths.cache,
            &config.paths.assets,
            &mut |_, _| {
                if cancelled.load(Ordering::Acquire) {
                    Err(super::Error::Native(crate::Error::Cancelled))
                } else {
                    Ok(())
                }
            },
        )?;
        if target.is_none() {
            reporter.error(
                Phase::Error,
                Values {
                    detail: Some(
                        "model rejected after an earlier runtime failure; see diagnostic report",
                    ),
                    ..complete()
                },
                super::delivery_error::Classification {
                    code: "rejected",
                    retryable: false,
                },
                0,
                0,
                smoke::wall_time()?,
            )?;
            return Ok(false);
        }
        if super::precompiled::installed(&active, &config.paths.cache, &config.paths.assets)?
            .is_none()
        {
            return Err(
                super::Error::Invalid("installed runtime package is incomplete".into()).into(),
            );
        }
        reporter.update(
            Phase::Installed,
            Values {
                detail: Some("verified model and runtime installed; used on next model start"),
                ..complete()
            },
            true,
            started.elapsed(),
            smoke::wall_time()?,
        )?;
    } else {
        reporter.update(
            if model::active_compiled_path(config.paths).is_some() {
                Phase::Compiled
            } else {
                Phase::Ready
            },
            complete(),
            true,
            started.elapsed(),
            smoke::wall_time()?,
        )?;
    }
    writeln!(
        std::io::stdout().lock(),
        "big model {}: {}",
        if changed { "updated" } else { "ready" },
        path.display()
    )?;
    Ok(true)
}

pub fn run(config: &Config<'_>) -> Result<(), Error> {
    run_retrying(config, false, &AtomicBool::new(false))
}

pub fn run_retrying(
    config: &Config<'_>,
    retry_network: bool,
    cancelled: &AtomicBool,
) -> Result<(), Error> {
    if config.network_wait_seconds < 0.0 {
        return Err(
            super::Error::Invalid("network wait seconds must be non-negative".into()).into(),
        );
    }
    let present = presence::present(config.devices);
    let compiled = model::compiled_path(config.paths).is_some();
    let known = remembered(config.params)?;
    if !(known || present || compiled) {
        return Ok(());
    }
    if !known {
        remember(config.params)?;
    }
    deliver(
        &DeliveryConfig {
            paths: config.paths,
            manifest_url: config.manifest_url,
            network_wait_seconds: config.network_wait_seconds,
            startup: false,
            startup_fast_path: false,
        },
        retry_network,
        cancelled,
    )
    .map(|_| ())
}

/// Startup is explicitly requested by the launcher: no hardware-history gate and no GPU open.
/// Standalone CLI invocations retain full companion verification; pass `defer_companion_verify = true`
/// only when the launcher will immediately run `--boot` next.
pub fn prepare_for_startup(
    paths: &Paths,
    manifest_url: &str,
    retry_network: bool,
    cancelled: &AtomicBool,
) -> Result<Delivery, Error> {
    prepare_for_startup_with_options(paths, manifest_url, retry_network, false, cancelled)
}

pub fn prepare_for_startup_with_options(
    paths: &Paths,
    manifest_url: &str,
    retry_network: bool,
    defer_companion_verify: bool,
    cancelled: &AtomicBool,
) -> Result<Delivery, Error> {
    deliver(
        &DeliveryConfig {
            paths,
            manifest_url,
            network_wait_seconds: 0.0,
            startup: true,
            startup_fast_path: defer_companion_verify,
        },
        retry_network,
        cancelled,
    )
}

fn deliver(
    config: &DeliveryConfig<'_>,
    retry_network: bool,
    cancelled: &AtomicBool,
) -> Result<Delivery, Error> {
    let mut reporter = Reporter::new(&config.paths.cache, smoke::wall_time()?);
    let mut attempts = 0u32;
    while !cancelled.load(Ordering::Acquire) {
        // Each attempt identifies its own model; nothing carries over.
        let mut known = None;
        match update(config, &mut reporter, retry_network, cancelled, &mut known) {
            Ok(true) => return Ok(Delivery::Delivered),
            Ok(false) => return Ok(Delivery::Failed),
            Err(error) => {
                if cancelled.load(Ordering::Acquire) {
                    return Ok(Delivery::Failed);
                }
                attempts = attempts.saturating_add(1);
                let (class, retry) = report_failure(
                    &mut reporter,
                    &error,
                    known.as_ref(),
                    &config.paths.assets,
                    retry_network,
                    attempts,
                    smoke::wall_time()?,
                )?;
                writeln!(
                    std::io::stderr().lock(),
                    "eGPU delivery {}: {}; {}",
                    class.code,
                    error,
                    if retry {
                        "retrying in 30 seconds"
                    } else {
                        "stopped"
                    }
                )?;
                if !retry {
                    return Ok(if class.retryable {
                        Delivery::NetworkUnavailable
                    } else {
                        Delivery::Failed
                    });
                }
                let until = Instant::now() + Duration::from_secs(30);
                while Instant::now() < until && !cancelled.load(Ordering::Acquire) {
                    std::thread::park_timeout(
                        until
                            .saturating_duration_since(Instant::now())
                            .min(Duration::from_millis(200)),
                    );
                }
            }
        }
    }
    Ok(Delivery::Failed)
}

/// Writes the failed attempt to `status.json`, naming the model the attempt
/// had identified (or none) and, for a missing file, which companion of that
/// model is absent. Returns the classification and whether to retry.
fn report_failure(
    reporter: &mut Reporter,
    error: &Error,
    known: Option<&Manifest>,
    assets: &Path,
    retry_network: bool,
    attempts: u32,
    wall_time: f64,
) -> Result<(super::delivery_error::Classification, bool), Error> {
    let class = match error {
        Error::Delivery(error) => super::delivery_error::classify(error),
        Error::Io(error) => super::delivery_error::io(error),
        Error::Params(openpilot_params::Error::Io(error))
        | Error::Clock(crate::Error::Io(error)) => super::delivery_error::io(error),
        _ => super::delivery_error::Classification {
            code: "install",
            retryable: false,
        },
    };
    let retry = retry_network && class.retryable;
    let mut detail = error.to_string();
    if let Some(missing) = known.and_then(|model| missing_companions(error, assets, model)) {
        detail = format!("{detail}; {missing}");
    }
    let detail: String = detail.chars().take(2000).collect();
    reporter.error(
        if retry {
            Phase::WaitingForNetwork
        } else {
            Phase::Error
        },
        Values {
            model: known,
            downloaded: None,
            detail: Some(&detail),
        },
        class,
        attempts,
        if retry { 30 } else { 0 },
        wall_time,
    )?;
    Ok((class, retry))
}

/// For a "file not found" failure: the asset root, or the companions of
/// `model` under it, that do not exist. `None` for any other error or when
/// nothing is missing, so other details stay as they were.
fn missing_companions(error: &Error, assets: &Path, model: &Manifest) -> Option<String> {
    let io = match error {
        Error::Io(io) | Error::Delivery(super::Error::Io(io)) => io,
        _ => return None,
    };
    if io.kind() != std::io::ErrorKind::NotFound {
        return None;
    }
    if !assets.is_dir() {
        return Some(format!("eGPU asset root missing: {}", assets.display()));
    }
    let missing: Vec<String> = ["manifest.json", "model.hcq-meta.json", "model.hcq.json"]
        .iter()
        .map(|name| format!("models/{}/{name}", model.sha256))
        .filter(|relative| !assets.join(relative).is_file())
        .collect();
    (!missing.is_empty()).then(|| {
        format!(
            "missing native companion under {}: {}",
            assets.display(),
            missing.join(", ")
        )
    })
}

#[cfg(test)]
mod tests;
