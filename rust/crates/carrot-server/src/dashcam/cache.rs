use super::{catalog::Catalog, read_state::ReadState, Failure};
use crate::{config::Config, Error, Value};
use num_traits::ToPrimitive;
use std::{
    collections::HashSet,
    fs,
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::{SystemTime, UNIX_EPOCH},
};

struct Cached {
    signature: Option<(i128, u64)>,
    time: f64,
    routes: Option<Vec<Value>>,
}
pub struct Service {
    pub(super) root: PathBuf,
    pub catalog: Catalog,
    pub(super) read_state: ReadState,
    cached: Mutex<Cached>,
    pub(super) delete_lock: Mutex<()>,
    monotonic: Mutex<Option<f64>>,
    wall: Option<i64>,
}
impl Service {
    pub(crate) fn root(&self) -> &Path {
        &self.root
    }

    pub fn original(config: &Config) -> Arc<Self> {
        let root = std::env::var_os("CARROT_DASHCAM_ROOT")
            .filter(|value| !value.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| "/data/media/0/realdata".into());
        Self::for_test(
            root,
            config.state.join("dashcam_read_state.json"),
            None,
            None,
        )
    }
    pub fn for_test(
        root: PathBuf,
        state: PathBuf,
        wall: Option<i64>,
        monotonic: Option<f64>,
    ) -> Arc<Self> {
        Arc::new(Self {
            catalog: Catalog::new(root.clone()),
            root,
            read_state: ReadState::new(state),
            cached: Mutex::new(Cached {
                signature: None,
                time: 0.,
                routes: None,
            }),
            delete_lock: Mutex::new(()),
            monotonic: Mutex::new(monotonic),
            wall,
        })
    }
    pub fn set_monotonic(&self, now: f64) -> Result<(), Failure> {
        *self
            .monotonic
            .lock()
            .map_err(|_| Error::Source("dashcam clock lock poisoned".into()))? = Some(now);
        Ok(())
    }
    fn now(&self) -> Result<f64, Failure> {
        if let Some(now) = *self
            .monotonic
            .lock()
            .map_err(|_| Error::Source("dashcam clock lock poisoned".into()))?
        {
            return Ok(now);
        }
        let time = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
        Ok(time
            .tv_sec
            .to_f64()
            .ok_or_else(|| Error::Source("invalid monotonic seconds".into()))?
            + time
                .tv_nsec
                .to_f64()
                .ok_or_else(|| Error::Source("invalid monotonic fraction".into()))?
                / 1e9)
    }
    pub(super) fn wall(&self) -> i64 {
        self.wall.unwrap_or_else(|| {
            let seconds = match SystemTime::now().duration_since(UNIX_EPOCH) {
                Ok(time) => time.as_secs_f64(),
                Err(error) => -error.duration().as_secs_f64(),
            };
            Value::Float(seconds)
                .int()
                .ok()
                .and_then(|value| value.to_i64())
                .unwrap_or(0)
        })
    }
    pub fn invalidate_cache(&self) -> Result<(), Failure> {
        {
            let mut cached = self
                .cached
                .lock()
                .map_err(|_| Error::Source("dashcam route lock poisoned".into()))?;
            cached.signature = None;
            cached.time = 0.;
            cached.routes = None;
        }
        self.catalog.invalidate()
    }
    pub fn storage_info(&self) -> Option<Value> {
        let target = if self.root.exists() {
            self.root.as_path()
        } else {
            self.root.parent()?
        };
        let stat = rustix::fs::statvfs(target).ok()?;
        let unit = u128::from(if stat.f_frsize > 0 {
            stat.f_frsize
        } else {
            stat.f_bsize
        });
        let total = u128::from(stat.f_blocks).saturating_mul(unit);
        let available = u128::from(stat.f_bavail).saturating_mul(unit);
        let used = total.saturating_sub(available);
        Some(Value::object([
            (
                "totalBytes",
                Value::integer(total.min(u128::from(u64::MAX)) as u64),
            ),
            (
                "availableBytes",
                Value::integer(available.min(u128::from(u64::MAX)) as u64),
            ),
            (
                "usedBytes",
                Value::integer(used.min(u128::from(u64::MAX)) as u64),
            ),
        ]))
    }
    pub(super) fn route_delete_status(
        &self,
        route: &str,
        top_level_entries: Option<&[std::ffi::CString]>,
        route_segments: &[Value],
        is_current_route: bool,
    ) -> (bool, bool, Option<&'static str>) {
        super::delete::inspect_route_candidates_for_get(
            &self.root,
            route,
            top_level_entries,
            route_segments,
            is_current_route,
        )
    }
    pub fn cached_routes(&self) -> Result<Vec<Value>, Failure> {
        let signature = fs::metadata(&self.root).ok().map(|metadata| {
            (
                i128::from(metadata.mtime()) * 1_000_000_000 + i128::from(metadata.mtime_nsec()),
                metadata.size(),
            )
        });
        let now = self.now()?;
        {
            let cached = self
                .cached
                .lock()
                .map_err(|_| Error::Source("dashcam route lock poisoned".into()))?;
            if let Some(routes) = &cached.routes {
                if now - cached.time < 300. && signature == cached.signature {
                    return Ok(routes.clone());
                }
            }
        }
        self.catalog.invalidate()?;
        let routes = self.catalog.build_routes()?;
        let mut cached = self
            .cached
            .lock()
            .map_err(|_| Error::Source("dashcam route lock poisoned".into()))?;
        cached.time = self.now()?;
        cached.signature = signature;
        cached.routes = Some(routes.clone());
        Ok(routes)
    }
    pub(super) fn visible_routes(&self, offroad: bool) -> Result<(Vec<Value>, usize), Failure> {
        let routes = self.cached_routes()?;
        let mut hidden = HashSet::new();
        'tail: for entry in &routes {
            for segment in super::pages::segments(entry)?.iter().rev() {
                if self.catalog.segment_is_complete(segment)? {
                    break 'tail;
                }
                let Value::Text(points) = segment else {
                    return Err(Error::Source("expected segment text".into()).into());
                };
                let path = super::paths::value_path(segment)?;
                if !super::delete::locked_segment_is_visible(&self.root, &path, offroad) {
                    hidden.insert(points.clone());
                }
            }
        }
        if hidden.is_empty() {
            return Ok((routes, 0));
        }
        let mut visible = Vec::new();
        for mut entry in routes {
            let segments = super::pages::segments(&entry)?
                .iter()
                .filter(|segment| !matches!(segment,Value::Text(points) if hidden.contains(points)))
                .cloned()
                .collect::<Vec<_>>();
            if segments.is_empty() {
                continue;
            }
            let count = segments.len();
            crate::json_fields::set(&mut entry, "segmentFolders", Value::Array(segments))?;
            crate::json_fields::set(&mut entry, "segmentCount", Value::integer(count))?;
            visible.push(entry);
        }
        Ok((visible, hidden.len()))
    }
    pub(super) fn recent(&self, limit: usize) -> Result<Vec<Value>, Failure> {
        let mut completed = Vec::new();
        for entry in self.cached_routes()? {
            for segment in super::pages::segments(&entry)?.iter().rev() {
                if !self.catalog.segment_is_complete(segment)? {
                    continue;
                }
                completed.push(segment.clone());
                if completed.len() >= limit {
                    return Ok(completed);
                }
            }
        }
        Ok(completed)
    }
}
