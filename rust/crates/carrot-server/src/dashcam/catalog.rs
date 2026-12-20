pub use super::selectors::{
    segment_file_summary, source_qlog, source_rlog, source_video, source_video_end_epoch,
};
use super::{paths, selectors, Failure};
use crate::{Error, Value};
use num_bigint::BigInt;
use std::{
    collections::HashMap,
    fs,
    path::{Path, PathBuf},
    sync::Mutex,
};

pub const MAX_CACHED_SEGMENTS: usize = 1024;

struct BoundedCache<V> {
    generation: u64,
    entries: HashMap<Vec<u32>, V>,
}

impl<V: Copy> BoundedCache<V> {
    fn new() -> Self {
        Self {
            generation: 0,
            entries: HashMap::new(),
        }
    }
    fn clear(&mut self) {
        self.generation = self.generation.wrapping_add(1);
        self.entries.clear();
        self.entries.shrink_to(0);
    }
    fn get(&self, key: &[u32]) -> (u64, Option<V>) {
        (self.generation, self.entries.get(key).copied())
    }
    fn insert_if_current(&mut self, expected_generation: u64, key: Vec<u32>, value: V) {
        if self.generation != expected_generation {
            return;
        }
        if !self.entries.contains_key(&key) && self.entries.len() >= MAX_CACHED_SEGMENTS {
            return;
        }
        self.entries.insert(key, value);
    }
}

pub struct Catalog {
    root: PathBuf,
    end_epochs: Mutex<BoundedCache<i64>>,
    segment_sizes: Mutex<BoundedCache<u64>>,
}
pub type RouteKey = (u8, u32, Vec<u32>, Vec<u32>);
pub fn route_creation_key(route: &Value) -> Result<RouteKey, Failure> {
    let raw = paths::points(route)?;
    let hex = |point: &u32| matches!(*point, 48..=57 | 65..=70 | 97..=102);
    if raw.len() == 20
        && raw[8..10] == [45, 45]
        && raw[..8].iter().all(hex)
        && raw[10..].iter().all(hex)
    {
        let number = raw[..8]
            .iter()
            .filter_map(|point| char::from_u32(*point))
            .collect::<String>();
        let number = u32::from_str_radix(&number, 16)
            .map_err(|_| Error::Source("invalid route count".into()))?;
        Ok((1, number, Vec::new(), raw))
    } else {
        Ok((0, 0, raw.clone(), raw))
    }
}
pub fn segment_creation_key(segment: &Value) -> Result<(RouteKey, BigInt, Vec<u32>), Failure> {
    let raw = paths::points(segment)?;
    let parts = paths::parts(&raw);
    let route = if parts.len() >= 2 {
        Value::Text(parts[..parts.len() - 1].join(&[45, 45][..]))
    } else {
        Value::Text(raw.clone())
    };
    Ok((
        route_creation_key(&route)?,
        paths::segment_index(segment),
        raw,
    ))
}
impl Catalog {
    pub fn new(root: PathBuf) -> Self {
        Self {
            root,
            end_epochs: Mutex::new(BoundedCache::new()),
            segment_sizes: Mutex::new(BoundedCache::new()),
        }
    }
    pub fn invalidate(&self) -> Result<(), Failure> {
        self.end_epochs
            .lock()
            .map_err(|_| Error::Source("dashcam epoch lock poisoned".into()))?
            .clear();
        self.segment_sizes
            .lock()
            .map_err(|_| Error::Source("dashcam size lock poisoned".into()))?
            .clear();
        Ok(())
    }
    #[cfg(test)]
    pub(super) fn cached_size_count(&self) -> usize {
        self.segment_sizes
            .lock()
            .map(|cache| cache.entries.len())
            .unwrap_or(0)
    }
    #[cfg(test)]
    pub(super) fn cached_size_capacity(&self) -> usize {
        self.segment_sizes
            .lock()
            .map(|cache| cache.entries.capacity())
            .unwrap_or(0)
    }
    pub fn segment_is_complete(&self, segment: &Value) -> Result<bool, Failure> {
        selectors::segment_is_complete(&self.root, segment)
    }
    pub fn build_routes(&self) -> Result<Vec<Value>, Failure> {
        if !self.root.is_dir() {
            return Ok(Vec::new());
        }
        let entries =
            fs::read_dir(&self.root).map_err(|error| crate::state::io_error(error, &self.root))?;
        let mut groups: Vec<(Vec<u32>, Vec<Vec<u32>>)> = Vec::new();
        for entry in entries.flatten() {
            if !entry.file_type().is_ok_and(|kind| kind.is_dir()) {
                continue;
            }
            let Value::Text(name) = paths::path_value(Path::new(&entry.file_name())) else {
                continue;
            };
            let parts = paths::parts(&name);
            if parts.len() < 2
                || !parts.last().is_some_and(|part| {
                    !part.is_empty()
                        && part
                            .iter()
                            .all(|point| crate::param_qr::is_python_digit(*point))
                })
            {
                continue;
            }
            let route = parts[..parts.len() - 1].join(&[45, 45][..]);
            if let Some((_, names)) = groups.iter_mut().find(|(value, _)| value == &route) {
                names.push(name);
            } else {
                groups.push((route, vec![name]));
            }
        }
        let mut routes = Vec::new();
        for (route, mut segments) in groups {
            segments.sort_by(|first, second| {
                paths::segment_index(&Value::Text(first.clone()))
                    .cmp(&paths::segment_index(&Value::Text(second.clone())))
                    .then_with(|| first.cmp(second))
            });
            let key = route_creation_key(&Value::Text(route.clone()))?;
            let title = route
                .iter()
                .position(|point| *point != 48)
                .map_or_else(|| route.clone(), |start| route[start..].to_vec());
            let route = Value::Text(route);
            let count = segments.len();
            routes.push((
                key,
                Value::object([
                    ("route", route.clone()),
                    ("title", Value::Text(title)),
                    ("dateLabel", paths::route_date_label(&route)),
                    (
                        "segmentFolders",
                        Value::Array(segments.into_iter().map(Value::Text).collect()),
                    ),
                    ("segmentCount", Value::integer(count)),
                ]),
            ));
        }
        routes.sort_by(|(first, _), (second, _)| second.cmp(first));
        Ok(routes.into_iter().map(|(_, route)| route).collect())
    }
    fn end_epoch(&self, segment: &Value) -> Result<i64, Failure> {
        let points = paths::points(segment)?;
        let (generation, cached) = self
            .end_epochs
            .lock()
            .map_err(|_| Error::Source("dashcam epoch lock poisoned".into()))?
            .get(&points);
        if let Some(epoch) = cached {
            return Ok(epoch);
        }
        let epoch = source_video_end_epoch(
            &self
                .root
                .join(paths::value_path(&Value::Text(points.clone()))?),
        );
        if epoch > 0 {
            self.end_epochs
                .lock()
                .map_err(|_| Error::Source("dashcam epoch lock poisoned".into()))?
                .insert_if_current(generation, points, epoch);
        }
        Ok(epoch)
    }
    pub fn compute_segment_times(
        &self,
        segments: &[Value],
        seed: &Value,
    ) -> Result<Value, Failure> {
        let mut times = Vec::new();
        let mut previous_index: Option<BigInt> = None;
        let mut previous_end = 0;
        if seed.truth() {
            let end = self.end_epoch(seed)?;
            if end > 0 {
                previous_index = Some(paths::segment_index(seed));
                previous_end = end;
            }
        }
        for name in segments {
            let index = paths::segment_index(name);
            let end = self.end_epoch(name)?;
            if end <= 0 {
                previous_index = None;
                previous_end = 0;
                continue;
            }
            let contiguous = previous_end > 0
                && end >= previous_end
                && previous_index
                    .as_ref()
                    .is_some_and(|previous| index == previous + 1);
            let start = if contiguous {
                previous_end
            } else {
                end.saturating_sub(60)
            }
            .clamp(0, end);
            let Value::Text(key) = name else {
                return Err(Error::Source("unhashable segment name".into()).into());
            };
            crate::json_fields::insert(
                &mut times,
                key.clone(),
                Value::object([
                    ("startEpoch", Value::integer(start)),
                    ("endEpoch", Value::integer(end)),
                ]),
            );
            previous_index = Some(index);
            previous_end = end;
        }
        Ok(Value::Object(times))
    }
    pub fn route_time_bounds(&self, segments: &[Value]) -> Result<(i64, i64), Failure> {
        let Some(first) = segments.first() else {
            return Ok((0, 0));
        };
        let first_end = self.end_epoch(first)?;
        let last_end = if segments.last() == Some(first) {
            first_end
        } else {
            self.end_epoch(&segments[segments.len() - 1])?
        };
        Ok((
            if first_end > 0 {
                first_end.saturating_sub(60).max(0)
            } else {
                0
            },
            last_end.max(0),
        ))
    }
    pub fn segment_size(&self, segment: &Value) -> Result<u64, Failure> {
        let points = paths::points(segment)?;
        let (generation, cached) = self
            .segment_sizes
            .lock()
            .map_err(|_| Error::Source("dashcam size lock poisoned".into()))?
            .get(&points);
        if let Some(size) = cached {
            return Ok(size);
        }
        let path = self
            .root
            .join(paths::value_path(&Value::Text(points.clone()))?);
        let size = dir_regular_bytes(&path);
        if size > 0 && selectors::segment_dir_is_complete(&path) {
            self.segment_sizes
                .lock()
                .map_err(|_| Error::Source("dashcam size lock poisoned".into()))?
                .insert_if_current(generation, points, size);
        }
        Ok(size)
    }
    pub fn route_size(&self, segments: &[Value]) -> Result<u64, Failure> {
        let mut total = 0_u64;
        for segment in segments {
            total = total.saturating_add(self.segment_size(segment)?);
        }
        Ok(total)
    }
    pub fn segment_has_preserve(&self, segment: &Value) -> bool {
        let Ok(points) = paths::points(segment) else {
            return false;
        };
        let Ok(rel) = paths::value_path(&Value::Text(points)) else {
            return false;
        };
        has_preserve_xattr(&self.root.join(rel))
    }
    pub fn route_has_preserve(&self, segments: &[Value]) -> bool {
        segments
            .iter()
            .any(|segment| self.segment_has_preserve(segment))
    }
}

fn dir_regular_bytes(root: &Path) -> u64 {
    let mut stack = vec![root.to_path_buf()];
    let mut total = 0_u64;
    while let Some(dir) = stack.pop() {
        let Ok(entries) = fs::read_dir(&dir) else {
            continue;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            let Ok(meta) = fs::symlink_metadata(&path) else {
                continue;
            };
            let kind = meta.file_type();
            if kind.is_symlink() {
                continue;
            }
            if kind.is_dir() {
                stack.push(path);
            } else if kind.is_file() {
                total = total.saturating_add(meta.len());
            }
        }
    }
    total
}

pub(super) fn has_preserve_xattr(path: &Path) -> bool {
    let mut buffer = [0_u8; 2];
    matches!(
        rustix::fs::lgetxattr(path, "user.preserve", &mut buffer[..]),
        Ok(1) if buffer[0] == b'1'
    )
}
