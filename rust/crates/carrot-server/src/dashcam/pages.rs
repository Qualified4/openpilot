use super::{
    cache::Service,
    delete::{self, RuntimeState},
    paths, road_viewer, Failure,
};
use crate::{Error, Value};
use num_traits::ToPrimitive;
use std::collections::HashMap;

pub(super) fn segments(entry: &Value) -> Result<&[Value], Failure> {
    match entry.get("segmentFolders") {
        Value::Array(values) => Ok(values),
        value if !value.truth() => Ok(&[]),
        value => {
            Err(Error::Source(format!("'{}' object is not iterable", value.type_name())).into())
        }
    }
}

struct PreparedRoutePage {
    entry: Value,
    all_segments: Vec<Value>,
    page_segments: Vec<Value>,
    begin: usize,
    stop: usize,
    ordered_times: Vec<(Vec<u32>, Value)>,
    count: num_bigint::BigInt,
    offset: usize,
    limit: usize,
    end: usize,
    total: usize,
    start_epoch: i64,
    end_epoch: i64,
    size_bytes: u64,
    preserved: bool,
    is_active: bool,
    deletable: bool,
    delete_block_reason: Value,
}

fn prepare_route_page(
    service: &Service,
    runtime: &RuntimeState,
    top_level_entries: Option<&[std::ffi::CString]>,
    entry: &Value,
    unfiltered_segments: Option<&[Value]>,
    offset: usize,
    limit: usize,
    descending: bool,
) -> Result<PreparedRoutePage, Failure> {
    let all = segments(entry)?;
    let total = all.len();
    let offset = offset.min(total);
    let limit = limit.clamp(1, 2000);
    let end = offset.saturating_add(limit).min(total);
    let (begin, stop) = if descending {
        (total.saturating_sub(end), total.saturating_sub(offset))
    } else {
        (offset, end)
    };
    let page = &all[begin..stop];
    let seed = if begin > 0 {
        &all[begin - 1]
    } else {
        &Value::Null
    };
    let times = service.catalog.compute_segment_times(page, seed)?;
    let mut page_segments = page.to_vec();
    if descending {
        page_segments.reverse();
    }
    let mut ordered_times = Vec::new();
    for segment in &page_segments {
        let key = crate::json_fields::key(segment)?;
        if let Value::Object(fields) = &times {
            if let Some(value) = crate::json_fields::field(fields, &key) {
                ordered_times.push((key, value.clone()));
            }
        }
    }
    let (start_epoch, end_epoch) = service.catalog.route_time_bounds(all)?;
    let full_segments = unfiltered_segments.unwrap_or(all);
    let size_bytes = service.catalog.route_size(full_segments)?;
    let preserved = service.catalog.route_has_preserve(full_segments);
    let route_name = entry.get("route").string().unwrap_or_default();
    let valid_name = delete::validate_route_name(&route_name).is_ok()
        && full_segments.iter().all(|seg| {
            seg.string()
                .ok()
                .is_some_and(|name| delete::is_matching_segment_name(&name, &route_name))
        });
    let is_current = runtime
        .current_route
        .as_deref()
        .map(str::trim)
        .is_some_and(|active| !active.is_empty() && active == route_name);
    let (has_invalid_top_level, is_active, unsafe_reason) =
        service.route_delete_status(&route_name, top_level_entries, full_segments, is_current);
    let valid_name = valid_name && !has_invalid_top_level;
    let deletable = valid_name
        && !runtime.state_unavailable
        && !runtime.is_onroad
        && !is_active
        && unsafe_reason.is_none();
    let delete_block_reason = if runtime.is_onroad {
        Value::text("onroad")
    } else if runtime.state_unavailable {
        Value::text("state_unavailable")
    } else if is_active {
        Value::text("active_route")
    } else if !valid_name {
        Value::text("invalid_route")
    } else if let Some(reason) = unsafe_reason {
        Value::text(reason)
    } else {
        Value::Null
    };
    let count = if entry.get("segmentCount").truth() {
        entry.get("segmentCount").int().map_err(Error::from)?
    } else {
        total.into()
    };

    Ok(PreparedRoutePage {
        entry: entry.clone(),
        all_segments: all.to_vec(),
        page_segments,
        begin,
        stop,
        ordered_times,
        count,
        offset,
        limit,
        end,
        total,
        start_epoch,
        end_epoch,
        size_bytes,
        preserved,
        is_active,
        deletable,
        delete_block_reason,
    })
}

fn attach_upload_status(
    service: &Service,
    (paired, ledger): (bool, Option<&road_viewer::SegmentSnapshot>),
    runtime: &RuntimeState,
    prepared: PreparedRoutePage,
) -> Result<Value, Failure> {
    let mut uploaded = 0;
    let mut partial = 0;
    let mut states = Vec::with_capacity(prepared.page_segments.len());
    for (index, segment) in prepared.all_segments.iter().enumerate() {
        let status = ledger
            .and_then(|ledger| {
                segment.string().ok().map(|name| {
                    ledger.status(
                        &service.root,
                        &name,
                        !runtime.is_onroad && !runtime.state_unavailable,
                    )
                })
            })
            .unwrap_or("unuploaded");
        uploaded += usize::from(status == "uploaded");
        partial += usize::from(status == "partial");
        if status != "unuploaded" || (prepared.begin..prepared.stop).contains(&index) {
            states.push((crate::json_fields::key(segment)?, Value::text(status)));
        }
    }
    let rv_status = Value::object([
        ("paired", Value::Bool(paired)),
        ("uploaded_segments", Value::integer(uploaded)),
        ("total_segments", Value::integer(prepared.total)),
        (
            "status",
            Value::text(if uploaded == prepared.total && prepared.total > 0 {
                "uploaded"
            } else if uploaded + partial > 0 {
                "partial"
            } else {
                "unuploaded"
            }),
        ),
        ("segments", Value::Object(states)),
    ]);
    let mut result = prepared.entry;
    for (name, value) in [
        ("segmentFolders", Value::Array(prepared.page_segments)),
        ("road_viewer", rv_status),
        ("segmentTimes", Value::Object(prepared.ordered_times)),
        ("segmentCount", Value::Integer(prepared.count)),
        ("segmentOffset", Value::integer(prepared.offset)),
        ("segmentLimit", Value::integer(prepared.limit)),
        (
            "segmentsNextOffset",
            if prepared.end < prepared.total {
                Value::integer(prepared.end)
            } else {
                Value::Null
            },
        ),
        (
            "segmentsHasMore",
            Value::Bool(prepared.end < prepared.total),
        ),
        ("routeStartEpoch", Value::integer(prepared.start_epoch)),
        ("routeEndEpoch", Value::integer(prepared.end_epoch)),
        ("latestModifiedEpoch", Value::integer(prepared.end_epoch)),
        (
            "latestModifiedLabel",
            Value::text(&paths::relative_time(prepared.end_epoch, service.wall())),
        ),
        ("sizeBytes", Value::integer(prepared.size_bytes)),
        ("preserved", Value::Bool(prepared.preserved)),
        ("isActive", Value::Bool(prepared.is_active)),
        ("deletable", Value::Bool(prepared.deletable)),
        ("deleteBlockReason", prepared.delete_block_reason),
    ] {
        crate::json_fields::set(&mut result, name, value)?;
    }
    Ok(result)
}

pub(super) fn routes_payload(
    service: &Service,
    road_viewer: &road_viewer::Service,
    runtime: &RuntimeState,
    offset: usize,
    limit: usize,
    segment_limit: usize,
    descending: bool,
) -> Result<Value, Failure> {
    let (routes, hidden_locked_segments) =
        service.visible_routes(!runtime.is_onroad && !runtime.state_unavailable)?;
    let total = routes.len();
    let start = offset.min(total);
    let end = offset.saturating_add(limit).min(total);
    let page_slice = &routes[start..end];

    // Map ONLY the paged routes to their unfiltered segment lists (avoiding whole-realdata scan).
    let unfiltered = if page_slice.is_empty() {
        HashMap::new()
    } else {
        let mut wanted: HashMap<Vec<u32>, Vec<Value>> = page_slice
            .iter()
            .filter_map(|entry| match entry.get("route") {
                Value::Text(key) => Some((key.clone(), Vec::new())),
                _ => None,
            })
            .collect();
        for entry in service.cached_routes()? {
            if let Value::Text(key) = entry.get("route") {
                if let Some(slot) = wanted.get_mut(key) {
                    *slot = segments(&entry)?.to_vec();
                }
            }
        }
        wanted
    };

    // Snapshot realdata top-level entry names once per page request so GET evaluates the
    // EXACT same `<route>--*` candidate set (including top-level symlinks & non-digit suffixes) as DELETE.
    let top_level_entries = if page_slice.is_empty() {
        None
    } else {
        delete::read_realdata_top_level_entries(service.root())
    };

    // Perform ALL disk I/O (times, sizes, preserve xattr, active checks) OUTSIDE Road Viewer ledger lock.
    let prepared: Vec<PreparedRoutePage> = page_slice
        .iter()
        .map(|entry| {
            let full = match entry.get("route") {
                Value::Text(key) => unfiltered.get(key).map(Vec::as_slice),
                _ => None,
            };
            prepare_route_page(
                service,
                runtime,
                top_level_entries.as_deref(),
                entry,
                full,
                0,
                segment_limit,
                descending,
            )
        })
        .collect::<Result<Vec<_>, _>>()?;

    // Snapshot Road Viewer ledger strictly in memory under lock, release lock immediately,
    // then run all upload-status filesystem checks OUTSIDE the ledger lock.
    let seg_names: Vec<String> = prepared
        .iter()
        .flat_map(|item| item.all_segments.iter())
        .filter_map(|seg| seg.string().ok())
        .collect();
    let (paired, snapshot) =
        road_viewer.upload_status_snapshot(seg_names.iter().map(String::as_str));
    let page = prepared
        .into_iter()
        .map(|item| attach_upload_status(service, (paired, snapshot.as_ref()), runtime, item))
        .collect::<Result<Vec<_>, _>>()?;

    let storage = service.storage_info().unwrap_or(Value::Null);
    let current_route = runtime
        .current_route
        .as_deref()
        .map(str::trim)
        .filter(|value| !value.is_empty())
        .map_or(Value::Null, Value::text);
    Ok(Value::object([
        ("ok", Value::Bool(true)),
        ("routes", Value::Array(page)),
        (
            "hidden_locked_segments",
            Value::integer(hidden_locked_segments),
        ),
        ("isOnroad", Value::Bool(runtime.is_onroad)),
        (
            "driveStateUnavailable",
            Value::Bool(runtime.state_unavailable),
        ),
        ("currentRoute", current_route),
        ("storage", storage),
        ("root", super::paths::path_value(&service.root)),
        ("offset", Value::integer(offset)),
        ("limit", Value::integer(limit)),
        ("segmentLimit", Value::integer(segment_limit)),
        ("total", Value::integer(total)),
        (
            "nextOffset",
            if end < total {
                Value::integer(end)
            } else {
                Value::Null
            },
        ),
        ("hasMore", Value::Bool(end < total)),
    ]))
}

pub(super) fn segments_payload(
    service: &Service,
    road_viewer: &road_viewer::Service,
    runtime: &RuntimeState,
    route: &str,
    offset: usize,
    limit: usize,
    descending: bool,
) -> Result<Option<Value>, Failure> {
    let (routes, _) = service.visible_routes(!runtime.is_onroad && !runtime.state_unavailable)?;
    if route.is_empty() || route.contains(['/', '\\']) || matches!(route, "." | "..") {
        return Ok(None);
    }
    let Some(entry) = routes
        .iter()
        .find(|entry| entry.get("route").text_eq(route))
    else {
        return Ok(None);
    };
    let unfiltered = service
        .cached_routes()?
        .into_iter()
        .find(|item| item.get("route").text_eq(route))
        .and_then(|item| segments(&item).ok().map(|segs| segs.to_vec()));
    let top_level_entries = delete::read_realdata_top_level_entries(service.root());
    let prepared = prepare_route_page(
        service,
        runtime,
        top_level_entries.as_deref(),
        entry,
        unfiltered.as_deref(),
        offset,
        limit,
        descending,
    )?;
    let seg_names: Vec<String> = prepared
        .all_segments
        .iter()
        .filter_map(|seg| seg.string().ok())
        .collect();
    let (paired, snapshot) =
        road_viewer.upload_status_snapshot(seg_names.iter().map(String::as_str));
    let page = attach_upload_status(service, (paired, snapshot.as_ref()), runtime, prepared)?;
    Ok(Some(Value::object([
        ("ok", Value::Bool(true)),
        ("route", Value::text(route)),
        ("segments", page.get("segmentFolders").clone()),
        ("segmentTimes", page.get("segmentTimes").clone()),
        ("road_viewer", page.get("road_viewer").clone()),
        ("offset", page.get("segmentOffset").clone()),
        ("limit", page.get("segmentLimit").clone()),
        ("total", page.get("segmentCount").clone()),
        ("nextOffset", page.get("segmentsNextOffset").clone()),
        ("hasMore", page.get("segmentsHasMore").clone()),
    ])))
}

pub(super) fn bounded(value: Option<String>, name: &str, default: usize, maximum: usize) -> usize {
    let minimum: usize = if name == "offset" { 0 } else { 1 };
    let number = value
        .filter(|value| !value.is_empty())
        .and_then(|value| Value::text(&value).int().ok())
        .unwrap_or_else(|| default.into());
    number
        .max(minimum.into())
        .min(maximum.into())
        .to_usize()
        .unwrap_or(minimum)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    #[test]
    fn empty_routes_report_hidden_segments_and_refresh_after_unlock() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("segments");
        fs::create_dir(&root).unwrap();
        let dashcam = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
        let uploads =
            super::super::Uploads::for_test(root.clone(), temp.path().join("unused"), None);
        let viewer = road_viewer::Service::new(root.clone(), temp.path().join("state"), uploads);
        let counts = || {
            let runtime = RuntimeState {
                is_onroad: true,
                ..RuntimeState::default()
            };
            let payload = routes_payload(&dashcam, &viewer, &runtime, 0, 10, 5, false).unwrap();
            let body: serde_json::Value = serde_json::from_str(&payload.encode().unwrap()).unwrap();
            (
                body["total"].as_u64(),
                body["hidden_locked_segments"].as_u64(),
            )
        };
        assert_eq!(counts(), (Some(0), Some(0)));
        let segment = root.join("0000042a--0123456789--0");
        fs::create_dir(&segment).unwrap();
        fs::write(segment.join("rlog.zst"), b"log").unwrap();
        fs::write(segment.join("rlog.lock"), b"").unwrap();
        fs::write(segment.join("qcamera.ts.lock"), b"").unwrap();
        assert_eq!(counts(), (Some(0), Some(1)));
        fs::remove_file(segment.join("rlog.lock")).unwrap();
        fs::remove_file(segment.join("qcamera.ts.lock")).unwrap();
        assert_eq!(counts(), (Some(1), Some(0)));
    }

    #[test]
    fn get_routes_marks_symlink_and_uninspectable_routes_not_deletable() {
        use std::os::unix::fs::symlink;
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("segments");
        let outside = temp.path().join("outside");
        fs::create_dir(&root).unwrap();
        fs::create_dir(&outside).unwrap();
        let route = "0000042a--0123456789";
        let seg = root.join(format!("{route}--0"));
        fs::create_dir(&seg).unwrap();
        fs::write(seg.join("rlog.zst"), b"log").unwrap();
        fs::write(seg.join("qcamera.ts"), b"vid").unwrap();
        symlink(&outside, seg.join("escape")).unwrap();

        let dashcam = Service::for_test(root.clone(), temp.path().join("read.json"), None, None);
        let uploads =
            super::super::Uploads::for_test(root.clone(), temp.path().join("unused"), None);
        let viewer = road_viewer::Service::new(root.clone(), temp.path().join("state"), uploads);
        let payload =
            routes_payload(&dashcam, &viewer, &RuntimeState::default(), 0, 10, 5, false).unwrap();
        let body: serde_json::Value = serde_json::from_str(&payload.encode().unwrap()).unwrap();
        assert_eq!(body["routes"][0]["route"], route);
        assert_eq!(body["routes"][0]["deletable"], false);
        assert_eq!(body["routes"][0]["deleteBlockReason"], "symlink_rejected");

        // Top-level symlink sibling (`route--1 -> outside`) and non-digit suffix sibling (`route--tmp`)
        // must also mark the route `deletable: false` in GET (100% matching DELETE 400 rejection).
        let route_top_sym = "0000042b--abcdef1234";
        let seg_ok = root.join(format!("{route_top_sym}--0"));
        fs::create_dir(&seg_ok).unwrap();
        fs::write(seg_ok.join("rlog.zst"), b"log").unwrap();
        symlink(&outside, root.join(format!("{route_top_sym}--1"))).unwrap();

        let route_non_digit = "0000042c--1122334455";
        let seg_ok2 = root.join(format!("{route_non_digit}--0"));
        fs::create_dir(&seg_ok2).unwrap();
        fs::write(seg_ok2.join("rlog.zst"), b"log").unwrap();
        let bad_dir = root.join(format!("{route_non_digit}--tmp"));
        fs::create_dir(&bad_dir).unwrap();

        dashcam.invalidate_cache().unwrap();
        let payload =
            routes_payload(&dashcam, &viewer, &RuntimeState::default(), 0, 10, 5, false).unwrap();
        let body: serde_json::Value = serde_json::from_str(&payload.encode().unwrap()).unwrap();
        let by_route: HashMap<_, _> = body["routes"]
            .as_array()
            .unwrap()
            .iter()
            .map(|r| (r["route"].as_str().unwrap(), r))
            .collect();
        assert_eq!(by_route[route_top_sym]["deletable"], false);
        assert_eq!(
            by_route[route_top_sym]["deleteBlockReason"],
            "symlink_rejected"
        );
        assert_eq!(by_route[route_non_digit]["deletable"], false);
        assert_eq!(
            by_route[route_non_digit]["deleteBlockReason"],
            "invalid_route"
        );
    }
}
