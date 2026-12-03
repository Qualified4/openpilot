use super::{cache::Service, paths, road_viewer, Failure};
use crate::{Error, Value};
use num_traits::ToPrimitive;

pub(super) fn segments(entry: &Value) -> Result<&[Value], Failure> {
    match entry.get("segmentFolders") {
        Value::Array(values) => Ok(values),
        value if !value.truth() => Ok(&[]),
        value => {
            Err(Error::Source(format!("'{}' object is not iterable", value.type_name())).into())
        }
    }
}
fn route_page(
    service: &Service,
    (paired, ledger): (bool, Option<&road_viewer::Ledger>),
    entry: &Value,
    offset: usize,
    limit: usize,
    descending: bool,
) -> Result<Value, Failure> {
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
    let mut page = page.to_vec();
    if descending {
        page.reverse();
    }
    let mut ordered_times = Vec::new();
    for segment in &page {
        let key = crate::json_fields::key(segment)?;
        if let Value::Object(fields) = &times {
            if let Some(value) = crate::json_fields::field(fields, &key) {
                ordered_times.push((key, value.clone()));
            }
        }
    }
    let (start, end_epoch) = service.catalog.route_time_bounds(all)?;
    let count = if entry.get("segmentCount").truth() {
        entry.get("segmentCount").int().map_err(Error::from)?
    } else {
        total.into()
    };
    let mut uploaded = 0;
    let mut partial = 0;
    let mut states = Vec::with_capacity(page.len());
    for (index, segment) in all.iter().enumerate() {
        let status = ledger
            .and_then(|ledger| {
                segment
                    .string()
                    .ok()
                    .map(|name| ledger.status(&service.root, &name))
            })
            .unwrap_or("unuploaded");
        uploaded += usize::from(status == "uploaded");
        partial += usize::from(status == "partial");
        if status != "unuploaded" || (begin..stop).contains(&index) {
            states.push((crate::json_fields::key(segment)?, Value::text(status)));
        }
    }
    let rv_status = Value::object([
        ("paired", Value::Bool(paired)),
        ("uploaded_segments", Value::integer(uploaded)),
        ("total_segments", Value::integer(total)),
        (
            "status",
            Value::text(if uploaded == total && total > 0 {
                "uploaded"
            } else if uploaded + partial > 0 {
                "partial"
            } else {
                "unuploaded"
            }),
        ),
        ("segments", Value::Object(states)),
    ]);
    let mut result = entry.clone();
    for (name, value) in [
        ("segmentFolders", Value::Array(page)),
        ("road_viewer", rv_status),
        ("segmentTimes", Value::Object(ordered_times)),
        ("segmentCount", Value::Integer(count)),
        ("segmentOffset", Value::integer(offset)),
        ("segmentLimit", Value::integer(limit)),
        (
            "segmentsNextOffset",
            if end < total {
                Value::integer(end)
            } else {
                Value::Null
            },
        ),
        ("segmentsHasMore", Value::Bool(end < total)),
        ("routeStartEpoch", Value::integer(start)),
        ("routeEndEpoch", Value::integer(end_epoch)),
        ("latestModifiedEpoch", Value::integer(end_epoch)),
        (
            "latestModifiedLabel",
            Value::text(&paths::relative_time(end_epoch, service.wall())),
        ),
    ] {
        crate::json_fields::set(&mut result, name, value)?;
    }
    Ok(result)
}
pub(super) fn routes_payload(
    service: &Service,
    road_viewer: &road_viewer::Service,
    offset: usize,
    limit: usize,
    segment_limit: usize,
    descending: bool,
) -> Result<Value, Failure> {
    let (routes, hidden_locked_segments) = service.visible_routes()?;
    let total = routes.len();
    let end = offset.saturating_add(limit).min(total);
    let page = road_viewer.with_upload_status(|paired, ledger| {
        routes[offset.min(total)..end]
            .iter()
            .map(|entry| {
                route_page(
                    service,
                    (paired, ledger),
                    entry,
                    0,
                    segment_limit,
                    descending,
                )
            })
            .collect::<Result<Vec<_>, _>>()
    })?;
    Ok(Value::object([
        ("ok", Value::Bool(true)),
        ("routes", Value::Array(page)),
        (
            "hidden_locked_segments",
            Value::integer(hidden_locked_segments),
        ),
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
    route: &str,
    offset: usize,
    limit: usize,
    descending: bool,
) -> Result<Option<Value>, Failure> {
    let (routes, _) = service.visible_routes()?;
    if route.is_empty() || route.contains(['/', '\\']) || matches!(route, "." | "..") {
        return Ok(None);
    }
    let Some(entry) = routes
        .iter()
        .find(|entry| entry.get("route").text_eq(route))
    else {
        return Ok(None);
    };
    let page = road_viewer.with_upload_status(|paired, ledger| {
        route_page(service, (paired, ledger), entry, offset, limit, descending)
    })?;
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
            let payload = routes_payload(&dashcam, &viewer, 0, 10, 5, false).unwrap();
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
}
