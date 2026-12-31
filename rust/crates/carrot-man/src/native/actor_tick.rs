use super::super::{
    broadcast::Broadcast,
    bus, clock,
    config::Config,
    parameters::{Write, Writes},
};
use crate::{
    curve::{curve_speed, CurveInput, VisionCurveSpeed, NO_LIMIT_KPH},
    geos::Geos,
    navi_curve::{NaviCurveInput, NaviCurvePoint, NaviCurveSpeed},
    owner::Owner,
    route::{RouteInput, RouteUpdate},
    serv::TickInput,
    Error,
};
use openpilot_messaging::runtime::{PubMaster, SubMaster};
use openpilot_params::Params;
use std::{
    sync::atomic::{AtomicBool, Ordering},
    time::Duration,
};
const PARAMS_EVERY: u8 = 20;

#[derive(Default)]
pub(super) struct ParamsCache {
    onroad: Option<bool>,
    curve_factor: f64,
    next_refresh: Option<f64>,
    ticks_remaining: u8,
}

impl ParamsCache {
    fn needs_refresh(&self, now: f64) -> bool {
        self.ticks_remaining == 0 || self.next_refresh.is_none_or(|next| now >= next)
    }

    fn refreshed(&mut self, now: f64) {
        self.next_refresh = Some(now + 1.);
        self.ticks_remaining = PARAMS_EVERY - 1;
    }
}

pub(super) struct Tick<'a> {
    pub owner: &'a mut Owner,
    pub sub: &'a mut SubMaster,
    pub publisher: &'a mut PubMaster,
    pub vision: &'a mut VisionCurveSpeed,
    pub navi_curve: &'a mut NaviCurveSpeed,
    pub geos: Option<&'a Geos>,
    pub params: &'a Params,
    pub tick_params: &'a mut ParamsCache,
    pub writes: &'a Writes,
    pub config: &'a Config,
    pub network_connected: &'a AtomicBool,
    pub broadcast: &'a mut Broadcast,
    pub gps: &'a str,
}
pub(super) fn tick(context: Tick<'_>) -> Result<(), Error> {
    let Tick {
        owner,
        sub,
        publisher,
        vision,
        navi_curve,
        geos,
        params,
        tick_params,
        writes,
        config,
        network_connected,
        broadcast,
        gps,
    } = context;
    sub.update_with_optional(Duration::ZERO, &["livePose"])?;
    let inputs = bus::read(&sub.state, gps)?;
    let mono = clock::monotonic();
    let refresh = tick_params.needs_refresh(mono);
    network_connected.store(inputs.network_connected, Ordering::Relaxed);
    let navd_updated = inputs.navd_route.is_some();
    if let Some(route) = &inputs.navd_route {
        let coordinates = owner.route.send_routes(route, true)?;
        publisher.send(
            "navRoute",
            &crate::wire::route(&coordinates, clock::timestamp()?)?,
        )?;
    }
    if let Some(payload) = inputs.v2.clone() {
        owner.navigation.accept_v2(payload, mono);
    } else if !inputs.v2_alive {
        owner.navigation.v2_transport_lost(mono);
    }
    let projected = owner.navigation.select(mono).map_err(Error::Contract)?;
    let action = owner.serv.project(projected.clone());
    if let Some(action) = action {
        writes.send(Write::Traffic(action))?;
    }
    if refresh {
        tick_params.onroad = params.get_bool("IsOnroad").ok();
    }
    let route_update = projected.selection.snapshot.as_ref().map(|s| RouteUpdate {
        session_id: projected.session_id.clone(),
        sequence: i64::try_from(projected.sequences[4]).unwrap_or(i64::MAX),
        present: s.control.route_present,
        polyline: s.control.route_points.clone(),
        force: navd_updated,
        onroad: tick_params.onroad.unwrap_or(false),
    });
    if let Some(coordinates) = owner.route.update(route_update, navd_updated)? {
        publisher.send(
            "navRoute",
            &crate::wire::route(&coordinates, clock::timestamp()?)?,
        )?;
    }
    if refresh {
        tick_params.curve_factor = crate::serv::settings::Settings::curve_factor(params)?;
    }
    let factor = tick_params.curve_factor;
    let curve = if inputs.model_usable {
        inputs.car.as_ref().and_then(|car| {
            curve_speed(
                &inputs.model,
                CurveInput {
                    v_ego: car.v_ego,
                    sensitivity: factor,
                    lower_limit_kph: owner.serv.settings.curve_lower_limit,
                    speed_ratio: car.v_clu_ratio,
                    a_ego: car.a_ego,
                },
            )
        })
    } else {
        None
    };
    // In the target's units (cluster speed): see curve_speed's ratio.
    vision.ego_kph = inputs.car.as_ref().map(|car| {
        let ratio = if car.v_clu_ratio > 0.5 && car.v_clu_ratio <= 1.2 {
            car.v_clu_ratio
        } else {
            1.
        };
        car.v_ego * 3.6 / ratio
    });
    let vturn = vision.update_nanos(
        curve,
        mono,
        inputs.model_usable.then_some(inputs.model_stamp),
    );
    let navi_curve_speed = if let Some(car) = inputs
        .car
        .as_ref()
        .filter(|_| inputs.car_usable && inputs.selfdrive_alive)
    {
        let point = (car.vehicle_navi_curve_curvature.is_finite()
            && car.vehicle_navi_curve_curvature != 0.)
            .then_some(NaviCurvePoint {
                distance: car.vehicle_navi_curve_distance,
                curvature: car.vehicle_navi_curve_curvature,
            });
        let cruise = inputs.model.cruise_cluster_kph.unwrap_or(car.v_cruise);
        navi_curve.update(
            point,
            NaviCurveInput {
                v_ego: car.v_ego,
                sensitivity: factor,
                lower_limit_kph: owner.serv.settings.curve_lower_limit,
                speed_ratio: car.v_clu_ratio,
                cruise_kph: cruise,
                route_state: car.vehicle_navi_curve_route_state,
            },
            inputs.model_usable.then_some(&inputs.model),
            mono,
        )
    } else {
        navi_curve.reset();
        NO_LIMIT_KPH
    };
    owner.serv.curve_ahead = navi_curve.ahead();
    let onroad = match tick_params.onroad {
        Some(value) => value,
        None => params.get_bool("IsOnroad")?,
    };
    let preview = owner.route.preview(
        RouteInput {
            onroad,
            active_carrot: owner.serv.nav.active_carrot,
            position: (owner.serv.gps.longitude, owner.serv.gps.latitude),
            heading_deg: owner.serv.gps.bearing,
            road_limit: owner.serv.nav.road_limit,
            deceleration: owner.serv.settings.deceleration,
            v_ego: inputs.car.as_ref().map_or(0., |c| c.v_ego),
        },
        geos,
    )?;
    let paths = preview
        .points
        .iter()
        .zip(&preview.distances)
        .map(|(p, d)| format!("{:.2},{:.2},{d:.2}", p.0, p.1))
        .collect::<Vec<_>>()
        .join(";");
    if refresh {
        owner.serv.settings = crate::serv::settings::Settings::read(params)?;
        tick_params.onroad = Some(onroad);
        tick_params.refreshed(mono);
    } else {
        tick_params.ticks_remaining -= 1;
    }
    let decision = owner.serv.tick(TickInput {
        now: mono,
        car: inputs.car.clone(),
        selfdrive_alive: inputs.selfdrive_alive,
        distance_traveled: inputs.distance_traveled,
        vision_speed: vturn,
        navi_curve_speed,
        route_speed: preview.speed,
        gps: inputs.gps.clone(),
        nav_instruction: inputs.instruction.clone(),
        pose: inputs.pose,
    });
    let remote = owner
        .peers
        .selected()
        .map_or(String::new(), |a| a.ip().to_string());
    publisher.send(
        "carrotMan",
        &crate::wire::carrot(&owner.serv, &decision, &remote, clock::timestamp()?, &paths)?,
    )?;
    publisher.send(
        "navInstructionCarrot",
        &crate::wire::instruction(
            &owner.serv,
            &decision,
            bus::fallback(&sub.state)?,
            clock::timestamp()?,
        )?,
    )?;
    broadcast.send(owner, &inputs, params, writes, config, mono)?;
    Ok::<_, Error>(())
}

#[cfg(test)]
mod tests {
    use super::ParamsCache;

    #[test]
    fn upstream_port_params_tick_zero_twenty_and_wall_clock() {
        let mut params = ParamsCache::default();
        assert!(params.needs_refresh(100.));
        assert!(params.needs_refresh(100.05)); // An unsuccessful initial read never commits.
        params.refreshed(100.);
        for tick in 1..20 {
            assert!(!params.needs_refresh(100. + f64::from(tick) * 0.05));
            params.ticks_remaining -= 1;
        }
        assert!(params.needs_refresh(101.));
        params.refreshed(101.);
        assert!(params.needs_refresh(102.));
        assert!(!params.needs_refresh(101.999));
        assert!(ParamsCache::default().needs_refresh(101.));
    }
}
