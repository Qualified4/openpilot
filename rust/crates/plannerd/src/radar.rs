use crate::lead::Lead;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize)]
#[serde(default, rename_all = "camelCase", deny_unknown_fields)]
pub struct Radar {
    pub lead_one: Lead,
    pub lead_two: Lead,
    pub lead_cut_in_risk: Lead,
}

impl Radar {
    pub fn has_lead(&self) -> bool {
        self.lead_one.status || self.lead_two.status
    }

    /// The MPC cannot follow a lead with broken values, so it drives without that lead.
    pub fn without_unusable_leads(mut self) -> Self {
        for lead in [&mut self.lead_one, &mut self.lead_two] {
            if lead.status && !lead.valid_for_tuning() {
                *lead = Lead::default();
            }
        }
        self
    }
}

#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize, PartialEq, Eq, PartialOrd, Ord)]
#[serde(transparent)]
pub struct RadarSource(pub u16);

impl RadarSource {
    pub const fn corner(self) -> bool {
        matches!(self.0, 2..=4)
    }
}

#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize)]
#[serde(default, rename_all = "camelCase", deny_unknown_fields)]
pub struct RadarPoint {
    pub track_id: u64,
    pub measured: bool,
    pub d_rel: f64,
    pub v_rel: f64,
    pub a_rel: f64,
    pub a_lead: f64,
    pub j_lead: f64,
    pub radar_source: RadarSource,
}

#[test]
fn plan_reports_either_lead_but_not_cut_in_risk_alone() {
    let mut radar = Radar::default();
    radar.lead_cut_in_risk.status = true;
    for (one, two, expected) in [
        (false, false, false),
        (true, false, true),
        (false, true, true),
        (true, true, true),
    ] {
        radar.lead_one.status = one;
        radar.lead_two.status = two;
        assert_eq!(radar.has_lead(), expected);
    }
}
