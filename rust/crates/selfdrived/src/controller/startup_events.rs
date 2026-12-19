use super::{effects::Effects, views::Views, Controller, Error};
use crate::state::EventType;
use openpilot_cereal::{car_capnp::car_state, log_capnp::onroad_event::EventName};
use openpilot_messaging::state::State;
impl Controller {
    pub fn update_system_ready_alert(
        &mut self,
        cs: car_state::Reader<'_>,
        state: &State,
        effects: &mut impl Effects,
    ) -> Result<(), Error> {
        if self.system_ready_alerted || self.mode.replay || self.mode.simulation {
            return Ok(());
        }
        let ready = self.initialized
            && !self.config.passive
            && (Views { state }).device()?.get_started()
            && cs.get_can_valid()
            && !cs.get_can_timeout()
            && state.all_checks(&[])?
            && !self.events.contains(EventType::NoEntry);
        if !ready {
            self.system_ready_since = None;
            return Ok(());
        }
        let since = *self.system_ready_since.get_or_insert(state.frame());
        if (state.frame() - since) as f64 * 0.01 < 0.5
            || !self.alerts.current().alert_type.is_empty()
        {
            return Ok(());
        }
        self.events.add(EventName::SystemReady, false);
        self.update_alerts(cs, state, effects)?;
        self.system_ready_alerted = true;
        Ok(())
    }
}
