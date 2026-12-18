use super::wifi::WifiContext;
use crate::{context::Action, mici::widgets::dialog::InputOptions};
use openpilot_ui_framework::{network::WifiSession, Error};
use openpilot_wifi::{Command, Event, Network, SecurityType};
use std::{
    cell::{Cell, RefCell},
    collections::VecDeque,
    rc::Rc,
};
pub(super) struct CardState {
    pub network: Network,
    pub missing: bool,
    pub forgetting: bool,
    pub wrong_password: bool,
    pub shake_start: Option<f64>,
}
pub(super) struct Movement {
    pub ssid: String,
    pub scroll: bool,
}
pub(super) struct Model {
    pub context: WifiContext,
    pub session: WifiSession,
    pub networks: RefCell<Vec<Network>>,
    pub cards: RefCell<Vec<Rc<RefCell<CardState>>>>,
    pub order: RefCell<Vec<String>>,
    pub moves: RefCell<VecDeque<Movement>>,
    pub pending_move: Cell<bool>,
    pub re_sort: Cell<bool>,
    pub revision: Cell<u64>,
    events: Rc<RefCell<VecDeque<Event>>>,
}
impl Model {
    pub fn new(context: WifiContext, session: WifiSession) -> Rc<Self> {
        let events = session.subscribe();
        Rc::new(Self {
            context,
            session,
            events,
            networks: RefCell::new(Vec::new()),
            cards: RefCell::new(Vec::new()),
            order: RefCell::new(Vec::new()),
            moves: RefCell::new(VecDeque::new()),
            pending_move: Cell::new(false),
            re_sort: Cell::new(false),
            revision: Cell::new(0),
        })
    }
    pub fn process_callbacks(&self) {
        loop {
            let event = self.events.borrow_mut().pop_front();
            let Some(event) = event else { break };
            self.event(event);
        }
    }
    pub fn show(&self) {
        self.networks_updated(self.session.snapshot().networks);
        let networks = self.networks.borrow();
        let mut cards = self.cards.borrow_mut();
        *cards = networks
            .iter()
            .filter_map(|n| {
                cards
                    .iter()
                    .find(|c| c.borrow().network.ssid == n.ssid)
                    .cloned()
            })
            .collect();
        self.re_sort.set(true);
    }
    fn networks_updated(&self, networks: Vec<Network>) {
        self.revision.set(self.revision.get().wrapping_add(1));
        let mut unique: Vec<Network> = Vec::new();
        for network in networks {
            if let Some(existing) = unique.iter_mut().find(|item| item.ssid == network.ssid) {
                *existing = network;
            } else {
                unique.push(network);
            }
        }
        let snapshot = self.session.snapshot();
        let mut cards = self.cards.borrow_mut();
        for network in &unique {
            if let Some(card) = cards
                .iter()
                .find(|card| card.borrow().network.ssid == network.ssid)
            {
                let mut card = card.borrow_mut();
                card.network = network.clone();
                card.missing = false;
                if snapshot.connected_ssid.as_deref() == Some(network.ssid.as_str()) {
                    card.wrong_password = false;
                }
            } else {
                cards.push(Rc::new(RefCell::new(CardState {
                    network: network.clone(),
                    missing: false,
                    forgetting: false,
                    wrong_password: false,
                    shake_start: None,
                })));
            }
        }
        for card in cards.iter() {
            let mut card = card.borrow_mut();
            if !unique.iter().any(|n| n.ssid == card.network.ssid) {
                card.missing = true;
            }
        }
        *self.networks.borrow_mut() = unique;
    }
    pub fn event(&self, event: Event) {
        match event {
            Event::NetworksUpdated(networks) => self.networks_updated(networks),
            Event::NeedAuth(ssid) => {
                if let Some(card) = self.card(&ssid) {
                    let mut card = card.borrow_mut();
                    card.wrong_password = true;
                    card.shake_start = Some((self.context.now_monotonic)());
                }
            }
            Event::Forgotten(ssid) | Event::ForgetFailed(ssid) => {
                if let Some(card) = self.card(&ssid) {
                    card.borrow_mut().forgetting = false;
                }
            }
            Event::Activated | Event::Disconnected => {}
        }
    }
    pub fn card(&self, ssid: &str) -> Option<Rc<RefCell<CardState>>> {
        self.cards
            .borrow()
            .iter()
            .find(|card| card.borrow().network.ssid == ssid)
            .cloned()
    }
    pub fn report(&self, result: Result<(), Error>) {
        if let Err(error) = result {
            self.context.actions.push(Action::Failure(error.into()));
        }
    }
    pub fn request_move(&self, ssid: &str, scroll: bool) {
        if self
            .order
            .borrow()
            .iter()
            .position(|value| value == ssid)
            .is_some_and(|index| index > 0)
        {
            self.pending_move.set(true);
            self.moves.borrow_mut().push_back(Movement {
                ssid: ssid.into(),
                scroll,
            });
        }
    }
    pub fn connect(self: &Rc<Self>, ssid: &str) -> Result<(), Error> {
        let network = self
            .networks
            .borrow()
            .iter()
            .find(|n| n.ssid == ssid)
            .cloned();
        let Some(network) = network else {
            eprintln!("Trying to connect to unknown network: {ssid}");
            return Ok(());
        };
        let saved = self.session.snapshot().saved_ssids.contains(&network.ssid);
        let retry = saved
            && self
                .card(ssid)
                .is_some_and(|card| card.borrow().wrong_password);
        if network.security_type == SecurityType::Unsupported
            || (retry && network.security_type == SecurityType::Open)
        {
            return Ok(());
        }
        if saved && !retry {
            self.session.send(Command::Activate(network.ssid.clone()))?;
        } else if network.security_type == SecurityType::Open {
            self.session.send(Command::Connect {
                ssid: network.ssid.clone(),
                password: String::new(),
                hidden: false,
            })?;
        } else {
            let weak = Rc::downgrade(self);
            let ssid = network.ssid.clone();
            self.context.actions.push(Action::MiciInput(InputOptions {
                hint: (self.context.tr)("Enter password"),
                text: String::new(),
                minimum_length: 8,
                auto_return: String::new(),
                callback: Some(Rc::new(move |password| {
                    if let Some(model) = weak.upgrade() {
                        model.report(model.connect_with_password(&ssid, password, retry));
                    }
                })),
            }));
            return Ok(());
        }
        self.request_move(&network.ssid, true);
        Ok(())
    }
    fn connect_with_password(
        &self,
        ssid: &str,
        password: String,
        retry: bool,
    ) -> Result<(), Error> {
        self.session.send(if retry {
            Command::RetryPassword {
                ssid: ssid.into(),
                password,
            }
        } else {
            Command::Connect {
                ssid: ssid.into(),
                password,
                hidden: false,
            }
        })?;
        self.request_move(ssid, true);
        Ok(())
    }
    pub fn forget(&self, ssid: &str) -> Result<(), Error> {
        if let Some(card) = self.card(ssid) {
            let mut card = card.borrow_mut();
            if card.forgetting {
                return Ok(());
            }
            self.session.send(Command::Forget(ssid.into()))?;
            card.forgetting = true;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_ui_framework::network::WifiBackend;
    use openpilot_wifi::Snapshot;
    #[derive(Default, Clone)]
    struct Backend {
        sent: Rc<RefCell<Vec<Command>>>,
        reject: Rc<Cell<bool>>,
    }
    impl WifiBackend for Backend {
        fn snapshot(&self) -> Result<Snapshot, Error> {
            Ok(Snapshot {
                saved_ssids: vec!["테스트용긴핫스팟이름".into()],
                networks: vec![Network {
                    ssid: "테스트용긴핫스팟이름".into(),
                    security_type: SecurityType::Wpa2,
                    strength: 90,
                    is_tethering: false,
                }],
                ..Default::default()
            })
        }
        fn drain_events(&self) -> Result<Vec<Event>, Error> {
            Ok(vec![])
        }
        fn send(&self, command: Command) -> Result<(), Error> {
            if self.reject.get() {
                return Err(Error::Contract("queue full"));
            }
            self.sent.borrow_mut().push(command);
            Ok(())
        }
    }
    fn fixture() -> (Backend, Rc<Model>) {
        let backend = Backend::default();
        let model = Model::new(
            WifiContext {
                actions: Default::default(),
                pc: true,
                now_monotonic: Rc::new(|| 0.),
                tr: Rc::new(str::to_owned),
            },
            WifiSession::new(backend.clone()).unwrap(),
        );
        model.show();
        (backend, model)
    }
    #[test]
    #[ignore = "requires a display and the native raylib plugin"]
    fn korean_wifi_render() {
        use super::super::wifi::Wifi;
        use openpilot_ui_framework::{
            application::{Application, ApplicationConfig},
            widget::WidgetHandle,
        };
        let mut app = Application::new(ApplicationConfig {
            graphics: openpilot_startup_ui::config::Config {
                big: false,
                large_viewport: false,
                pc: true,
                scale: 1.,
            },
            assets: std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../../openpilot/selfdrive/assets"),
            language: "ko".into(),
            title: "mici Wi-Fi".into(),
            dimensions: None,
            fps: 20,
            diagnostics: Default::default(),
        })
        .unwrap();
        let translations = app.translations.clone();
        let context = WifiContext {
            actions: Default::default(),
            pc: true,
            now_monotonic: Rc::new(|| 0.),
            tr: Rc::new(move |text| translations.borrow().tr(text).to_owned()),
        };
        let wifi = Wifi::with_context(
            context,
            WifiSession::new(Backend::default()).unwrap(),
            &mut app.canvas,
        )
        .unwrap();
        let model = wifi.model.clone();
        app.push(WidgetHandle::new(wifi.navigation()));
        for frame in 0..6 {
            if frame == 2 {
                model.event(Event::NeedAuth("테스트용긴핫스팟이름".into()));
            }
            assert!(app.render(|_, _| Ok(())).unwrap());
        }
        assert!(
            model
                .card("테스트용긴핫스팟이름")
                .unwrap()
                .borrow()
                .wrong_password
        );
        assert!(model.context.actions.pop().is_none());
    }
    #[test]
    fn saved_auth_cancel_then_submit() {
        let (backend, model) = fixture();
        model.connect("테스트용긴핫스팟이름").unwrap();
        assert!(matches!(
            backend.sent.borrow_mut().pop(),
            Some(Command::Activate(_))
        ));
        model.event(Event::NeedAuth("테스트용긴핫스팟이름".into()));
        model.connect("테스트용긴핫스팟이름").unwrap();
        assert!(matches!(
            model.context.actions.pop(),
            Some(Action::MiciInput(_))
        ));
        assert!(backend.sent.borrow().is_empty());
        model.connect("테스트용긴핫스팟이름").unwrap();
        let Some(Action::MiciInput(input)) = model.context.actions.pop() else {
            panic!()
        };
        input.callback.unwrap()("new test value".into());
        assert!(
            matches!(backend.sent.borrow().as_slice(),[Command::RetryPassword{ssid,..}] if ssid=="테스트용긴핫스팟이름")
        );
    }
    #[test]
    fn forget_rejection_and_failure_unlock_card() {
        let (backend, model) = fixture();
        let card = model.card("테스트용긴핫스팟이름").unwrap();
        backend.reject.set(true);
        assert!(model.forget("테스트용긴핫스팟이름").is_err());
        assert!(!card.borrow().forgetting);
        backend.reject.set(false);
        for event in [
            Event::ForgetFailed("테스트용긴핫스팟이름".into()),
            Event::Forgotten("테스트용긴핫스팟이름".into()),
        ] {
            model.forget("테스트용긴핫스팟이름").unwrap();
            assert!(card.borrow().forgetting);
            model.event(event);
            assert!(!card.borrow().forgetting);
        }
    }
}
