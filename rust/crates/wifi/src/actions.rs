use crate::{
    bus::{self, Address},
    engine::Engine,
    settings, Command, Error, Event, MeteredType,
};

impl Engine {
    pub async fn execute(&self, command: Command) -> Result<(), Error> {
        match command {
            Command::SetActive(false) | Command::SetIpv4Forward(_) | Command::Stop => Ok(()),
            Command::SetActive(true) => {
                let (state, networks) =
                    tokio::join!(self.init_wifi_state(), self.update_networks());
                state?;
                networks
            }
            Command::Connect {
                ssid,
                password,
                hidden,
            } => self.connect(&ssid, &password, hidden).await,
            Command::Forget(ssid) => {
                let result = self.forget(&ssid).await;
                if result.is_err() {
                    self.state()?.events.push(Event::ForgetFailed(ssid));
                }
                result
            }
            Command::RetryPassword { ssid, password } => {
                let epoch = self.state()?.epoch;
                let result = self.retry_password(&ssid, password).await;
                if result.is_err() {
                    let mut state = self.state()?;
                    if state.epoch == epoch
                        && state.snapshot.wifi_state.ssid.as_deref() == Some(&ssid)
                    {
                        state.set_connecting(None);
                        state.events.push(Event::NeedAuth(ssid));
                    }
                }
                result
            }
            Command::Activate(ssid) => self.activate(&ssid).await,
            Command::SetTetheringPassword(password) => self.set_password(&password).await,
            Command::SetTetheringActive(active) => self.tether(active).await,
            Command::SetCurrentNetworkMetered(metered) => self.metered(metered).await,
        }
    }
    async fn connect(&self, ssid: &str, password: &str, hidden: bool) -> Result<(), Error> {
        self.forget(ssid).await?;
        let settings = settings::connection(ssid, password, hidden);
        let device = self.state()?.device.clone();
        let Some(device) = device else {
            self.warn("No WiFi device found".into());
            return self.init_wifi_state().await;
        };
        let options =
            dbus::arg::PropMap::from([("persist".into(), settings::value("volatile".to_owned()))]);
        let reply: Result<(dbus::Path<'static>, dbus::Path<'static>, dbus::arg::PropMap), Error> =
            self.main
                .call(
                    Address {
                        path: bus::NM_PATH,
                        interface: bus::NM,
                    },
                    "AddAndActivateConnection2",
                    (
                        settings,
                        dbus::Path::new(device).map_err(Error::Request)?,
                        dbus::Path::from("/"),
                        options,
                    ),
                )
                .await;
        match reply {
            Ok(_) => Ok(()),
            Err(Error::Reply(error)) => {
                self.warn(format!(
                    "Failed to add and activate connection for {ssid}: {error}"
                ));
                self.init_wifi_state().await
            }
            Err(error) => Err(error),
        }
    }
    async fn retry_password(&self, ssid: &str, password: String) -> Result<(), Error> {
        let path = self
            .state()?
            .connection(ssid)
            .ok_or(Error::Property("saved connection"))?
            .to_owned();
        let mut profile = self.connection_settings(&path).await?;
        replace_password(&mut profile, password)?;
        // Keep the stored profile intact. The activation monitor calls Save only on success.
        self.main
            .call::<_, ()>(
                Address {
                    path: &path,
                    interface: bus::CONNECTION,
                },
                "UpdateUnsaved",
                (profile,),
            )
            .await?;
        self.activate(ssid).await
    }
    pub async fn forget(&self, ssid: &str) -> Result<(), Error> {
        let path = self.state()?.connection(ssid).map(str::to_owned);
        if let Some(path) = path {
            self.main
                .call::<_, ()>(
                    Address {
                        path: &path,
                        interface: bus::CONNECTION,
                    },
                    "Delete",
                    (),
                )
                .await?;
        }
        self.state()?.events.push(Event::Forgotten(ssid.to_owned()));
        Ok(())
    }
    pub async fn activate(&self, ssid: &str) -> Result<(), Error> {
        let (connection, device) = {
            let state = self.state()?;
            (
                state.connection(ssid).map(str::to_owned),
                state.device.clone(),
            )
        };
        let (Some(connection), Some(device)) = (connection, device) else {
            self.warn(format!(
                "Failed to activate connection for {ssid}: connection or WiFi device unavailable"
            ));
            return self.init_wifi_state().await;
        };
        let reply: Result<(dbus::Path<'static>,), Error> = self
            .main
            .call(
                Address {
                    path: bus::NM_PATH,
                    interface: bus::NM,
                },
                "ActivateConnection",
                (
                    dbus::Path::new(connection).map_err(Error::Request)?,
                    dbus::Path::new(device).map_err(Error::Request)?,
                    dbus::Path::from("/"),
                ),
            )
            .await;
        match reply {
            Ok(_) => Ok(()),
            Err(Error::Reply(error)) => {
                self.warn(format!("Failed to activate connection for {ssid}: {error}"));
                self.init_wifi_state().await
            }
            Err(error) => Err(error),
        }
    }
    async fn metered(&self, metered: MeteredType) -> Result<(), Error> {
        if self.state()?.snapshot().tethering_active {
            return Ok(());
        }
        let Some((path, _)) = self.active_connection(&self.main).await? else {
            self.warn("No active WiFi connection found".into());
            return Ok(());
        };
        let mut settings = self.connection_settings(&path).await?;
        if settings.is_empty() {
            self.warn(format!("Failed to get connection settings for {path}"));
            return Ok(());
        }
        let code = match metered {
            MeteredType::Unknown => 0_i32,
            MeteredType::Yes => 1,
            MeteredType::No => 2,
        };
        settings
            .get_mut("connection")
            .ok_or(Error::Property("connection"))?
            .insert("metered".into(), settings::value(code));
        match self
            .main
            .call::<_, ()>(
                Address {
                    path: &path,
                    interface: bus::CONNECTION,
                },
                "Update",
                (settings,),
            )
            .await
        {
            Ok(()) => Ok(()),
            Err(Error::Reply(error)) => {
                self.warn(format!("Failed to update metered settings: {error}"));
                Ok(())
            }
            Err(error) => Err(error),
        }
    }
}

fn replace_password(profile: &mut bus::Settings, password: String) -> Result<(), Error> {
    let security = profile
        .get_mut("802-11-wireless-security")
        .ok_or(Error::Property("security"))?;
    let mode = security
        .get("key-mgmt")
        .ok_or(Error::Property("key-mgmt"))?;
    if !matches!(bus::text(mode, "key-mgmt")?.as_str(), "wpa-psk" | "sae") || password.is_empty() {
        return Err(Error::Property("personal Wi-Fi password"));
    }
    security.insert("psk".into(), settings::value(password));
    Ok(())
}

#[test]
fn retry_preserves_sae_and_rejects_open() {
    let mut profile = settings::connection("phone", "test value", true);
    let group = "802-11-wireless-security";
    profile
        .get_mut(group)
        .unwrap()
        .insert("key-mgmt".into(), settings::value("sae".to_string()));
    replace_password(&mut profile, "replacement".into()).unwrap();
    assert_eq!(
        bus::text(&profile[group]["key-mgmt"], "key-mgmt").unwrap(),
        "sae"
    );
    assert!(replace_password(
        &mut settings::connection("phone", "", false),
        "replacement".into()
    )
    .is_err());
}
