//! 받는 메시지의 목록. 구독도 해석도 이 표 하나를 따른다.

macro_rules! services {
    ($($service:ident $name:literal $hz:literal;)*) => {
        /// 화면이 쓰는 openpilot 서비스.
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        pub enum Service { $($service),* }

        impl Service {
            /// 구독하는 것 전부.
            pub const ALL: &[Service] = &[$(Service::$service),*];

            /// msgq 이름.
            pub const fn name(self) -> &'static str {
                match self { $(Service::$service => $name),* }
            }

            /// 보내는 주기(Hz). 0 이면 일이 있을 때만 보낸다.
            pub const fn hz(self) -> f32 {
                match self { $(Service::$service => $hz),* }
            }
        }
    };
}

services! {
    ModelV2 "modelV2" 20.0;
    CarState "carState" 100.0;
    CarControl "carControl" 100.0;
    CarOutput "carOutput" 100.0;
    CarParams "carParams" 0.02;
    ControlsState "controlsState" 100.0;
    SelfdriveState "selfdriveState" 100.0;
    LongitudinalPlan "longitudinalPlan" 20.0;
    LateralPlan "lateralPlan" 20.0;
    LiveParameters "liveParameters" 20.0;
    LiveCalibration "liveCalibration" 4.0;
    LivePose "livePose" 20.0;
    RadarState "radarState" 20.0;
    LiveTracks "liveTracks" 20.0;
    CarrotMan "carrotMan" 0.0;
    CarrotNavi "carrotNavi" 2.0;
    DriverMonitoringState "driverMonitoringState" 20.0;
    DriverStateV2 "driverStateV2" 20.0;
    RoadCameraState "roadCameraState" 20.0;
    WideRoadCameraState "wideRoadCameraState" 20.0;
    DeviceState "deviceState" 2.0;
    PandaStates "pandaStates" 10.0;
    PeripheralState "peripheralState" 2.0;
    GpsLocationExternal "gpsLocationExternal" 10.0;
    VisionResult "customReservedRawData0" 0.0;
    BlindspotSources "customReservedRawData1" 0.0;
}

/// 서비스 묶음.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct ServiceSet(u32);

impl ServiceSet {
    pub const fn of(services: &[Service]) -> Self {
        let mut bits = 0;
        let mut i = 0;
        while i < services.len() {
            bits |= 1 << services[i] as u32;
            i += 1;
        }
        Self(bits)
    }

    pub fn insert(&mut self, service: Service) {
        self.0 |= 1 << service as u32;
    }

    pub const fn touches(self, other: ServiceSet) -> bool {
        self.0 & other.0 != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 보내는 쪽 표가 바뀌면 살아 있음을 잘못 본다.
    #[test]
    fn matches_the_senders_table() {
        let table = include_str!("../../../../openpilot/cereal/services.py");
        for service in Service::ALL {
            let head = format!("\"{}\": (", service.name());
            let row = table.lines().find_map(|line| line.trim().strip_prefix(&head)).expect(&head);
            let hz: f32 = row.split(',').nth(1).unwrap().trim().trim_end_matches([')', '.']).parse().unwrap();
            assert_eq!(service.hz(), hz, "{}", service.name());
        }
    }
}
