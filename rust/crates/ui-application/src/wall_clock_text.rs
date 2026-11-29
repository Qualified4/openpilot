//! HUD wall-clock text, formatted only when the displayed second changes.
use chrono::{DateTime, Datelike, Local};

const WEEKDAYS: [&str; 7] = ["월", "화", "수", "목", "금", "토", "일"];

#[derive(Debug, Default)]
pub struct WallClockText {
    second: Option<i64>,
    pub time: String,
    pub date: String,
}

impl WallClockText {
    /// Returns true when the text was reformatted for a new second.
    pub fn refresh(&mut self, now: &DateTime<Local>) -> bool {
        let second = now.timestamp();
        if self.second == Some(second) {
            return false;
        }
        let day = now.weekday().num_days_from_monday() as usize;
        self.time = now.format("%H:%M:%S").to_string();
        self.date = format!("{}({})", now.format("%m-%d"), WEEKDAYS[day]);
        self.second = Some(second);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use chrono::TimeZone;

    fn at(h: u32, m: u32, s: u32) -> DateTime<Local> {
        Local
            .with_ymd_and_hms(2026, 11, 30, h, m, s)
            .single()
            .unwrap()
    }

    #[test]
    fn formats_seconds_and_weekday() {
        let mut clock = WallClockText::default();
        assert!(clock.refresh(&at(7, 42, 9)));
        assert_eq!(clock.time, "07:42:09");
        assert_eq!(clock.date, "11-30(월)");
    }

    #[test]
    fn reformats_only_when_the_second_changes() {
        let mut clock = WallClockText::default();
        let first = at(23, 59, 59);
        assert!(clock.refresh(&first));
        assert!(!clock.refresh(&(first + chrono::Duration::milliseconds(999))));
        assert_eq!(clock.time, "23:59:59");
        assert!(clock.refresh(&(first + chrono::Duration::seconds(1))));
        assert_eq!(clock.time, "00:00:00");
        assert_eq!(clock.date, "12-01(화)");
    }
}
