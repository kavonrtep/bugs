//! Watches whether the machine runs on battery.

use std::fs;
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

/// True if a system battery is discharging. Batteries of mice, headsets and
/// the like (scope "Device") don't count.
fn on_battery(root: &Path) -> bool {
    let Ok(entries) = fs::read_dir(root) else {
        return false;
    };
    entries.flatten().any(|e| {
        let is = |file: &str, value: &str| {
            fs::read_to_string(e.path().join(file)).is_ok_and(|s| s.trim() == value)
        };
        is("type", "Battery") && !is("scope", "Device") && is("status", "Discharging")
    })
}

/// Reading battery state can take a while on some laptops, so a thread does it
/// and drawing never waits.
pub fn watch() -> Arc<AtomicBool> {
    let root = Path::new("/sys/class/power_supply");
    let state = Arc::new(AtomicBool::new(on_battery(root)));
    let shared = state.clone();
    std::thread::spawn(move || {
        loop {
            std::thread::sleep(Duration::from_secs(10));
            shared.store(on_battery(root), Ordering::Relaxed);
        }
    });
    state
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detects_discharging_system_battery() {
        let root = std::env::temp_dir().join(format!("bugs-power-{}", std::process::id()));
        let put = |dev: &str, file: &str, value: &str| {
            fs::create_dir_all(root.join(dev)).unwrap();
            fs::write(root.join(dev).join(file), format!("{value}\n")).unwrap();
        };
        assert!(!on_battery(&root));
        put("mouse", "type", "Battery");
        put("mouse", "scope", "Device");
        put("mouse", "status", "Discharging");
        put("BAT0", "type", "Battery");
        put("BAT0", "status", "Not charging");
        assert!(!on_battery(&root));
        put("BAT0", "status", "Discharging");
        assert!(on_battery(&root));
        fs::remove_dir_all(&root).unwrap();
    }
}
