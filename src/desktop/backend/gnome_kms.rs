//! GNOME-specific scanout eligibility; never infer an eDP route from display order.
use std::time::Duration;

use anyhow::{Context, Result, bail, ensure};
use serde_json::Value;
use tokio::process::Command;

/// Validate the panel against a fresh compositor snapshot before invoking polkit.
pub struct KmsPanel;

impl KmsPanel {
    pub(crate) async fn connector(self, size: (u32, u32), fps: u32) -> Result<String> {
        let mut query = Command::new("busctl");
        query.kill_on_drop(true).args([
            "--user",
            "--json=short",
            "--timeout=1",
            "call",
            "org.gnome.Mutter.DisplayConfig",
            "/org/gnome/Mutter/DisplayConfig",
            "org.gnome.Mutter.DisplayConfig",
            "GetCurrentState",
        ]);
        let out = tokio::time::timeout(Duration::from_secs(2), query.output())
            .await
            .context("Mutter GetCurrentState timed out")?
            .context("running busctl for KMS panel selection")?;
        ensure!(
            out.status.success(),
            "Mutter GetCurrentState: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        let state =
            serde_json::from_slice(&out.stdout).context("parsing Mutter GetCurrentState")?;
        Ok(panel(&state, size, fps)?.to_owned())
    }
}

// GNOME's logical monitor may be scaled. Require its current native mode to
// match the portal capture and reject rotation, mirroring and virtual outputs.
fn panel(state: &Value, size: (u32, u32), fps: u32) -> Result<&str> {
    let data = &state["data"];
    let logical = data[2].as_array().context("missing logical monitors")?;
    let [output] = logical.as_slice() else {
        bail!("expected one logical display")
    };
    ensure!(output[3] == 0, "rotated display");
    let specs = output[5].as_array().context("missing output names")?;
    let [spec] = specs.as_slice() else {
        bail!("mirrored or missing panel")
    };
    let name = spec[0].as_str().context("missing connector")?;
    ensure!(
        crate::desktop::kms_client::valid_connector(name),
        "not an internal panel: {name}"
    );
    let monitor = data[1]
        .as_array()
        .context("missing monitors")?
        .iter()
        .find(|m| &m[0] == spec)
        .context("unknown panel")?;
    let mode = monitor[1]
        .as_array()
        .context("missing panel modes")?
        .iter()
        .find(|m| m[6]["is-current"]["data"] == true)
        .context("unknown active mode")?;
    ensure!(
        mode[1] == size.0 && mode[2] == size.1,
        "panel and portal sizes differ"
    );
    let hz = mode[3].as_f64().context("unknown refresh rate")?;
    ensure!(
        (hz - f64::from(fps)).abs() < 0.1,
        "panel refresh {hz} does not match {fps} fps"
    );
    Ok(name)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn native_compositors_never_offer_the_gnome_panel() {
        use super::super::{DesktopBackend, Hyprland, Niri};
        assert!(Niri.kms_panel().is_none());
        assert!(Hyprland.kms_panel().is_none());
    }

    #[test]
    fn require_an_unrotated_single_panel_matching_the_grant() {
        let spec = json!(["eDP-2", "vendor", "model", "serial"]);
        let mode = json!(["mode", 1920, 1080, 59.94, 1, [], {"is-current":{"data":true}}]);
        let mut state = json!({"data":[1,[[spec,[mode],{}]],[[0,0,1.25,0,true,[spec],{}]],{}]});
        let size = (1920, 1080);
        assert_eq!(panel(&state, size, 60).unwrap(), "eDP-2");
        assert!(panel(&state, size, 90).is_err());
        assert!(panel(&state, (2560, 1440), 60).is_err());
        state["data"][2][0][3] = json!(1);
        assert!(panel(&state, size, 60).is_err());
        state["data"][2][0][3] = json!(0);
        state["data"][2][0][5] = json!([spec, spec]);
        assert!(panel(&state, size, 60).is_err());
        state["data"][2][0][5] = json!([spec]);
        state["data"][2][0][5][0][0] = json!("HDMI-A-1");
        assert!(panel(&state, size, 60).is_err());
    }
}
