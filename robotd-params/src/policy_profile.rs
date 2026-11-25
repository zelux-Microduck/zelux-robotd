//! Reviewed execution profile for the first HD1910 walk trial, not deployment approval.
use crate::{BusProtocol, Mode, Params, ResolvedPolicy};
use serde::{Deserialize, Serialize};

pub const HD1910_WALK_SHA256: &str =
    "1cbf8730eadd75a5704332c9f3c10f60bfa9412135b907831c9dbd731ce1795f";

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum PolicyProfile {
    #[default]
    #[serde(rename = "native")]
    Native,
    #[serde(rename = "hd1910-walk-v2")]
    Hd1910WalkV2,
}

impl ResolvedPolicy {
    pub fn validate_profile(&self) -> Result<(), String> {
        if self.profile == PolicyProfile::Native {
            return Ok(());
        }
        // Explicit runtime execution choice, distinct from training defaults.
        if self.mode != Mode::Walk
            || self.action_scale != 1.0
            || self.head_lowpass != Some(0.5)
            || self.legs_lowpass != Some(0.7)
            || self.gain != 200
            || self.voltage_adapt
            || self.stand.is_some()
            || self.sitstand.is_some()
            || self.ground_pick.is_some()
            || !self.skills.is_empty()
        {
            return Err("hd1910-walk-v2 requires walk-only, action_scale=1, head_lowpass=0.5, legs_lowpass=0.7, gain=200, voltage_adapt=false; all other slots and skills must be disabled".into());
        }
        Ok(())
    }
}

pub fn validate(params: &Params) -> Result<(), String> {
    if params.policy.profile == PolicyProfile::Native {
        return Ok(());
    }
    if params.bus.protocol != BusProtocol::FeetechSts
        || params.control.hz != 50
        || params.safety.limp_fall
        || params.safety.gain_limp > 200
        || !params.policy.walk.as_ref().is_some_and(|p| p.is_absolute())
    {
        return Err("hd1910-walk-v2 requires feetech-sts, 50Hz, gain_limp<=200, limp_fall=false and an explicit absolute walk path".into());
    }
    params.policy.resolved().validate_profile()
}

#[cfg(test)]
mod tests {
    use super::*;
    fn trial() -> Params {
        let mut p = Params::default();
        p.bus.protocol = BusProtocol::FeetechSts;
        p.bus.feetech.p_scale = 0.025;
        p.policy.profile = PolicyProfile::Hd1910WalkV2;
        p.policy.walk = Some(std::env::temp_dir().join("policy.onnx"));
        p.policy.action_scale = Some(1.0);
        p.policy.head_lowpass = Some(0.5);
        p.policy.legs_lowpass = Some(0.7);
        p.policy.voltage_adapt = false;
        for slot in [
            crate::Slot::Stand,
            crate::Slot::SitStand,
            crate::Slot::GroundPick,
            crate::Slot::KickLeft,
            crate::Slot::KickRight,
            crate::Slot::Roulade,
        ] {
            p.policy.set_slot(slot, Some("none".into()));
        }
        p
    }
    #[test]
    fn explicit_trial_resolves_without_other_networks() {
        assert!(validate(&trial()).is_ok());
    }
    #[test]
    fn native_is_unchanged() {
        assert!(validate(&Params::default()).is_ok());
    }
    #[test]
    fn generic_sts_scale_does_not_select_native_ram_gain() {
        let mut p = trial();
        p.bus.feetech.p_scale = 0.16;
        assert!(validate(&p).is_ok());
    }
    #[test]
    fn hidden_default_networks_are_refused() {
        let mut p = trial();
        p.policy.sitstand = None;
        assert!(validate(&p).is_err());
    }
    #[test]
    fn altered_execution_is_refused() {
        let mut p = trial();
        p.policy.head_lowpass = Some(1.0);
        assert!(validate(&p).is_err());
        p = trial();
        p.policy.voltage_adapt = true;
        assert!(validate(&p).is_err());
        p = trial();
        p.policy.mode = Mode::Roller;
        assert!(validate(&p).is_err());
        p = trial();
        p.control.hz = 100;
        assert!(validate(&p).is_err());
    }
}
