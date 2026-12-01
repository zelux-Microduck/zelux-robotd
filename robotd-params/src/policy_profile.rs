//! Reviewed execution profile for the first HD1910 walk trial, not deployment approval.
use crate::{BusProtocol, Mode, Params, ResolvedPolicy};
use serde::{Deserialize, Serialize};

pub const HD1910_WALK_SHA256: &str =
    "1cbf8730eadd75a5704332c9f3c10f60bfa9412135b907831c9dbd731ce1795f";

pub fn skill_sha256(slot: &str) -> Option<&'static str> {
    match slot {
        "sitstand" => Some("1c94934c6421ec72ed48079cea74966868a7a59f7d732e0207d0f7bdaeed3c50"),
        "roulade" => Some("59e15d7b04d0c40e9b11b8a70bdecae6da87a5e096efc204fb58eea304fcbbac"),
        "ground_pick" => Some("b14e3a8b56ddbb8d2d831e727774a168c8f5b00194e3e431ae7593a840498c69"),
        "kick_left" => Some("ee0376c927044cdece056ba1d3e6eac77b3e02ee3f701f1feb437c183ed39a6d"),
        _ => None,
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum PolicyProfile {
    #[default]
    #[serde(rename = "native")]
    Native,
    #[serde(rename = "hd1910-walk-v2")]
    Hd1910WalkV2,
    /// Walking plus explicitly selected exported posture/one-shot networks.
    #[serde(rename = "hd1910-skills-v1")]
    Hd1910SkillsV1,
}

impl PolicyProfile {
    pub fn is_hd1910(self) -> bool {
        matches!(self, Self::Hd1910WalkV2 | Self::Hd1910SkillsV1)
    }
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
            || (self.profile == PolicyProfile::Hd1910WalkV2
                && (self.sitstand.is_some()
                    || self.ground_pick.is_some()
                    || !self.skills.is_empty()))
        {
            return Err("HD1910 requires action_scale=1, head_lowpass=0.5, legs_lowpass=0.7, gain=200, voltage_adapt=false, stand disabled; walk-v2 additionally requires all skills disabled".into());
        }
        if self.profile == PolicyProfile::Hd1910SkillsV1 {
            if (self.sitstand.is_some()
                && (self.sitstand_ramp_s != 2.0 || self.sitstand_rise_s != 1.0))
                || (self.ground_pick.is_some()
                    && (self.ground_pick_period != 4.0
                        || self.ground_pick_end_phase != 0.7
                        || self.ground_pick_action_scale != 1.0
                        || self.ground_pick_gain_ratio != 1.0))
            {
                return Err("HD1910 skills require exported sit/pick timing and scale/gain".into());
            }
            for path in self.sitstand.iter().chain(self.ground_pick.iter()) {
                if !path.is_absolute() {
                    return Err("HD1910 skills require explicit absolute model paths".into());
                }
            }
            for skill in &self.skills {
                if !matches!(skill.name.as_str(), "roulade" | "kick_left")
                    || !skill.resolved_path().is_some_and(|path| path.is_absolute())
                    || skill.command != [0.0; 3]
                    || skill.unwind != [0.0; 3]
                    || skill.unwind_s != 0.0
                    || skill.duration != if skill.name == "roulade" { 1.0 } else { 0.5 }
                    || skill.chain != (skill.name == "roulade")
                    || skill.params.action_scale != Some(1.0)
                    || skill.params.gain_ratio.is_some_and(|ratio| ratio != 1.0)
                {
                    return Err("HD1910 skills require exported zero-command timing, scale=1 and explicit supported models".into());
                }
            }
        }
        Ok(())
    }
}

pub fn validate(params: &Params) -> Result<(), String> {
    if params.policy.profile == PolicyProfile::Native {
        return Ok(());
    }
    if params.policy.profile == PolicyProfile::Hd1910SkillsV1 {
        for slot in [
            crate::Slot::Stand,
            crate::Slot::SitStand,
            crate::Slot::GroundPick,
            crate::Slot::KickLeft,
            crate::Slot::KickRight,
            crate::Slot::Roulade,
        ] {
            if params.policy.slot(slot).is_none() {
                return Err(
                    "HD1910 skills require every optional slot to be explicit (path or none)"
                        .into(),
                );
            }
        }
    }
    if params.bus.protocol != BusProtocol::FeetechSts
        || params.control.hz != 50
        || params.safety.limp_fall
        || params.safety.gain_limp > 200
        || !params.policy.walk.as_ref().is_some_and(|p| p.is_absolute())
    {
        return Err("HD1910 requires feetech-sts, 50Hz, gain_limp<=200, limp_fall=false and an explicit absolute walk path".into());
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
    fn skills_profile_is_explicit_and_keeps_the_native_driver_contract() {
        let mut p = trial();
        p.policy.profile = PolicyProfile::Hd1910SkillsV1;
        p.policy.sitstand = Some(std::env::temp_dir().join("sitstand/policy.onnx"));
        p.policy.roulade = Some(std::env::temp_dir().join("roulade/policy.onnx"));
        p.policy.skills = vec![crate::SkillDef {
            name: "roulade".into(),
            duration: 1.0,
            chain: true,
            params: crate::SkillOverrides {
                action_scale: Some(1.0),
                ..Default::default()
            },
            ..Default::default()
        }];
        assert!(validate(&p).is_ok());
        assert!(p.policy.profile.is_hd1910());
        p.policy.skills[0].duration = 2.0;
        assert!(validate(&p).is_err());
        p.policy.skills[0].duration = 1.0;
        p.policy.stand = Some(std::env::temp_dir().join("teacher.onnx"));
        assert!(validate(&p).is_err());
    }
    #[test]
    fn skills_profile_refuses_hidden_models_and_missing_weight_slots() {
        let mut p = trial();
        p.policy.profile = PolicyProfile::Hd1910SkillsV1;
        p.policy.sitstand = None;
        assert!(validate(&p).is_err());
        p.policy.sitstand = Some("none".into());
        p.policy.kick_right = Some(std::env::temp_dir().join("missing.onnx"));
        assert!(validate(&p).is_err());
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
