//! Deployment data exported by Training Studio. No motor or service operations.
use crate::model::{DEFAULT_POSITION, JOINT_NAMES, MOUTH_INDEX, NUM_JOINTS};
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::path::Path;

#[derive(Clone, Debug)]
pub struct Contract {
    pub task: String,
    pub slot: String,
    pub home: [f64; NUM_JOINTS],
    pub scale: f64,
    pub training_action_scale: f64,
    pub ema_old_weight: f64,
    /// Explicitly unfiltered exports use direct targets for this model only.
    pub target_filter_passthrough: bool,
    /// A separately declared deployment override; never rewrites the training contract.
    pub runtime_execution_profile: Option<RuntimeExecutionProfile>,
    /// Runtime coefficients declared by this roller export, separate from training EMA.
    pub roller_execution: Option<(f64, f64, f64)>,
    pub body_padding: bool,
    pub head_padding: bool,
    pub firmware_p: u8,
    pub sit_ramp_s: f64,
    pub command_period_s: Option<f64>,
    pub limits: [(f64, f64); 13],
}

/// Uniform runtime tuning explicitly selected for one exported model. It applies to the
/// same Walk network in every posture; there is no inference-phase or IMU classifier.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RuntimeExecutionProfile {
    pub schema: String,
    pub model_sha256: String,
    pub mode: String,
    pub action_scale: f64,
    pub head_lowpass: f64,
    pub legs_lowpass: f64,
}

impl RuntimeExecutionProfile {
    fn validate(&self, contract: &Contract, digest: &str) -> Result<(), String> {
        if self.schema != "microduck-runtime-execution/v1"
            || self.mode != "uniform"
            || self.model_sha256 != digest
        {
            return Err("runtime execution profile identity or uniform mode mismatch".into());
        }
        if !contract.is_unfiltered_joint_walk()
            || contract.training_action_scale != 1.0
            || contract.ema_old_weight != 0.0
        {
            return Err(
                "uniform runtime profile requires the unfiltered scale-1 VelStand rough contract"
                    .into(),
            );
        }
        if !self.action_scale.is_finite()
            || !(0.1..=2.0).contains(&self.action_scale)
            || !self.head_lowpass.is_finite()
            || !(0.0..=1.0).contains(&self.head_lowpass)
            || self.head_lowpass == 0.0
            || !self.legs_lowpass.is_finite()
            || !(0.0..=1.0).contains(&self.legs_lowpass)
            || self.legs_lowpass == 0.0
        {
            return Err("invalid uniform action scale or target filter coefficients".into());
        }
        Ok(())
    }
}
fn number(v: Option<&Value>, name: &str) -> Result<f64, String> {
    v.and_then(Value::as_f64)
        .filter(|x| x.is_finite())
        .ok_or_else(|| format!("missing finite {name}"))
}
pub fn task_slot(task: &str) -> Result<&'static str, String> {
    if task.starts_with("Mjlab-Velocity-")
        || matches!(
            task,
            "Mjlab-VelStand-Flat-MicroDuck" | "Mjlab-VelStand-Rough-Backlash-MicroDuck"
        )
    {
        Ok("walk")
    } else if task.starts_with("Mjlab-SitStand-") {
        Ok("sitstand")
    } else if task.starts_with("Mjlab-StandUp-") {
        Ok("stand")
    } else if task.starts_with("Mjlab-GroundPick-")
        || matches!(
            task,
            "Mjlab-RollerCrouch-Flat-Backlash-MicroDuck" | "Mjlab-Spin-Flat-MicroDuck"
        )
    {
        Ok("ground_pick")
    } else if task.starts_with("Mjlab-Roulade-") {
        Ok("roulade")
    } else {
        Err(format!("task adapter not supported: {task}"))
    }
}
fn read_json(path: &Path) -> Result<Value, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    serde_json::from_slice(&bytes).map_err(|e| format!("{}: {e}", path.display()))
}
impl Contract {
    /// The gait uses the saved walking scale. Recovery retains the official
    /// standing scale; neither path multiplies its training scale a second time.
    pub fn uses_global_action_scale(&self) -> bool {
        matches!(
            self.task.as_str(),
            "Mjlab-Velocity-Rough-Backlash-MicroDuck" | "Mjlab-VelStand-Rough-Backlash-MicroDuck"
        )
    }
    pub fn is_unfiltered_joint_walk(&self) -> bool {
        self.task == "Mjlab-VelStand-Rough-Backlash-MicroDuck"
            && self.slot == "walk"
            && self.target_filter_passthrough
    }
    pub fn clamp_command(&self, mut c: crate::obs::Command, velocity: bool) -> crate::obs::Command {
        if velocity {
            for i in 0..3 {
                c.twist[i] = c.twist[i].clamp(self.limits[i].0, self.limits[i].1);
            }
        }
        for i in 0..4 {
            c.head[i] = c.head[i].clamp(self.limits[i + 3].0, self.limits[i + 3].1);
        }
        c.body.z = c.body.z.clamp(self.limits[9].0, self.limits[9].1);
        c.body.roll = c.body.roll.clamp(self.limits[10].0, self.limits[10].1);
        c.body.pitch = c.body.pitch.clamp(self.limits[11].0, self.limits[11].1);
        c
    }
    pub fn load(path: &Path) -> Result<Self, String> {
        let directory = path.parent().ok_or("model has no directory")?;
        let contract_path = directory.join("deployment-contract.json");
        let json = read_json(&contract_path)?;
        let manifest = read_json(&directory.join("manifest.json"))?;
        let bytes = std::fs::read(path).map_err(|e| e.to_string())?;
        let digest = Sha256::digest(&bytes)
            .iter()
            .map(|b| format!("{b:02x}"))
            .collect::<String>();
        if manifest["onnx_sha256"].as_str() != Some(&digest) || manifest["task"] != json["task"] {
            return Err("model checksum or task differs from export manifest".into());
        }
        let mut contract =
            Self::parse(&json).map_err(|e| format!("{}: {e}", contract_path.display()))?;
        let runtime_path = directory.join("deployment-runtime.json");
        if runtime_path.exists() {
            let runtime = read_json(&runtime_path)?;
            contract
                .apply_runtime_commands(&runtime, &digest)
                .map_err(|e| format!("{}: {e}", runtime_path.display()))?;
        }
        let execution_path = directory.join("deployment-execution.json");
        if execution_path.exists() {
            // Typed parsing also rejects duplicate fields instead of losing them in Value.
            let bytes = std::fs::read(&execution_path)
                .map_err(|e| format!("{}: {e}", execution_path.display()))?;
            let profile: RuntimeExecutionProfile = serde_json::from_slice(&bytes)
                .map_err(|e| format!("{}: {e}", execution_path.display()))?;
            profile
                .validate(&contract, &digest)
                .map_err(|e| format!("{}: {e}", execution_path.display()))?;
            contract.runtime_execution_profile = Some(profile);
        }
        Ok(contract)
    }
    fn apply_runtime_commands(&mut self, runtime: &Value, digest: &str) -> Result<(), String> {
        if runtime["schema"] != "microduck-runtime-commands/v1"
            || runtime["model_sha256"].as_str() != Some(digest)
        {
            return Err("runtime command ranges belong to another model".into());
        }
        for (name, dimension, offset, padding) in [
            ("head_pose", 4, 3, self.head_padding),
            ("body_pose", 6, 7, self.body_padding),
        ] {
            if let Some(value) = runtime["commands"].get(name) {
                if padding {
                    return Err("runtime command ranges cannot override zero padding".into());
                }
                let rows = value
                    .as_array()
                    .filter(|r| r.len() == dimension)
                    .ok_or("runtime command dimension mismatch")?;
                for (i, row) in rows.iter().enumerate() {
                    let row = row
                        .as_array()
                        .filter(|r| r.len() == 2)
                        .ok_or("runtime command range mismatch")?;
                    let lo = number(row.first(), "runtime lower limit")?;
                    let hi = number(row.get(1), "runtime upper limit")?;
                    if lo > hi {
                        return Err("invalid runtime command range".into());
                    }
                    self.limits[offset + i] = (lo, hi);
                }
            }
        }
        Ok(())
    }
    pub fn parse(v: &Value) -> Result<Self, String> {
        // Target-filter format and encoder-side backlash observations are independent.
        // Roulade has both an older EMA export and a newer target-filter export under
        // the same task name, but neither one declares backlash observations.
        let backlash_observations = matches!(
            v["task"].as_str(),
            Some(
                "Mjlab-Velocity-Rough-Backlash-MicroDuck"
                    | "Mjlab-StandUp-Rough-Backlash-MicroDuck"
                    | "Mjlab-VelStand-Rough-Backlash-MicroDuck"
                    | "Mjlab-GroundPick-Flat-Backlash-MicroDuck"
                    | "Mjlab-Velocity-Swizzle-Backlash-MicroDuck"
                    | "Mjlab-RollerCrouch-Flat-Backlash-MicroDuck"
                    | "Mjlab-BallKickLeft-Flat-Backlash-MicroDuck"
            )
        ) && v["task_adapter"] == "hd1910-official0151";
        let ball_kick = matches!(
            v["task"].as_str(),
            Some("Mjlab-BallKick-Flat-MicroDuck" | "Mjlab-BallKickLeft-Flat-Backlash-MicroDuck")
        );
        let roller_export = matches!(
            v["task"].as_str(),
            Some(
                "Mjlab-Velocity-Swizzle-Backlash-MicroDuck"
                    | "Mjlab-RollerCrouch-Flat-Backlash-MicroDuck"
                    | "Mjlab-Spin-Flat-MicroDuck"
            )
        ) && v["task_adapter"] == "hd1910-official0151";
        let roller_crouch = v["task"] == "Mjlab-RollerCrouch-Flat-Backlash-MicroDuck";
        let roller_stand = v["task"] == "Mjlab-RollerStandUp-Flat-MicroDuck";
        let current_target_contract = roller_export
            || roller_stand
            || backlash_observations
            || (v["task_adapter"] == "hd1910-official0151"
                && (v["task"] == "Mjlab-Roulade-Flat-MicroDuck" || ball_kick)
                && (v.get("action_filter").is_some()
                    || v.get("export_contract_revision").is_some()));
        let official_supported = v["task_adapter"] == "hd1910-official0151"
            && matches!(
                v["task"].as_str(),
                Some(
                    "Mjlab-VelStand-Flat-MicroDuck"
                        | "Mjlab-GroundPick-Flat-MicroDuck"
                        | "Mjlab-GroundPick-Flat-Backlash-MicroDuck"
                        | "Mjlab-Roulade-Flat-MicroDuck"
                        | "Mjlab-StandUp-Flat-MicroDuck"
                        | "Mjlab-Velocity-Rough-Backlash-MicroDuck"
                        | "Mjlab-StandUp-Rough-Backlash-MicroDuck"
                        | "Mjlab-VelStand-Rough-Backlash-MicroDuck"
                        | "Mjlab-BallKick-Flat-MicroDuck"
                        | "Mjlab-BallKickLeft-Flat-Backlash-MicroDuck"
                        | "Mjlab-Velocity-Swizzle-Backlash-MicroDuck"
                        | "Mjlab-RollerCrouch-Flat-Backlash-MicroDuck"
                        | "Mjlab-Spin-Flat-MicroDuck"
                        | "Mjlab-RollerStandUp-Flat-MicroDuck"
                )
            )
            && v["target_firmware"]["version"] == "0.15.1"
            && v["control_hz"] == 50.0;
        let v2_supported = v["task_adapter"] == "hd1910-v2"
            && matches!(
                v["task"].as_str(),
                Some(
                    "Mjlab-StandUp-Flat-MicroDuck-V2-HD1910"
                        | "Mjlab-Velocity-Flat-MicroDuck-V2-HD1910"
                )
            );
        if v["schema"] != "microduck-deployment-contract/v1"
            || (v["task_adapter"] != "hd1910-v1" && !v2_supported && !official_supported)
            || v["input_dim"] != 61
            || v["output_dim"] != 14
            || v["obs_normalizer"] != "baked_in_onnx"
        {
            return Err(
                "requires an adapted HD1910 contract, normalized ONNX obs[1,61] -> actions[1,14]"
                    .into(),
            );
        }
        let task = v["task"].as_str().ok_or("missing task")?.to_string();
        let slot = if roller_stand {
            // No automatic stand slot or invented execution window: this export only
            // permits a separately configured zero-command skill.
            if !v["slot"].is_null()
                || v["role"] != "roller_stand"
                || v["robot_mode"] != "roller"
                || !v["required_skill_settings"].is_null()
                || v["runtime_compatibility"]["native_runtime"]["route"] != "manual_skill"
                || v["command_contract"]
                    != serde_json::json!({
                        "encoding":"constant", "idle":[0,0,0],
                        "twist":"zeros", "head":"zeros", "body":"zeros"
                    })
            {
                return Err(
                    "roller stand requires its unbound manual zero-command contract".into(),
                );
            }
            "roller_stand".to_string()
        } else if ball_kick {
            let slot = v["slot"].as_str().ok_or("missing ball kick slot")?;
            if !matches!(slot, "kick_left" | "kick_right")
                || v["role"].as_str() != Some(slot)
                || (task == "Mjlab-BallKickLeft-Flat-Backlash-MicroDuck" && slot != "kick_left")
            {
                return Err("ball kick slot and role must agree on kick_left or kick_right".into());
            }
            let skill = &v["required_skill_settings"];
            let zero_command = |value: &Value| {
                value.as_array().is_some_and(|values| {
                    values.len() == 3 && values.iter().all(|v| v.as_f64() == Some(0.0))
                })
            };
            if v["command_encoding"] != "constant"
                || v["command_contract"]["encoding"] != "constant"
                || v["command_contract"]["twist"] != "zeros"
                || v["command_contract"]["head"] != "zeros"
                || v["command_contract"]["body"] != "zeros"
                || !zero_command(&v["command_contract"]["idle"])
                || skill["name"].as_str() != Some(slot)
                || skill["duration"].as_f64() != Some(0.5)
                || skill["chain"] != false
                || !zero_command(&skill["command"])
                || !zero_command(&skill["unwind"])
                || skill["unwind_s"].as_f64() != Some(0.0)
                || skill["params"]["action_scale"].as_f64() != Some(1.0)
            {
                return Err(
                    "ball kick requires its exported 0.5-second zero-command one-shot".into(),
                );
            }
            slot.to_string()
        } else {
            task_slot(&task)?.to_string()
        };
        let names: Vec<_> = JOINT_NAMES
            .iter()
            .enumerate()
            .filter(|(i, _)| *i != MOUTH_INDEX)
            .map(|(_, n)| *n)
            .collect();
        if v["onnx_metadata"]["joint_names"].as_str() != Some(&names.join(",")) {
            return Err("policy joint order mismatch".into());
        }
        let mut home = DEFAULT_POSITION;
        let joints = v["model"]["joints"]
            .as_array()
            .ok_or("missing model joints")?;
        for (index, name) in JOINT_NAMES.iter().enumerate() {
            if index == MOUTH_INDEX {
                home[index] = 0.0;
                continue;
            }
            let rows: Vec<_> = joints
                .iter()
                .filter(|j| j["name"].as_str() == Some(name))
                .collect();
            if rows.len() != 1 {
                return Err(format!("missing or duplicate Home joint {name}"));
            }
            home[index] = number(rows[0].get("home_rad"), "joint Home")?;
        }
        let action = &v["actions"]["joint_pos"];
        if action["use_default_offset"] != true
            || action["offset"] != 0.0
            || !action["clip"].is_null()
        {
            return Err("unsupported action offset/clip".into());
        }
        let inference_scale = if official_supported && v["inference_action_scale"].is_null() {
            1.0
        } else {
            number(v["inference_action_scale"].get("value"), "inference scale")?
        };
        let training_scale = number(action.get("scale"), "training scale")?;
        if inference_scale != 1.0
            || (!official_supported && v["inference_action_scale"]["baked_into_onnx"] != false)
        {
            return Err("this profile requires inference scale 1.0, outside ONNX".into());
        }
        // This export trains the existing target filter, with no separate raw-action EMA.
        let ema = if current_target_contract && v.get("action_ema_old_weight").is_none() {
            0.0
        } else {
            number(v.get("action_ema_old_weight"), "action EMA")?
        };
        if !(0.0..1.0).contains(&ema) || training_scale <= 0.0 || training_scale > 2.0 {
            return Err("invalid action scale or EMA".into());
        }
        let target_filter_passthrough =
            current_target_contract && v["action_filter"]["enabled"] == false;
        if current_target_contract {
            let filter = &v["action_filter"];
            let required = &v["required_policy_settings"];
            let scale_setting = match slot.as_str() {
                "roulade" => "roulade_action_scale",
                "ground_pick" => "ground_pick_action_scale",
                _ => "action_scale",
            };
            let required_scale = if roller_stand {
                number(v.get("runtime_action_scale"), "roller stand runtime scale")?
            } else if ball_kick {
                number(
                    v["required_skill_settings"]["params"].get("action_scale"),
                    "required skill action scale",
                )?
            } else {
                number(required.get(scale_setting), "required action scale")?
            };
            if !filter["enabled"].is_boolean()
                || filter["version"] != 1
                || filter["control_hz"] != 50.0
                || filter["stage"] != "joint_position_target_after_home_and_scale"
                || filter["reset"] != "first_target_passthrough_per_environment"
                || filter["update"] != "once_per_policy_step"
                || filter["previous_action_observation"] != "raw_policy_output"
                || filter["onnx"] != "external_filter_not_baked_into_graph"
                || (required_scale != training_scale
                    && !(roller_crouch && required_scale == 0.8 && training_scale == 1.0))
                || ema != 0.0
            {
                return Err("unsupported current target-filter mapping".into());
            }
            for (name, alpha) in [
                ("head_lowpass", "head_alpha"),
                ("legs_lowpass", "legs_alpha"),
            ] {
                let value = number(filter.get(alpha), "target filter alpha")?;
                if value <= 0.0
                    || value > 1.0
                    || (number(required.get(name), "required target filter")? != value
                        && !(roller_crouch
                            && match name {
                                "head_lowpass" => {
                                    number(required.get(name), "required target filter")? == 0.5
                                }
                                "legs_lowpass" => {
                                    number(required.get(name), "required target filter")? == 0.7
                                }
                                _ => false,
                            }))
                    || (target_filter_passthrough && value != 1.0)
                    || (!target_filter_passthrough
                        && number(action.get(alpha), "trained target filter")? != value)
                    || (target_filter_passthrough
                        && !action[alpha].is_null()
                        && number(action.get(alpha), "trained target filter")? != value)
                {
                    return Err("target filter differs from training".into());
                }
            }
        }
        let roller_execution = if roller_export || roller_stand {
            let required = &v["required_policy_settings"];
            let scale_key = if slot == "ground_pick" {
                "ground_pick_action_scale"
            } else {
                "action_scale"
            };
            let scale = if roller_stand {
                number(v.get("runtime_action_scale"), "roller scale")?
            } else {
                number(required.get(scale_key), "roller scale")?
            };
            let head = number(required.get("head_lowpass"), "roller head filter")?;
            let legs = number(required.get("legs_lowpass"), "roller leg filter")?;
            if !(0.0..=2.0).contains(&scale)
                || scale == 0.0
                || !(0.0..=1.0).contains(&head)
                || head == 0.0
                || !(0.0..=1.0).contains(&legs)
                || legs == 0.0
            {
                return Err("invalid roller execution coefficients".into());
            }
            Some((scale, head, legs))
        } else {
            None
        };
        let terms = v["observations"]["terms"]
            .as_object()
            .ok_or("missing observations")?;
        let expected = [
            "base_ang_vel",
            "projected_gravity",
            "joint_pos",
            "joint_vel",
            "actions",
            "command",
            "head_command",
            "body_command",
        ];
        if terms.len() != expected.len() || expected.iter().any(|n| !terms.contains_key(*n)) {
            return Err("unsupported observation terms".into());
        }
        for (name, ordinary, backlash) in [
            ("joint_pos", "joint_pos_rel", "joint_pos_rel_backlash"),
            ("joint_vel", "joint_vel_rel", "joint_vel_rel_backlash"),
        ] {
            let expected = if backlash_observations {
                backlash
            } else {
                ordinary
            };
            if current_target_contract
                && terms[name]["func"]["callable"]
                    .as_str()
                    .and_then(|s| s.rsplit('.').next())
                    != Some(expected)
            {
                return Err(format!("requires {expected} observation for {name}"));
            }
        }
        for t in terms.values() {
            if !t["clip"].is_null()
                || (!t["scale"].is_null() && t["scale"] != 1.0)
                || t["history_length"].as_u64().unwrap_or(0) != 0
            {
                return Err("unsupported observation scaling/history".into());
            }
        }
        let head = terms["head_command"]["func"]["callable"]
            .as_str()
            .ok_or("missing head observation function")?;
        let head_padding = head.ends_with("zero_command_padding");
        if !head_padding && !head.ends_with("generated_commands") {
            return Err("unsupported head command function".into());
        }
        if head_padding && terms["head_command"]["params"]["dim"] != 4 {
            return Err("requires four head padding slots".into());
        }
        let body = terms["body_command"]["func"]["callable"]
            .as_str()
            .ok_or("missing body observation function")?;
        let body_padding = body.ends_with("zero_command_padding");
        if !body_padding && !body.ends_with("generated_commands") {
            return Err("unsupported body command function".into());
        }
        if body_padding && terms["body_command"]["params"]["dim"] != 6 {
            return Err("requires six body padding slots".into());
        }
        if roller_export {
            // A model trained for wheels cannot silently occupy a walking/other skill slot.
            let expected = if v["task"] == "Mjlab-Velocity-Swizzle-Backlash-MicroDuck" {
                "walk"
            } else {
                "ground_pick"
            };
            if v["slot"].as_str() != Some(expected)
                || v["robot_mode"] != "roller"
                || (v["task"] == "Mjlab-Velocity-Swizzle-Backlash-MicroDuck"
                    && (v["commands"]["twist"]["ranges"]["ang_vel_z"]
                        != serde_json::json!([-0.5, 0.5])
                        || v["commands"]["twist"]["ranges"]["lin_vel_y"]
                            != serde_json::json!([0.0, 0.0])))
            {
                return Err("roller contract has unexpected mode, slot or heading range".into());
            }
        }
        if ball_kick
            && (!head_padding
                || !body_padding
                || terms["command"]["func"]["callable"]
                    .as_str()
                    .and_then(|s| s.rsplit('.').next())
                    != Some("generated_commands"))
        {
            return Err(
                "ball kick requires zero head/body padding and its constant twist command".into(),
            );
        }
        let acts = v["model"]["actuators"]
            .as_array()
            .ok_or("missing BAM actuator")?;
        if acts.len() != 1
            || acts[0]["parameter_file"]["sha256"]
                != "ef2d51adfb1cc0831b9b02ca19aa9176fceecdf725148d084378d7d9a64afceb"
        {
            return Err("unsupported HD1910 BAM parameter file".into());
        }
        let p = number(acts[0].get("kp_fw"), "BAM firmware P")?;
        if p.fract() != 0.0 || !(1.0..=32.0).contains(&p) {
            return Err("invalid BAM firmware P".into());
        }
        let sit_ramp_s = v["commands"]["twist"]["ramp_s"].as_f64().unwrap_or(2.0);
        let mut limits = [(-1.0, 1.0); 13];
        fn range(v: &Value) -> Result<(f64, f64), String> {
            let a = v
                .as_array()
                .filter(|a| a.len() == 2)
                .ok_or("missing command range")?;
            let lo = number(a.first(), "command lower limit")?;
            let hi = number(a.get(1), "command upper limit")?;
            if lo > hi {
                return Err("invalid command range".into());
            }
            Ok((lo, hi))
        }
        if slot == "walk" {
            for (i, key) in ["lin_vel_x", "lin_vel_y", "ang_vel_z"].iter().enumerate() {
                limits[i] = range(&v["commands"]["twist"]["ranges"][*key])?;
            }
        }
        for i in 0..4 {
            limits[3 + i] = if head_padding {
                (0.0, 0.0)
            } else {
                range(&v["commands"]["head_pose"]["ranges"][i])?
            };
        }
        for i in 0..6 {
            limits[7 + i] = if body_padding {
                (0.0, 0.0)
            } else {
                range(&v["commands"]["body_pose"]["ranges"][i])?
            };
        }
        let command_period_s = v["commands"]["twist"]["period"]
            .as_f64()
            .or_else(|| v["commands"]["twist"]["period_s"].as_f64());
        if slot == "ground_pick"
            && (v["commands"]["twist"]["class_type"]["callable"]
                .as_str()
                .is_none_or(|s| !s.ends_with("GroundPickPhaseCommand"))
                || command_period_s.is_none_or(|p| !p.is_finite() || p <= 0.0))
        {
            return Err("ground pick requires a phase command and positive cycle period".into());
        }
        if current_target_contract
            && slot == "ground_pick"
            && Some(number(
                v["required_policy_settings"].get("ground_pick_period"),
                "required ground pick period",
            )?) != command_period_s
        {
            return Err("ground pick period differs from training".into());
        }
        Ok(Self {
            task,
            slot,
            home,
            // This export's trained scale describes policy.action_scale, which
            // the existing controller already reads from the saved UI setting.
            scale: if current_target_contract {
                1.0
            } else {
                training_scale
            },
            training_action_scale: training_scale,
            ema_old_weight: ema,
            target_filter_passthrough,
            runtime_execution_profile: None,
            roller_execution,
            body_padding,
            head_padding,
            firmware_p: p as u8,
            sit_ramp_s,
            command_period_s,
            limits,
        })
    }
}
