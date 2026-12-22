//! The bridge: carries the robot's orders to the simulated hand, and reads what that hand feels.
//!
//! The only place where the robot and the simulation meet. On a real robot this file is replaced by motors and sensors.
//! It goes through the simulation's interface (`sim_rs::api`) and the model built from the hand's TOML file.

use math::{Quat, Real, Vec3};
use robot::{Feel, HandCommand};
use sim_rs::{BodyId, JointId, ModelInstance, ModelSpec, Shape, World};

/// Collision group bitmask constants (matches `robot/config/hand3.toml`).
pub const GROUP_WORLD: u32 = 1;
pub const GROUP_HAND: u32 = 2;

/// Sensor snapshot read from a spawned `Hand`.
#[derive(Clone, Debug)]
pub struct HandSensors {
    pub wrist_pos: Vec3,
    pub wrist_quat: Quat,
    pub joint_pos: Vec<Real>,
    pub joint_vel: Vec<Real>,
    pub tendon_force_n: [Real; 3],
    pub tendon_len_m: [Real; 3],
    pub spread_angles_rad: [Real; 4],
    pub thumb_swing_rad: Real,
    pub thumb_roll_rad: Real,
}

/// Live TOML-driven Hand instance inside a `World`.
#[derive(Clone, Debug)]
pub struct Hand {
    pub model: ModelInstance,
    pub palm: BodyId,
    /// Cached world-space offset `(palm.pos - wrist_pos)` at spawn so `move_wrist`
    /// never teleports an off-origin palm (like real `hand.xml`'s `z = -0.0425`).
    pub palm_local_offset: Vec3,
    /// Offset from wrist origin to palm center in the **hand's own local frame** (for rotating wrist poses).
    pub palm_body_local_offset: Vec3,
    pub spread_joints: [JointId; 4],
    pub thumb_swing_joint: JointId,
    pub thumb_lift_joint: JointId,
    pub thumb_roll_joint: JointId,
}

impl Hand {
    /// Spawns a hand from any compatible `ModelSpec` (e.g. loaded from `robot/config/hand3.toml`).
    pub fn from_spec(
        world: &mut World,
        spec: &ModelSpec,
        wrist_pos: Vec3,
        wrist_quat: Quat,
        gap_half_y: Real,
    ) -> Result<Self, String> {
        let model = spec.spawn_with_gap(world, wrist_pos, wrist_quat, gap_half_y)?;
        Self::from_model(world, model, wrist_pos, wrist_quat)
    }

    /// Takes hold of a hand that already stands in the world.
    pub fn from_model(world: &World, model: ModelInstance, wrist_pos: Vec3, wrist_quat: Quat) -> Result<Self, String> {
        let palm = model
            .body("palm")
            .ok_or("hand TOML missing body 'palm'")?;
        let spread_joints = [
            model.joint("index_spread").ok_or("hand TOML missing joint 'index_spread'")?,
            model.joint("middle_spread").ok_or("hand TOML missing joint 'middle_spread'")?,
            model.joint("ring_spread").ok_or("hand TOML missing joint 'ring_spread'")?,
            model.joint("little_spread").ok_or("hand TOML missing joint 'little_spread'")?,
        ];
        let thumb_swing_joint = model
            .joint("thumb_swing")
            .ok_or("hand TOML missing joint 'thumb_swing'")?;
        let thumb_lift_joint = model
            .joint("thumb_lift")
            .ok_or("hand TOML missing joint 'thumb_lift'")?;
        let thumb_roll_joint = model
            .joint("thumb_roll")
            .ok_or("hand TOML missing joint 'thumb_roll'")?;
        let palm_local_offset = world.body_state(palm).pos - wrist_pos;
        let palm_body_local_offset = wrist_quat.conj().rotate(palm_local_offset);
        Ok(Self {
            model,
            palm,
            palm_local_offset,
            palm_body_local_offset,
            spread_joints,
            thumb_swing_joint,
            thumb_lift_joint,
            thumb_roll_joint,
        })
    }

    /// Reads the palm face X-offset directly from the spawned palm shape (zero hardcoded values).
    pub fn palm_face_x(&self, world: &World) -> Real {
        match world.shape(self.palm) {
            Shape::Box { half } => half.x,
            _ => 0.0,
        }
    }

    /// All colliding body IDs belonging to this hand.
    pub fn bodies(&self) -> &[BodyId] {
        &self.model.colliding_body_ids
    }

    /// All physical joint IDs belonging to this hand.
    pub fn joints(&self) -> &[JointId] {
        &self.model.joint_ids
    }

    /// Applies one control tick (tendons, TOML polynomial couplings, and position servos).
    pub fn apply_command(&mut self, world: &mut World, cmd: HandCommand, dt: Real) {
        self.model.set_tendon_close("fingers_base", cmd.close[0]);
        self.model.set_tendon_close("fingers_tips", cmd.close[1]);
        self.model.set_tendon_close("thumb_flex", cmd.close[2]);
        self.model.set_servo_target("index_spread", cmd.spread_rad);
        self.model.set_servo_target("thumb_swing", cmd.thumb_swing_rad);
        self.model.set_servo_target("thumb_lift", cmd.thumb_root_rad);
        self.model.apply_controls(world, dt);
    }

    /// Smoothly moves the kinematic palm toward `target_pos` (wrist frame) over `dt`.
    pub fn move_wrist(&self, world: &mut World, target_pos: Vec3, dt: Real) {
        self.model.move_body(world, "palm", target_pos + self.palm_local_offset, dt);
    }

    /// Smoothly moves and rotates the kinematic palm toward `(target_pos, target_quat)` over `dt`.
    pub fn move_wrist_pose(
        &self,
        world: &mut World,
        target_pos: Vec3,
        target_quat: Quat,
        dt: Real,
    ) {
        let palm_pos = target_pos + target_quat.rotate(self.palm_body_local_offset);
        self.model.move_body_pose(world, "palm", palm_pos, target_quat, dt);
    }

    /// Total normal contact force magnitude exerted by this hand on `target` (N).
    pub fn contact_force_on(&self, world: &World, target: BodyId, dt: Real) -> Real {
        self.model.contact_force_on(world, target, dt)
    }

    /// Latest pulling tension on `[fingers_base, fingers_tips, thumb_flex]` (N).
    pub fn tendon_tensions(&self) -> [Real; 3] {
        let get = |name| {
            self.model
                .tendons
                .iter()
                .find(|t| t.name == name)
                .map(|t| t.tendon.tension)
                .unwrap_or(0.0)
        };
        [get("fingers_base"), get("fingers_tips"), get("thumb_flex")]
    }

    /// Reads the full sensor snapshot from `world`.
    pub fn read_sensors(&self, world: &World) -> HandSensors {
        let s = self.model.read_sensors(world);
        let f_n = self.tendon_tensions();
        let len = |name| {
            self.model
                .tendons
                .iter()
                .find(|t| t.name == name)
                .map(|t| t.tendon.length)
                .unwrap_or(0.0)
        };
        HandSensors {
            wrist_pos: world.body_state(self.palm).pos,
            wrist_quat: world.body_state(self.palm).quat,
            joint_pos: s.joint_pos,
            joint_vel: s.joint_vel,
            tendon_force_n: f_n,
            tendon_len_m: [len("fingers_base"), len("fingers_tips"), len("thumb_flex")],
            spread_angles_rad: self.spread_joints.map(|id| world.joint_state(id).position),
            thumb_swing_rad: world.joint_state(self.thumb_swing_joint).position,
            thumb_roll_rad: world.joint_state(self.thumb_roll_joint).position,
        }
    }
}

/// What the hand feels of `target` right now, from the contact forces of the last step.
pub fn read_feel(world: &World, hand: &Hand, target: BodyId, dt: Real) -> Feel {
    let mut out = Feel {
        tendon_n: hand.tendon_tensions(),
        friction_margin: 1.0,
        ..Default::default()
    };
    let palm_id = hand.palm;
    let obj_b = world.body_state(target);
    let palm_b = world.body_state(palm_id);
    let rot = palm_b.rot;

    // Relative motion of object with respect to the hand (in hand frame).
    out.rel_vel = rot.mul_transpose_vec(obj_b.vel - palm_b.vel);
    out.rel_omega = rot.mul_transpose_vec(obj_b.omega - palm_b.omega);
    out.slip_speed_m_s = out.rel_vel.len();
    out.spin_speed_rad_s = out.rel_omega.len();

    if dt <= 0.0 {
        return out;
    }
    let obj_pos = obj_b.pos;

    let finger_groups: [[&str; 3]; 4] = [
        ["index_1", "index_2", "index_3"],
        ["middle_1", "middle_2", "middle_3"],
        ["ring_1", "ring_2", "ring_3"],
        ["little_1", "little_2", "little_3"],
    ];
    let mut finger_ids = [[usize::MAX; 3]; 4];
    for (fi, names) in finger_groups.iter().enumerate() {
        for (li, name) in names.iter().enumerate() {
            if let Some(id) = hand.model.body(name) {
                finger_ids[fi][li] = id;
            }
        }
    }
    let thumb_ids: [usize; 3] = [
        hand.model.body("thumb_1").unwrap_or(usize::MAX),
        hand.model.body("thumb_2").unwrap_or(usize::MAX),
        hand.model.body("thumb_3").unwrap_or(usize::MAX),
    ];

    for c in world.contacts_on(target, dt) {
        if c.normal_n <= 1e-4 {
            continue;
        }
        let (other, fn_mag, ft_mag) = (c.other, c.normal_n, c.friction_f.len());
        // Total force exerted BY the hand ON the object (world frame).
        let f_on_obj_w = c.force();
        let f_on_obj_h = rot.mul_transpose_vec(f_on_obj_w);
        let f_on_hand_h = -f_on_obj_h;
        let r_w = c.point - obj_pos;
        let tau_on_obj_h = rot.mul_transpose_vec(r_w.cross(f_on_obj_w));

        let mut matched = false;
        if other == palm_id {
            out.palm_n += fn_mag;
            out.palm_f = out.palm_f + f_on_hand_h;
            matched = true;
        } else if thumb_ids.contains(&other) {
            out.thumb_n += fn_mag;
            out.thumb_f = out.thumb_f + f_on_hand_h;
            matched = true;
        } else {
            for (fi, group) in finger_ids.iter().enumerate() {
                if group.contains(&other) {
                    out.fingers_n[fi] += fn_mag;
                    out.fingers_f[fi] = out.fingers_f[fi] + f_on_hand_h;
                    matched = true;
                    break;
                }
            }
        }
        if matched {
            out.contact_count += 1;
            out.net_force = out.net_force + f_on_obj_h;
            out.net_torque = out.net_torque + tau_on_obj_h;
            if c.friction > 1e-4 && fn_mag > 0.05 {
                let ratio = (ft_mag / (c.friction * fn_mag)).clamp(0.0, 1.5);
                out.slip_ratio = out.slip_ratio.max(ratio);
            }
        }
    }

    out.friction_margin = (1.0 - out.slip_ratio).clamp(0.0, 1.0);
    let f_sum = out.finger_sum();
    let hi = out.thumb_n.max(f_sum);
    let lo = out.thumb_n.min(f_sum);
    out.balance = if hi > 0.15 { lo / hi } else { 0.0 };
    let stab = (-out.slip_speed_m_s * 20.0 - out.spin_speed_rad_s * 3.0).exp();
    out.quality = if out.contact_count > 0 && out.thumb_n > 0.1 && f_sum > 0.1 {
        (0.40 * out.balance + 0.35 * out.friction_margin + 0.25 * stab).clamp(0.0, 1.0)
    } else {
        0.0
    };
    out
}
