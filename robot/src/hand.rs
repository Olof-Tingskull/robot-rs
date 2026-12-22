//! What the robot tells its hand ([`HandCommand`]) and what the hand feels ([`Feel`]): plain numbers, nothing else.
//!
//! This is the whole border between the robot and whatever carries its orders out. Today that is the simulation
//! (`workbench/src/bridge.rs`); on a real robot it is the motors and the sensors, and nothing in this crate changes.

use math::{Real, Vec3};

/// Command sent to the hand each control tick.
#[derive(Clone, Copy, Debug)]
pub struct HandCommand {
    /// Normalized tendon closing targets `0.0` (open) .. `1.0` (closed with overdrive).
    pub close: [Real; 3],
    /// Desired finger spread angle on `index_spread` (rad); coupled fingers follow TOML polynomials.
    pub spread_rad: Real,
    /// Desired thumb swing angle (rad).
    pub thumb_swing_rad: Real,
    /// Desired thumb root/lift angle (rad); `thumb_roll` follows its TOML polynomial coupling.
    pub thumb_root_rad: Real,
}

impl Default for HandCommand {
    fn default() -> Self {
        Self {
            close: [0.0, 0.0, 0.0],
            spread_rad: 0.0,
            thumb_swing_rad: 0.0,
            thumb_root_rad: 0.0,
        }
    }
}

/// Full-wrench tactile, slip, and force-closure sensor snapshot read from the solver each tick.
///
/// Forces are expressed in the **hand frame** as the force exerted **by the object on the hand**
/// (and `net_wrench` is the net force/torque exerted **by the hand on the object** around its COM).
#[derive(Clone, Copy, Debug, Default)]
pub struct Feel {
    /// Normal force magnitude on `[index, middle, ring, little]` (N).
    pub fingers_n: [Real; 4],
    /// Full 3D contact force (normal + friction) on each finger, in hand frame (N).
    pub fingers_f: [Vec3; 4],
    /// Normal force magnitude on thumb links (N).
    pub thumb_n: Real,
    /// Full 3D contact force on thumb links, in hand frame (N).
    pub thumb_f: Vec3,
    /// Normal force magnitude on the palm (N).
    pub palm_n: Real,
    /// Full 3D contact force on the palm, in hand frame (N).
    pub palm_f: Vec3,
    /// Pulling tension on `[fingers_base, fingers_tips, thumb_flex]` (N).
    pub tendon_n: [Real; 3],
    /// Total active contact count between hand and object.
    pub contact_count: usize,
    /// Net force the hand exerts on the object, in hand frame (N).
    pub net_force: Vec3,
    /// Net torque the hand exerts around the object's center of mass, in hand frame (N·m).
    pub net_torque: Vec3,
    /// Worst (highest) friction utilization `|f_t| / (mu * f_n)` across active contacts (`1.0` = slipping).
    pub slip_ratio: Real,
    /// Worst (lowest) friction-cone margin `1.0 - slip_ratio` (`1.0` = pure normal squeeze, `0.0` = slipping).
    pub friction_margin: Real,
    /// Relative linear velocity of object minus palm, in hand frame (m/s).
    pub rel_vel: Vec3,
    /// Relative angular velocity of object minus palm, in hand frame (rad/s).
    pub rel_omega: Vec3,
    /// Relative sliding speed magnitude (m/s).
    pub slip_speed_m_s: Real,
    /// Relative spin speed magnitude (rad/s).
    pub spin_speed_rad_s: Real,
    /// Opposing squeeze balance `min(thumb_n, finger_sum) / max(thumb_n, finger_sum)` (`0..1`).
    pub balance: Real,
    /// Combined physical grasp quality score (`0..1`).
    pub quality: Real,
}

impl Feel {
    pub fn finger_sum(&self) -> Real {
        self.fingers_n.iter().sum()
    }
}
