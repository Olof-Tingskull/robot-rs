//! Linear multi-joint tendons ("linor") and PD position servos matching `robot/hardware/hand/flat/hand.toml`.
//!
//! A fixed linear tendon runs over several joints with lever arms `c_i` (m/rad):
//! - tendon travel:  `L = Σ c_i * q_i`     (increases as joints curl positive)
//! - tendon speed:   `v = Σ c_i * q_dot_i`
//! - pull-only force: `T = clamp(k * (target - L) - c * v, 0, max_force)`
//! - torque on each joint: `τ_i = c_i * T` (automatic differential / whiffletree sharing!)

use crate::joint::{Joint, JointId};
use crate::math::Real;

/// Linear multi-joint pull-only tendon driven by a speed-limited cable servo.
#[derive(Clone, Debug)]
pub struct Tendon {
    /// `(joint_id, lever_arm_m)` pairs in this tendon's path.
    pub joints: Vec<(JointId, Real)>,
    /// Cable spring stiffness (N/m). `hand.toml`: 4000 N/m.
    pub stiffness: Real,
    /// Cable damping (N·s/m). `hand.xml`: 20 N·s/m.
    pub damping: Real,
    /// Maximum pulling force (N). `hand.toml`: 600 / 320 / 120 N.
    pub max_force: Real,
    /// Maximum motor cable speed (m/s). `hand.toml`: 0.06 m/s.
    pub max_speed: Real,
    /// Current motor spool target length (m), slewed toward `goal` at `max_speed`.
    pub target: Real,
    /// Desired spool length (m). Set from outside each tick.
    pub goal: Real,
    /// Latest measured tendon travel (m).
    pub length: Real,
    /// Latest applied pulling tension (N, always `>= 0`).
    pub tension: Real,
}

impl Tendon {
    pub fn new(
        joints: Vec<(JointId, Real)>,
        stiffness: Real,
        damping: Real,
        max_force: Real,
        max_speed: Real,
    ) -> Self {
        Self {
            joints,
            stiffness,
            damping,
            max_force,
            max_speed,
            target: 0.0,
            goal: 0.0,
            length: 0.0,
            tension: 0.0,
        }
    }

    /// Maximum tendon travel when every joint stands at its upper stop, plus optional overdrive (m).
    pub fn full_travel(&self, joints: &[Joint], overdrive_m: Real) -> Real {
        let sum: Real = self
            .joints
            .iter()
            .map(|&(jid, lever)| {
                let hi = joints[jid].limits.map(|(_, h)| h).unwrap_or(0.0);
                lever * hi
            })
            .sum();
        sum + overdrive_m
    }

    /// Sets normalized closing target `0.0` (open) .. `1.0` (fully closed with overdrive).
    pub fn set_close(&mut self, close: Real, full_travel: Real) {
        self.goal = close.clamp(0.0, 1.0) * full_travel;
    }

    /// Slews the motor spool toward `goal`, computes pull-only tension, and **adds**
    /// `lever_i * tension` to each joint's `motor_effort` (call after clearing `motor_effort` each tick).
    pub fn apply(&mut self, joints: &mut [Joint], dt: Real) {
        let max_step = self.max_speed * dt;
        self.target += (self.goal - self.target).clamp(-max_step, max_step);

        let mut len = 0.0;
        let mut vel = 0.0;
        for &(jid, lever) in &self.joints {
            len += lever * joints[jid].position;
            vel += lever * joints[jid].velocity;
        }
        self.length = len;
        let tension = (self.stiffness * (self.target - len) - self.damping * vel)
            .clamp(0.0, self.max_force);
        self.tension = tension;

        for &(jid, lever) in &self.joints {
            joints[jid].motor_effort += lever * tension;
        }
    }
}

/// Simple torque-clamped PD position servo for a single hinge joint (`spread`, `thumb_swing`, `thumb_lift`).
#[derive(Clone, Copy, Debug)]
pub struct PositionServo {
    pub joint: JointId,
    pub kp: Real,
    pub kd: Real,
    pub max_torque: Real,
    pub target: Real,
}

impl PositionServo {
    pub fn apply(&self, joints: &mut [Joint]) {
        let j = &mut joints[self.joint];
        let tau = (self.kp * (self.target - j.position) - self.kd * j.velocity)
            .clamp(-self.max_torque, self.max_torque);
        j.motor_effort += tau;
    }
}
