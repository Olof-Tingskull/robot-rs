//! Simulation world: owns flat arrays of bodies, manifolds, and the solver.

use crate::body::{Body, BodyId};
use crate::collide::{Manifold, collide};
use crate::joint::{Joint, JointId, JointKind};
use crate::math::{Real, Vec3};
use crate::rope::{Cable, CableId};
use crate::solver::{Solver, SolverConfig};

/// Simulation world with deterministic fixed-timestep stepping.
#[derive(Clone)]
pub struct World {
    pub bodies: Vec<Body>,
    pub cables: Vec<Cable>,
    pub joints: Vec<Joint>,
    pub manifolds: Vec<Manifold>,
    pub solver: Solver,
    pub solver_cfg: SolverConfig,
    pub gravity: Vec3,
    pub time: Real,
}

impl Default for World {
    fn default() -> Self {
        Self::new(Vec3::new(0.0, 0.0, -9.81))
    }
}

impl World {
    pub fn new(gravity: Vec3) -> Self {
        Self {
            bodies: Vec::new(),
            cables: Vec::new(),
            joints: Vec::new(),
            manifolds: Vec::new(),
            solver: Solver::default(),
            solver_cfg: SolverConfig::default(),
            gravity,
            time: 0.0,
        }
    }

    pub fn add_body(&mut self, mut body: Body) -> BodyId {
        body.sync_inertia();
        let id = self.bodies.len();
        self.bodies.push(body);
        id
    }

    pub fn add_cable(&mut self, cable: Cable) -> CableId {
        let id = self.cables.len();
        self.cables.push(cable);
        id
    }

    pub fn add_joint(&mut self, mut joint: Joint) -> JointId {
        let (pos, vel, _) = joint.measure(&self.bodies);
        joint.position = pos;
        joint.velocity = vel;
        let id = self.joints.len();
        self.joints.push(joint);
        id
    }

    /// Advances the simulation by `dt` seconds using semi-implicit Euler + PGS solver.
    pub fn step(&mut self, dt: Real) {
        // 0a. Apply joint return springs and motor torques/forces.
        //     Joint viscous damping is applied **implicitly** below so even tiny 7 g
        //     fingertips (I ~ 1e-6 kg·m^2) remain unconditionally stable for any damping value!
        for j in self.joints.iter_mut().filter(|j| !j.off) {
            let (pos, vel, axis) = j.measure(&self.bodies);
            j.position = pos;
            j.velocity = vel;
            let effort = j.motor_effort - j.stiffness * (pos - j.spring_ref);
            if effort == 0.0 {
                continue;
            }
            match j.kind {
                JointKind::Hinge => {
                    let t = axis * effort;
                    self.bodies[j.a].apply_torque(-t);
                    self.bodies[j.b].apply_torque(t);
                }
                JointKind::Slide => {
                    let f = axis * effort;
                    let pa = self.bodies[j.a].pos + self.bodies[j.a].rot.mul_vec(j.local_anchor_a);
                    let pb = self.bodies[j.b].pos + self.bodies[j.b].rot.mul_vec(j.local_anchor_b);
                    self.bodies[j.a].apply_force_at_point(-f, pa);
                    self.bodies[j.b].apply_force_at_point(f, pb);
                }
                JointKind::Weld => {}
            }
        }

        // 0b. Apply tension-only elastic lines / tendon springs and internal rope damping as forces.
        for cab in &mut self.cables {
            let (pa, pb) = cab.world_anchors(&self.bodies);
            let d = pb - pa;
            let len = d.len();
            cab.current_length = len;
            if len < 1e-9 {
                if cab.elastic.is_some() {
                    cab.tension = 0.0;
                }
                continue;
            }
            let va = self.bodies[cab.a].vel
                + self.bodies[cab.a].omega.cross(pa - self.bodies[cab.a].pos);
            let vb = self.bodies[cab.b].vel
                + self.bodies[cab.b].omega.cross(pb - self.bodies[cab.b].pos);

            // Internal relative-velocity damping (conserves linear momentum; models fiber friction).
            if cab.joint_damping > 0.0 {
                let f_d = (vb - va) * cab.joint_damping;
                self.bodies[cab.a].apply_force_at_point(f_d, pa);
                self.bodies[cab.b].apply_force_at_point(-f_d, pb);
            }

            let Some((k, c)) = cab.elastic else {
                continue;
            };
            let stretch = len - cab.rest_length;
            if stretch <= 0.0 {
                cab.tension = 0.0;
                continue;
            }
            let dir = d * (1.0 / len);
            let vn = (vb - va).dot(dir);
            let force_mag = (k * stretch + c * vn).max(0.0);
            cab.tension = force_mag;
            let f = dir * force_mag;
            self.bodies[cab.a].apply_force_at_point(f, pa);
            self.bodies[cab.b].apply_force_at_point(-f, pb);
        }

        // 1. Integrate forces -> velocities (symplectic Euler).
        for b in &mut self.bodies {
            if b.is_static {
                b.force = Vec3::ZERO;
                b.torque = Vec3::ZERO;
                continue;
            }
            let acc = b.force * b.inv_mass + self.gravity * b.gravity_scale;
            b.vel += acc * dt;
            let ang_acc = b.inv_inertia_world.mul_vec(b.torque);
            b.omega += ang_acc * dt;

            if b.linear_damping > 0.0 {
                b.vel = b.vel * (1.0 - b.linear_damping * dt).max(0.0);
            }
            if b.angular_damping > 0.0 {
                b.omega = b.omega * (1.0 - b.angular_damping * dt).max(0.0);
            }

            b.force = Vec3::ZERO;
            b.torque = Vec3::ZERO;
        }

        // Note: implicit viscous joint damping is solved directly as a coupled CFM row
        // inside `Solver::solve` so light distal links feel the full chain inertia with
        // zero steady-state attenuation.

        // 2. Broad-phase (bounding sphere) + narrow-phase collision detection.
        self.manifolds.clear();
        let n = self.bodies.len();
        for i in 0..n {
            let ri = self.bodies[i].shape.bounding_radius();
            if ri == 0.0 {
                continue; // Non-colliding anchor point
            }
            for j in (i + 1)..n {
                let a = &self.bodies[i];
                let b = &self.bodies[j];
                let (whole_a, whole_b) = (a.part_of.map_or(i, |(id, ..)| id), b.part_of.map_or(j, |(id, ..)| id));
                if whole_a == whole_b || self.bodies[whole_a].is_static && self.bodies[whole_b].is_static {
                    continue;
                }
                if (a.group & b.mask) == 0 || (b.group & a.mask) == 0 {
                    continue;
                }
                let rj = b.shape.bounding_radius();
                if rj == 0.0 {
                    continue;
                }
                if ri.is_finite() && rj.is_finite() {
                    let r_sum = ri + rj;
                    if (b.pos - a.pos).len_sq() > r_sum * r_sum {
                        continue;
                    }
                }
                // Last, since there may be many joints.
                let joined = |jt: &Joint| (jt.a == whole_a && jt.b == whole_b) || (jt.a == whole_b && jt.b == whole_a);
                if self.joints.iter().any(|jt| !jt.collide_connected && !jt.off && joined(jt)) {
                    continue;
                }
                if let Some(mut m) = collide(i, a, j, b) {
                    if (whole_a, whole_b) != (i, j) {
                        // It is the whole bodies that press on each other, each part of them with touches of its own.
                        (m.a, m.b) = (whole_a, whole_b);
                        let part = ((i * 4099 + j) as u32).wrapping_mul(65_537);
                        for point in &mut m.points[..m.count] {
                            point.feature_id = point.feature_id.wrapping_add(part);
                        }
                    }
                    self.manifolds.push(m);
                }
            }
        }

        // 3. Solve contact, cable, and joint impulses (elliptic Coulomb + twist/roll + split-impulse fix).
        self.solver.solve(
            &mut self.bodies,
            &self.manifolds,
            &mut self.cables,
            &mut self.joints,
            dt,
            &self.solver_cfg,
        );

        // 4. Integrate velocities -> positions.
        for b in &mut self.bodies {
            if b.is_static {
                continue;
            }
            b.pos += b.vel * dt;
            b.quat = b.quat.integrate(b.omega, dt);
            b.sync_inertia();
        }
        self.carry_parts();

        // Update joint readouts after integration.
        for j in &mut self.joints {
            let (pos, vel, _) = j.measure(&self.bodies);
            j.position = pos;
            j.velocity = vel;
        }

        self.time += dt;
    }

    /// Puts every shape that is part of a body where that body is now.
    pub fn carry_parts(&mut self) {
        for id in 0..self.bodies.len() {
            if let Some((whole, at, turn)) = self.bodies[id].part_of {
                let whole = self.bodies[whole];
                let part = &mut self.bodies[id];
                part.pos = whole.pos + whole.quat.rotate(at);
                part.quat = whole.quat.mul(turn).normalized();
                part.rot = part.quat.to_mat3();
            }
        }
    }

    /// Total normal force magnitude acting between bodies `a` and `b` in the last step (N).
    pub fn contact_normal_force(&self, a: BodyId, b: BodyId, dt: Real) -> Real {
        let (lo, hi) = if a < b { (a, b) } else { (b, a) };
        let inv_dt = 1.0 / dt;
        self.solver
            .constraints
            .iter()
            .filter(|c| c.a == lo && c.b == hi)
            .map(|c| c.jn * inv_dt)
            .sum()
    }

    /// Read-only contact snapshot from the last step (for visualization and diagnostics).
    pub fn debug_contacts(&self, dt: Real) -> Vec<ContactSnapshot> {
        let inv_dt = 1.0 / dt;
        self.solver
            .constraints
            .iter()
            .map(|c| ContactSnapshot {
                point: self.bodies[c.b].pos + c.rb,
                normal: c.normal,
                normal_force: c.jn * inv_dt,
                friction_force: (c.t1 * c.jt1 + c.t2 * c.jt2) * inv_dt,
                penetration: c.penetration,
            })
            .collect()
    }

    /// Total mechanical energy (kinetic + gravitational potential) of all dynamic bodies.
    pub fn total_energy(&self) -> Real {
        let mut e = 0.0;
        for b in &self.bodies {
            if b.is_static {
                continue;
            }
            let m = b.mass();
            let lin_ke = 0.5 * m * b.vel.len_sq();
            // Rotational KE in body frame: 0.5 * omega_b^T * I_b * omega_b.
            let wb = b.rot.mul_transpose_vec(b.omega);
            let rot_ke = 0.5
                * (wb.x * wb.x / b.inv_inertia_body.x
                    + wb.y * wb.y / b.inv_inertia_body.y
                    + wb.z * wb.z / b.inv_inertia_body.z);
            let pe = -m * (self.gravity * b.gravity_scale).dot(b.pos);
            e += lin_ke + rot_ke + pe;
        }
        e
    }
}

/// Snapshot of a single solved contact point for rendering and inspection.
#[derive(Clone, Copy, Debug)]
pub struct ContactSnapshot {
    pub point: Vec3,
    pub normal: Vec3,
    pub normal_force: Real,
    pub friction_force: Vec3,
    pub penetration: Real,
}
