//! Projected Gauss-Seidel (Sequential Impulse) contact solver with:
//! - Exact **elliptic Coulomb friction cone** (coupled 2x2 tangent block projected onto a circle)
//! - **Warm starting** of normal and world-space friction impulses across ticks (zero ramp creep)
//! - **Split-impulse positional correction** (resolves overlap along the normal without injecting
//!   fake tangential velocity or artificial bounce)

use crate::body::{Body, BodyId, combine_materials};
use crate::collide::Manifold;
use crate::joint::{Joint, JointKind};
use crate::math::{Real, Vec3};
use crate::rope::Cable;

/// Solver tuning parameters (no hidden magic numbers).
#[derive(Clone, Copy, Debug)]
pub struct SolverConfig {
    /// Velocity PGS iterations per step.
    pub iterations: usize,
    /// Positional correction iterations per step (split-impulse).
    pub position_iterations: usize,
    /// Allowed penetration before positional correction starts (m).
    pub slop: Real,
    /// Fraction of overlap resolved per substep (0..1).
    pub position_factor: Real,
    /// Minimum closing speed to trigger restitution bounce (m/s).
    pub restitution_threshold: Real,
    /// Whether to reuse previous step's solved impulses as initial guess.
    pub warm_start: bool,
}

impl Default for SolverConfig {
    fn default() -> Self {
        Self {
            iterations: 20,
            position_iterations: 4,
            slop: 0.0001, // 0.1 mm
            position_factor: 0.4,
            restitution_threshold: 0.5,
            warm_start: true,
        }
    }
}

/// Cached impulse for warm-starting across ticks.
#[derive(Clone, Copy, Debug)]
pub struct CachedImpulse {
    pub a: BodyId,
    pub b: BodyId,
    pub feature_id: u32,
    pub jn: Real,
    /// World-space friction impulse vector applied to body B (and negated on body A).
    pub jt_world: Vec3,
}

/// Precomputed constraint data for one contact point.
#[derive(Clone, Copy, Debug)]
pub struct ContactConstraint {
    pub a: BodyId,
    pub b: BodyId,
    pub feature_id: u32,
    pub normal: Vec3,
    pub t1: Vec3,
    pub t2: Vec3,
    pub ra: Vec3,
    pub rb: Vec3,
    pub penetration: Real,
    pub friction: Real,
    pub twist_friction: Real,
    pub rolling_friction: Real,
    pub restitution: Real,
    pub bias: Real,
    /// When `Some((v_bias, gamma))`, this contact models a nonlinear Hunt-Crossley soft-tissue pad
    /// solved **implicitly** inside PGS:
    ///   `djn = -(vn - v_bias + gamma * jn) / (k_n + gamma)` (exact `F0 = k * d^1.5` at rest,
    ///   full force on 1.2 kg bottles, unconditionally stable on 5 g dice at `dt = 1 ms`).
    pub soft_cfm: Option<(Real, Real)>,
    /// Depth-coupled viscous shear factor `(0..1)` for tangential/rotational drag inside soft tissue.
    pub soft_shear_damp: Real,
    /// Inverse effective mass along contact normal.
    pub k_n_inv: Real,
    /// Isotropic proximal step size `1 / lambda_max(K_t)` for the elliptic Coulomb cone.
    pub alpha_t: Real,
    /// Inverse angular effective mass along normal (for twist resistance).
    pub k_twist_inv: Real,
    /// Isotropic angular step size `1 / lambda_max(K_roll)` for rolling resistance.
    pub alpha_roll: Real,
    /// Accumulated normal impulse (`>= 0`, applied to B along `+normal`).
    pub jn: Real,
    /// Accumulated tangent impulse `(jt1, jt2)` along `(t1, t2)`.
    pub jt1: Real,
    pub jt2: Real,
    /// Accumulated twist angular impulse around `normal`.
    pub j_twist: Real,
    /// Accumulated rolling angular impulse `(jr1, jr2)` around `(t1, t2)`.
    pub jr1: Real,
    pub jr2: Real,
}

/// Precomputed constraint data for one articulated `Hinge` or `Slide` joint.
#[derive(Clone, Copy, Debug)]
struct JointConstraint {
    joint_idx: usize,
    kind: JointKind,
    a: BodyId,
    b: BodyId,
    ra: Vec3,
    rb: Vec3,
    axis: Vec3,
    /// Linear equality constraint directions & errors (`3` for Hinge, `2` for Slide).
    lin_dirs: [Vec3; 3],
    lin_err: [Real; 3],
    lin_k_inv: [Real; 3],
    lin_j: [Real; 3],
    lin_count: usize,
    /// Angular equality constraint directions & errors (`2` for Hinge, `3` for Slide).
    ang_dirs: [Vec3; 3],
    ang_err: [Real; 3],
    ang_k_inv: [Real; 3],
    ang_j: [Real; 3],
    ang_count: usize,
    /// Optional active hard unilateral limit: `dir` is `+1` at lower stop, `-1` at upper stop.
    limit_sign: Real,
    limit_err: Real,
    limit_k_inv: Real,
    limit_j: Real,
    /// Implicit viscous joint damper solved as a coupled CFM velocity row: `j_d = -d * dt * v+`.
    damp_cfm: Real,
    damp_k_inv: Real,
    damp_j: Real,
}

/// Precomputed constraint data for one inextensible rope/cable segment.
#[derive(Clone, Copy, Debug)]
struct CableConstraint {
    cable_idx: usize,
    a: BodyId,
    b: BodyId,
    ra: Vec3,
    rb: Vec3,
    dir: Vec3,
    stretch: Real,
    k_inv: Real,
    jn: Real,
}

/// Reusable scratch buffers so `step()` performs zero heap allocations once warmed up.
#[derive(Clone, Default)]
pub struct Solver {
    pub constraints: Vec<ContactConstraint>,
    cable_constraints: Vec<CableConstraint>,
    joint_constraints: Vec<JointConstraint>,
    prev_cache: Vec<CachedImpulse>,
    next_cache: Vec<CachedImpulse>,
    pseudo_v: Vec<Vec3>,
    pseudo_w: Vec<Vec3>,
}

impl Solver {
    /// Builds contact, cable, and joint constraints, applies warm-start impulses,
    /// solves velocity constraints with elliptic Coulomb + twist/roll friction, and saves cache.
    pub fn solve(
        &mut self,
        bodies: &mut [Body],
        manifolds: &[Manifold],
        cables: &mut [Cable],
        joints: &mut [Joint],
        dt: Real,
        cfg: &SolverConfig,
    ) {
        self.constraints.clear();
        self.cable_constraints.clear();
        self.joint_constraints.clear();
        self.next_cache.clear();

        // 0a. Build joint constraints (hinge / slide with hard unilateral end stops).
        for (ji, j) in joints.iter().enumerate() {
            let ba = &bodies[j.a];
            let bb = &bodies[j.b];
            if j.off || ba.is_static && bb.is_static {
                continue;
            }
            let pa = ba.pos + ba.rot.mul_vec(j.local_anchor_a);
            let pb = bb.pos + bb.rot.mul_vec(j.local_anchor_b);
            let ra = pa - ba.pos;
            let rb = pb - bb.pos;
            let axis_a = ba.rot.mul_vec(j.local_axis_a).normalized_or(Vec3::Z);
            let axis_b = bb.rot.mul_vec(j.local_axis_b).normalized_or(Vec3::Z);
            let (u, v) = axis_a.orthonormal_basis();
            let d = pb - pa;
            let inv_m_sum = ba.inv_mass + bb.inv_mass;

            let mut jc = JointConstraint {
                joint_idx: ji,
                kind: j.kind,
                a: j.a,
                b: j.b,
                ra,
                rb,
                axis: axis_a,
                lin_dirs: [Vec3::ZERO; 3],
                lin_err: [0.0; 3],
                lin_k_inv: [0.0; 3],
                lin_j: if cfg.warm_start { j.cache_lin } else { [0.0; 3] },
                lin_count: 0,
                ang_dirs: [Vec3::ZERO; 3],
                ang_err: [0.0; 3],
                ang_k_inv: [0.0; 3],
                ang_j: if cfg.warm_start { j.cache_ang } else { [0.0; 3] },
                ang_count: 0,
                limit_sign: 0.0,
                limit_err: 0.0,
                limit_k_inv: 0.0,
                limit_j: 0.0,
                damp_cfm: 0.0,
                damp_k_inv: 0.0,
                damp_j: 0.0,
            };

            if j.damping > 0.0 && dt > 0.0 {
                let eff = match j.kind {
                    JointKind::Hinge => pure_ang_term(ba, axis_a) + pure_ang_term(bb, axis_a),
                    JointKind::Slide => inv_m_sum + angular_term(ba, ra, axis_a) + angular_term(bb, rb, axis_a),
                    JointKind::Weld => 0.0,
                };
                if eff > 1e-18 {
                    let cfm = 1.0 / (j.damping * dt);
                    jc.damp_cfm = cfm;
                    jc.damp_k_inv = 1.0 / (eff + cfm);
                }
            }

            match j.kind {
                JointKind::Hinge => {
                    // 3 linear rows lock anchor points together.
                    jc.lin_count = 3;
                    for (k, dir) in [Vec3::X, Vec3::Y, Vec3::Z].iter().enumerate() {
                        jc.lin_dirs[k] = *dir;
                        jc.lin_err[k] = d.dot(*dir);
                        let eff = inv_m_sum + angular_term(ba, ra, *dir) + angular_term(bb, rb, *dir);
                        jc.lin_k_inv[k] = if eff > 1e-18 { 1.0 / eff } else { 0.0 };
                    }
                    // 2 angular rows align axis_b onto axis_a.
                    let e_rot = axis_b.cross(axis_a); // rotating B by +e_rot aligns axis_b -> axis_a
                    jc.ang_count = 2;
                    for (k, dir) in [u, v].iter().enumerate() {
                        jc.ang_dirs[k] = *dir;
                        jc.ang_err[k] = -e_rot.dot(*dir); // store negative so position fix uses `-err`
                        let eff = pure_ang_term(ba, *dir) + pure_ang_term(bb, *dir);
                        jc.ang_k_inv[k] = if eff > 1e-18 { 1.0 / eff } else { 0.0 };
                    }
                    if let Some((lo, hi)) = j.limits {
                        let (ang, _, _) = j.measure(bodies);
                        let eff = pure_ang_term(ba, axis_a) + pure_ang_term(bb, axis_a);
                        if eff > 1e-18 {
                            if ang <= lo + 1e-4 {
                                jc.limit_sign = 1.0;
                                jc.limit_err = (lo - ang).max(0.0);
                                jc.limit_k_inv = 1.0 / eff;
                                if cfg.warm_start {
                                    jc.limit_j = j.cache_limit.max(0.0);
                                }
                            } else if ang >= hi - 1e-4 {
                                jc.limit_sign = -1.0;
                                jc.limit_err = (ang - hi).max(0.0);
                                jc.limit_k_inv = 1.0 / eff;
                                if cfg.warm_start {
                                    jc.limit_j = j.cache_limit.min(0.0);
                                }
                            }
                        }
                    }
                }
                JointKind::Slide => {
                    // 2 linear rows keep child on the rail perpendicular to axis_a.
                    jc.lin_count = 2;
                    for (k, dir) in [u, v].iter().enumerate() {
                        jc.lin_dirs[k] = *dir;
                        jc.lin_err[k] = d.dot(*dir);
                        let eff = inv_m_sum + angular_term(ba, ra, *dir) + angular_term(bb, rb, *dir);
                        jc.lin_k_inv[k] = if eff > 1e-18 { 1.0 / eff } else { 0.0 };
                    }
                    // 3 angular rows lock relative orientation to rel_quat0.
                    let e_rot = turned_wrong(ba, bb, j);
                    jc.ang_count = 3;
                    for (k, dir) in [Vec3::X, Vec3::Y, Vec3::Z].iter().enumerate() {
                        jc.ang_dirs[k] = *dir;
                        jc.ang_err[k] = e_rot.dot(*dir);
                        let eff = pure_ang_term(ba, *dir) + pure_ang_term(bb, *dir);
                        jc.ang_k_inv[k] = if eff > 1e-18 { 1.0 / eff } else { 0.0 };
                    }
                    if let Some((lo, hi)) = j.limits {
                        let pos = d.dot(axis_a);
                        let eff = inv_m_sum + angular_term(ba, ra, axis_a) + angular_term(bb, rb, axis_a);
                        if eff > 1e-18 {
                            if pos <= lo + 1e-4 {
                                jc.limit_sign = 1.0;
                                jc.limit_err = (lo - pos).max(0.0);
                                jc.limit_k_inv = 1.0 / eff;
                                if cfg.warm_start {
                                    jc.limit_j = j.cache_limit.max(0.0);
                                }
                            } else if pos >= hi - 1e-4 {
                                jc.limit_sign = -1.0;
                                jc.limit_err = (pos - hi).max(0.0);
                                jc.limit_k_inv = 1.0 / eff;
                                if cfg.warm_start {
                                    jc.limit_j = j.cache_limit.min(0.0);
                                }
                            }
                        }
                    }
                }
                JointKind::Weld => {
                    let (wrong, eff) = (turned_wrong(ba, bb, j), |dir| pure_ang_term(ba, dir) + pure_ang_term(bb, dir));
                    (jc.lin_count, jc.ang_count) = (3, 3);
                    for (k, dir) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
                        let push = inv_m_sum + angular_term(ba, ra, dir) + angular_term(bb, rb, dir);
                        (jc.lin_dirs[k], jc.lin_err[k], jc.lin_k_inv[k]) = (dir, d.dot(dir), if push > 1e-18 { 1.0 / push } else { 0.0 });
                        (jc.ang_dirs[k], jc.ang_err[k], jc.ang_k_inv[k]) = (dir, wrong.dot(dir), if eff(dir) > 1e-18 { 1.0 / eff(dir) } else { 0.0 });
                    }
                }
            }
            self.joint_constraints.push(jc);
        }

        // 0b. Build inextensible cable constraints (slack cables have zero force).
        for (ci, cab) in cables.iter_mut().enumerate() {
            let (pa, pb) = cab.world_anchors(bodies);
            let d = pb - pa;
            let len = d.len();
            cab.current_length = len;
            if cab.elastic.is_some() {
                continue; // Elastic spring-damper lines already applied as forces in World::step.
            }
            let stretch = len - cab.rest_length;
            if stretch < -0.0005 || len < 1e-9 {
                cab.tension = 0.0;
                cab.cached_jn = 0.0;
                continue;
            }
            let dir = d * (1.0 / len);
            let ba = &bodies[cab.a];
            let bb = &bodies[cab.b];
            let ra = pa - ba.pos;
            let rb = pb - bb.pos;
            let k = ba.inv_mass + bb.inv_mass + angular_term(ba, ra, dir) + angular_term(bb, rb, dir);
            if k <= 1e-18 {
                cab.tension = 0.0;
                cab.cached_jn = 0.0;
                continue;
            }
            let jn = if cfg.warm_start { cab.cached_jn.min(0.0) } else { 0.0 };
            self.cable_constraints.push(CableConstraint {
                cable_idx: ci,
                a: cab.a,
                b: cab.b,
                ra,
                rb,
                dir,
                stretch,
                k_inv: 1.0 / k,
                jn,
            });
        }

        if manifolds.is_empty() && self.cable_constraints.is_empty() && self.joint_constraints.is_empty() {
            self.prev_cache.clear();
            return;
        }

        // 1. Build contact constraints & match warm-start cache.
        for m in manifolds {
            let (friction, restitution, twist_friction, rolling_friction, soft_pad) =
                combine_materials(bodies[m.a].material, bodies[m.b].material);
            let ba = &bodies[m.a];
            let bb = &bodies[m.b];
            let inv_m_sum = ba.inv_mass + bb.inv_mass;

            for cp in &m.points[..m.count] {
                let ra = cp.point - ba.pos;
                let rb = cp.point - bb.pos;
                let n = cp.normal;
                let (t1, t2) = n.orthonormal_basis();

                // Effective mass along normal.
                let k_n = inv_m_sum + angular_term(ba, ra, n) + angular_term(bb, rb, n);
                if k_n <= 1e-18 {
                    continue;
                }

                // 2x2 tangent Delassus matrix -> isotropic step size `1 / lambda_max(K_t)`.
                // This projected-gradient (Moreau-Jean) update is continuous, convergent, and
                // completely free of sideways bias at off-center sliding corners.
                let k11 = inv_m_sum + angular_term(ba, ra, t1) + angular_term(bb, rb, t1);
                let k22 = inv_m_sum + angular_term(ba, ra, t2) + angular_term(bb, rb, t2);
                let k12 = angular_cross_term(ba, ra, t1, t2) + angular_cross_term(bb, rb, t1, t2);
                let half_sum = 0.5 * (k11 + k22);
                let half_diff = 0.5 * (k11 - k22);
                let lambda_max = half_sum + (half_diff * half_diff + k12 * k12).sqrt();
                let alpha_t = if lambda_max > 1e-18 { 1.0 / lambda_max } else { 0.0 };

                // Relative velocity at contact point.
                let v_rel = rel_vel(ba, bb, ra, rb);
                let vn = v_rel.dot(n);

                let (bias, soft_cfm, twist_friction, rolling_friction, soft_shear_damp) =
                    if let Some(pad) = soft_pad {
                        // Implicit Hunt-Crossley soft-tissue constraint inside PGS:
                        //   F0 = k * d^1.5,  k_tan = 1.5 * k * sqrt(d),  c_d = F0 * damping
                        //   c_eff = k_tan * dt + c_d,  gamma = 1 / (c_eff * dt),  v_bias = F0 / c_eff
                        // At rest (`vn = 0`): `jn = v_bias / gamma = F0 * dt = k * d^1.5 * dt` (EXACT Hertz!)
                        let (cfm, soft_d) = if cp.penetration > 0.0 {
                            let d = cp.penetration;
                            let sd = d.sqrt();
                            let f0 = pad.stiffness * d * sd;
                            let k_tan = 1.5 * pad.stiffness * sd;
                            let c_eff = (k_tan * dt + f0 * pad.damping).max(1e-9);
                            let gamma = 1.0 / (c_eff * dt);
                            let v_bias = f0 / c_eff;
                            (Some((v_bias, gamma)), d)
                        } else {
                            (Some((0.0, 1e9)), 0.0)
                        };
                        // Hertzian contact patch radius `a = sqrt(R * d)`: deeper squeeze wraps more
                        // soft skin around the object, growing twist & rolling resistance smoothly.
                        let patch_a = (pad.patch_radius_m.max(0.0) * soft_d).sqrt();
                        let tw_eff = twist_friction
                            + pad.tissue_twist_gain * friction * (2.0 / 3.0) * patch_a;
                        let rl_eff = rolling_friction + pad.tissue_roll_gain * patch_a;
                        let f_eq = if soft_d > 0.0 {
                            pad.stiffness * soft_d * soft_d.sqrt()
                        } else {
                            0.0
                        };
                        let sh_d = if f_eq > 0.0 && pad.shear_damping > 0.0 {
                            let c_s = f_eq * pad.shear_damping * dt;
                            (c_s * alpha_t / (1.0 + c_s * alpha_t)).clamp(0.0, 0.65)
                        } else {
                            0.0
                        };
                        (0.0, cfm, tw_eff, rl_eff, sh_d)
                    } else {
                        let b = if vn < -cfg.restitution_threshold && restitution > 0.0 {
                            -restitution * vn
                        } else {
                            0.0
                        };
                        (b, None, twist_friction, rolling_friction, 0.0)
                    };

                let mut jn = 0.0;
                let mut jt1 = 0.0;
                let mut jt2 = 0.0;

                if cfg.warm_start && bias == 0.0 && !self.prev_cache.is_empty() {
                    let key = (m.a, m.b, cp.feature_id);
                    if let Ok(idx) = self.prev_cache.binary_search_by_key(&key, |c| (c.a, c.b, c.feature_id)) {
                        let c = &self.prev_cache[idx];
                        jn = c.jn;
                        jt1 = c.jt_world.dot(t1);
                        jt2 = c.jt_world.dot(t2);
                    }
                }

                // Angular effective mass terms for optional twist & rolling resistance (`condim=6`).
                let (k_twist_inv, alpha_roll) = if twist_friction > 0.0 || rolling_friction > 0.0 {
                    let kt = pure_ang_term(ba, n) + pure_ang_term(bb, n);
                    let kr1 = pure_ang_term(ba, t1) + pure_ang_term(bb, t1);
                    let kr2 = pure_ang_term(ba, t2) + pure_ang_term(bb, t2);
                    let kr12 = pure_ang_cross_term(ba, t1, t2) + pure_ang_cross_term(bb, t1, t2);
                    let hs = 0.5 * (kr1 + kr2);
                    let hd = 0.5 * (kr1 - kr2);
                    let lmax = hs + (hd * hd + kr12 * kr12).sqrt();
                    (
                        if kt > 1e-18 { 1.0 / kt } else { 0.0 },
                        if lmax > 1e-18 { 1.0 / lmax } else { 0.0 },
                    )
                } else {
                    (0.0, 0.0)
                };

                self.constraints.push(ContactConstraint {
                    a: m.a,
                    b: m.b,
                    feature_id: cp.feature_id,
                    normal: n,
                    t1,
                    t2,
                    ra,
                    rb,
                    penetration: cp.penetration,
                    friction,
                    twist_friction,
                    rolling_friction,
                    restitution,
                    bias,
                    soft_cfm,
                    soft_shear_damp,
                    k_n_inv: 1.0 / k_n,
                    alpha_t,
                    k_twist_inv,
                    alpha_roll,
                    jn,
                    jt1,
                    jt2,
                    j_twist: 0.0,
                    jr1: 0.0,
                    jr2: 0.0,
                });
            }
        }

        // 2. Apply warm-start impulses.
        for c in &self.constraints {
            if cfg.warm_start {
                let p = c.normal * c.jn + c.t1 * c.jt1 + c.t2 * c.jt2;
                apply_impulse(bodies, c.a, c.b, c.ra, c.rb, p);
            }
        }
        if cfg.warm_start {
            for cc in &self.cable_constraints {
                if cc.jn < 0.0 {
                    apply_impulse(bodies, cc.a, cc.b, cc.ra, cc.rb, cc.dir * cc.jn);
                }
            }
            for jc in &self.joint_constraints {
                for k in 0..jc.lin_count {
                    apply_impulse(bodies, jc.a, jc.b, jc.ra, jc.rb, jc.lin_dirs[k] * jc.lin_j[k]);
                }
                for k in 0..jc.ang_count {
                    apply_ang_impulse(bodies, jc.a, jc.b, jc.ang_dirs[k] * jc.ang_j[k]);
                }
                if jc.limit_sign != 0.0 && jc.limit_j != 0.0 {
                    match jc.kind {
                        JointKind::Hinge | JointKind::Weld => apply_ang_impulse(bodies, jc.a, jc.b, jc.axis * jc.limit_j),
                        JointKind::Slide => apply_impulse(bodies, jc.a, jc.b, jc.ra, jc.rb, jc.axis * jc.limit_j),
                    }
                }
            }
        }

        // 3. Velocity PGS iterations (symmetric sweeps on joints & cables eliminate chain lag).
        let n_cab = self.cable_constraints.len();
        let n_jnt = self.joint_constraints.len();
        for iter in 0..cfg.iterations {
            for k in 0..n_jnt {
                let ji = if (iter & 1) == 0 { k } else { n_jnt - 1 - k };
                let jc = &mut self.joint_constraints[ji];
                for m in 0..jc.lin_count {
                    let dir = jc.lin_dirs[m];
                    let vn = rel_vel(&bodies[jc.a], &bodies[jc.b], jc.ra, jc.rb).dot(dir);
                    let dj = -vn * jc.lin_k_inv[m];
                    jc.lin_j[m] += dj;
                    apply_impulse(bodies, jc.a, jc.b, jc.ra, jc.rb, dir * dj);
                }
                for m in 0..jc.ang_count {
                    let dir = jc.ang_dirs[m];
                    let wn = (bodies[jc.b].omega - bodies[jc.a].omega).dot(dir);
                    let dj = -wn * jc.ang_k_inv[m];
                    jc.ang_j[m] += dj;
                    apply_ang_impulse(bodies, jc.a, jc.b, dir * dj);
                }
                if jc.damp_cfm > 0.0 {
                    let vn = match jc.kind {
                        JointKind::Hinge | JointKind::Weld => (bodies[jc.b].omega - bodies[jc.a].omega).dot(jc.axis),
                        JointKind::Slide => rel_vel(&bodies[jc.a], &bodies[jc.b], jc.ra, jc.rb).dot(jc.axis),
                    };
                    let dj = -(vn + jc.damp_cfm * jc.damp_j) * jc.damp_k_inv;
                    jc.damp_j += dj;
                    match jc.kind {
                        JointKind::Hinge | JointKind::Weld => apply_ang_impulse(bodies, jc.a, jc.b, jc.axis * dj),
                        JointKind::Slide => apply_impulse(bodies, jc.a, jc.b, jc.ra, jc.rb, jc.axis * dj),
                    }
                }
                if jc.limit_sign != 0.0 {
                    let (new_j, old_j) = match jc.kind {
                        JointKind::Hinge | JointKind::Weld => {
                            let wn = (bodies[jc.b].omega - bodies[jc.a].omega).dot(jc.axis);
                            let try_j = jc.limit_j - wn * jc.limit_k_inv;
                            let clamped = if jc.limit_sign > 0.0 { try_j.max(0.0) } else { try_j.min(0.0) };
                            (clamped, jc.limit_j)
                        }
                        JointKind::Slide => {
                            let vn = rel_vel(&bodies[jc.a], &bodies[jc.b], jc.ra, jc.rb).dot(jc.axis);
                            let try_j = jc.limit_j - vn * jc.limit_k_inv;
                            let clamped = if jc.limit_sign > 0.0 { try_j.max(0.0) } else { try_j.min(0.0) };
                            (clamped, jc.limit_j)
                        }
                    };
                    let dj = new_j - old_j;
                    jc.limit_j = new_j;
                    match jc.kind {
                        JointKind::Hinge | JointKind::Weld => apply_ang_impulse(bodies, jc.a, jc.b, jc.axis * dj),
                        JointKind::Slide => apply_impulse(bodies, jc.a, jc.b, jc.ra, jc.rb, jc.axis * dj),
                    }
                }
            }

            for k in 0..n_cab {
                let ci = if (iter & 1) == 0 { k } else { n_cab - 1 - k };
                let cc = &mut self.cable_constraints[ci];
                let vn = rel_vel(&bodies[cc.a], &bodies[cc.b], cc.ra, cc.rb).dot(cc.dir);
                let djn = -vn * cc.k_inv;
                // Tension-only: negative impulse pulls anchors toward each other.
                let new_jn = (cc.jn + djn).min(0.0);
                let applied = new_jn - cc.jn;
                cc.jn = new_jn;
                apply_impulse(bodies, cc.a, cc.b, cc.ra, cc.rb, cc.dir * applied);
            }

            for c in &mut self.constraints {
                // Normal impulse (unilateral `jn >= 0`): rigid or implicit Hunt-Crossley soft-tissue pad.
                let vn = rel_vel(&bodies[c.a], &bodies[c.b], c.ra, c.rb).dot(c.normal);
                let djn = if let Some((v_bias, gamma)) = c.soft_cfm {
                    let k_n = if c.k_n_inv > 1e-18 { 1.0 / c.k_n_inv } else { 0.0 };
                    -(vn - v_bias + gamma * c.jn) / (k_n + gamma)
                } else {
                    -(vn - c.bias) * c.k_n_inv
                };
                let new_jn = (c.jn + djn).max(0.0);
                let applied_n = new_jn - c.jn;
                c.jn = new_jn;
                apply_impulse(bodies, c.a, c.b, c.ra, c.rb, c.normal * applied_n);

                // Elliptic Coulomb friction: isotropic projected update onto the disk ||jt|| <= mu * jn.
                let max_jt = c.friction * c.jn;
                if max_jt > 0.0 {
                    let v_rel = rel_vel(&bodies[c.a], &bodies[c.b], c.ra, c.rb);
                    let vt1 = v_rel.dot(c.t1);
                    let vt2 = v_rel.dot(c.t2);

                    // Soft-tissue viscous shear resistance: resists moving inside indented skin.
                    let vt_damp = 1.0 + c.soft_shear_damp;
                    let mut new_jt1 = c.jt1 - c.alpha_t * vt1 * vt_damp;
                    let mut new_jt2 = c.jt2 - c.alpha_t * vt2 * vt_damp;
                    let mag_sq = new_jt1 * new_jt1 + new_jt2 * new_jt2;
                    if mag_sq > max_jt * max_jt {
                        let scale = max_jt / mag_sq.sqrt();
                        new_jt1 *= scale;
                        new_jt2 *= scale;
                    }
                    let applied_t = c.t1 * (new_jt1 - c.jt1) + c.t2 * (new_jt2 - c.jt2);
                    c.jt1 = new_jt1;
                    c.jt2 = new_jt2;
                    apply_impulse(bodies, c.a, c.b, c.ra, c.rb, applied_t);
                } else if c.jt1 != 0.0 || c.jt2 != 0.0 {
                    let applied_t = c.t1 * (-c.jt1) + c.t2 * (-c.jt2);
                    c.jt1 = 0.0;
                    c.jt2 = 0.0;
                    apply_impulse(bodies, c.a, c.b, c.ra, c.rb, applied_t);
                }

                // Twist resistance (spinning around contact normal, `condim >= 4`).
                if c.twist_friction > 0.0 && c.jn > 0.0 {
                    let max_tw = c.twist_friction * c.jn;
                    let wn = (bodies[c.b].omega - bodies[c.a].omega).dot(c.normal);
                    let new_tw = (c.j_twist - wn * c.k_twist_inv * (1.0 + c.soft_shear_damp))
                        .clamp(-max_tw, max_tw);
                    let d_tw = new_tw - c.j_twist;
                    c.j_twist = new_tw;
                    apply_ang_impulse(bodies, c.a, c.b, c.normal * d_tw);
                }

                // Rolling resistance (tumbling around tangent axes, `condim = 6`).
                if c.rolling_friction > 0.0 && c.jn > 0.0 {
                    let max_r = c.rolling_friction * c.jn;
                    let w_rel = bodies[c.b].omega - bodies[c.a].omega;
                    let rd = 1.0 + c.soft_shear_damp;
                    let mut nr1 = c.jr1 - c.alpha_roll * w_rel.dot(c.t1) * rd;
                    let mut nr2 = c.jr2 - c.alpha_roll * w_rel.dot(c.t2) * rd;
                    let mag_sq = nr1 * nr1 + nr2 * nr2;
                    if mag_sq > max_r * max_r {
                        let s = max_r / mag_sq.sqrt();
                        nr1 *= s;
                        nr2 *= s;
                    }
                    let d_r = c.t1 * (nr1 - c.jr1) + c.t2 * (nr2 - c.jr2);
                    c.jr1 = nr1;
                    c.jr2 = nr2;
                    apply_ang_impulse(bodies, c.a, c.b, d_r);
                }
            }
        }

        // 4. Save warm-start caches (skip high-speed bounce impulses).
        for jc in &self.joint_constraints {
            joints[jc.joint_idx].cache_lin = jc.lin_j;
            joints[jc.joint_idx].cache_ang = jc.ang_j;
            joints[jc.joint_idx].cache_limit = jc.limit_j;
        }
        let inv_dt = 1.0 / dt;
        for cc in &self.cable_constraints {
            cables[cc.cable_idx].cached_jn = cc.jn;
            cables[cc.cable_idx].tension = (-cc.jn * inv_dt).max(0.0);
        }
        for c in &self.constraints {
            if c.bias == 0.0 {
                self.next_cache.push(CachedImpulse {
                    a: c.a,
                    b: c.b,
                    feature_id: c.feature_id,
                    jn: c.jn,
                    jt_world: c.t1 * c.jt1 + c.t2 * c.jt2,
                });
            }
        }
        self.next_cache.sort_unstable_by_key(|c| (c.a, c.b, c.feature_id));
        core::mem::swap(&mut self.prev_cache, &mut self.next_cache);

        // 5. Split-impulse positional correction (rigid contacts + taut cables).
        self.solve_positions(bodies, dt, cfg);
    }

    fn solve_positions(&mut self, bodies: &mut [Body], dt: Real, cfg: &SolverConfig) {
        if cfg.position_iterations == 0 || dt <= 0.0 {
            return;
        }
        let n_bodies = bodies.len();
        self.pseudo_v.clear();
        self.pseudo_v.resize(n_bodies, Vec3::ZERO);
        self.pseudo_w.clear();
        self.pseudo_w.resize(n_bodies, Vec3::ZERO);

        let inv_dt = 1.0 / dt;
        let any_contact = self
            .constraints
            .iter()
            .any(|c| c.soft_cfm.is_none() && c.penetration > cfg.slop);
        let any_cable = self.cable_constraints.iter().any(|cc| cc.stretch > 0.0002);
        let any_joint = !self.joint_constraints.is_empty();
        if !any_contact && !any_cable && !any_joint {
            return;
        }

        for _ in 0..cfg.position_iterations {
            for jc in &self.joint_constraints {
                for m in 0..jc.lin_count {
                    let dir = jc.lin_dirs[m];
                    let da = self.pseudo_v[jc.a] + self.pseudo_w[jc.a].cross(jc.ra);
                    let db = self.pseudo_v[jc.b] + self.pseudo_w[jc.b].cross(jc.rb);
                    let err = jc.lin_err[m] + (db - da).dot(dir) * dt;
                    let dp = -cfg.position_factor * err * inv_dt * jc.lin_k_inv[m];
                    let p = dir * dp;
                    if !bodies[jc.a].is_static {
                        self.pseudo_v[jc.a] -= p * bodies[jc.a].inv_mass;
                        self.pseudo_w[jc.a] -= bodies[jc.a].inv_inertia_world.mul_vec(jc.ra.cross(p));
                    }
                    if !bodies[jc.b].is_static {
                        self.pseudo_v[jc.b] += p * bodies[jc.b].inv_mass;
                        self.pseudo_w[jc.b] += bodies[jc.b].inv_inertia_world.mul_vec(jc.rb.cross(p));
                    }
                }
                for m in 0..jc.ang_count {
                    let dir = jc.ang_dirs[m];
                    let dw = (self.pseudo_w[jc.b] - self.pseudo_w[jc.a]).dot(dir) * dt;
                    let err = jc.ang_err[m] + dw;
                    let dp = -cfg.position_factor * err * inv_dt * jc.ang_k_inv[m];
                    let p = dir * dp;
                    if !bodies[jc.a].is_static {
                        self.pseudo_w[jc.a] -= bodies[jc.a].inv_inertia_world.mul_vec(p);
                    }
                    if !bodies[jc.b].is_static {
                        self.pseudo_w[jc.b] += bodies[jc.b].inv_inertia_world.mul_vec(p);
                    }
                }
                if jc.limit_sign != 0.0 && jc.limit_err > 0.0 {
                    match jc.kind {
                        JointKind::Hinge | JointKind::Weld => {
                            let dw = (self.pseudo_w[jc.b] - self.pseudo_w[jc.a]).dot(jc.axis) * dt;
                            let rem = jc.limit_err - jc.limit_sign * dw;
                            if rem > 0.0 {
                                let dp = jc.limit_sign * cfg.position_factor * rem * inv_dt * jc.limit_k_inv;
                                let p = jc.axis * dp;
                                if !bodies[jc.a].is_static {
                                    self.pseudo_w[jc.a] -= bodies[jc.a].inv_inertia_world.mul_vec(p);
                                }
                                if !bodies[jc.b].is_static {
                                    self.pseudo_w[jc.b] += bodies[jc.b].inv_inertia_world.mul_vec(p);
                                }
                            }
                        }
                        JointKind::Slide => {
                            let da = self.pseudo_v[jc.a] + self.pseudo_w[jc.a].cross(jc.ra);
                            let db = self.pseudo_v[jc.b] + self.pseudo_w[jc.b].cross(jc.rb);
                            let dd = (db - da).dot(jc.axis) * dt;
                            let rem = jc.limit_err - jc.limit_sign * dd;
                            if rem > 0.0 {
                                let dp = jc.limit_sign * cfg.position_factor * rem * inv_dt * jc.limit_k_inv;
                                let p = jc.axis * dp;
                                if !bodies[jc.a].is_static {
                                    self.pseudo_v[jc.a] -= p * bodies[jc.a].inv_mass;
                                    self.pseudo_w[jc.a] -= bodies[jc.a].inv_inertia_world.mul_vec(jc.ra.cross(p));
                                }
                                if !bodies[jc.b].is_static {
                                    self.pseudo_v[jc.b] += p * bodies[jc.b].inv_mass;
                                    self.pseudo_w[jc.b] += bodies[jc.b].inv_inertia_world.mul_vec(jc.rb.cross(p));
                                }
                            }
                        }
                    }
                }
            }

            for cc in &self.cable_constraints {
                if cc.stretch <= 0.0 {
                    continue;
                }
                let da = self.pseudo_v[cc.a] + self.pseudo_w[cc.a].cross(cc.ra);
                let db = self.pseudo_v[cc.b] + self.pseudo_w[cc.b].cross(cc.rb);
                let cur_stretch = cc.stretch + (db - da).dot(cc.dir) * dt;
                if cur_stretch <= 0.0 {
                    continue;
                }
                let dp = -cfg.position_factor * cur_stretch * inv_dt * cc.k_inv;
                let p = cc.dir * dp;
                if !bodies[cc.a].is_static {
                    self.pseudo_v[cc.a] -= p * bodies[cc.a].inv_mass;
                    self.pseudo_w[cc.a] -= bodies[cc.a].inv_inertia_world.mul_vec(cc.ra.cross(p));
                }
                if !bodies[cc.b].is_static {
                    self.pseudo_v[cc.b] += p * bodies[cc.b].inv_mass;
                    self.pseudo_w[cc.b] += bodies[cc.b].inv_inertia_world.mul_vec(cc.rb.cross(p));
                }
            }

            for c in &self.constraints {
                if c.soft_cfm.is_some() {
                    continue; // Soft pads genuinely compress!
                }
                let da = self.pseudo_v[c.a] + self.pseudo_w[c.a].cross(c.ra);
                let db = self.pseudo_v[c.b] + self.pseudo_w[c.b].cross(c.rb);
                let current_sep = (db - da).dot(c.normal) * dt;
                let err = (c.penetration - cfg.slop) - current_sep;
                if err <= 0.0 {
                    continue;
                }
                let dp = cfg.position_factor * err * inv_dt * c.k_n_inv;
                let p = c.normal * dp;
                if !bodies[c.a].is_static {
                    self.pseudo_v[c.a] -= p * bodies[c.a].inv_mass;
                    self.pseudo_w[c.a] -= bodies[c.a].inv_inertia_world.mul_vec(c.ra.cross(p));
                }
                if !bodies[c.b].is_static {
                    self.pseudo_v[c.b] += p * bodies[c.b].inv_mass;
                    self.pseudo_w[c.b] += bodies[c.b].inv_inertia_world.mul_vec(c.rb.cross(p));
                }
            }
        }

        for i in 0..n_bodies {
            let b = &mut bodies[i];
            if b.is_static {
                continue;
            }
            let pv = self.pseudo_v[i];
            let pw = self.pseudo_w[i];
            if pv.len_sq() > 1e-24 || pw.len_sq() > 1e-24 {
                b.pos += pv * dt;
                b.quat = b.quat.integrate(pw, dt);
                b.sync_inertia();
            }
        }
    }
}

/// How `b` is turned wrong against `a`, seen from how they were put together: an axis times the angle.
fn turned_wrong(a: &Body, b: &Body, joint: &Joint) -> Vec3 {
    let meant = a.quat.mul(joint.rel_quat0);
    let mut wrong = meant.conj().mul(b.quat);
    if wrong.w < 0.0 {
        wrong = crate::math::Quat::new(-wrong.w, -wrong.x, -wrong.y, -wrong.z);
    }
    meant.rotate(Vec3::new(wrong.x, wrong.y, wrong.z) * 2.0)
}

#[inline]
fn rel_vel(a: &Body, b: &Body, ra: Vec3, rb: Vec3) -> Vec3 {
    (b.vel + b.omega.cross(rb)) - (a.vel + a.omega.cross(ra))
}

#[inline]
fn angular_term(b: &Body, r: Vec3, dir: Vec3) -> Real {
    if b.is_static {
        return 0.0;
    }
    let rxn = r.cross(dir);
    rxn.dot(b.inv_inertia_world.mul_vec(rxn))
}

#[inline]
fn angular_cross_term(b: &Body, r: Vec3, d1: Vec3, d2: Vec3) -> Real {
    if b.is_static {
        return 0.0;
    }
    let r1 = r.cross(d1);
    let r2 = r.cross(d2);
    r1.dot(b.inv_inertia_world.mul_vec(r2))
}

#[inline]
fn pure_ang_term(b: &Body, dir: Vec3) -> Real {
    if b.is_static {
        return 0.0;
    }
    dir.dot(b.inv_inertia_world.mul_vec(dir))
}

#[inline]
fn pure_ang_cross_term(b: &Body, d1: Vec3, d2: Vec3) -> Real {
    if b.is_static {
        return 0.0;
    }
    d1.dot(b.inv_inertia_world.mul_vec(d2))
}

#[inline]
fn apply_ang_impulse(bodies: &mut [Body], a: BodyId, b: BodyId, p: Vec3) {
    if !bodies[a].is_static {
        bodies[a].omega -= bodies[a].inv_inertia_world.mul_vec(p);
    }
    if !bodies[b].is_static {
        bodies[b].omega += bodies[b].inv_inertia_world.mul_vec(p);
    }
}

#[inline]
fn apply_impulse(bodies: &mut [Body], a: BodyId, b: BodyId, ra: Vec3, rb: Vec3, p: Vec3) {
    if !bodies[a].is_static {
        bodies[a].vel -= p * bodies[a].inv_mass;
        bodies[a].omega -= bodies[a].inv_inertia_world.mul_vec(ra.cross(p));
    }
    if !bodies[b].is_static {
        bodies[b].vel += p * bodies[b].inv_mass;
        bodies[b].omega += bodies[b].inv_inertia_world.mul_vec(rb.cross(p));
    }
}
