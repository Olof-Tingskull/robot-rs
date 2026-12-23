use sim_rs::{Body, Cable, Joint, Material, Quat, Shape, SoftPad, Vec3, World};

const DT: f64 = 0.001;
const G: f64 = 9.81;

#[test]
fn free_fall_matches_kinematics() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let id = w.add_body(Body::dynamic_sphere(
        0.02,
        0.1,
        Vec3::new(0.0, 0.0, 5.0),
        Material::default(),
    ));
    let steps = 500; // 0.5 s
    for _ in 0..steps {
        w.step(DT);
    }
    let t = steps as f64 * DT;
    let z_expected = 5.0 - 0.5 * G * t * t;
    let v_expected = -G * t;
    assert!(
        (w.bodies[id].pos.z - z_expected).abs() < 0.005,
        "z={} expected={}",
        w.bodies[id].pos.z,
        z_expected
    );
    assert!(
        (w.bodies[id].vel.z - v_expected).abs() < 1e-9,
        "vz={} expected={}",
        w.bodies[id].vel.z,
        v_expected
    );
}

#[test]
fn resting_box_normal_force_and_no_drift() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let mat = Material::default();
    let table = w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let mass = 0.25;
    let hz = 0.03;
    let b = w.add_body(Body::dynamic_box(
        Vec3::new(0.04, 0.04, hz),
        mass,
        Vec3::new(0.0, 0.0, hz + 0.005),
        Quat::IDENTITY,
        mat,
    ));

    for _ in 0..2000 {
        w.step(DT);
    }
    let fn_n = w.contact_normal_force(table, b, DT);
    let expected = mass * G;
    assert!(
        (fn_n - expected).abs() < 1e-3,
        "normal force {fn_n} vs expected {expected}"
    );
    assert!(
        (w.bodies[b].pos.z - hz).abs() < 2e-4,
        "resting z={} vs expected {}",
        w.bodies[b].pos.z,
        hz
    );
    assert!(w.bodies[b].vel.len() < 1e-4, "residual vel={:?}", w.bodies[b].vel);
}

#[test]
fn friction_is_elliptic_coulomb_no_creep() {
    // Same style of test as hand-sim's test_friction_is_coulomb:
    // At 50% and 95% of mu along ANY azimuth (including 45 deg), a box must NOT creep.
    let mu: f64 = 0.8;
    for &(fraction, yaw_deg) in &[(0.50_f64, 0.0_f64), (0.95, 0.0), (0.95, 45.0)] {
        let tan_theta = fraction * mu;
        let theta = tan_theta.atan();
        let yaw = yaw_deg.to_radians();

        let mat = Material {
            friction: mu,
            restitution: 0.0,
            priority: 1,
            soft_pad: None,
            twist_friction: 0.0,
            rolling_friction: 0.0,
        };
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        // Ramp tilted by `theta` around axis perpendicular to yaw direction.
        let tilt_axis = Vec3::new(-yaw.sin(), yaw.cos(), 0.0);
        let q = Quat::from_axis_angle(tilt_axis, theta);
        let normal = q.rotate(Vec3::Z);
        let _ramp = w.add_body(Body::plane(normal, 0.0, mat));

        let hz = 0.025;
        let start = normal * hz;
        let b = w.add_body(Body::dynamic_box(
            Vec3::new(0.04, 0.03, hz),
            0.2,
            start,
            q,
            mat,
        ));

        for _ in 0..2000 {
            w.step(DT);
        }

        let moved = (w.bodies[b].pos - start).len();
        assert!(
            moved < 1e-4,
            "box crept {moved:.6} m at {fraction:.2}*mu, yaw={yaw_deg}°"
        );
    }
}

#[test]
fn friction_slides_above_coulomb_limit() {
    let mu = 0.4;
    let theta = 35.0_f64.to_radians(); // tan(35°) = 0.70 > 0.4
    let mat = Material {
        friction: mu,
        restitution: 0.0,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let q = Quat::from_axis_angle(Vec3::Y, theta);
    let normal = q.rotate(Vec3::Z);
    let _ramp = w.add_body(Body::plane(normal, 0.0, mat));

    let hz = 0.02;
    let start = normal * hz;
    let b = w.add_body(Body::dynamic_box(
        Vec3::new(0.03, 0.03, hz),
        0.5,
        start,
        q,
        mat,
    ));

    let steps = 500; // 0.5 s
    for _ in 0..steps {
        w.step(DT);
    }
    let t = steps as f64 * DT;
    let a_expected = G * (theta.sin() - mu * theta.cos());
    let d_expected = 0.5 * a_expected * t * t;
    let slope_dir = q.rotate(Vec3::X);
    let d_actual = (w.bodies[b].pos - start).dot(slope_dir);

    assert!(
        (d_actual - d_expected).abs() < 0.01,
        "slide distance {d_actual:.4} vs expected {d_expected:.4}"
    );
}

#[test]
fn priority_friction_overrides_object_friction() {
    // Low-friction object (0.1) on high-priority rubber surface (0.8) holds on a 30° slope (tan 30° = 0.577).
    let theta = 30.0_f64.to_radians();
    let rubber = Material {
        friction: 0.8,
        restitution: 0.0,
        priority: 2,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let slick = Material {
        friction: 0.1,
        restitution: 0.0,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let q = Quat::from_axis_angle(Vec3::Y, theta);
    let normal = q.rotate(Vec3::Z);
    let _ramp = w.add_body(Body::plane(normal, 0.0, rubber));
    let start = normal * 0.02;
    let b = w.add_body(Body::dynamic_box(Vec3::splat(0.02), 0.1, start, q, slick));

    for _ in 0..1000 {
        w.step(DT);
    }
    assert!(
        (w.bodies[b].pos - start).len() < 1e-4,
        "priority friction failed: moved {}",
        (w.bodies[b].pos - start).len()
    );
}

#[test]
fn three_box_stack_is_stable() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let mat = Material {
        friction: 0.7,
        restitution: 0.0,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let table = w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let h = 0.04;
    let b1 = w.add_body(Body::dynamic_box(
        Vec3::splat(h),
        0.3,
        Vec3::new(0.0, 0.0, h),
        Quat::IDENTITY,
        mat,
    ));
    let b2 = w.add_body(Body::dynamic_box(
        Vec3::splat(h),
        0.2,
        Vec3::new(0.002, -0.001, 3.0 * h),
        Quat::from_axis_angle(Vec3::Z, 0.3),
        mat,
    ));
    let b3 = w.add_body(Body::dynamic_box(
        Vec3::splat(h),
        0.1,
        Vec3::new(-0.001, 0.002, 5.0 * h),
        Quat::from_axis_angle(Vec3::Z, -0.2),
        mat,
    ));

    for _ in 0..4000 {
        w.step(DT);
    }

    assert!((w.bodies[b1].pos.z - h).abs() < 1e-3, "b1 z={}", w.bodies[b1].pos.z);
    assert!((w.bodies[b2].pos.z - 3.0 * h).abs() < 1e-3, "b2 z={}", w.bodies[b2].pos.z);
    assert!((w.bodies[b3].pos.z - 5.0 * h).abs() < 1.5e-3, "b3 z={}", w.bodies[b3].pos.z);
    let fn_total = w.contact_normal_force(table, b1, DT);
    let expected = (0.3 + 0.2 + 0.1) * G;
    assert!(
        (fn_total - expected).abs() < 5e-3,
        "stack normal force {fn_total} vs {expected}"
    );
}

#[test]
fn sphere_bounce_restitution() {
    let e = 0.7;
    let mat_floor = Material {
        friction: 0.5,
        restitution: 0.0,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let mat_ball = Material {
        friction: 0.5,
        restitution: e,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.add_body(Body::plane(Vec3::Z, 0.0, mat_floor));
    let r = 0.03;
    let h0 = 1.0;
    let ball = w.add_body(Body::dynamic_sphere(r, 0.1, Vec3::new(0.0, 0.0, h0 + r), mat_ball));

    let mut bounced = false;
    let mut max_after_bounce = 0.0_f64;
    for _ in 0..1500 {
        let prev_vz = w.bodies[ball].vel.z;
        w.step(DT);
        if prev_vz < -1.0 && w.bodies[ball].vel.z > 0.0 {
            bounced = true;
        }
        if bounced {
            max_after_bounce = max_after_bounce.max(w.bodies[ball].pos.z - r);
        }
    }
    assert!(bounced, "ball never bounced");
    let expected_h = e * e * h0;
    assert!(
        (max_after_bounce - expected_h).abs() < 0.06,
        "bounce apex {max_after_bounce:.4} vs expected {expected_h:.4}"
    );
}

#[test]
fn simulation_is_bit_deterministic() {
    fn run_once() -> (Vec3, Quat, Vec3, Vec3) {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        let mat = Material::default();
        w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let a = w.add_body(Body::dynamic_box(
            Vec3::new(0.04, 0.03, 0.02),
            0.2,
            Vec3::new(0.0, 0.0, 0.15),
            Quat::from_axis_angle(Vec3::new(1.0, 0.5, 0.2), 0.7),
            mat,
        ));
        let b = w.add_body(Body::dynamic_sphere(0.025, 0.15, Vec3::new(0.02, 0.01, 0.30), mat));
        w.bodies[b].vel = Vec3::new(-0.1, 0.05, 0.0);
        for _ in 0..1000 {
            w.step(DT);
        }
        (
            w.bodies[a].pos,
            w.bodies[a].quat,
            w.bodies[b].pos,
            w.bodies[b].vel,
        )
    }

    assert_eq!(run_once(), run_once());
}

#[test]
fn isotropic_friction_all_eight_directions() {
    // At 95% of mu, a box must hold without creeping in EVERY direction (round cone, not square!).
    let mu: f64 = 0.8;
    let tan_theta = 0.95 * mu;
    let theta = tan_theta.atan();
    let dirs = [0.0_f64, 22.5, 45.0, 90.0, 135.0, 180.0, 225.0, 315.0];

    for yaw_deg in dirs {
        let yaw = yaw_deg.to_radians();
        let mat = Material {
            friction: mu,
            restitution: 0.0,
            priority: 1,
            soft_pad: None,
            twist_friction: 0.0,
            rolling_friction: 0.0,
        };
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        let tilt_axis = Vec3::new(-yaw.sin(), yaw.cos(), 0.0);
        let q = Quat::from_axis_angle(tilt_axis, theta);
        let normal = q.rotate(Vec3::Z);
        w.add_body(Body::plane(normal, 0.0, mat));

        let hz = 0.025;
        let start = normal * hz;
        let b = w.add_body(Body::dynamic_box(
            Vec3::new(0.04, 0.03, hz),
            0.2,
            start,
            q,
            mat,
        ));
        for _ in 0..2000 {
            w.step(DT);
        }
        let moved = (w.bodies[b].pos - start).len();
        assert!(moved < 1e-4, "crept {moved:.6} m at yaw={yaw_deg}°");
    }
}

#[test]
fn sphere_rolls_down_ramp_no_slip() {
    // Solid sphere rolling without slipping: a = (5/7) * g * sin(theta), v = omega * r.
    let theta = 20.0_f64.to_radians();
    let mu = 0.8; // well above (2/7)*tan(20°) = 0.104 needed for pure rolling
    let r = 0.04;
    let mat = Material {
        friction: mu,
        restitution: 0.0,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let q = Quat::from_axis_angle(Vec3::Y, theta);
    let normal = q.rotate(Vec3::Z);
    w.add_body(Body::plane(normal, 0.0, mat));
    let start = normal * r;
    let ball = w.add_body(Body::dynamic_sphere(r, 0.3, start, mat));

    let steps = 500; // 0.5 s
    for _ in 0..steps {
        w.step(DT);
    }
    let t = steps as f64 * DT;
    let a_expected = (5.0 / 7.0) * G * theta.sin();
    let d_expected = 0.5 * a_expected * t * t;
    let v_expected = a_expected * t;
    let slope_dir = q.rotate(Vec3::X);
    let d_actual = (w.bodies[ball].pos - start).dot(slope_dir);
    let v_actual = w.bodies[ball].vel.dot(slope_dir);
    let omega_r = w.bodies[ball].omega.y * r;

    assert!(
        (d_actual - d_expected).abs() < 0.005,
        "roll dist {d_actual:.4} vs expected {d_expected:.4}"
    );
    assert!(
        (v_actual - v_expected).abs() < 0.01,
        "roll vel {v_actual:.4} vs expected {v_expected:.4}"
    );
    assert!(
        (v_actual - omega_r).abs() < 0.01,
        "no-slip violated: v={v_actual:.4} vs omega*r={omega_r:.4}"
    );
}

#[test]
fn box_stopping_distance_on_flat_table() {
    let mu = 0.5;
    let v0 = 1.0;
    let mat = Material {
        friction: mu,
        restitution: 0.0,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let hz = 0.025;
    let b = w.add_body(Body::dynamic_box(
        Vec3::new(0.05, 0.04, hz),
        0.3,
        Vec3::new(0.0, 0.0, hz),
        Quat::IDENTITY,
        mat,
    ));
    w.bodies[b].vel = Vec3::new(v0, 0.0, 0.0);

    for _ in 0..1000 {
        w.step(DT);
    }
    let d_expected = v0 * v0 / (2.0 * mu * G);
    let d_actual = w.bodies[b].pos.x;
    assert!(
        (d_actual - d_expected).abs() < 0.005,
        "stop dist {d_actual:.4} vs expected {d_expected:.4}"
    );
    assert!(
        w.bodies[b].vel.len() < 1e-4,
        "should have stopped, vel={:?}",
        w.bodies[b].vel
    );
}

#[test]
fn spinning_box_friction_stops_rotation() {
    let mat = Material {
        friction: 0.6,
        restitution: 0.0,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let hz = 0.02;
    let b = w.add_body(Body::dynamic_box(
        Vec3::new(0.05, 0.05, hz),
        0.2,
        Vec3::new(0.0, 0.0, hz),
        Quat::IDENTITY,
        mat,
    ));
    w.bodies[b].omega = Vec3::new(0.0, 0.0, 10.0);

    for _ in 0..1000 {
        w.step(DT);
    }
    assert!(
        w.bodies[b].omega.len() < 0.05,
        "spinning box did not stop: omega={:?}",
        w.bodies[b].omega
    );
}

#[test]
fn elastic_sphere_bounce_no_energy_gain() {
    // Semi-implicit Euler + discrete impact detection has O(dt) energy drift on e=1 bounces
    // (each bounce reflects velocity at slight penetration depth before lifting back out).
    // Verify drift is small AND shrinks proportionally when dt is quartered.
    let run = |dt: f64| {
        let mat = Material {
            friction: 0.0,
            restitution: 1.0,
            priority: 1,
            soft_pad: None,
            twist_friction: 0.0,
            rolling_friction: 0.0,
        };
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let _ball = w.add_body(Body::dynamic_sphere(0.03, 0.2, Vec3::new(0.0, 0.0, 0.53), mat));
        let e0 = w.total_energy();
        let steps = (3.0 / dt).round() as usize;
        let mut max_e = e0;
        for _ in 0..steps {
            w.step(dt);
            max_e = max_e.max(w.total_energy());
        }
        (max_e - e0) / e0
    };

    let drift_1ms = run(0.001);
    let drift_quarter = run(0.00025);
    assert!(drift_1ms < 0.05, "1 ms bounce energy drift too high: {drift_1ms:.4}");
    assert!(
        drift_quarter < drift_1ms,
        "energy drift did not shrink with smaller dt: 1ms={drift_1ms:.4}, 0.25ms={drift_quarter:.4}"
    );
}

#[test]
fn sphere_sphere_head_on_elastic_collision() {
    let mat = Material {
        friction: 0.0,
        restitution: 1.0,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let mut w = World::new(Vec3::ZERO); // zero gravity isolates collision law
    let a = w.add_body(Body::dynamic_sphere(0.05, 1.0, Vec3::new(-0.15, 0.0, 0.0), mat));
    let b = w.add_body(Body::dynamic_sphere(0.05, 1.0, Vec3::new(0.15, 0.0, 0.0), mat));
    w.bodies[a].vel = Vec3::new(1.0, 0.0, 0.0);
    w.bodies[b].vel = Vec3::new(-0.5, 0.0, 0.0);

    let p0 = w.bodies[a].vel * w.bodies[a].mass() + w.bodies[b].vel * w.bodies[b].mass();
    let e0 = w.total_energy();

    for _ in 0..400 {
        w.step(DT);
    }
    let p1 = w.bodies[a].vel * w.bodies[a].mass() + w.bodies[b].vel * w.bodies[b].mass();
    let e1 = w.total_energy();

    // Equal-mass 1D elastic collision swaps velocities.
    assert!((w.bodies[a].vel.x - (-0.5)).abs() < 0.01, "va={:?}", w.bodies[a].vel);
    assert!((w.bodies[b].vel.x - 1.0).abs() < 0.01, "vb={:?}", w.bodies[b].vel);
    assert!((p1 - p0).len() < 1e-9, "momentum drift: {:?}", p1 - p0);
    assert!((e1 - e0).abs() < 0.01, "energy drift: {e1} vs {e0}");
}

#[test]
fn sphere_sphere_off_center_conserves_momentum() {
    let mat = Material {
        friction: 0.4,
        restitution: 0.7,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let mut w = World::new(Vec3::ZERO);
    let a = w.add_body(Body::dynamic_sphere(0.05, 0.8, Vec3::new(-0.2, 0.0, 0.0), mat));
    let b = w.add_body(Body::dynamic_sphere(0.04, 0.3, Vec3::new(0.2, 0.04, 0.02), mat));
    w.bodies[a].vel = Vec3::new(1.2, 0.05, -0.02);
    w.bodies[b].vel = Vec3::new(-0.8, -0.1, 0.03);

    let p0 = w.bodies[a].vel * w.bodies[a].mass() + w.bodies[b].vel * w.bodies[b].mass();
    for _ in 0..500 {
        w.step(DT);
    }
    let p1 = w.bodies[a].vel * w.bodies[a].mass() + w.bodies[b].vel * w.bodies[b].mass();
    assert!((p1 - p0).len() < 1e-9, "momentum not conserved: {:?}", p1 - p0);
    assert!(w.bodies[a].vel.y.abs() > 0.01 || w.bodies[b].vel.y.abs() > 0.01, "should deflect");
}

#[test]
fn sphere_topples_tall_standing_box() {
    let mat = Material {
        friction: 0.6,
        restitution: 0.1,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let pillar = w.add_body(Body::dynamic_box(
        Vec3::new(0.025, 0.04, 0.12),
        0.2,
        Vec3::new(0.0, 0.0, 0.12),
        Quat::IDENTITY,
        mat,
    ));
    let ball = w.add_body(Body::dynamic_sphere(0.03, 0.4, Vec3::new(-0.20, 0.0, 0.24), mat));
    w.bodies[ball].vel = Vec3::new(1.5, 0.0, 0.0);

    for _ in 0..1500 {
        w.step(DT);
    }
    // Pillar should have fallen onto its side (up vector no longer pointing along +Z).
    let up = w.bodies[pillar].quat.rotate(Vec3::Z);
    assert!(up.z.abs() < 0.25, "pillar did not topple: up={up:?}");
    assert!(w.bodies[pillar].pos.z < 0.05, "pillar did not settle flat: z={}", w.bodies[pillar].pos.z);
}

#[test]
fn box_box_offset_collision_conserves_momentum_and_spins() {
    let mat = Material {
        friction: 0.3,
        restitution: 0.6,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let mut w = World::new(Vec3::ZERO);
    let a = w.add_body(Body::dynamic_box(
        Vec3::new(0.05, 0.05, 0.05),
        0.5,
        Vec3::new(-0.2, 0.0, 0.0),
        Quat::IDENTITY,
        mat,
    ));
    let b = w.add_body(Body::dynamic_box(
        Vec3::new(0.05, 0.05, 0.05),
        0.5,
        Vec3::new(0.2, 0.05, 0.0),
        Quat::from_axis_angle(Vec3::Z, 0.2),
        mat,
    ));
    w.bodies[a].vel = Vec3::new(1.0, 0.0, 0.0);
    w.bodies[b].vel = Vec3::new(-0.4, 0.0, 0.0);

    let p0 = w.bodies[a].vel * w.bodies[a].mass() + w.bodies[b].vel * w.bodies[b].mass();
    for _ in 0..500 {
        w.step(DT);
    }
    let p1 = w.bodies[a].vel * w.bodies[a].mass() + w.bodies[b].vel * w.bodies[b].mass();
    assert!((p1 - p0).len() < 1e-8, "momentum drift: {:?}", p1 - p0);
    assert!(
        w.bodies[a].omega.len() > 0.2 && w.bodies[b].omega.len() > 0.2,
        "offset collision should induce spin: wa={:?} wb={:?}",
        w.bodies[a].omega,
        w.bodies[b].omega
    );
}

#[test]
fn tall_five_box_stack_stability() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let mat = Material {
        friction: 0.7,
        restitution: 0.0,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let table = w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let h = 0.035;
    let m = 0.15;
    let mut ids = Vec::new();
    for i in 0..5 {
        let z = h * (2.0 * i as f64 + 1.0);
        let yaw = if i % 2 == 0 { 0.12 } else { -0.1 };
        ids.push(w.add_body(Body::dynamic_box(
            Vec3::splat(h),
            m,
            Vec3::new(0.0, 0.0, z),
            Quat::from_axis_angle(Vec3::Z, yaw),
            mat,
        )));
    }
    for _ in 0..4000 {
        w.step(DT);
    }
    for (i, &id) in ids.iter().enumerate() {
        let z_expected = h * (2.0 * i as f64 + 1.0);
        assert!(
            (w.bodies[id].pos.z - z_expected).abs() < 2e-3,
            "box {i} z={} expected {z_expected}",
            w.bodies[id].pos.z
        );
    }
    let fn_n = w.contact_normal_force(table, ids[0], DT);
    let expected = 5.0 * m * G;
    assert!((fn_n - expected).abs() < 0.02, "5-box weight {fn_n} vs {expected}");
}

#[test]
fn tipped_box_falls_flat_and_settles() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let mat = Material {
        friction: 0.6,
        restitution: 0.1,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let half = Vec3::new(0.06, 0.04, 0.02);
    let b = w.add_body(Body::dynamic_box(
        half,
        0.2,
        Vec3::new(0.0, 0.0, 0.15),
        Quat::from_axis_angle(Vec3::new(1.0, 0.6, 0.0), 0.9),
        mat,
    ));
    for _ in 0..2500 {
        w.step(DT);
    }
    assert!(w.bodies[b].vel.len() < 0.01, "still moving: {:?}", w.bodies[b].vel);
    assert!(w.bodies[b].omega.len() < 0.05, "still spinning: {:?}", w.bodies[b].omega);
    // Box should rest flat with center height equal to one of its half-extents.
    let z = w.bodies[b].pos.z;
    let min_err = [half.x, half.y, half.z]
        .iter()
        .map(|h| (z - h).abs())
        .fold(f64::INFINITY, f64::min);
    assert!(min_err < 1e-3, "box did not settle flat on a face: z={z}");
}

#[test]
fn static_box_room_containment() {
    let mat = Material {
        friction: 0.2,
        restitution: 0.75,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let wall_half = 0.02;
    let room = 0.25;
    w.add_body(Body::static_box(
        Vec3::new(wall_half, room + wall_half, 0.2),
        Vec3::new(room + wall_half, 0.0, 0.2),
        Quat::IDENTITY,
        mat,
    ));
    w.add_body(Body::static_box(
        Vec3::new(wall_half, room + wall_half, 0.2),
        Vec3::new(-(room + wall_half), 0.0, 0.2),
        Quat::IDENTITY,
        mat,
    ));
    w.add_body(Body::static_box(
        Vec3::new(room + wall_half, wall_half, 0.2),
        Vec3::new(0.0, room + wall_half, 0.2),
        Quat::IDENTITY,
        mat,
    ));
    w.add_body(Body::static_box(
        Vec3::new(room + wall_half, wall_half, 0.2),
        Vec3::new(0.0, -(room + wall_half), 0.2),
        Quat::IDENTITY,
        mat,
    ));

    let r = 0.03;
    let ball = w.add_body(Body::dynamic_sphere(r, 0.1, Vec3::new(0.0, 0.0, 0.2), mat));
    w.bodies[ball].vel = Vec3::new(2.2, 1.7, 0.5);

    for _ in 0..3000 {
        w.step(DT);
        let p = w.bodies[ball].pos;
        assert!(
            p.x.abs() < room && p.y.abs() < room && p.z > -0.01,
            "ball escaped room: {p:?}"
        );
    }
}

#[test]
fn box_on_tilted_box_holds_by_friction() {
    let mu: f64 = 0.8;
    let theta = (0.75 * mu).atan();
    let mat = Material {
        friction: mu,
        restitution: 0.0,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let q = Quat::from_axis_angle(Vec3::Y, theta);
    let n = q.rotate(Vec3::Z);
    let slab_hz = 0.02;
    let _slab = w.add_body(Body::static_box(
        Vec3::new(0.25, 0.15, slab_hz),
        Vec3::ZERO,
        q,
        mat,
    ));
    let box_hz = 0.025;
    let start = n * (slab_hz + box_hz);
    let b = w.add_body(Body::dynamic_box(
        Vec3::new(0.04, 0.03, box_hz),
        0.2,
        start,
        q,
        mat,
    ));

    for _ in 0..2000 {
        w.step(DT);
    }
    let moved = (w.bodies[b].pos - start).len();
    assert!(moved < 2e-4, "box-on-box ramp crept {moved:.6} m");
}

#[test]
fn box_box_restitution_drop() {
    let e = 0.6;
    let mat_static = Material {
        friction: 0.5,
        restitution: 0.0,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let mat_drop = Material {
        friction: 0.5,
        restitution: e,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.add_body(Body::static_box(
        Vec3::new(0.2, 0.2, 0.02),
        Vec3::new(0.0, 0.0, -0.02),
        Quat::IDENTITY,
        mat_static,
    ));
    let hz = 0.03;
    let h0 = 0.5;
    let b = w.add_body(Body::dynamic_box(
        Vec3::splat(hz),
        0.2,
        Vec3::new(0.0, 0.0, h0 + hz),
        Quat::IDENTITY,
        mat_drop,
    ));

    let mut bounced = false;
    let mut apex = 0.0_f64;
    for _ in 0..1200 {
        let prev = w.bodies[b].vel.z;
        w.step(DT);
        if prev < -1.0 && w.bodies[b].vel.z > 0.0 {
            bounced = true;
        }
        if bounced {
            apex = apex.max(w.bodies[b].pos.z - hz);
        }
    }
    assert!(bounced, "box did not bounce");
    let expected = e * e * h0;
    assert!(
        (apex - expected).abs() < 0.05,
        "box bounce apex {apex:.4} vs expected {expected:.4}"
    );
}

#[test]
fn high_mass_ratio_stack_stays_upright() {
    // 10:1 heavy box resting on a light box (classic PGS stress test).
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = 40;
    let mat = Material {
        friction: 0.7,
        restitution: 0.0,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let table = w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let h = 0.04;
    let light = w.add_body(Body::dynamic_box(
        Vec3::splat(h),
        0.1,
        Vec3::new(0.0, 0.0, h),
        Quat::IDENTITY,
        mat,
    ));
    let heavy = w.add_body(Body::dynamic_box(
        Vec3::splat(h),
        1.0,
        Vec3::new(0.0, 0.0, 3.0 * h),
        Quat::IDENTITY,
        mat,
    ));

    for _ in 0..3000 {
        w.step(DT);
    }
    assert!((w.bodies[light].pos.z - h).abs() < 2e-3, "light z={}", w.bodies[light].pos.z);
    assert!((w.bodies[heavy].pos.z - 3.0 * h).abs() < 3e-3, "heavy z={}", w.bodies[heavy].pos.z);
    let fn_n = w.contact_normal_force(table, light, DT);
    let expected = 1.1 * G;
    assert!((fn_n - expected).abs() < 0.1, "10:1 stack force {fn_n} vs {expected}");
}

#[test]
fn timestep_convergence_free_fall() {
    let simulate = |dt: f64| {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        let id = w.add_body(Body::dynamic_sphere(0.02, 0.1, Vec3::new(0.0, 0.0, 5.0), Material::default()));
        let steps = (0.5 / dt).round() as usize;
        for _ in 0..steps {
            w.step(dt);
        }
        w.bodies[id].pos.z
    };
    let z_exact = 5.0 - 0.5 * G * 0.25;
    let e_coarse = (simulate(0.004) - z_exact).abs();
    let e_mid = (simulate(0.002) - z_exact).abs();
    let e_fine = (simulate(0.001) - z_exact).abs();
    assert!(e_mid < e_coarse && e_fine < e_mid, "errors not shrinking: {e_coarse}, {e_mid}, {e_fine}");
}

#[test]
fn brick_tower_collapse_settles_cleanly() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = 24;
    let mat = Material {
        friction: 0.65,
        restitution: 0.05,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let (brick_l, brick_w, brick_h) = (0.06, 0.02, 0.015);
    let layers = 10;
    let mut top = Vec::new();
    for layer in 0..layers {
        let z = brick_h * (2.0 * layer as f64 + 1.0);
        let along_x = layer % 2 == 0;
        let q = if along_x {
            Quat::IDENTITY
        } else {
            Quat::from_axis_angle(Vec3::Z, core::f64::consts::FRAC_PI_2)
        };
        for k in -1..=1 {
            let off = k as f64 * (2.0 * brick_w + 0.001);
            let pos = if along_x {
                Vec3::new(0.0, off, z)
            } else {
                Vec3::new(off, 0.0, z)
            };
            let id = w.add_body(Body::dynamic_box(
                Vec3::new(brick_l, brick_w, brick_h),
                0.12,
                pos,
                q,
                mat,
            ));
            if layer == layers - 1 {
                top.push(id);
            }
        }
    }
    let ball = w.add_body(Body::dynamic_sphere(0.045, 2.2, Vec3::new(-0.28, 0.02, 0.16), mat));
    w.bodies[ball].vel = Vec3::new(1.9, -0.05, 0.65);

    let start_top_z = top.iter().map(|&id| w.bodies[id].pos.z).sum::<f64>() / top.len() as f64;
    for _ in 0..3000 {
        w.step(DT);
    }
    let end_top_z = top.iter().map(|&id| w.bodies[id].pos.z).sum::<f64>() / top.len() as f64;
    assert!(end_top_z < start_top_z * 0.5, "tower did not collapse: {start_top_z} -> {end_top_z}");
    for (i, b) in w.bodies.iter().enumerate() {
        assert!(
            b.pos.x.is_finite() && b.pos.y.is_finite() && b.pos.z.is_finite(),
            "NaN body {i}"
        );
        assert!(b.pos.z > -0.05 && b.pos.len() < 10.0, "body {i} exploded: {:?}", b.pos);
    }
}

#[test]
fn cube_avalanche_64_stays_contained_and_stable() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = 16;
    let mat = Material {
        friction: 0.55,
        restitution: 0.12,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let wh = 0.015;
    let room = 0.24;
    for (half, pos) in [
        (Vec3::new(wh, room + wh, 0.08), Vec3::new(room + wh, 0.0, 0.08)),
        (Vec3::new(wh, room + wh, 0.08), Vec3::new(-(room + wh), 0.0, 0.08)),
        (Vec3::new(room + wh, wh, 0.08), Vec3::new(0.0, room + wh, 0.08)),
        (Vec3::new(room + wh, wh, 0.08), Vec3::new(0.0, -(room + wh), 0.08)),
    ] {
        w.add_body(Body::static_box(half, pos, Quat::IDENTITY, mat));
    }

    let h = 0.022;
    let spacing = 0.062;
    let mut idx = 0usize;
    for gz in 0..4 {
        for gy in 0..4 {
            for gx in 0..4 {
                let jitter_x = ((idx * 17) % 7) as f64 * 0.0025 - 0.0075;
                let jitter_y = ((idx * 29) % 7) as f64 * 0.0025 - 0.0075;
                let pos = Vec3::new(
                    (gx as f64 - 1.5) * spacing + jitter_x,
                    (gy as f64 - 1.5) * spacing + jitter_y,
                    0.09 + gz as f64 * 0.068,
                );
                let axis = Vec3::new((idx as f64 * 0.7).sin(), (idx as f64 * 1.1).cos(), 0.5);
                let q = Quat::from_axis_angle(axis, (idx as f64 * 0.55) % 1.2);
                w.add_body(Body::dynamic_box(Vec3::splat(h), 0.06, pos, q, mat));
                idx += 1;
            }
        }
    }

    for _ in 0..2500 {
        w.step(DT);
    }
    for (i, b) in w.bodies.iter().skip(5).enumerate() {
        assert!(b.pos.z.is_finite() && b.pos.z > -0.02, "cube {i} escaped floor: {:?}", b.pos);
        assert!(
            b.pos.x.abs() < room && b.pos.y.abs() < room,
            "cube {i} escaped tray: {:?}",
            b.pos
        );
    }
}

#[test]
fn domino_chain_topples_all_tiles() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let mat = Material {
        friction: 0.6,
        restitution: 0.08,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let half = Vec3::new(0.008, 0.032, 0.07);
    let count = 14;
    let spacing = 0.078;
    let mut tiles = Vec::new();
    for i in 0..count {
        let x = -0.42 + i as f64 * spacing;
        tiles.push(w.add_body(Body::dynamic_box(half, 0.1, Vec3::new(x, 0.0, half.z), Quat::IDENTITY, mat)));
    }
    let ball = w.add_body(Body::dynamic_sphere(0.03, 0.35, Vec3::new(-0.58, 0.0, 0.14), mat));
    w.bodies[ball].vel = Vec3::new(1.3, 0.0, 0.0);

    for _ in 0..3000 {
        w.step(DT);
    }
    let fallen = tiles
        .iter()
        .filter(|&&id| w.bodies[id].quat.rotate(Vec3::Z).z.abs() < 0.5)
        .count();
    assert_eq!(fallen, count, "only {fallen}/{count} dominos toppled");
}

#[test]
fn pendulum_cable_period_and_inextensibility() {
    // Small-angle pendulum period T = 2*pi*sqrt(L/g).
    let l = 0.5;
    let theta0: f64 = 0.15; // small angle (~8.6 deg)
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = 30;
    let anchor = w.add_body(Body::anchor(Vec3::new(0.0, 0.0, 1.0)));
    let bob = w.add_body(Body::dynamic_sphere(
        0.025,
        0.5,
        Vec3::new(l * theta0.sin(), 0.0, 1.0 - l * theta0.cos()),
        Material::default(),
    ));
    let cab = w.add_cable(Cable::inextensible(anchor, Vec3::ZERO, bob, Vec3::ZERO, l));

    let t_expected = 2.0 * core::f64::consts::PI * (l / G).sqrt();
    let half_period_steps = (0.5 * t_expected / DT).round() as usize;
    let mut max_stretch = 0.0_f64;
    for _ in 0..half_period_steps {
        w.step(DT);
        max_stretch = max_stretch.max((w.cables[cab].current_length - l).abs());
    }
    let x_half = w.bodies[bob].pos.x;
    let x_expected = -l * theta0.sin();
    assert!(
        (x_half - x_expected).abs() < 0.006,
        "pendulum half-period x={x_half:.4} vs {x_expected:.4}"
    );
    assert!(
        max_stretch < 0.001,
        "cable stretched too much: {:.3} mm",
        max_stretch * 1000.0
    );
}

#[test]
fn slack_cable_applies_zero_force() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let anchor = w.add_body(Body::anchor(Vec3::new(0.0, 0.0, 1.0)));
    let ball = w.add_body(Body::dynamic_sphere(
        0.02,
        0.2,
        Vec3::new(0.0, 0.0, 0.7), // 0.3 m below anchor, cable length = 0.8 m (slack!)
        Material::default(),
    ));
    let cab = w.add_cable(Cable::inextensible(anchor, Vec3::ZERO, ball, Vec3::ZERO, 0.8));

    let steps = 250; // 0.25 s: drops 0.306 m -> total 0.606 m < 0.8 m
    for _ in 0..steps {
        w.step(DT);
        assert_eq!(w.cables[cab].tension, 0.0, "slack cable pulled!");
    }
    let t = steps as f64 * DT;
    let z_expected = 0.7 - 0.5 * G * t * t;
    assert!(
        (w.bodies[ball].pos.z - z_expected).abs() < 0.002,
        "slack cable affected free fall"
    );
}

#[test]
fn elastic_line_equilibrium_and_damping() {
    // Mass hanging on tension-only spring-damper settles at z = anchor_z - (L + m*g/k).
    let l = 0.3;
    let k = 100.0;
    let c = 8.0;
    let m = 0.5;
    let anchor_z = 1.0;
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let anchor = w.add_body(Body::anchor(Vec3::new(0.0, 0.0, anchor_z)));
    let mass = w.add_body(Body::dynamic_sphere(
        0.025,
        m,
        Vec3::new(0.0, 0.0, anchor_z - l),
        Material::default(),
    ));
    let cab = w.add_cable(Cable::elastic(anchor, Vec3::ZERO, mass, Vec3::ZERO, l, k, c));

    for _ in 0..3000 {
        w.step(DT);
    }
    let z_expected = anchor_z - (l + m * G / k);
    assert!(
        (w.bodies[mass].pos.z - z_expected).abs() < 1e-3,
        "elastic equilibrium z={} vs {z_expected}",
        w.bodies[mass].pos.z
    );
    assert!(
        (w.cables[cab].tension - m * G).abs() < 0.05,
        "elastic tension {} vs {}",
        w.cables[cab].tension,
        m * G
    );
}

#[test]
fn hanging_rope_drapes_cleanly_over_box() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = 32;
    let mat = Material {
        friction: 0.55,
        restitution: 0.05,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    w.add_body(Body::static_box(
        Vec3::new(0.055, 0.09, 0.06),
        Vec3::new(-0.08, 0.0, 0.06),
        Quat::IDENTITY,
        mat,
    ));

    let anchor_pos = Vec3::new(0.0, 0.0, 0.42);
    let mut prev = w.add_body(Body::anchor(anchor_pos));
    let seg_len = 0.036;
    let mut cab_ids = Vec::new();
    let mut bead_ids = Vec::new();
    for i in 1..=14 {
        let b = w.add_body(Body::dynamic_sphere(
            0.012,
            0.05,
            anchor_pos + Vec3::new(-(i as f64) * seg_len, 0.0, 0.0),
            mat,
        ));
        w.bodies[b].linear_damping = 0.15;
        let mut cab = Cable::inextensible(prev, Vec3::ZERO, b, Vec3::ZERO, seg_len);
        cab.joint_damping = 0.8;
        cab_ids.push(w.add_cable(cab));
        bead_ids.push(b);
        prev = b;
    }

    for _ in 0..3000 {
        w.step(DT);
    }
    for &id in &cab_ids {
        let stretch_mm = (w.cables[id].current_length - seg_len).max(0.0) * 1000.0;
        assert!(stretch_mm < 2.0, "rope segment stretched {stretch_mm:.2} mm");
    }
    let max_speed = bead_ids
        .iter()
        .map(|&id| w.bodies[id].vel.len())
        .fold(0.0_f64, f64::max);
    assert!(
        max_speed < 0.05,
        "rope still swinging/oscillating after 3 s: max_speed={max_speed:.3} m/s"
    );
}

#[test]
fn soft_fingertip_pad_hertzian_indentation() {
    // Verify Hunt-Crossley nonlinear pad compresses realistically with load:
    // F = k * depth^1.5 => depth = (F / k)^(2/3).
    // With SoftPad::FINGERTIP (k = 86_000): 5 N -> ~1.5 mm, 0.5 N -> ~0.32 mm.
    let run_load = |force_n: f64| {
        let soft = Material {
            friction: 0.8,
            restitution: 0.0,
            priority: 2,
            soft_pad: Some(SoftPad::FINGERTIP),
            twist_friction: 0.0,
            rolling_friction: 0.0,
        };
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.add_body(Body::plane(Vec3::Z, 0.0, soft));
        let mass = force_n / G;
        let hz = 0.02;
        // Single sphere contact gives exact analytic Hertzian formula depth = (F / k)^(2/3).
        let b = w.add_body(Body::dynamic_sphere(hz, mass, Vec3::new(0.0, 0.0, hz), Material::default()));
        for _ in 0..2000 {
            w.step(DT);
        }
        hz - w.bodies[b].pos.z
    };

    let d_heavy = run_load(5.0);
    let d_light = run_load(0.5);
    let exp_heavy = (5.0_f64 / SoftPad::FINGERTIP.stiffness).powf(2.0 / 3.0);
    let exp_light = (0.5_f64 / SoftPad::FINGERTIP.stiffness).powf(2.0 / 3.0);

    assert!(
        (d_heavy - exp_heavy).abs() < 0.0002,
        "5 N sink {:.3} mm vs expected {:.3} mm",
        d_heavy * 1000.0,
        exp_heavy * 1000.0
    );
    assert!(
        (d_light - exp_light).abs() < 0.00015,
        "0.5 N sink {:.3} mm vs expected {:.3} mm",
        d_light * 1000.0,
        exp_light * 1000.0
    );
    // Nonlinearity: 10x force gives ~4.64x depth, NOT 10x!
    let ratio = d_heavy / d_light;
    assert!(ratio > 4.0 && ratio < 5.3, "unexpected load-depth ratio {ratio:.2}");
}

#[test]
fn cylinder_standing_on_plane_normal_force() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let mat = Material::default();
    let table = w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let mass = 0.7;
    let hh = 0.11;
    let cyl = w.add_body(Body::dynamic_cylinder(
        0.036,
        hh,
        mass,
        Vec3::new(0.0, 0.0, hh + 0.01),
        Quat::IDENTITY,
        mat,
    ));

    for _ in 0..2000 {
        w.step(DT);
    }
    let fn_n = w.contact_normal_force(table, cyl, DT);
    assert!((fn_n - mass * G).abs() < 0.01, "cylinder Fn={fn_n} vs {}", mass * G);
    assert!((w.bodies[cyl].pos.z - hh).abs() < 5e-4, "cyl z={}", w.bodies[cyl].pos.z);
    assert!(w.bodies[cyl].quat.rotate(Vec3::Z).z > 0.999, "standing cylinder tilted");
}

#[test]
fn cylinder_lying_rolls_without_slipping() {
    // Solid cylinder rolling without slipping: a = (2/3) * g * sin(theta), v = omega * r.
    let theta = 22.0_f64.to_radians();
    let r = 0.032;
    let mat = Material { friction: 0.8, restitution: 0.0, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let q = Quat::from_axis_angle(Vec3::Y, theta);
    let n = q.rotate(Vec3::Z);
    w.add_body(Body::plane(n, 0.0, mat));
    let q_lie = q.mul(Quat::from_axis_angle(Vec3::X, core::f64::consts::FRAC_PI_2));
    let start = n * r;
    let cyl = w.add_body(Body::dynamic_cylinder(r, 0.045, 0.3, start, q_lie, mat));

    let steps = 500;
    for _ in 0..steps {
        w.step(DT);
    }
    let t = steps as f64 * DT;
    let a_exp = (2.0 / 3.0) * G * theta.sin();
    let d_exp = 0.5 * a_exp * t * t;
    let d_act = (w.bodies[cyl].pos - start).dot(q.rotate(Vec3::X));
    assert!((d_act - d_exp).abs() < 0.008, "cyl roll dist {d_act:.4} vs {d_exp:.4}");
}

#[test]
fn capsule_drops_and_rests_flat() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let mat = Material::default();
    let table = w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let r = 0.014;
    let mass = 0.08;
    let cap = w.add_body(Body::dynamic_capsule(
        r,
        0.045,
        mass,
        Vec3::new(0.0, 0.0, 0.12),
        Quat::from_axis_angle(Vec3::Y, 1.1),
        mat,
    ));

    for _ in 0..2500 {
        w.step(DT);
    }
    assert!((w.bodies[cap].pos.z - r).abs() < 5e-4, "capsule z={}", w.bodies[cap].pos.z);
    let fn_n = w.contact_normal_force(table, cap, DT);
    assert!((fn_n - mass * G).abs() < 0.01, "capsule Fn={fn_n} vs {}", mass * G);
}

#[test]
fn ellipsoid_drops_and_settles_on_flat_axis() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let mat = Material::default();
    w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let radii = Vec3::new(0.04, 0.03, 0.02);
    let ell = w.add_body(Body::dynamic_ellipsoid(
        radii,
        0.15,
        Vec3::new(0.0, 0.0, 0.045),
        Quat::from_axis_angle(Vec3::Y, 0.45),
        mat,
    ));
    // Small rotational damping settles rocking (explicit rolling resistance comes next).
    w.bodies[ell].angular_damping = 1.5;
    for _ in 0..3000 {
        w.step(DT);
    }
    assert!((w.bodies[ell].pos.z - radii.z).abs() < 1e-3, "ellipsoid z={}", w.bodies[ell].pos.z);
}

#[test]
fn cylinder_box_gjk_collision() {
    // Tests GJK+EPA for a flat-ended cylinder resting on top of a static box.
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let mat = Material::default();
    let box_hz = 0.02;
    let slab = w.add_body(Body::static_box(
        Vec3::new(0.1, 0.1, box_hz),
        Vec3::new(0.0, 0.0, box_hz),
        Quat::IDENTITY,
        mat,
    ));
    let cyl_hh = 0.035;
    let mass = 0.2;
    let cyl = w.add_body(Body::dynamic_cylinder(
        0.03,
        cyl_hh,
        mass,
        Vec3::new(0.0, 0.0, 2.0 * box_hz + cyl_hh + 0.04),
        Quat::IDENTITY,
        mat,
    ));
    for _ in 0..2000 {
        w.step(DT);
    }
    let exp_z = 2.0 * box_hz + cyl_hh;
    assert!((w.bodies[cyl].pos.z - exp_z).abs() < 2e-3, "cyl on box z={} vs {exp_z}", w.bodies[cyl].pos.z);
    let fn_n = w.contact_normal_force(slab, cyl, DT);
    assert!((fn_n - mass * G).abs() < 0.05, "cyl on box Fn={fn_n} vs {}", mass * G);
}

#[test]
fn ellipsoid_capsule_gjk_conserves_momentum() {
    let mat = Material { friction: 0.3, restitution: 0.6, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
    let mut w = World::new(Vec3::ZERO);
    let a = w.add_body(Body::dynamic_ellipsoid(
        Vec3::new(0.04, 0.03, 0.025),
        0.4,
        Vec3::new(-0.18, 0.0, 0.0),
        Quat::from_axis_angle(Vec3::Z, 0.3),
        mat,
    ));
    let b = w.add_body(Body::dynamic_capsule(
        0.02,
        0.04,
        0.3,
        Vec3::new(0.18, 0.015, 0.0),
        Quat::from_axis_angle(Vec3::X, 0.8),
        mat,
    ));
    w.bodies[a].vel = Vec3::new(1.0, 0.0, 0.0);
    w.bodies[b].vel = Vec3::new(-0.5, 0.0, 0.0);

    let p0 = w.bodies[a].vel * w.bodies[a].mass() + w.bodies[b].vel * w.bodies[b].mass();
    for _ in 0..500 {
        w.step(DT);
    }
    let p1 = w.bodies[a].vel * w.bodies[a].mass() + w.bodies[b].vel * w.bodies[b].mass();
    assert!((p1 - p0).len() < 1e-8, "GJK momentum drift: {:?}", p1 - p0);
    assert!(w.bodies[a].vel.x < 0.5, "shapes passed through without colliding");
}

#[test]
fn rolling_friction_stops_sphere_at_expected_distance() {
    // Pure rolling ball deceleration: a_roll = -g * mu_r / r => stopping distance d = v0^2 / (2 * a).
    let r = 0.03;
    let mu_r = 0.0012; // metres (dimensionless mu_eff = mu_r / r = 0.04)
    let v0 = 0.9;
    let mat = Material {
        friction: 0.8,
        restitution: 0.0,
        priority: 2,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: mu_r,
    };
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let ball = w.add_body(Body::dynamic_sphere(r, 0.25, Vec3::new(0.0, 0.0, r), mat));
    w.bodies[ball].vel = Vec3::new(v0, 0.0, 0.0);
    w.bodies[ball].omega = Vec3::new(0.0, v0 / r, 0.0);

    for _ in 0..3600 {
        w.step(DT);
    }
    // Solid sphere effective rolling inertia is (7/5)*m => a = (5/7) * g * (mu_r / r).
    let a = (5.0 / 7.0) * G * (mu_r / r);
    let d_expected = v0 * v0 / (2.0 * a);
    let d_actual = w.bodies[ball].pos.x;
    assert!(w.bodies[ball].vel.len() < 0.01, "ball still rolling: {:?}", w.bodies[ball].vel);
    assert!(
        (d_actual - d_expected).abs() < 0.01,
        "rolling stop dist {d_actual:.4} vs expected {d_expected:.4}"
    );
}

#[test]
fn twist_friction_stops_spinning_sphere() {
    let mat = Material {
        friction: 0.6,
        restitution: 0.0,
        priority: 2,
        soft_pad: None,
        twist_friction: 0.003,
        rolling_friction: 0.0,
    };
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let ball = w.add_body(Body::dynamic_sphere(0.03, 0.25, Vec3::new(0.0, 0.0, 0.03), mat));
    w.bodies[ball].omega = Vec3::new(0.0, 0.0, 15.0);

    for _ in 0..2000 {
        w.step(DT);
    }
    assert!(
        w.bodies[ball].omega.z.abs() < 0.05,
        "spinning sphere did not stop: omega_z={}",
        w.bodies[ball].omega.z
    );
}

#[test]
fn hinge_door_hits_hard_stops_and_closes() {
    let mut w = World::new(Vec3::ZERO);
    w.solver_cfg.iterations = 32;
    let mat = Material::rigid(0.5, 0.0);
    let frame = w.add_body(Body::static_box(Vec3::new(0.02, 0.02, 0.1), Vec3::ZERO, Quat::IDENTITY, mat));
    let door = w.add_body(Body::dynamic_box(Vec3::new(0.1, 0.01, 0.1), 0.4, Vec3::new(0.12, 0.0, 0.0), Quat::IDENTITY, mat));
    let hi = 90.0_f64.to_radians();
    let mut j = Joint::hinge(&w.bodies, frame, door, Vec3::new(0.02, 0.0, 0.0), Vec3::Z, Some((0.0, hi)));
    j.damping = 0.05;
    let jid = w.add_joint(j);

    // Push open hard against 90° stop
    w.joints[jid].motor_effort = 0.4;
    for _ in 0..1500 {
        w.step(DT);
    }
    let open_deg = w.joints[jid].position.to_degrees();
    assert!(open_deg > 88.5 && open_deg < 90.5, "door open stop={open_deg:.2}°");

    // Push shut hard against 0° stop
    w.joints[jid].motor_effort = -0.4;
    for _ in 0..1500 {
        w.step(DT);
    }
    let closed_deg = w.joints[jid].position.to_degrees();
    assert!(closed_deg > -0.5 && closed_deg < 1.5, "door closed stop={closed_deg:.2}°");
}

#[test]
fn slide_drawer_stays_on_rail_and_stops() {
    let mut w = World::new(Vec3::ZERO);
    w.solver_cfg.iterations = 32;
    let mat = Material::rigid(0.5, 0.0);
    let frame = w.add_body(Body::static_box(Vec3::new(0.02, 0.1, 0.1), Vec3::ZERO, Quat::IDENTITY, mat));
    let drawer = w.add_body(Body::dynamic_box(Vec3::new(0.08, 0.08, 0.05), 0.5, Vec3::new(0.1, 0.0, 0.0), Quat::IDENTITY, mat));
    let mut j = Joint::slide(&w.bodies, frame, drawer, Vec3::new(0.1, 0.0, 0.0), Vec3::X, Some((0.0, 0.15)));
    j.damping = 4.0;
    let jid = w.add_joint(j);

    w.joints[jid].motor_effort = 3.0;
    for _ in 0..1500 {
        w.step(DT);
    }
    assert!((w.joints[jid].position - 0.15).abs() < 0.002, "drawer open pos={}", w.joints[jid].position);
    assert!(w.bodies[drawer].pos.y.abs() < 0.001 && w.bodies[drawer].pos.z.abs() < 0.001, "drawer drifted off rail");

    w.joints[jid].motor_effort = -3.0;
    for _ in 0..1500 {
        w.step(DT);
    }
    assert!(w.joints[jid].position.abs() < 0.002, "drawer closed pos={}", w.joints[jid].position);
}

#[test]
fn articulated_finger_stops_hold_firm_under_backwards_torque() {
    // 3-segment hand.toml finger pushed HARD backwards against its 0° end stops.
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = 48;
    let mat = Material::rigid(0.8, 0.0);
    let palm = w.add_body(Body::static_box(Vec3::new(0.0125, 0.02, 0.03), Vec3::new(0.0, 0.0, 0.2), Quat::IDENTITY, mat));
    let lens = [0.0463, 0.0313, 0.0206];
    let stops = [90.0_f64, 100.0, 80.0];
    let mut prev = palm;
    let mut z = 0.17;
    let mut jids = Vec::new();
    for i in 0..3 {
        let seg = w.add_body(Body::dynamic_capsule(0.006, lens[i] * 0.5 - 0.004, 0.01, Vec3::new(0.0, 0.0, z - lens[i] * 0.5), Quat::IDENTITY, mat));
        let mut j = Joint::hinge(&w.bodies, prev, seg, Vec3::new(0.0, 0.0, z), Vec3::new(0.0, -1.0, 0.0), Some((0.0, stops[i].to_radians())));
        j.damping = 0.005;
        j.motor_effort = -0.2; // try to bend backwards hard!
        jids.push(w.add_joint(j));
        prev = seg;
        z -= lens[i];
    }
    for _ in 0..1000 {
        w.step(DT);
    }
    let palm_pos = w.bodies[palm].pos;
    for (i, &jid) in jids.iter().enumerate() {
        let deg = w.joints[jid].position.to_degrees();
        let dist = (w.bodies[w.joints[jid].b].pos - palm_pos).len();
        assert!(dist < 0.15, "finger link {i} detached/exploded: dist={dist:.3} m");
        assert!(deg > -0.5 && deg < 1.0, "joint {i} bent past 0° stop: {deg:.3}°");
    }
}

#[test]
fn tendon_whiffletree_shares_pull_differentially() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = 40;
    let mat = Material::rigid(0.7, 0.0);
    let base = w.add_body(Body::static_box(
        Vec3::new(0.015, 0.065, 0.025),
        Vec3::new(-0.015, 0.0, 0.15),
        Quat::IDENTITY,
        mat,
    ));
    w.bodies[base].group = 2;
    w.bodies[base].mask = 1;

    let mut pairs = Vec::new();
    let mut jids = Vec::new();
    for fy in [-0.04_f64, 0.04_f64] {
        let seg = w.add_body(Body::dynamic_capsule(
            0.008,
            0.025,
            0.02,
            Vec3::new(0.0, fy, 0.095),
            Quat::IDENTITY,
            mat,
        ));
        w.bodies[seg].group = 2;
        w.bodies[seg].mask = 1;
        let mut j = Joint::hinge(
            &w.bodies,
            base,
            seg,
            Vec3::new(0.0, fy, 0.125),
            Vec3::new(0.0, -1.0, 0.0),
            Some((0.0, 90.0_f64.to_radians())),
        );
        j.stiffness = 0.01;
        j.damping = 0.02;
        let jid = w.add_joint(j);
        pairs.push((jid, 0.0025));
        jids.push(jid);
    }
    // Block stops finger 0 early; finger 1 is free to keep curling on the same tendon.
    w.add_body(Body::static_box(
        Vec3::new(0.01, 0.02, 0.04),
        Vec3::new(0.025, -0.04, 0.07),
        Quat::IDENTITY,
        mat,
    ));

    let mut tendon = sim_rs::Tendon::new(pairs, 4000.0, 20.0, 120.0, 0.03);
    let full = tendon.full_travel(&w.joints, 0.01);
    for step in 0..1500 {
        let t = step as f64 * DT;
        tendon.set_close((t / 0.6).min(0.8), full);
        for j in &mut w.joints {
            j.motor_effort = 0.0;
        }
        tendon.apply(&mut w.joints, DT);
        w.step(DT);
    }
    let q0 = w.joints[jids[0]].position.to_degrees();
    let q1 = w.joints[jids[1]].position.to_degrees();
    assert!(q1 > q0 + 30.0, "differential failed: q0={q0:.1}°, q1={q1:.1}°");
}

#[test]
fn robot_hand_tendons_lift_and_hold_can() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = 48;
    let glove = Material {
        friction: 0.95,
        restitution: 0.0,
        priority: 2,
        soft_pad: None,
        twist_friction: 0.003,
        rolling_friction: 0.0005,
    };
    let can_mat = Material {
        friction: 0.6,
        restitution: 0.0,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.001,
        rolling_friction: 0.0003,
    };
    w.add_body(Body::plane(Vec3::Z, 0.0, Material::rigid(0.6, 0.0)));
    let can_hh = 0.068;
    let can = w.add_body(Body::dynamic_cylinder(
        0.030,
        can_hh,
        0.20,
        Vec3::new(0.056, 0.0, can_hh),
        Quat::IDENTITY,
        can_mat,
    ));
    w.bodies[can].group = 1;
    w.bodies[can].mask = 1 | 2;

    let palm_z0 = 0.068;
    let palm = w.add_body(Body::static_box(
        Vec3::new(0.012, 0.048, 0.045),
        Vec3::new(-0.014, 0.0, palm_z0),
        Quat::IDENTITY,
        glove,
    ));
    w.bodies[palm].group = 2;
    w.bodies[palm].mask = 1;

    let qx = Quat::from_axis_angle(Vec3::Y, core::f64::consts::FRAC_PI_2);
    let mut base_pairs = Vec::new();
    let mut tip_pairs = Vec::new();
    for fz in [0.035, 0.057, 0.079, 0.101] {
        let mut prev = palm;
        let mut px = 0.0;
        for (i, (&l, &stop)) in [0.0463, 0.0313, 0.0206].iter().zip([90.0_f64, 100.0, 80.0].iter()).enumerate() {
            let seg = w.add_body(Body::dynamic_capsule(0.007, (l * 0.5 - 0.0042_f64).max(0.003), [0.016, 0.011, 0.008][i], Vec3::new(px + l * 0.5, 0.043, fz), qx, glove));
            w.bodies[seg].group = 2;
            w.bodies[seg].mask = 1;
            let mut j = Joint::hinge(&w.bodies, prev, seg, Vec3::new(px, 0.043, fz), -Vec3::Z, Some((0.0, stop.to_radians())));
            j.stiffness = [0.01, 0.015, 0.02][i];
            j.damping = 0.02;
            let jid = w.add_joint(j);
            if i == 0 { base_pairs.push((jid, 0.00225)); } else { tip_pairs.push((jid, if i == 1 { 0.00175 } else { 0.00125 })); }
            prev = seg;
            px += l;
        }
    }
    let mut thumb_pairs = Vec::new();
    let mut prev = palm;
    let mut px = 0.0;
    for (i, (&l, &lev)) in [0.038, 0.029, 0.022].iter().zip([0.009, 0.008, 0.006].iter()).enumerate() {
        let seg = w.add_body(Body::dynamic_capsule(0.008, (l * 0.5 - 0.005_f64).max(0.003), 0.018, Vec3::new(px + l * 0.5, -0.044, palm_z0), qx, glove));
        w.bodies[seg].group = 2;
        w.bodies[seg].mask = 1;
        let mut j = Joint::hinge(&w.bodies, prev, seg, Vec3::new(px, -0.044, palm_z0), Vec3::Z, Some((0.0, 90.0_f64.to_radians())));
        j.stiffness = if i == 0 { 0.012 } else { 0.015 };
        j.damping = 0.025;
        thumb_pairs.push((w.add_joint(j), lev));
        prev = seg;
        px += l;
    }

    let mut t_base = sim_rs::Tendon::new(base_pairs, 4000.0, 20.0, 600.0, 0.06);
    let mut t_tips = sim_rs::Tendon::new(tip_pairs, 4000.0, 20.0, 320.0, 0.06);
    let mut t_thumb = sim_rs::Tendon::new(thumb_pairs, 4000.0, 20.0, 120.0, 0.06);
    let (fb, ft, fth) = (t_base.full_travel(&w.joints, 0.01), t_tips.full_travel(&w.joints, 0.01), t_thumb.full_travel(&w.joints, 0.01));

    for step in 0..3200 {
        let t = step as f64 * DT;
        let close = (t / 0.7).min(1.0);
        t_base.set_close(close * 0.65, fb);
        t_tips.set_close(close * 0.65, ft);
        t_thumb.set_close(close * 0.55, fth);
        for j in &mut w.joints { j.motor_effort = 0.0; }
        t_base.apply(&mut w.joints, DT);
        t_tips.apply(&mut w.joints, DT);
        t_thumb.apply(&mut w.joints, DT);
        let lift_t = ((t - 1.0) / 1.2).clamp(0.0, 1.0);
        let s = lift_t * lift_t * lift_t * (10.0 + lift_t * (-15.0 + 6.0 * lift_t));
        let target_z = palm_z0 + 0.11 * s;
        w.bodies[palm].vel = Vec3::new(0.0, 0.0, (target_z - w.bodies[palm].pos.z) / DT);
        w.bodies[palm].pos.z = target_z;
        w.step(DT);
    }
    let lifted = w.bodies[can].pos.z - can_hh;
    assert!(lifted > 0.07, "can not lifted: rose {:.1} mm", lifted * 1000.0);
}

#[test]
fn double_pendulum_joints_stay_connected() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = 40;
    let pivot = Vec3::new(0.0, 0.0, 0.5);
    let base = w.add_body(Body::anchor(pivot));
    let l = 0.16;
    let qx = Quat::from_axis_angle(Vec3::Y, core::f64::consts::FRAC_PI_2);
    let a1 = w.add_body(Body::dynamic_capsule(0.012, l * 0.5, 0.4, pivot + Vec3::new(l * 0.5, 0.0, 0.0), qx, Material::default()));
    let a2 = w.add_body(Body::dynamic_capsule(0.012, l * 0.5, 0.3, pivot + Vec3::new(1.5 * l, 0.0, 0.0), qx, Material::default()));
    w.add_joint(Joint::hinge(&w.bodies, base, a1, pivot, Vec3::Y, None));
    w.add_joint(Joint::hinge(&w.bodies, a1, a2, pivot + Vec3::new(l, 0.0, 0.0), Vec3::Y, None));

    let mut max_gap = 0.0_f64;
    for _ in 0..4000 {
        w.step(DT);
        let p1 = w.bodies[a1].pos + w.bodies[a1].rot.mul_vec(Vec3::new(0.0, 0.0, l * 0.5));
        let p2 = w.bodies[a2].pos + w.bodies[a2].rot.mul_vec(Vec3::new(0.0, 0.0, -l * 0.5));
        max_gap = max_gap.max((p2 - p1).len());
    }
    assert!(max_gap < 0.004, "double pendulum separated: {:.2} mm", max_gap * 1000.0);
}

#[test]
fn toml_scene_door_and_drawer_runs_without_rust_hardcoding() {
    let spec = sim_rs::ModelSpec::load_from_toml(sim_rs::DEFAULT_DOOR_DRAWER_TOML)
        .expect("should load config/scenes/door_drawer.toml");
    let (mut w, inst) = spec.build_world().expect("should build scene world");
    let hinge = inst.joint("door_hinge").unwrap();
    let slide = inst.joint("drawer_slide").unwrap();
    for s in 0..3400 {
        let open = (s as f64 * DT) < 1.7;
        w.joints[hinge].motor_effort = if open { 0.18 } else { -0.18 };
        w.joints[slide].motor_effort = if open { 2.4 } else { -2.4 };
        w.step(DT);
    }
    assert!(w.joints[hinge].position.to_degrees().abs() < 2.0);
    assert!(w.joints[slide].position.abs() < 0.0025);
}

#[test]
fn api_turns_a_door_and_reads_it() {
    let spec = sim_rs::ModelSpec::load_from_toml(sim_rs::DEFAULT_DOOR_DRAWER_TOML).unwrap();
    let (mut w, inst) = spec.build_world().unwrap();
    let hinge = inst.joint("door_hinge").unwrap();
    w.set_joint_effort(hinge, 0.18);
    assert_eq!(w.joint_state(hinge).effort, 0.18);
    for _ in 0..1000 {
        w.step(DT);
    }
    assert!(w.joint_state(hinge).position.to_degrees() > 5.0);
}

#[test]
fn api_push_lasts_one_step_and_contacts_carry_the_weight() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let floor = w.add_body(Body::plane(Vec3::Z, 0.0, Material::rigid(0.6, 0.0)));
    let id = w.add_body(Body::dynamic_box(Vec3::splat(0.04), 0.5, Vec3::new(0.0, 0.0, 0.04), Quat::IDENTITY, Material::rigid(0.6, 0.0)));
    for _ in 0..1000 {
        w.step(DT);
    }
    let up: f64 = w.contacts_on(id, DT).map(|c| c.force().z).sum();
    assert!((up - 0.5 * G).abs() < 0.05, "the floor should carry the box: {up} N");
    assert!(w.contacts_on(id, DT).all(|c| c.other == floor));
    let down: f64 = w.contacts_on(floor, DT).map(|c| c.force().z).sum();
    assert!((up + down).abs() < 1e-9, "the two bodies push each other equally");

    w.push_body(id, Vec3::new(0.0, 0.0, 50.0), w.body_state(id).pos);
    w.step(DT);
    let after = w.body_state(id).vel.z;
    assert!((after - (50.0 / 0.5 - G) * DT).abs() < 1e-3, "one push: {after} m/s");
    w.step(DT);
    assert!(w.body_state(id).vel.z < after, "the push is gone after one step");
}

#[test]
fn round_things_lie_flat_on_each_other_and_on_a_round_table() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -9.81));
    let m = Material::default();
    w.add_body(Body::still(Shape::Cylinder { radius: 0.45, half_height: 0.01 }, Vec3::new(0.0, 0.0, -0.01), Quat::IDENTITY, m));
    let plate = |z: f64, x: f64| Body::dynamic_cylinder(0.12, 0.01, 0.45, Vec3::new(x, 0.0, z), Quat::IDENTITY, m);
    let (low, high) = (w.add_body(plate(0.01, 0.0)), w.add_body(plate(0.031, 0.05)));
    let book = w.add_body(Body::dynamic_box(Vec3::new(0.08, 0.05, 0.008), 0.5, Vec3::new(-0.25, 0.0, 0.009), Quat::IDENTITY, m));
    for _ in 0..1000 {
        w.step(0.001);
    }
    for (id, z) in [(low, 0.01), (high, 0.03), (book, 0.008)] {
        let is = w.body_state(id);
        assert!((is.pos.z - z).abs() < 5e-4 && is.vel.len() < 1e-3 && is.quat.w.abs() > 0.99999, "{id}: {:?} {:?}", is.pos, is.vel);
    }
}

#[test]
fn a_joint_counts_whole_turns() {
    let mut w = World::new(Vec3::ZERO);
    let m = Material::default();
    let a = w.add_body(Body::still(Shape::Box { half: Vec3::new(0.01, 0.01, 0.01) }, Vec3::ZERO, Quat::IDENTITY, m));
    let b = w.add_body(Body::dynamic_box(Vec3::new(0.05, 0.05, 0.05), 1.0, Vec3::new(0.0, 0.0, 0.2), Quat::IDENTITY, m));
    let id = w.add_joint(Joint::hinge(&w.bodies, a, b, Vec3::ZERO, Vec3::Z, None));
    w.bodies[b].omega = Vec3::Z * 5.0;
    for _ in 0..2000 {
        w.step(0.001);
    }
    assert!((w.joint_state(id).position - 10.0).abs() < 0.05, "{}", w.joint_state(id).position);
}

#[test]
fn a_round_thing_right_over_the_middle_of_a_round_table_stays_on_it() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let m = Material::default();
    w.add_body(Body::still(Shape::Cylinder { radius: 0.59, half_height: 0.0125 }, Vec3::new(0.0, 0.0, -0.0125), Quat::IDENTITY, m));
    let egg = w.add_body(Body::dynamic_ellipsoid(Vec3::new(0.022, 0.022, 0.029), 0.06, Vec3::new(0.0, 0.0, 0.029), Quat::IDENTITY, m));
    for _ in 0..500 {
        w.step(DT);
    }
    assert!((w.bodies[egg].pos.z - 0.029).abs() < 2e-3, "it is at {}", w.bodies[egg].pos.z);
}
