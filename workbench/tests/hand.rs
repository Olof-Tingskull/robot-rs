use workbench::{Body, Material, Quat, Vec3, World};

const DT: f64 = 0.001;
const G: f64 = 9.81;

#[test]
fn hand3_lifts_1kg_bottle_by_side() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = 56;
    w.add_body(Body::plane(Vec3::Z, 0.0, Material::rigid(0.6, 0.0)));
    let bottle_hh = 0.11;
    let bottle = w.add_body(Body::dynamic_cylinder(
        0.036,
        bottle_hh,
        1.0,
        Vec3::new(0.056, 0.0, bottle_hh),
        Quat::IDENTITY,
        Material {
            friction: 0.6,
            restitution: 0.0,
            priority: 1,
            soft_pad: None,
            twist_friction: 0.001,
            rolling_friction: 0.0003,
        },
    ));
    w.bodies[bottle].group = workbench::GROUP_WORLD;
    w.bodies[bottle].mask = 3;

    let hand_spec = workbench::ModelSpec::load_from_toml(workbench::DEFAULT_HAND_SIDE_TOML).unwrap();
    let wrist0 = Vec3::new(0.0, 0.0, 0.095);
    let mut hand = workbench::Hand::from_spec(&mut w, &hand_spec, wrist0, Quat::IDENTITY, 0.044).unwrap();

    for step in 0..3200 {
        let t = step as f64 * DT;
        let c = (t / 0.7).min(1.0);
        hand.apply_command(
            &mut w,
            workbench::HandCommand {
                close: [c * 0.78, c * 0.78, c * 0.65],
                thumb_root_rad: c * 0.25,
                ..Default::default()
            },
            DT,
        );
        let lift_t = ((t - 1.0) / 1.2).clamp(0.0, 1.0);
        let s = lift_t * lift_t * lift_t * (10.0 + lift_t * (-15.0 + 6.0 * lift_t));
        hand.move_wrist(&mut w, wrist0 + Vec3::new(0.0, 0.0, 0.10 * s), DT);
        w.step(DT);
    }

    let lifted = w.bodies[bottle].pos.z - bottle_hh;
    assert!(lifted > 0.07, "Hand 3 failed to lift 1 kg bottle: rose {:.1} mm", lifted * 1000.0);
    // Verify no finger flexion joint bent backwards past 0°.
    for &jid in hand.joints() {
        if hand.spread_joints.contains(&jid)
            || jid == hand.thumb_swing_joint
            || jid == hand.thumb_lift_joint
            || jid == hand.thumb_roll_joint
        {
            continue;
        }
        let deg = w.joints[jid].position.to_degrees();
        assert!(deg > -1.0, "Hand 3 flexion joint {jid} bent backwards: {deg:.2}°");
    }
}

#[test]
fn hand3_pinches_and_lifts_cuboid_box_straight() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = 48;
    w.add_body(Body::plane(Vec3::Z, 0.0, Material::rigid(0.6, 0.0)));
    let half = Vec3::new(0.026, 0.020, 0.060);
    let box_id = w.add_body(Body::dynamic_box(
        half,
        0.35,
        Vec3::new(0.052, 0.0, half.z),
        Quat::IDENTITY,
        Material::rigid(0.6, 0.0),
    ));
    w.bodies[box_id].group = workbench::GROUP_WORLD;
    w.bodies[box_id].mask = 3;

    let hand_spec = workbench::ModelSpec::load_from_toml(workbench::DEFAULT_HAND_SIDE_TOML).unwrap();
    let wrist0 = Vec3::new(0.0, 0.0, 0.065);
    let mut hand = workbench::Hand::from_spec(&mut w, &hand_spec, wrist0, Quat::IDENTITY, 0.032).unwrap();

    for step in 0..3000 {
        let t = step as f64 * DT;
        let c = (t / 0.65).min(1.0);
        hand.apply_command(
            &mut w,
            workbench::HandCommand {
                close: [c * 0.65, c * 0.55, c * 0.5],
                thumb_root_rad: c * 0.22,
                ..Default::default()
            },
            DT,
        );
        let lift_t = ((t - 0.9) / 1.1).clamp(0.0, 1.0);
        let s = lift_t * lift_t * lift_t * (10.0 + lift_t * (-15.0 + 6.0 * lift_t));
        hand.move_wrist(&mut w, wrist0 + Vec3::new(0.0, 0.0, 0.10 * s), DT);
        w.step(DT);
    }

    let lifted = w.bodies[box_id].pos.z - half.z;
    let tilt_deg = w.bodies[box_id].quat.rotate(Vec3::Z).z.clamp(-1.0, 1.0).acos().to_degrees();
    assert!(lifted > 0.075, "Hand 3 failed to lift box: rose {:.1} mm", lifted * 1000.0);
    assert!(tilt_deg < 10.0, "Box tilted too much in Hand 3: {tilt_deg:.1}°");
}

#[test]
fn loads_real_hand_and_things_toml_configs() {
    let spec = workbench::ModelSpec::load_from_toml(workbench::DEFAULT_HAND_TOML)
        .expect("should load config/hand3.toml");
    assert_eq!(spec.name, "hand3_real");
    assert_eq!(spec.bodies.len(), 22); // palm + 6 carriers + 12 finger slabs + 3 thumb slabs
    assert_eq!(spec.joints.len(), 21);
    assert_eq!(spec.tendons.len(), 3);
    assert_eq!(spec.servos.len(), 7);
    assert_eq!(spec.couplings.len(), 4);
    assert_eq!(spec.tendons[0].max_force, 600.0);
    assert_eq!(spec.tendons[1].max_force, 320.0);
    assert_eq!(spec.tendons[2].max_force, 120.0);

    let things = workbench::ThingSpec::load_from_toml(workbench::DEFAULT_THINGS_TOML)
        .expect("should load config/things.toml");
    assert!(things.len() >= 44, "expected >= 44 things, got {}", things.len());
    assert!(things.iter().any(|t| t.name == "wine bottle" && t.from_side));
    assert!(things.iter().any(|t| t.name == "salt shaker" && t.from_side));
}

#[test]
fn hand3_sensors_and_couplings_match_hand_xml() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = 48;
    let spec = workbench::ModelSpec::load_from_toml(workbench::DEFAULT_HAND_TOML).unwrap();
    let mut hand = workbench::Hand::from_spec(&mut w, &spec, Vec3::ZERO, Quat::IDENTITY, 0.035).unwrap();
    let cmd = workbench::HandCommand {
        close: [0.2, 0.2, 0.2],
        spread_rad: 0.15,
        thumb_swing_rad: 0.5,
        thumb_root_rad: 0.4,
    };
    for _ in 0..1000 {
        hand.apply_command(&mut w, cmd, DT);
        w.step(DT);
    }
    let s = hand.read_sensors(&w);
    assert_eq!(s.joint_pos.len(), 21);
    assert_eq!(s.joint_vel.len(), 21);
    assert!(
        (s.spread_angles_rad[0] - 0.15).abs() < 0.015,
        "index spread={}",
        s.spread_angles_rad[0]
    );
    assert!(
        (s.spread_angles_rad[1] - 0.05).abs() < 0.01,
        "middle spread={}",
        s.spread_angles_rad[1]
    );
    assert!(
        (s.spread_angles_rad[2] + 0.05).abs() < 0.01,
        "ring spread={}",
        s.spread_angles_rad[2]
    );
    assert!(
        (s.spread_angles_rad[3] + 0.15).abs() < 0.015,
        "little spread={}",
        s.spread_angles_rad[3]
    );
    assert!(
        (s.thumb_swing_rad - 0.5).abs() < 0.02,
        "thumb swing={}",
        s.thumb_swing_rad
    );
    let lift = w.joints[hand.thumb_lift_joint].position;
    let expected_roll = -2.2439585555555555 * lift + 0.7142741924200322 * lift * lift;
    assert!(
        (lift - 0.4).abs() < 0.02,
        "thumb lift={lift}"
    );
    assert!(
        (s.thumb_roll_rad - expected_roll).abs() < 0.005,
        "thumb roll={} vs expected {expected_roll}",
        s.thumb_roll_rad
    );
    assert!(
        s.joint_vel[18].abs() < 0.05,
        "thumb roll should be calm (no buzz): vel={}",
        s.joint_vel[18]
    );
}

#[test]
fn real_hand3_side_grasp_passes_strict_geometric_audit() {
    // Guards against "fake passes" where lift looks good while the back/fingernail
    // of the thumb presses the object or distal links pass through the palm.
    let spec = workbench::ModelSpec::load_from_toml(workbench::DEFAULT_HAND_TOML).unwrap();
    let q_side = Quat::from_axis_angle(Vec3::X, -core::f64::consts::FRAC_PI_2);

    for &(name, r, hh, m, bx, by, sw, li_o, li_c, cb, ct, cth) in &[
        ("can 350g", 0.030_f64, 0.080_f64, 0.35_f64, 0.0445_f64, -0.062_f64, 15.0_f64, 90.0_f64, 50.0_f64, 0.78_f64, 0.65_f64, 0.45_f64),
        ("bottle 1kg", 0.033, 0.110, 1.00, 0.0475, -0.065, 15.0, 90.0, 50.0, 0.85, 0.75, 0.50),
    ] {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.solver_cfg.iterations = 56;
        w.add_body(Body::plane(Vec3::Z, 0.0, Material::rigid(0.6, 0.0)));
        let obj = w.add_body(Body::dynamic_cylinder(
            r, hh, m, Vec3::new(bx, by, hh), Quat::IDENTITY,
            Material {
                friction: 0.6,
                restitution: 0.0,
                priority: 1,
                soft_pad: None,
                twist_friction: 0.001,
                rolling_friction: 0.0003,
            },
        ));
        w.bodies[obj].group = workbench::GROUP_WORLD;
        w.bodies[obj].mask = 3;

        let w_start = Vec3::new(-0.115, 0.0, 0.095);
        let w_grasp = Vec3::new(0.0, 0.0, 0.095);
        let mut hand = workbench::Hand::from_spec(&mut w, &spec, w_start, q_side, 0.0).unwrap();
        let mut audit = workbench::GraspAudit::new(&w, obj, 0.35, 1.1);

        for s in 0..3800 {
            let t = s as f64 * DT;
            let pre = (t / 0.35).min(1.0);
            let app_t = ((t - 0.35) / 0.7).clamp(0.0, 1.0);
            let app_e = app_t * app_t * app_t * (10.0 + app_t * (-15.0 + 6.0 * app_t));
            let c = ((t - 1.1) / 0.7).clamp(0.0, 1.0);
            let li_deg = li_o + c * (li_c - li_o);
            let lift_t = ((t - 2.0) / 1.1).clamp(0.0, 1.0);
            let lift_e = lift_t * lift_t * lift_t * (10.0 + lift_t * (-15.0 + 6.0 * lift_t));
            hand.apply_command(
                &mut w,
                workbench::HandCommand {
                    close: [c * cb, c * ct, c * cth],
                    spread_rad: 0.0,
                    thumb_swing_rad: pre * sw.to_radians(),
                    thumb_root_rad: pre * li_deg.to_radians(),
                },
                DT,
            );
            hand.move_wrist(&mut w, w_start + (w_grasp - w_start) * app_e + Vec3::new(0.0, 0.0, 0.095 * lift_e), DT);
            w.step(DT);
            if s % 40 == 0 {
                audit.sample(&w, &hand, obj, DT);
            }
        }
        let lifted_mm = (w.bodies[obj].pos.z - hh) * 1000.0;
        let tilt_deg = w.bodies[obj].quat.rotate(Vec3::Z).z.clamp(-1.0, 1.0).acos().to_degrees();
        let (ok, msg) = audit.evaluate(lifted_mm, tilt_deg, 75.0, 10.0, 15.0, 0.50);
        assert!(ok, "{name} failed strict GraspAudit: {msg}");
    }
}
