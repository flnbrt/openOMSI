use super::*;

/// A road that banks by `rate` (rad per metre along it) from y = 0 to 20 m, level before.
fn twisting(rate: f64) -> impl Fn(f64, f64, f64) -> GroundProbe {
    move |x, y, top| {
        let z = x * rate * y.clamp(0.0, 20.0);
        if z <= top {
            GroundProbe {
                below: Some(z),
                above: None,
            }
        } else {
            GroundProbe {
                below: None,
                above: Some(z),
            }
        }
    }
}

/// A plateau 5 cm high and 3 m long under the right-hand wheels from y = 0 (ramps of half a
/// metre), the left-hand ones on the level: a kerb under one side.
fn kerb_right(x: f64, y: f64, top: f64) -> GroundProbe {
    let z = if x > 0.0 {
        0.05 * ((y / 0.5).clamp(0.0, 1.0) - ((y - 3.5) / 0.5).clamp(0.0, 1.0))
    } else {
        0.0
    };
    if z <= top {
        GroundProbe {
            below: Some(z),
            above: None,
        }
    } else {
        GroundProbe {
            below: None,
            above: Some(z),
        }
    }
}

/// What the realistic model damps is the body rocking on its springs, not the body turning
/// with the road: on a level road its sway rate is its roll and pitch rate, on a road that
/// banks under it (a kerb under one side, a twisting road) the turning it follows is no sway.
#[test]
fn the_sway_damped_is_the_bodys_rocking_on_its_springs_not_the_roads_tilt() {
    let mut rb = RigidBody::from_definition(&bus(), &[]);
    rb.realistic = true;
    rb.place(DVec3::ZERO, 0.0);
    let g = road(1e9, 0.0);
    run(&mut rb, 3.0, 0.0, 0.0, &g);
    rb.omega.x += 0.01;
    rb.omega.y += 0.02;
    let before = rb.road_tilt.expect("four wheels down").0;
    rb.step(1.0 / 60.0, 0.0, &[0.0; 4], 0.0, &g);
    let sway = rb.sway_since(before, rb.road_tilt.unwrap().0, 1.0 / 60.0);
    assert!(
        (sway.x - rb.omega.x).abs() < 0.1 * rb.omega.x.abs(),
        "{sway:?} {:?}",
        rb.omega
    );
    assert!(
        (sway.y - rb.omega.y).abs() < 0.1 * rb.omega.y.abs(),
        "{sway:?} {:?}",
        rb.omega
    );

    let mut rb = RigidBody::from_definition(&bus(), &[]);
    rb.realistic = true;
    rb.place(DVec3::new(0.0, -20.0, 0.0), 0.0);
    let g = twisting(0.002);
    run(&mut rb, 3.0, 0.0, 0.0, &g);
    rb.velocity = rb.orientation.mul_vec3(Vec3::Y) * 5.0;
    for w in rb.wheels.iter_mut() {
        w.spin = 5.0 / w.radius;
    }
    // into the twist (the bus spans 6 m of it), half way through
    while rb.position.y < 12.0 {
        rb.step(1.0 / 60.0, 0.0, &[0.0; 4], 0.0, &g);
    }
    let before = rb.road_tilt.expect("four wheels down").0;
    rb.step(1.0 / 60.0, 0.0, &[0.0; 4], 0.0, &g);
    let sway = rb.sway_since(before, rb.road_tilt.unwrap().0, 1.0 / 60.0);
    assert!(
        rb.omega.y.abs() > 0.005,
        "it banks with the road: {:?}",
        rb.omega
    );
    assert!(
        sway.y.abs() < 0.2 * rb.omega.y.abs(),
        "{sway:?} {:?}",
        rb.omega
    );
}

/// The realistic model's bus settles from a jolt as OMSI 2's does: the same damping a
/// second, as a damper against the wheels instead of on the body's turning.
#[test]
fn a_rocking_body_settles_as_in_omsi_2() {
    let settle = |realistic: bool| {
        let mut rb = RigidBody::from_definition(&bus(), &[]);
        rb.realistic = realistic;
        rb.place(DVec3::ZERO, 0.0);
        let g = road(1e9, 0.0);
        run(&mut rb, 3.0, 0.0, 0.0, &g);
        let (_, _, level) = rb.heading_pitch_bank();
        rb.omega.y += 0.05;
        let mut peaks = Vec::new();
        let mut last = 0.0f32;
        let mut rising = true;
        for _ in 0..360 {
            rb.step(1.0 / 60.0, 0.0, &[0.0; 4], 0.0, &g);
            let b = (rb.heading_pitch_bank().2 - level).abs();
            if rising && b < last {
                peaks.push(last);
            }
            rising = b >= last;
            last = b;
        }
        peaks
    };
    let (real, omsi) = (settle(true), settle(false));
    eprintln!("peaks realistic {real:?}\n      OMSI 2    {omsi:?}");
    assert!(real.len() >= 2 && omsi.len() >= 2);
    // the second swing against the first: what a swing takes away
    let (dr, d_o) = (real[1] / real[0], omsi[1] / omsi[0]);
    assert!((dr - d_o).abs() < 0.15, "realistic {dr}, OMSI 2 {d_o}");
}

/// A wheel that lifts or comes down moves the plane fitted through the wheels standing (the
/// road under a bus on a twisting road is no plane) without the road turning: for that
/// substep the body is damped against the world, not jolted by the jump.
#[test]
fn a_wheel_that_lifts_turns_no_road_under_the_body() {
    let mut rb = RigidBody::from_definition(&bus(), &[]);
    rb.realistic = true;
    rb.place(DVec3::new(0.0, 10.0, 0.0), 0.0);
    let g = twisting(0.002);
    run(&mut rb, 3.0, 0.0, 0.0, &g);
    let h = 1.0 / 240.0;
    let omega = |rb: &RigidBody| Vec2::new(rb.omega.x, rb.omega.y);
    let (four, _) = rb.road_tilt().expect("four wheels down");
    rb.wheels[0].on_ground = false;
    let (three, _) = rb.road_tilt().expect("three wheels down");
    let jump = rb.sway_since(four, three, h) - omega(&rb);
    eprintln!("plane {four:?} -> {three:?}: {jump:?} rad/s");
    assert!(jump.length() > 0.1, "the plane moves: {jump:?}");
    assert_eq!(rb.sway_rate(h), omega(&rb), "a wheel lifts");
    assert_eq!(
        rb.sway_rate(h),
        rb.sway_since(three, three, h),
        "it stays up"
    );
    rb.wheels[0].on_ground = true;
    assert_eq!(rb.sway_rate(h), omega(&rb), "it comes down");
}

/// The right-hand wheels climb a kerb and come down from it at 30 km/h: the body swings after
/// it less in the realistic model than in OMSI 2's, whose damping on the body's turning
/// against the world held it back from the kerb's tilt as it began, and it swung after it.
#[test]
fn the_body_swings_less_after_a_kerb_under_one_side() {
    let swing_after = |realistic: bool| {
        let mut rb = RigidBody::from_definition(&bus(), &[]);
        rb.realistic = realistic;
        rb.place(DVec3::new(0.0, -25.0, 0.0), 0.0);
        let g = kerb_right;
        run(&mut rb, 3.0, 0.0, 0.0, &g);
        let v = 30.0 / 3.6;
        rb.velocity = rb.orientation.mul_vec3(Vec3::Y) * v;
        for w in rb.wheels.iter_mut() {
            w.spin = v / w.radius;
        }
        let mut level = 0.0;
        for _ in 0..60 {
            rb.step(1.0 / 60.0, 0.0, &[0.0; 4], 0.0, &g);
            level += rb.heading_pitch_bank().2 / 60.0;
        }
        let rear = rb
            .wheels
            .iter()
            .map(|w| w.attach.y - rb.cog.y)
            .fold(f32::MAX, f32::min) as f64;
        // until the rear axle is off it, then from half a second to four seconds later
        while rb.position.y + rear < 4.0 {
            rb.step(1.0 / 60.0, 0.0, &[0.0; 4], 0.0, &g);
        }
        run(&mut rb, 0.5, 0.0, 0.0, &g);
        let mut swing = 0.0f32;
        for _ in 0..210 {
            rb.step(1.0 / 60.0, 0.0, &[0.0; 4], 0.0, &g);
            swing = swing.max((rb.heading_pitch_bank().2 - level).abs());
        }
        swing
    };
    let (real, omsi) = (swing_after(true), swing_after(false));
    eprintln!("swing after the kerb: realistic {real} deg, OMSI 2 {omsi} deg");
    // (a fifth less; damped against the world it swung a tenth more than OMSI 2's)
    assert!(
        real < 0.85 * omsi,
        "realistic {real} deg, OMSI 2 {omsi} deg"
    );
}

/// A vehicle whose file says its own dampers are all it has (`[body_damping_off]`) rocks in
/// the realistic model as its struts alone damp it: each swing after a jolt is what the
/// strut theory gives for `achse_daempfer` (the roll damping c x^2 against the springs'
/// k x_travel x_force, Omsi.exe's arms, and the body's roll inertia). Without the keyword
/// the body takes OMSI 2's damping besides, as before.
#[test]
fn a_body_with_its_own_dampers_only_rocks_as_they_damp_it() {
    let swings = |own: bool| {
        let mut rb = RigidBody::from_definition(&bus(), &[]);
        rb.realistic = true;
        rb.own_damping = own;
        rb.place(DVec3::ZERO, 0.0);
        let g = road(1e9, 0.0);
        run(&mut rb, 3.0, 0.0, 0.0, &g);
        let (_, _, level) = rb.heading_pitch_bank();
        rb.omega.y += 0.05;
        let (mut peaks, mut last, mut rising) = (Vec::new(), 0.0f32, true);
        for _ in 0..600 {
            rb.step(1.0 / 60.0, 0.0, &[0.0; 4], 0.0, &g);
            let b = (rb.heading_pitch_bank().2 - level).abs();
            if rising && b < last {
                peaks.push(last);
            }
            rising = b >= last;
            last = b;
        }
        (rb, peaks)
    };
    let (rb, own) = swings(true);
    let arm = |w: &RigidWheel| w.attach.x + w.lever - rb.cog.x;
    let k: f32 = rb
        .wheels
        .iter()
        .map(|w| w.spring * (w.attach.x - rb.cog.x) * arm(w))
        .sum();
    let c: f32 = rb.wheels.iter().map(|w| w.damper * arm(w).powi(2)).sum();
    let zeta = c / (2.0 * (k * rb.inertia.y).sqrt());
    // what a half swing keeps of the one before
    let theory = (-std::f32::consts::PI * zeta / (1.0 - zeta * zeta).sqrt()).exp();
    assert!(own.len() >= 6, "{own:?}");
    let kept = (own[5] / own[0]).powf(1.0 / 5.0);
    eprintln!("own dampers: zeta {zeta}, a swing keeps {kept} (theory {theory}) {own:?}");
    assert!((kept - theory).abs() < 0.03, "{kept} against {theory}");
    let (_, with) = swings(false);
    assert!(with[1] / with[0] < 0.5 * theory, "{with:?}");
}

/// In OMSI 2's model `[body_damping_off]` changes nothing: Omsi.exe damps every body alike.
#[test]
fn body_damping_off_leaves_omsi_2s_model_as_it_is() {
    let rock = |own: bool| {
        let mut rb = RigidBody::from_definition(&bus(), &[]);
        rb.realistic = false;
        rb.own_damping = own;
        rb.place(DVec3::ZERO, 0.0);
        let g = road(1e9, 0.0);
        run(&mut rb, 1.0, 0.0, 0.0, &g);
        rb.omega.y += 0.05;
        run(&mut rb, 3.0, 0.0, 0.0, &g);
        (rb.position, rb.orientation, rb.omega)
    };
    assert_eq!(rock(true), rock(false));
}
