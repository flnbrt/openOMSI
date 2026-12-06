//! An axle that says where its springs and dampers sit (`track.rs`).

use super::super::track;
use super::*;
use omsi_vehicle::vehicle::Suspension;

/// The test bus (tyres 2.08 m apart, Omsi.exe's arm 1.2 m) with `[suspension]` lines for its
/// front and rear axle (none: no block).
fn bus_with(front: &[&str], rear: &[&str]) -> Vehicle {
    let mut v = bus();
    for (axle, lines) in [(0, front), (1, rear)] {
        if !lines.is_empty() {
            let mut l = vec![format!("axle {axle}")];
            l.extend(lines.iter().map(|s| s.to_string()));
            v.suspensions.push(Suspension::parse(
                &l.iter().map(|s| s.as_str()).collect::<Vec<_>>(),
            ));
        }
    }
    v
}

/// A body of `v` settled on a flat road, realistic (its road a little uneven).
fn settled(v: &Vehicle) -> RigidBody {
    let mut rb = RigidBody::from_definition(v, &[]);
    rb.realistic = true;
    rb.place(DVec3::ZERO, 0.0);
    run(&mut rb, 3.0, 0.0, 0.0, &road(1e9, 0.0));
    rb
}

/// The struts of `rb` as a beam with the body rolled by `roll` rad and turning about its length
/// at `rate` rad/s, on `ground`: each axle's roll moment on the body (N m, from where the tyres
/// stand) and the wheels' forces.
fn moments(
    rb: &mut RigidBody,
    roll: f32,
    rate: f32,
    ground: &dyn Fn(f64, f64, f64) -> GroundProbe,
) -> ([f32; 2], Vec<f32>) {
    let rot = rb.orientation * Quat::from_rotation_y(roll);
    let body = track::Body {
        rot,
        up: rot.mul_vec3(Vec3::Z),
        position: rb.position,
        cog: rb.cog,
        velocity: Vec3::ZERO,
        omega: rot.mul_vec3(Vec3::new(0.0, rate, 0.0)),
    };
    let beams = track::beams(
        &mut rb.wheels,
        &rb.wheel_axle,
        true,
        &body,
        1.0 / 240.0,
        ground,
    );
    let n: Vec<f32> = beams.iter().map(|b| b.map_or(f32::NAN, |b| b.2)).collect();
    let mut m = [0.0f32; 2];
    for (i, w) in rb.wheels.iter().enumerate() {
        m[rb.wheel_axle[i]] += w.attach.x * n[i];
    }
    (m, n)
}

/// The springs roll the body as a pair of their rate at their own spacing (Fancher et al.
/// 1986 p. 59): 2 k (s / 2)^2. Without `spring_track` the pair keeps Omsi.exe's roll
/// stiffness, 2 k x_tyre x_max. Heave is the same either way.
#[test]
fn a_beam_rolls_the_body_on_its_springs_where_they_sit() {
    let roll = 0.005;
    let mut rb = settled(&bus_with(
        &["spring_track 1.31", "damper_track 1.14"],
        &["damper_track 1.94"],
    ));
    let ground = road(1e9, 0.0);
    // (against the level body's own moment: the road's unevenness differs a little between
    // the sides)
    let (m0, level) = moments(&mut rb, 0.0, 0.0, &ground);
    let (m1, rolled) = moments(&mut rb, roll, 0.0, &ground);
    let m = [m1[0] - m0[0], m1[1] - m0[1]];
    let k = |i: usize| rb.wheels[i].spring * rb.wheels[i].spring_factor;
    let x_tyre = rb.wheels[0].attach.x.abs();
    let x_max = (rb.wheels[0].attach.x + rb.wheels[0].lever).abs();
    let front = 2.0 * k(0) * (1.31f32 / 2.0).powi(2) * roll;
    let rear = 2.0 * k(2) * x_tyre * x_max * roll;
    assert!(
        (m[0].abs() / front - 1.0).abs() < 0.01,
        "front {} against {front}",
        m[0]
    );
    assert!(
        (m[1].abs() / rear - 1.0).abs() < 0.01,
        "rear {} against {rear}",
        m[1]
    );
    // (the same roll at the host's arm: about 2.9 times the front's)
    assert!(front * 2.5 < 2.0 * k(0) * x_tyre * x_max * roll);
    let (sum_level, sum_rolled) = (level.iter().sum::<f32>(), rolled.iter().sum::<f32>());
    assert!(
        (sum_rolled / sum_level - 1.0).abs() < 1e-3,
        "heave: {sum_rolled} against {sum_level}"
    );
}

/// The dampers damp the body's roll at their own spacing, 2 c (d / 2)^2; without
/// `damper_track`, at Omsi.exe's arm.
#[test]
fn a_beam_damps_the_roll_where_its_dampers_sit() {
    let rate = 0.2;
    let mut rb = settled(&bus_with(&["damper_track 1.14"], &["spring_track 1.52"]));
    let (m0, _) = moments(&mut rb, 0.0, 0.0, &road(1e9, 0.0));
    let (m, _) = moments(&mut rb, 0.0, rate, &road(1e9, 0.0));
    let c = |i: usize| rb.wheels[i].damper;
    let x_max = (rb.wheels[2].attach.x + rb.wheels[2].lever).abs();
    let front = 2.0 * c(0) * (1.14f32 / 2.0).powi(2) * rate;
    let rear = 2.0 * c(2) * x_max * x_max * rate;
    let (df, dr) = ((m[0] - m0[0]).abs(), (m[1] - m0[1]).abs());
    assert!(
        (df / front - 1.0).abs() < 0.01,
        "front {df} against {front}"
    );
    assert!((dr / rear - 1.0).abs() < 0.01, "rear {dr} against {rear}");
}

/// A wheel whose road falls away slowly carries less and less and then nothing: the beam
/// turns about the other tyre, and the axle's roll moment on the body has no step on the way.
/// So too with the body rolling: the dampers balance the beam with the springs, and no tyre
/// pulls on the road.
#[test]
fn a_wheel_lifts_off_the_beam_without_a_step() {
    for rate in [0.0, 0.2, -0.2] {
        let mut rb = settled(&bus_with(&["spring_track 1.31", "damper_track 1.14"], &[]));
        let (mut last, mut steps, mut most) = (None::<f32>, 0.0f32, 0.0f32);
        let (mut left, mut lifted, mut pulled) = (f32::NAN, false, 0.0f32);
        for i in 0..=600 {
            let drop = i as f64 * 0.0005;
            // the road under the front axle's left tyre falls by `drop`
            let ground = move |x: f64, y: f64, _top: f64| GroundProbe {
                below: Some(if x < 0.0 && y > 0.0 { -drop } else { 0.0 }),
                above: None,
            };
            let (m, n) = moments(&mut rb, 0.0, rate, &ground);
            if let Some(l) = last {
                steps = steps.max((m[0] - l).abs());
            }
            most = most.max(m[0].abs());
            last = Some(m[0]);
            lifted |= n[0] == 0.0 && n[1] > 0.0;
            pulled = pulled.min(n[0]).min(n[1]);
            left = n[0];
        }
        assert!(
            lifted && left == 0.0,
            "the left tyre lifts ({rate}): {left}"
        );
        assert!(pulled >= 0.0, "a tyre pulls ({rate}): {pulled}");
        assert!(
            steps < 0.01 * most,
            "a step of {steps} N m in {most} ({rate})"
        );
    }
}

/// A `[suspension]` block that does not place the springs keeps every strut Omsi.exe's: in
/// either model the body runs over a kerb exactly as without the block. The tracks work in
/// both.
#[test]
fn without_tracks_nothing_changes() {
    let over_a_kerb = |v: &Vehicle, realistic: bool| {
        let mut rb = RigidBody::from_definition(v, &[]);
        rb.realistic = realistic;
        rb.place(DVec3::ZERO, 0.0);
        // a kerb under the right wheels only
        let (kerb, flat) = (road(6.0, 0.08), road(1e9, 0.0));
        let g = move |x: f64, y: f64, top: f64| {
            if x > 0.0 {
                kerb(x, y, top)
            } else {
                flat(x, y, top)
            }
        };
        run(&mut rb, 1.0, 0.0, 0.0, &g);
        run(&mut rb, 4.0, 6000.0, 0.0, &g);
        (rb.position, rb.orientation, rb.velocity, rb.omega)
    };
    let plain = bus();
    let coil = bus_with(&["type coil"], &["type coil"]);
    let tracks = bus_with(
        &["spring_track 1.31", "damper_track 1.14"],
        &["spring_track 1.52"],
    );
    for realistic in [false, true] {
        assert_eq!(
            over_a_kerb(&plain, realistic),
            over_a_kerb(&coil, realistic)
        );
        assert_ne!(
            over_a_kerb(&plain, realistic),
            over_a_kerb(&tracks, realistic),
            "the tracks work (realistic: {realistic})"
        );
    }
}

/// The body stands where it stood: the beam changes roll, not the ride height or the pitch
/// (the road's unevenness, a little different under the two sides, may bank it a little).
#[test]
fn a_beam_keeps_the_ride_height() {
    let plain = settled(&bus());
    let tracks = settled(&bus_with(
        &["spring_track 1.31", "damper_track 1.14"],
        &["spring_track 1.52", "damper_track 1.94"],
    ));
    let (a, b) = (plain.heading_pitch_bank(), tracks.heading_pitch_bank());
    let dz = (plain.position.z - tracks.position.z).abs();
    assert!(dz < 2e-4, "ride height {dz}");
    assert!((a.1 - b.1).abs() < 5e-3, "pitch {} against {}", a.1, b.1);
}
