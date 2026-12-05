use super::*;

/// Drives `climb` along y at `v` m/s over the ground `g(y)` (substeps of 1/120 s) from `y0`
/// for `metres`; gives (y, ground, what the strut stands on) at each substep.
fn ride(v: f64, y0: f64, metres: f64, g: impl Fn(f64) -> f64) -> Vec<(f64, f64, f64)> {
    let h = 1.0 / 120.0;
    let mut c = Climb::default();
    let mut out = Vec::new();
    let mut y = y0;
    while y < y0 + metres {
        out.push((y, g(y), c.ground(g(y), 0.0, y, 0.5, h as f32)));
        y += v * h;
    }
    out
}

/// A wheel of 0.5 m rolls up a 15 cm kerb along its centre's arc about the edge: the strut's
/// ground reaches the top about sqrt(2 r H - H^2) = 0.36 m after the centre passed the edge,
/// rising as steeply as the arc does; down again it is taken at once.
#[test]
fn a_wheel_rolls_up_a_kerb_along_its_arc_and_drops_off_at_once() {
    for v in [1.39, 8.0] {
        let up = ride(v, -1.0, 2.0, |y| if y >= 0.0 { 0.15 } else { 0.0 });
        let top = up.iter().find(|s| s.2 > 0.149).map(|s| s.0).unwrap();
        assert!((0.3..0.42).contains(&top), "{v} m/s: on top at {top} m");
        // never above the ground, never steeper than the arc at the edge (h / sqrt(2 r h - h^2))
        for w in up.windows(2) {
            assert!(w[1].2 <= w[1].1 + 1e-9);
            let rise = (w[1].2 - w[0].2) / (w[1].0 - w[0].0);
            assert!(rise < 0.357 / 0.35 * 1.05, "{rise} at {}", w[1].0);
        }
        let down = ride(v, -1.0, 2.0, |y| if y >= 0.0 { 0.0 } else { 0.15 });
        assert!(down.iter().all(|s| s.2 == s.1), "{v} m/s: dropped late");
    }
}

/// On a grade the strut stands on the road as Omsi.exe's does: a ramp from a level road (10 %
/// and 25 %, as steep as a depot's) is followed, the wheel's centre turning onto it within a
/// few centimetres; after a metre on it the strut's ground is the road's to the millimetre.
#[test]
fn a_ramp_is_followed_not_climbed() {
    for grade in [0.10, 0.25] {
        for v in [1.39, 15.0] {
            let s = ride(v, -1.0, 6.0, |y| grade * y.max(0.0));
            let lag = s.iter().map(|s| s.1 - s.2).fold(0.0, f64::max);
            let late = s
                .iter()
                .filter(|s| s.0 > 1.0)
                .map(|s| (s.1 - s.2).abs())
                .fold(0.0, f64::max);
            eprintln!(
                "{grade} at {v} m/s: largest lag {:.2} mm, after a metre {late:e} m",
                lag * 1e3
            );
            assert!(late < 1e-3, "{grade} at {v}: {late}");
            assert!(lag < 0.01, "{grade} at {v}: {lag}");
        }
    }
}

/// A bus driving onto a 15 cm step at walking pace: in OMSI 2's model the springs take the step
/// in one substep and the body is struck; in the realistic model the wheels roll up it and the
/// body rises with far less of a blow.
#[test]
fn a_bus_rolls_onto_a_kerb_instead_of_being_struck_by_it() {
    let jolt = |realistic: bool| {
        let mut rb = RigidBody::from_definition(&bus(), &[]);
        rb.realistic = realistic;
        rb.place(DVec3::new(0.0, -8.0, 0.0), 0.0);
        let g = road(0.0, 0.15);
        run(&mut rb, 1.0, 0.0, 5000.0, &g);
        let fwd = rb.orientation.mul_vec3(Vec3::Y);
        let mut peak = 0.0f32;
        for _ in 0..(12.0 * 60.0) as usize {
            // (held at walking pace, as a driver creeps onto a kerb)
            rb.velocity = fwd * 1.39 + Vec3::Z * rb.velocity.z;
            for w in rb.wheels.iter_mut() {
                w.spin = 1.39 / w.radius;
            }
            let vz = rb.velocity.z;
            rb.step(1.0 / 60.0, 0.0, &[0.0; 4], 0.0, &g);
            peak = peak.max(((rb.velocity.z - vz) * 60.0).abs());
        }
        assert!(rb.origin().y > 6.0, "stuck at {}", rb.origin().y);
        peak
    };
    let (omsi, real) = (jolt(false), jolt(true));
    eprintln!("the body's largest vertical acceleration: OMSI 2 {omsi} m/s², realistic {real}");
    assert!(real < 0.5 * omsi, "{real} against {omsi}");
}
