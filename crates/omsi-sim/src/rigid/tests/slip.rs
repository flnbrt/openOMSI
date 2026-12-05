use super::*;
use crate::rigid::slip::{SLIP_STIFFNESS, V_REF, peak_slip, slip_curve};

/// A truck tyre's pull rises with its slip at 13.8 x its load per unit slip on a dry road,
/// peaks near 15 % of slip and keeps 0.6 of the peak sliding (0.4 on ice), the slope falling
/// with the grip so that the peak stays where it is.
#[test]
fn the_tyres_pull_peaks_near_fifteen_percent_of_slip() {
    for (mu, slide) in [(0.85, 0.6), (0.1, 0.4)] {
        let s_p = peak_slip(mu);
        assert!((0.13..0.17).contains(&s_p), "mu {mu}: peak at {s_p}");
        assert!((slip_curve(s_p, mu).0 - 1.0).abs() < 1e-4);
        assert!(slip_curve(0.5 * s_p, mu).0 < 1.0 && slip_curve(2.0 * s_p, mu).0 < 1.0);
        // the slope at no slip, in newtons per unit slip per newton of load
        let slope = slip_curve(1e-4, mu).0 / 1e-4 * mu;
        let want = SLIP_STIFFNESS * mu / 0.85;
        assert!(
            (slope - want).abs() < 0.01 * want,
            "mu {mu}: {slope} against {want}"
        );
        let locked = slip_curve(-1.0, mu).0;
        assert!((locked + slide).abs() < 0.02, "mu {mu}: sliding {locked}");
    }
}

/// The driven wheels' rim and the bus's speed: (rim - v) of each driven wheel, after `secs`
/// of `torque` from rest (or from `v0`) on a road of grip `mu`.
fn drive(realistic: bool, mu: f32, v0: f32, torque: f32, secs: f32) -> (RigidBody, Vec<f32>) {
    let mut rb = RigidBody::from_definition(&bus(), &[]);
    rb.realistic = realistic;
    rb.place(DVec3::ZERO, 0.0);
    let g = road(1e9, 0.0);
    run(&mut rb, 1.0, 0.0, 5000.0, &g);
    rb.friction = mu;
    rb.velocity = rb.orientation.mul_vec3(Vec3::Y) * v0;
    for w in rb.wheels.iter_mut() {
        w.spin = v0 / w.radius;
    }
    run(&mut rb, secs, torque, 0.0, &g);
    let v = rb.forward_speed();
    let rims = rb
        .wheels
        .iter()
        .filter(|w| w.driven)
        .map(|w| w.spin * w.radius - v)
        .collect();
    (rb, rims)
}

/// The driving torque that asks `share` of the driven tyres' grip at rest.
fn share_of_grip(share: f32, mu: f32) -> f32 {
    let rb = RigidBody::from_definition(&bus(), &[]);
    rb.wheels
        .iter()
        .filter(|w| w.driven)
        .map(|w| share * mu * w.rest_load * w.radius)
        .sum()
}

/// A driven wheel turns a little faster than the road at every pull, as a tyre does - the slip
/// a traction control watches - and spins only when it is asked more than the road gives. In
/// OMSI 2's model it turns with the road until then (a substep behind it).
#[test]
fn a_driven_wheel_slips_a_little_before_it_spins() {
    let torque = share_of_grip(0.5, 0.85);
    let (rb, rims) = drive(true, 0.85, 10.0, torque, 2.0);
    let v = rb.forward_speed();
    for rim in &rims {
        let s = rim / v;
        assert!(s > 0.005 && s < peak_slip(0.85), "slip {s} at {v} m/s");
    }
    let (rb, rims) = drive(false, 0.85, 10.0, torque, 2.0);
    let v = rb.forward_speed();
    assert!(rims.iter().all(|r| r.abs() < 0.002 * v), "OMSI 2: {rims:?}");
}

/// From a standstill on ice: asked 70 % of what the ice gives, the driven wheels creep (their
/// rim a little faster than the bus, within the curve's rise) and the bus pulls away about as
/// in OMSI 2's model, where they pass all of the drive (a little less: the slip they creep at
/// takes the wheels' inertia); asked half as much again as the ice gives, they spin and the
/// bus gets the sliding tyres' pull, less than the grip.
#[test]
fn a_bus_pulls_away_on_ice_with_its_wheels_creeping() {
    let mu = 0.1;
    let (rb, rims) = drive(true, mu, 0.0, share_of_grip(0.7, mu), 2.0);
    let v = rb.forward_speed();
    let (omsi, _) = drive(false, mu, 0.0, share_of_grip(0.7, mu), 2.0);
    let want = omsi.forward_speed();
    eprintln!("creeping: {v} m/s (OMSI 2 {want}), rims {rims:?}");
    assert!(v > 0.9 * want && v < 1.01 * want, "{v} against {want}");
    assert!(
        rims.iter()
            .all(|r| *r > 0.0 && *r < peak_slip(mu) * V_REF.max(v)),
        "{rims:?}"
    );
    let (rb, rims) = drive(true, mu, 0.0, share_of_grip(1.5, mu), 2.0);
    let v = rb.forward_speed();
    let driven: f32 = rb
        .wheels
        .iter()
        .filter(|w| w.driven)
        .map(|w| mu * w.rest_load)
        .sum();
    let grip = driven / rb.mass * 2.0;
    eprintln!("spinning: {v} m/s (the full grip {grip}), rims {rims:?}");
    assert!(rims.iter().all(|r| *r > 1.0), "{rims:?}");
    assert!(v < 0.95 * grip && v > 0.3 * grip, "{v} against {grip}");
}

/// A braked wheel turns a little slower than the road - the slip an ABS watches - and locks
/// when the brake is more than the road takes; a locked tyre slides with less than its grip
/// and pulls across only against its sliding, so a bus with locked wheels does not steer.
#[test]
fn a_braked_wheel_slips_before_it_locks_and_a_locked_one_slides_on() {
    let roll = |brake: f32, steer: f32| {
        let mut rb = RigidBody::from_definition(&bus(), &[]);
        rb.realistic = true;
        rb.place(DVec3::ZERO, 0.0);
        let g = road(1e9, 0.0);
        run(&mut rb, 1.0, 0.0, 0.0, &g);
        rb.velocity = rb.orientation.mul_vec3(Vec3::Y) * 15.0;
        for w in rb.wheels.iter_mut() {
            w.spin = 15.0 / w.radius;
        }
        let (h0, _, _) = rb.heading_pitch_bank();
        for _ in 0..30 {
            rb.step(1.0 / 60.0, 0.0, &[brake; 4], steer, &g);
        }
        let v = rb.forward_speed();
        let slips: Vec<f32> = rb
            .wheels
            .iter()
            .map(|w| (w.spin * w.radius - v) / v)
            .collect();
        // (the turn in degrees, either way)
        let turned = (rb.heading_pitch_bank().0 - h0 + 540.0).rem_euclid(360.0) - 180.0;
        (slips, turned)
    };
    let (slips, _) = roll(8_000.0, 0.0);
    assert!(
        slips.iter().all(|s| *s < -0.002 && *s > -peak_slip(0.85)),
        "{slips:?}"
    );
    let (slips, turned) = roll(80_000.0, 20.0);
    assert!(slips.iter().all(|s| *s < -0.99), "locked: {slips:?}");
    let (_, rolling) = roll(0.0, 20.0);
    eprintln!("heading change in half a second: locked {turned}, rolling {rolling}");
    assert!(
        turned.abs() < 0.2 * rolling.abs(),
        "{turned} against {rolling}"
    );
}

/// A pusher's driven rear axle (a coupled part) turns on the same curve as the bus's own
/// wheels: it creeps at a pull the ice gives and spins, passing less than the grip, beyond.
#[test]
fn a_pushers_driven_rear_axle_slips_on_the_same_curve() {
    let push = |share: f32| {
        let mut def = bus();
        def.axles.iter_mut().for_each(|a| a.driven = false);
        let rear = CoupledPart {
            point: Vec3::new(0.0, -4.456, 0.503),
            dir: Vec3::Y,
            mass: 0.0,
            driven_wheels: 2,
            radius: 0.47,
            driven_load: 70_000.0,
            brake: 0.0,
            load: 70_000.0,
            joint_load: 0.0,
            spin: 0.0,
            slipping: false,
            inertia_inv: DEFAULT_INERTIA_INV,
            slip: Slip::default(),
        };
        let g = road(1e9, 0.0);
        let mut rb = RigidBody::from_definition(&def, &[]);
        rb.realistic = true;
        rb.coupled = vec![rear];
        rb.place(DVec3::ZERO, 0.0);
        run(&mut rb, 1.0, 0.0, 5000.0, &g);
        rb.friction = 0.1;
        // (the driving torque that asks `share` of the 0.1 x 35 kN each tyre carries)
        run(&mut rb, 2.0, share * 0.1 * 70_000.0 * 0.47, 0.0, &g);
        let part = rb.coupled[0];
        (part, rb.forward_speed())
    };
    let (part, v) = push(0.7);
    let rim = part.spin * part.radius - v;
    assert!(
        rim > 0.0 && rim < peak_slip(0.1) * V_REF.max(v),
        "{part:?} at {v}"
    );
    assert!(!part.slipping);
    let (part, v) = push(1.5);
    assert!(
        part.slipping && part.spin * part.radius > v + 1.0,
        "{part:?} at {v}"
    );
}
