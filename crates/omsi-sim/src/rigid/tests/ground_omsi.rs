use super::walls::climb_in;
use super::*;
use crate::rigid::ground_omsi::face_normal;

fn plane(a: f64, b: f64) -> impl Fn(f64, f64, f64) -> GroundProbe {
    move |x, y, top| {
        let z = a * x + b * y;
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

/// The face's normal is the plane's, and a step's corner beside the point is not a slope:
/// the normal is read on the side that lies at the face's own height.
#[test]
fn the_face_normal_is_the_faces_own() {
    let g = plane(0.1, -0.2);
    let n = face_normal(&g, 3.0, 4.0, 0.1 * 3.0 - 0.2 * 4.0, 10.0);
    let want = Vec3::new(-0.1, 0.2, 1.0).normalize();
    assert!((n - want).length() < 1e-5, "{n:?} against {want:?}");
    // a 15 cm step 1 cm ahead of the point, and 1 cm behind it
    for (at, z) in [(0.01, 0.0), (-0.01, 0.15)] {
        let step = road(at, 0.15);
        let n = face_normal(&step, 0.0, 0.0, z, 10.0);
        assert!((n - Vec3::Z).length() < 1e-6, "step at {at}: {n:?}");
    }
}

/// OMSI 2's model splits the spring's force by the face's normal as Omsi.exe does: on a face
/// sloping along the bus the wheel's push along it is the force times the slope against the
/// body, `n · fwd / n · up`; on a flat face, however high, there is none.
#[test]
fn the_spring_is_split_by_the_faces_normal() {
    // the front axle on a 30 % face rising ahead, the rear on the flat
    let g = |_x: f64, y: f64, top: f64| {
        let z = if y > 2.0 { 0.3 * (y - 2.0) } else { 0.0 };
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
    };
    let mut rb = RigidBody::from_definition(&bus(), &[]);
    rb.place(DVec3::new(0.0, 0.0, 0.3), 0.0);
    run(&mut rb, 2.0, 0.0, 30_000.0, &g);
    rb.step(1.0 / 60.0, 0.0, &[30_000.0; 4], 0.0, &g);
    let (up, fwd) = (
        rb.orientation.mul_vec3(Vec3::Z),
        rb.orientation.mul_vec3(Vec3::Y),
    );
    let face = Vec3::new(0.0, -0.3, 1.0).normalize();
    for w in &rb.wheels {
        let fwd_h = Vec3::new(fwd.x, fwd.y, 0.0).normalize();
        let n = if w.attach.y > rb.cog.y { face } else { Vec3::Z };
        let want = w.load * (n - up * n.dot(up)).dot(fwd_h) / n.dot(up);
        assert!(
            (w.step_force - want).abs() < 0.02 * w.load,
            "wheel at {:?}: pushed {} N along, want {want}",
            w.attach,
            w.step_force
        );
    }
}

/// In OMSI 2's model whatever lies under the wheel up to 3 m is ground the spring stands on,
/// as in Omsi.exe: a 15 cm kerb the idle creep takes, and a 60 cm face across the road a
/// firm push drives onto, the spring at `achse_maxforce` and the body sinking into the rest
/// (realistic: `climbs_a_kerb_but_not_a_wall`). Only the side ray (`side_rays`) and the body's
/// collisions with solid objects stop a wheel.
#[test]
fn omsi_model_stands_on_what_lies_under_the_wheel() {
    let (rb, front) = climb_in(false, &road(6.0, 0.15), 1400.0, 15.0);
    assert!(
        front > 7.0,
        "idle creep stopped at the kerb: front axle at {front}"
    );
    assert!(
        rb.wheels.iter().any(|w| (w.ground_z - 0.15).abs() < 1e-3),
        "no wheel on the kerb"
    );
    // the 60 cm face: the front springs at their cap while the front axle alone is up on it
    let face = road(6.0, 0.6);
    let mut rb = RigidBody::from_definition(&bus(), &[]);
    rb.place(DVec3::ZERO, 0.0);
    run(&mut rb, 1.0, 0.0, 5000.0, &face);
    let mut capped = false;
    for _ in 0..12 * 60 {
        rb.step(1.0 / 60.0, 6000.0, &[0.0; 4], 0.0, &face);
        let front: Vec<_> = rb.wheels.iter().filter(|w| w.attach.y > rb.cog.y).collect();
        let rear_down = rb
            .wheels
            .iter()
            .any(|w| w.attach.y < rb.cog.y && w.ground_z < 0.3);
        if rear_down && front.iter().all(|w| (w.ground_z - 0.6).abs() < 1e-3) {
            capped |= front.iter().all(|w| w.load >= w.max_force * 0.999);
        }
    }
    let front = rb.origin().y + 3.238;
    assert!(
        front > 6.5,
        "front axle at {front}: stopped at a 60 cm face"
    );
    assert!(capped, "the front springs never at their cap on the face");
}

/// A vertical face along y at `x0` (world), facing the ray's start.
fn face_at(x0: f64) -> impl Fn(DVec3, DVec3) -> Option<(f64, Vec3)> {
    move |a: DVec3, b: DVec3| {
        let t = (x0 - a.x) / (b.x - a.x);
        (0.0..=1.0)
            .contains(&t)
            .then(|| (t, Vec3::new(-(b.x - a.x).signum() as f32, 0.0, 0.0)))
    }
}

/// A bus standing at a face along it, pushed sideways into it at 0.3 m/s: Omsi.exe's side ray
/// (`side_rays`) bounces it off a face on its right, turning its speed there round, and not
/// off one on its left (the face's normal, turned towards the wheel, passes the angle test
/// only towards the turning centre's side: driving straight, a face to the right of a wheel),
/// nor off one met at more than 0.26 rad.
#[test]
fn the_side_ray_bounces_a_bus_off_a_face_on_its_right() {
    let flat = road(1e9, 0.0);
    for (side, bounce) in [(1.0f64, true), (-1.0, false)] {
        let mut rb = RigidBody::from_definition(&bus(), &[]);
        rb.place(DVec3::ZERO, 0.0);
        run(&mut rb, 2.0, 0.0, 0.0, &flat);
        // the face across the right (left) tyres' tread
        let w = rb
            .wheels
            .iter()
            .find(|w| w.attach.x as f64 * side > 0.0)
            .unwrap();
        let x0 = side * (w.attach.x.abs() as f64 + 0.25 * w.lever.abs() as f64);
        let v = 0.3 * side as f32;
        rb.velocity.x = v;
        rb.holding = true;
        rb.side_rays(&face_at(x0));
        // (the tyres' grip takes a sideways push away within a frame anyway: the ray alone)
        if bounce {
            // (the impulse turns the speed round at the tyre's side, the bus as a whole
            // moving away from the face)
            assert!(
                rb.velocity.x < -0.05,
                "not bounced off the right: {}",
                rb.velocity.x
            );
            // (a bounce leaves the tyres sliding, 0x7e29e7)
            assert!(!rb.holding, "still holding after a bounce");
        } else {
            assert_eq!(rb.velocity.x, v, "bounced off the left");
            assert!(rb.holding, "the holding state changed without a bounce");
        }
    }
    // faces 12° and 20° off the bus's length, on the right: 0.26 rad × e^(−0.3 / 5) is 14°
    let mut rb = RigidBody::from_definition(&bus(), &[]);
    rb.place(DVec3::ZERO, 0.0);
    run(&mut rb, 2.0, 0.0, 0.0, &flat);
    rb.velocity.x = 0.3;
    for (deg, bounce) in [(12.0f32, true), (20.0, false)] {
        let mut rb = rb.clone();
        let n = Vec3::new(-deg.to_radians().cos(), deg.to_radians().sin(), 0.0);
        let skew = |a: DVec3, b: DVec3| (b.x > a.x).then_some((0.5, n));
        rb.side_rays(&skew);
        assert_eq!(
            rb.velocity.x != 0.3,
            bounce,
            "a face {deg}° off: {}",
            rb.velocity.x
        );
    }
}

/// While OMSI 2's model holds the body standing as a whole (`stand`, Omsi.exe's state 2 of
/// `+0x1d8`), the side ray bounces nothing (0x7e29b9); once it no longer stands, it does.
#[test]
fn the_side_ray_bounces_nothing_while_the_body_stands() {
    let flat = road(1e9, 0.0);
    let mut rb = RigidBody::from_definition(&bus(), &[]);
    rb.place(DVec3::ZERO, 0.0);
    run(&mut rb, 2.0, 0.0, 0.0, &flat);
    let w = rb.wheels.iter().find(|w| w.attach.x > 0.0).unwrap();
    let x0 = w.attach.x.abs() as f64 + 0.25 * w.lever.abs() as f64;
    for (stood, bounce) in [(true, false), (false, true)] {
        let mut rb = rb.clone();
        rb.velocity.x = 0.3;
        rb.stood = stood;
        rb.side_rays(&face_at(x0));
        assert_eq!(
            rb.velocity.x != 0.3,
            bounce,
            "standing {stood}: {}",
            rb.velocity.x
        );
    }
}

/// Omsi.exe's bounce acts at `achse_maxwidth` / 2 on the right whichever wheel's ray met the
/// face (0x7e2722 - 0x7e275b, used unchanged by the impulse at 0x7e29d8): a left wheel's
/// bounce (turning left, where a face on its left passes the angle test) turns the bus as one
/// at the right-hand side would.
#[test]
fn a_bounce_acts_at_the_right_hand_side() {
    let flat = road(1e9, 0.0);
    let mut rb = RigidBody::from_definition(&bus(), &[]);
    rb.place(DVec3::ZERO, 0.0);
    run(&mut rb, 2.0, 0.0, 0.0, &flat);
    rb.steer_axles(-0.2);
    assert!(rb.kappa < 0.0);
    rb.velocity.x = -0.3;
    let left = rb
        .wheels
        .iter()
        .find(|w| w.attach.x < 0.0 && w.attach.y > rb.cog.y)
        .unwrap()
        .clone();
    let x0 = -(left.attach.x.abs() as f64 + 0.25 * left.lever.abs() as f64);
    // only the front left tyre's ray meets the face
    let y_front = left.attach.y;
    let rot = rb.orientation;
    let (pos, cog) = (rb.position, rb.cog);
    let faces = move |a: DVec3, b: DVec3| {
        let at = rot.inverse().mul_vec3((a - pos).as_vec3()) + cog;
        if (at.y - y_front).abs() > 0.01 || b.x >= a.x {
            return None;
        }
        let t = (x0 - a.x) / (b.x - a.x);
        (0.0..=1.0).contains(&t).then_some((t, Vec3::X))
    };
    let mut want = rb.clone();
    rb.side_rays(&faces);
    assert!(rb.velocity.x > -0.3, "no bounce");
    // the same impulse at the right-hand point
    let outer = left.attach.x.abs() + left.lever.abs();
    let r = rot.mul_vec3(Vec3::new(outer, left.attach.y, 0.0) - cog);
    let v = want.velocity + rot.mul_vec3(want.omega).cross(r);
    let j = 2.0 * -v.dot(Vec3::X) / want.inv_mass_at(r, Vec3::X);
    want.apply_impulse(r, Vec3::X * j);
    assert!(
        (rb.omega - want.omega).length() < 1e-6,
        "{:?} against {:?}",
        rb.omega,
        want.omega
    );
}
