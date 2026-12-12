//! OMSI 2's model: the ground a wheel stands on as Omsi.exe reads it.
//!
//! Omsi.exe asks the ground at one point a wheel, on the model's origin plane under it: the
//! highest face up to 3 m over that point (0x7e496a, the query at 0x7aec3c), its height and its
//! normal. The spring stands on the height. The normal splits the spring's force: the part
//! along the body's up axis lifts the body, the rest pushes it along and across, by the force
//! times the face's slope against the body - Omsi.exe stores the two parts per wheel where
//! the face's up component is above 0 (0x7e4c9e - 0x7e4d5b) and adds them to the body's forces
//! along and across at its next step, at the centre of gravity, with no moment (0x7e2b5e -
//! 0x7e2b9b; here in the same substep: Omsi.exe steps once a frame, and its frame's delay
//! would serve nothing at four substeps a frame). A flat face, however high over the road
//! beside it, pushes nothing; a sloped one (a kerb's chamfer, a ramp, the side of a speed
//! cushion) pushes the body down its slope. There is no envelope,
//! no step the tyre climbs and no limit to how high the ground may lie. Omsi.exe stops a wheel
//! at a spline's or an object's face only with a second, sideways ray (0x7e26f8,
//! `side_rays` below); a face met across the wheel's path is driven onto. The body's
//! collision with objects stays as it is.

use super::*;

/// The normal of the face at (x, y), whose height there is `z`, where the ground does not
/// give its faces' own (`Ground::face_normal`; a test's ground): from the ground a few
/// millimetres either side, along x and along y, each time on the side that lies nearer the
/// face's own height - the same face, not the one beyond an edge it lies at (a step's corner
/// read from both sides would be a slope as steep as the step over two centimetres).
pub(super) fn face_normal(
    probe: &dyn Fn(f64, f64, f64) -> GroundProbe,
    x: f64,
    y: f64,
    z: f64,
    top: f64,
) -> Vec3 {
    const D: f64 = 0.02;
    let at = |dx: f64, dy: f64| probe(x + dx, y + dy, top).below;
    let grade = |a: Option<f64>, b: Option<f64>| match (a, b) {
        (Some(a), Some(b)) if (a - z).abs() <= (b - z).abs() => (a - z) / D,
        (_, Some(b)) => (z - b) / D,
        (Some(a), None) => (a - z) / D,
        (None, None) => 0.0,
    };
    let gx = grade(at(D, 0.0), at(-D, 0.0));
    let gy = grade(at(0.0, D), at(0.0, -D));
    Vec3::new(-gx as f32, -gy as f32, 1.0).normalize()
}

/// Omsi.exe's strut for one wheel (see `RigidBody::step_slice`): returns the tyre's force,
/// its static part and the strut's force.
#[allow(clippy::too_many_arguments)]
pub(super) fn omsi_strut(
    w: &mut RigidWheel,
    r: f32,
    hub0: DVec3,
    position: DVec3,
    cog: Vec3,
    body_cog: Vec3,
    rot: Quat,
    up: Vec3,
    velocity: Vec3,
    omega_world: Vec3,
    h: f32,
    probe: &dyn Fn(f64, f64, f64) -> GroundProbe,
    omsi_ground: Option<Option<&dyn Ground>>,
) -> (f32, f32, f32, Vec3) {
    // Omsi.exe's suspension (0x7e47aa..0x7e4de8): the body hangs straight on
    // the ground point under each wheel. The spring pushes by how far the
    // ground lies over the wheel's unloaded place, times `Axle_Springfactor`
    // and `achse_feder`; below it the wheel is in the air, pushes nothing and
    // the tyres stop holding (0x7e4b13). Pressed, the damper takes
    // `achse_daempfer` times the body's upward speed where the strut acts
    // (the roll rate at `achse_maxwidth` / 2, 0x7e4899), and the whole never
    // passes `achse_maxforce` (0x7e4b71) - there is no wheel of its own mass,
    // no tyre and no bump stop between the road and the body. (Those, with a
    // tyre envelope smoothing the road, had the bus float over what it drove
    // on: "like a boat on the sea".)
    let k = w.spring * w.spring_factor.max(0.0);
    // (the realistic model: no higher than `CLIMB` radii over the hub, where the tyre's
    // envelope meets what is higher as a face; nothing under it, Omsi.exe's ground query
    // looks from 3 m over the model origin's plane, 0x7a0985 - a wheel that sank through a
    // face at a joint of two surfaces, or into a bridge deck, found nothing within reach,
    // the spring let go and the bus fell through the world. OMSI 2's model takes Omsi.exe's
    // 3 m at once, see the module's notes.)
    // The spring's point is where Omsi.exe puts it (0x7e47aa): on the model's
    // origin plane (z = 0) under the wheel, and its height over the ground is
    // measured straight up. Measured from the hub less the `.bus` file's tyre
    // radius instead, a mod whose tyre mesh is larger than that radius stood
    // with its wheels drawn sunk a few centimetres into the road.
    let plane0 = position
        + rot
            .mul_vec3(Vec3::new(w.attach.x, w.attach.y, 0.0) - cog)
            .as_dvec3();
    let reach = plane0.z + 3.0;
    let top = if omsi_ground.is_some() {
        reach
    } else {
        hub0.z + (CLIMB * r) as f64
    };
    let under = probe(plane0.x, plane0.y, top)
        .below
        .or_else(|| probe(plane0.x, plane0.y, reach).below);
    // (and the face's normal, which splits the spring's force: see `face_normal`)
    let normal = match (under, omsi_ground) {
        (Some(g), Some(ground)) => ground
            .and_then(|ground| ground.face_normal(plane0.x, plane0.y, g))
            .unwrap_or_else(|| face_normal(probe, plane0.x, plane0.y, g, top)),
        _ => Vec3::Z,
    };
    // (the road's own unevenness lifts the ground under the tyre; the ground itself stays
    // what it is for everything that asks where it lies)
    let t = under.map(|g| (g - plane0.z) as f32 + w.rough);
    if let Some(g) = under {
        w.ground_z = g;
        w.ground_seen = true;
    }
    let r_out = rot.mul_vec3(w.attach - body_cog + Vec3::new(w.lever, 0.0, 0.0));
    let v_up = (velocity + omega_world.cross(r_out)).dot(up);
    let mut n = 0.0f32;
    if let Some(t) = t {
        // (a coil strut is this and nothing else: `Strut::spring` is `k * t` for it)
        if w.strut.kind == omsi_vehicle::vehicle::SuspensionKind::Air && k > 1.0 {
            w.strut
                .level(k, t, w.rest_load / k, h, w.rest_load.max(1.0));
        }
        let spring = w.strut.spring(k, t);
        if spring >= 0.0 {
            n = (spring - w.strut.damping(w.damper, v_up)).min(w.max_force);
        }
    }
    let travel = t.unwrap_or(-DROOP);
    let full = if k > 1.0 { w.max_force / k } else { BUMP };
    w.compression_rate = if w.touch.is_some() {
        (travel.clamp(-DROOP, full) - w.compression) / h
    } else {
        0.0
    };
    w.compression = travel.clamp(-DROOP, full);
    w.touch = t;
    let on = t.is_some_and(|t| k * t >= 0.0);
    w.on_ground = on;
    w.load = n.max(0.0);
    (
        if on { n.max(0.0) } else { 0.0 },
        if on { n.max(0.0) } else { 0.0 },
        n,
        normal,
    )
}

/// Omsi.exe's split of a wheel's spring force `tyre_static` by the normal of the face it
/// stands on (0x7e4c9e - 0x7e4d5b): the part not along the body's `up` axis, added at the
/// centre of gravity with no moment (0x7e2b5e - 0x7e2b9b); none where the face does not face up.
pub(super) fn omsi_split(face: Vec3, up: Vec3, tyre_static: f32) -> Vec3 {
    let along_up = face.dot(up);
    if along_up > 0.0 {
        (face - up * along_up) * (tyre_static / along_up)
    } else {
        Vec3::ZERO
    }
}

impl RigidBody {
    /// Omsi.exe's side ray of each wheel (0x7e25a4 - 0x7e29ff): from the tyre's inner face
    /// outwards over its width, 5 cm over the model's origin plane and as far over it as the
    /// spring is pressed, at the axle (0x7e2600 - 0x7e26f8). Where it meets a steep face of a
    /// spline or a surface object that the body's speed there (taken at `achse_maxwidth` / 2 on
    /// the right, for either wheel, 0x7e2705 - 0x7e27bc) closes on, and whose normal lies
    /// within 0.26 × e^(−speed / 5) rad of the wheel's sideways direction (towards the turning
    /// centre's side: `kappa` and `rot_pnt_long`; 14.9° standing, 5.5° at 18 km/h, 0x7e27bf -
    /// 0x7e2906), the body bounces off it: an impulse that turns that speed along the normal
    /// round (twice it, 0x7e29c2 - 0x7e29e0, the impulse at 0x7b02d4). Ray 0x7aeb68 turns the
    /// face's normal towards the wheel (0x7aec0a - 0x7aec27), so driving straight only a face
    /// to the right of a wheel passes the test - a stop's kerb.
    pub(super) fn side_rays(&mut self, faces: &dyn Fn(DVec3, DVec3) -> Option<(f64, Vec3)>) {
        let rot = self.orientation;
        let inv = rot.inverse();
        for i in 0..self.wheels.len() {
            let w = &self.wheels[i];
            let side = w.attach.x.signum();
            let width = 2.0 * w.lever.abs();
            if w.attach.x == 0.0 || width <= 0.0 {
                continue;
            }
            // (the tyre's inner face: `attach` lies between `achse_minwidth` / 2 and
            // `achse_maxwidth` / 2, `lever` out to the latter)
            let inner = w.attach.x - w.lever;
            let origin = Vec3::new(inner, w.attach.y, 0.05 + w.compression.max(0.0));
            let a = self.position + rot.mul_vec3(origin - self.cog).as_dvec3();
            let b = a + rot.mul_vec3(Vec3::X * side * width).as_dvec3();
            let Some((_, n)) = faces(a, b) else { continue };
            let outer = w.attach.x.abs() + w.lever.abs();
            let r = rot.mul_vec3(Vec3::new(outer, w.attach.y, 0.0) - self.cog);
            let v = self.velocity + rot.mul_vec3(self.omega).cross(r);
            let closing = -v.dot(n);
            let u = if self.kappa == 0.0 {
                -Vec3::X
            } else {
                Vec3::new(-1.0 / self.kappa, w.attach.y - self.rot_pnt_long, 0.0).normalize()
            };
            let angle = inv.mul_vec3(n).dot(u).clamp(-1.0, 1.0).acos();
            // (not while the body stands, held as a whole: Omsi.exe's state 2, 0x7e29b9)
            if closing > 0.0 && angle < 0.26 * (-v.length() / 5.0).exp() && !self.stood {
                let j = 2.0 * closing / self.inv_mass_at(r, n);
                self.apply_impulse(r, n * j);
                // (and the tyres slide until they hold again, 0x7e29e7: the bounce's
                // sideways kick is not taken straight back by the holding state)
                self.holding = false;
            }
        }
    }
}
