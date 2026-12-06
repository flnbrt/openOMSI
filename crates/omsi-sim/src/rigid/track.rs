//! Where an axle's springs and dampers sit across (`[suspension]` `spring_track`, `damper_track`).
//!
//! Omsi.exe measures a strut's travel where the tyres stand, (`achse_maxwidth` +
//! `achse_minwidth`) / 4 from the middle (0x7e47b3), reads its damper's speed at
//! `achse_maxwidth` / 2 (0x7e4899) and turns the body with its force there too (0x7e4bad).
//! The body so rolls on a spring pair as stiff as 2 k x_tyre x_max and is roll-damped by
//! 2 c x_max^2. A bus's springs and dampers sit elsewhere: the bellows of a rigid axle well
//! inside its tyres (ZF's RL 75 A front axle about 1.31 m apart against a tyre track of about
//! 2.1 m, its AV 133 drive axle 1.52 m against 1.81 m; ZF TU Product Overview 2020 p. 4, 7),
//! the drive axle's dampers outside its bellows (1.94 m). The roll stiffness of a spring pair
//! is its rate times the square of half its spacing (Fancher et al. 1986, UMTRI-86-12 p. 59);
//! with the A21's widths the host's springs rolled 2.8 / 1.8 times as stiff as the real ones
//! and its dampers 4.2 / 1.5 times as much.
//!
//! An axle whose `[suspension]` block gives `spring_track` or `damper_track` works here as one
//! rigid beam between its tyres, its springs at +-s / 2 and its dampers at +-d / 2:
//! - a spring's travel is the beam's at its place, `t_mean + r (t_i - t_mean)` with
//!   `r = s / tyre track`, and the damper reads the body's speed at its own place;
//! - the forces reach the road through the tyres by the same map turned round,
//!   `F_mean + r (F_i - F_mean)` (the same work: nothing gained or lost), and the body takes
//!   them where the tyres stand, which gives it the springs' and dampers' own roll moment.
//!
//! Heave and pitch stay as they are (the mean travel and the mean force do not change); the
//! roll stiffness becomes 2 k (s / 2)^2 and the roll damping 2 c (d / 2)^2. A key left out
//! keeps the host's roll for its part: the spring pair's stiffness at the arm
//! sqrt(x_tyre x_max), the damper at `achse_maxwidth` / 2.
//!
//! A tyre carries only by pushing. Where the beam would pull one up from the road, the beam
//! turns about the other tyre instead, as far as it takes for the lifted one to carry nothing:
//! its load goes to 0 without a step, and the lifted wheel hangs on the beam. Where it hangs,
//! the springs and the dampers balance about the standing tyre, so both keep their own arms;
//! all of their force goes to the road through that tyre. Both tyres free: the beam hangs on
//! the body and pushes nothing.
//!
//! The keys are the file's own choice and work in both models: OMSI 2's and Realistic road
//! physics. Without them, and with `OMSI_TYRE_SUSPENSION`, every strut is Omsi.exe's
//! (`omsi_strut`).

use super::*;

/// The body as the struts see it in one substep.
pub(super) struct Body {
    pub rot: Quat,
    pub up: Vec3,
    pub position: DVec3,
    pub cog: Vec3,
    pub velocity: Vec3,
    /// Its turning in the world's frame (rad/s).
    pub omega: Vec3,
}

impl Body {
    /// The body's speed along its up at `p` (body frame).
    fn up_speed(&self, p: Vec3) -> f32 {
        (self.velocity + self.omega.cross(self.rot.mul_vec3(p - self.cog))).dot(self.up)
    }
}

/// How far the ground stands over the wheel's unloaded place (m; None: nothing under it), as
/// Omsi.exe finds it; keeps the ground's height on the wheel.
#[allow(clippy::too_many_arguments)]
pub(super) fn ground_travel(
    w: &mut RigidWheel,
    r: f32,
    hub0: DVec3,
    position: DVec3,
    cog: Vec3,
    rot: Quat,
    probe: &dyn Fn(f64, f64, f64) -> GroundProbe,
) -> Option<f32> {
    let top = hub0.z + (CLIMB * r) as f64;
    // (nothing under it: Omsi.exe's ground query looks from 3 m over the model
    // origin's plane, 0x7a0985 - a wheel that sank through a face at a joint of
    // two surfaces, or into a bridge deck, found nothing within reach, the
    // spring let go and the bus fell through the world)
    // The spring's point is where Omsi.exe puts it (0x7e47aa): on the model's
    // origin plane (z = 0) under the wheel, and its height over the ground is
    // measured straight up. Measured from the hub less the `.bus` file's tyre
    // radius instead, a mod whose tyre mesh is larger than that radius stood
    // with its wheels drawn sunk a few centimetres into the road.
    let plane0 = position
        + rot
            .mul_vec3(Vec3::new(w.attach.x, w.attach.y, 0.0) - cog)
            .as_dvec3();
    let under = probe(plane0.x, plane0.y, top)
        .below
        .or_else(|| probe(plane0.x, plane0.y, plane0.z + 3.0).below);
    // (the road's own unevenness lifts the ground under the tyre; the ground itself stays
    // what it is for everything that asks where it lies)
    let t = under.map(|g| (g - plane0.z) as f32 + w.rough);
    if let Some(g) = under {
        w.ground_z = g;
        w.ground_seen = true;
    }
    t
}

/// Keeps a strut's state after its substep: the ground's travel `t`, the wheel's own
/// `travel`, whether the tyre stands (`on`) and the strut's force `n` (spring rate `k`).
/// Returns the tyre's force, its static part and the strut's force.
pub(super) fn settle(
    w: &mut RigidWheel,
    t: Option<f32>,
    travel: f32,
    on: bool,
    n: f32,
    k: f32,
    h: f32,
) -> (f32, f32, f32) {
    let full = if k > 1.0 { w.max_force / k } else { BUMP };
    w.compression_rate = if w.touch.is_some() {
        (travel.clamp(-DROOP, full) - w.compression) / h
    } else {
        0.0
    };
    w.compression = travel.clamp(-DROOP, full);
    w.touch = t;
    w.on_ground = on;
    w.load = n.max(0.0);
    (
        if on { n.max(0.0) } else { 0.0 },
        if on { n.max(0.0) } else { 0.0 },
        n,
    )
}

/// The struts of every axle that works as a beam this substep, by wheel (the tyre's force,
/// its static part, the strut's force at the tyre; see `omsi_strut`); empty when none does.
pub(super) fn beams(
    wheels: &mut [RigidWheel],
    axle_of: &[usize],
    on: bool,
    body: &Body,
    h: f32,
    probe: &dyn Fn(f64, f64, f64) -> GroundProbe,
) -> Vec<Option<(f32, f32, f32)>> {
    // (a `[suspension]` block is per axle, so the pair's first wheel speaks for both)
    let keyed = |w: &RigidWheel| w.strut.spring_track.is_some() || w.strut.damper_track.is_some();
    if !on || !wheels.iter().any(keyed) {
        return Vec::new();
    }
    let mut out = vec![None; wheels.len()];
    let mut i = 0;
    while i + 1 < wheels.len() {
        let pair = axle_of.get(i).is_some() && axle_of.get(i) == axle_of.get(i + 1);
        let across = wheels[i].attach.x * wheels[i + 1].attach.x < 0.0;
        if !(pair && across && keyed(&wheels[i])) {
            i += 1;
            continue;
        }
        let (a, b) = wheels.split_at_mut(i + 1);
        let [l, r] = beam([&mut a[i], &mut b[0]], body, h, probe);
        (out[i], out[i + 1]) = (Some(l), Some(r));
        i += 2;
    }
    out
}

/// `f` (two values at the tyres) as the beam carries it `ratio` times as far out, or back.
fn spread(f: [f32; 2], ratio: f32) -> [f32; 2] {
    let mean = 0.5 * (f[0] + f[1]);
    [mean + ratio * (f[0] - mean), mean + ratio * (f[1] - mean)]
}

/// One axle as a beam (see the module): its two wheels' results.
fn beam(
    mut w: [&mut RigidWheel; 2],
    body: &Body,
    h: f32,
    probe: &dyn Fn(f64, f64, f64) -> GroundProbe,
) -> [(f32, f32, f32); 2] {
    // half the tyre track, and Omsi.exe's arm (`achse_maxwidth` / 2)
    let x_tyre = (0.5 * (w[0].attach.x.abs() + w[1].attach.x.abs())).max(0.1);
    let x_max = 0.5 * ((w[0].attach.x + w[0].lever).abs() + (w[1].attach.x + w[1].lever).abs());
    let x_spring = w[0]
        .strut
        .spring_track
        .map_or((x_tyre * x_max).sqrt(), |s| 0.5 * s);
    let x_damper = w[0].strut.damper_track.map_or(x_max, |d| 0.5 * d);
    let (r_s, r_d) = (x_spring / x_tyre, x_damper / x_tyre);
    let k = [0, 1].map(|j| w[j].spring * w[j].spring_factor.max(0.0));
    let t = [0, 1].map(|j| {
        let hub0 = body.position + body.rot.mul_vec3(w[j].attach - body.cog).as_dvec3();
        let r = w[j].radius;
        ground_travel(
            &mut *w[j],
            r,
            hub0,
            body.position,
            body.cog,
            body.rot,
            probe,
        )
    });
    // the levelling valves see their own bellows' travel
    if let [Some(t0), Some(t1)] = t {
        let at = spread([t0, t1], r_s);
        for j in 0..2 {
            if w[j].strut.kind == omsi_vehicle::vehicle::SuspensionKind::Air && k[j] > 1.0 {
                let load = w[j].rest_load;
                w[j].strut.level(k[j], at[j], load / k[j], h, load.max(1.0));
            }
        }
    }
    let struts = [w[0].strut, w[1].strut];
    // the dampers, on the body's speed where they sit (Omsi.exe's damper works on the body's
    // own speed, 0x7e4899): it does not depend on where the beam's ends are, so it is fixed
    // for the substep, lifted wheel or not
    let damping = [0, 1].map(|j| {
        let a = w[j].attach;
        let x = a.x.signum() * x_damper;
        struts[j].damping(w[j].damper, body.up_speed(Vec3::new(x, a.y, a.z)))
    });
    let damped = spread(damping, r_d);
    // what the springs and dampers put on the tyres with the beam's ends at `travel`
    let loads = |travel: [f32; 2]| {
        let at = spread(travel, r_s);
        let f = spread([0, 1].map(|j| struts[j].spring(k[j], at[j])), r_s);
        [f[0] - damped[0], f[1] - damped[1]]
    };
    let mut on = [false; 2];
    let mut travel = [t[0].unwrap_or(-DROOP), t[1].unwrap_or(-DROOP)];
    let mut load = [0.0f32; 2];
    let lifted = match t {
        [Some(t0), Some(t1)] => {
            load = loads([t0, t1]);
            if load[0] >= 0.0 && load[1] >= 0.0 {
                on = [true; 2];
                None
            } else {
                // (the one the beam would pull hardest; whether the other then carries is
                // seen with the beam turned)
                Some(usize::from(load[1] < load[0]))
            }
        }
        [Some(_), None] => Some(1),
        [None, Some(_)] => Some(0),
        [None, None] => None,
    };
    if let Some(up) = lifted {
        // the beam turns about the standing tyre until the lifted one carries nothing: its
        // load grows as its end comes down, so the end lies between its ground (or far
        // below) and where that load is 0. (The springs and the dampers balance there, so
        // both keep their own arms about the standing tyre.)
        let stand = 1 - up;
        let carried = |end: f32| {
            let mut tr = travel;
            tr[up] = end;
            tr[stand] = t[stand].unwrap_or(0.0);
            loads(tr)[up]
        };
        let mut lo = t[up].unwrap_or(travel[stand] - 1.0);
        let mut hi = lo + 0.05;
        while carried(hi) < 0.0 && hi < lo + 2.0 {
            hi += 2.0 * (hi - lo);
        }
        for _ in 0..32 {
            let mid = 0.5 * (lo + hi);
            if carried(mid) < 0.0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        travel[up] = hi;
        travel[stand] = t[stand].unwrap_or(0.0);
        let total = loads(travel).iter().sum::<f32>();
        if total > 0.0 {
            on[stand] = true;
            load = [0.0; 2];
            load[stand] = total;
        }
    }
    let mut res = [(0.0, 0.0, 0.0); 2];
    for j in 0..2 {
        let n = if on[j] {
            load[j].min(w[j].max_force)
        } else {
            0.0
        };
        res[j] = settle(&mut *w[j], t[j], travel[j], on[j], n, k[j], h);
    }
    res
}
