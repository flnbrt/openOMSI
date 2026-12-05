//! The realistic model's wheel over a step. Omsi.exe's strut stands on the ground point under
//! the wheel's centre (`omsi_strut`), so a kerb's edge reaches the springs within one substep:
//! the bellows, the damper and the bump stop take the whole step at once and the body is
//! struck (18 - 22 m/s² at the seats onto a 10 - 15 cm kerb). A wheel rolls up the edge
//! instead: its centre turns about the edge on the tyre's radius, rising at first as steeply as
//! the edge is high and then ever less. With Realistic road physics the strut stands on the
//! ground such a rigid wheel's centre rides along; the road's own unevenness comes on top as
//! before, and everything else that asks where the ground lies gets the ground itself.
//!
//! The ground is read under the centre only, so the climb begins where a rigid wheel would
//! already be at the top: it comes `sqrt(2 r H - H^2)` late (0.36 m for 15 cm on a 0.5 m
//! wheel). A step down is taken at once (the body falls onto the springs by itself), and on a
//! grade the wheel has no lag: what the road's own grade gives is followed, only the rise
//! beyond it is climbed. The grade turns at most as a wheel's centre path does over a bend
//! of the road, by its length over the radius.

use super::*;

/// What the strut stands on while a wheel climbs (realistic model).
#[derive(Clone, Copy, Debug)]
pub struct Climb {
    /// The height (m) the strut stands on; NaN: none yet.
    z: f64,
    /// The road's grade under the wheel (rise per metre along its way).
    grade: f64,
    /// Where the ground was read last (x, y) and its height there.
    last: DVec3,
}

impl Default for Climb {
    fn default() -> Self {
        Climb {
            z: f64::NAN,
            grade: 0.0,
            last: DVec3::NAN,
        }
    }
}

/// A wheel standing at a step climbs it at no less than this speed (m/s): a bus placed below a
/// step does not stay sunk into the road.
const CREEP: f64 = 0.3;

impl Climb {
    /// The height the strut of a wheel of radius `r` stands on, the ground under its centre at
    /// (`x`, `y`) lying at `g`, after a substep of `h` seconds.
    pub(super) fn ground(&mut self, g: f64, x: f64, y: f64, r: f32, h: f32) -> f64 {
        let r = f64::from(r.max(0.1));
        if self.z.is_nan() || self.last.is_nan() {
            *self = Climb {
                z: g,
                grade: 0.0,
                last: DVec3::new(x, y, g),
            };
            return g;
        }
        let d = DVec2::new(x - self.last.x, y - self.last.y).length();
        if d > 1e-4 {
            let seen = (g - self.last.z) / d;
            self.grade += (seen - self.grade).clamp(-d / r, d / r);
        }
        // the road as the wheel's centre has followed it, carried on along its grade; what lies
        // higher is a step, climbed along the centre's arc about its edge
        let road = self.z + self.grade * d;
        let step = (g - road).clamp(0.0, r);
        // (a centre `step` under the top lies `ahead` before it, and rolls on by `d`)
        let ahead = (2.0 * r * step - step * step).sqrt() - d.max(CREEP * f64::from(h));
        self.z = g - (r - (r * r - ahead.max(0.0).powi(2)).sqrt());
        self.last = DVec3::new(x, y, g);
        self.z
    }
}

impl RigidWheel {
    /// The ground the strut stands on, `g` lying under the wheel's centre at (`x`, `y`): in the
    /// realistic model the one its centre rides along (see the module's notes), else `g`.
    pub(super) fn strut_ground(&mut self, g: f64, x: f64, y: f64, h: f32, realistic: bool) -> f64 {
        if !realistic || !self.ground_seen {
            self.climb = Climb::default();
        }
        if realistic {
            self.climb.ground(g, x, y, self.radius, h)
        } else {
            g
        }
    }
}
