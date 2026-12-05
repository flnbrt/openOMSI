//! The realistic model's tyre along the road: a slip curve instead of OMSI's grip-or-slide.
//!
//! Omsi.exe's wheel either grips (turns with the road and passes on whatever it is asked, up
//! to the grip) or slips (passes the full grip and turns by its own torques), see
//! [`RigidWheel::advance_spin`]. A real tyre's pull rises with its slip, peaks and falls off
//! as the tread slides: a driven wheel turns a little faster than the road at every pull, a
//! traction control sees that slip before the wheel spins, and a spinning or locked wheel
//! passes less than the grip. With Realistic road physics every wheel on the ground turns on
//! that curve, and a wheel only stands still with the tyres' static hold while its brake holds
//! it at a standstill.
//!
//! The curve is TMsimple's (Rill and Hirschberg; Lex 2015, TU Graz, p. 17):
//! `F = mu N sin(B (1 - exp(-|s| / A)))`, with its slope at no slip, its peak (mu N) and what is
//! left when the tyre slides. A radial truck tyre's slope is 13.8 x the load per unit slip on a
//! dry road (Chalmers 2020, TME180, p. 17, table 3.1: 315/70 R22.5 at 8 bar, 506 kN at
//! 36.7 kN; bias-ply 8.3 - 9.8, UMTRI 1986 compilation p. 20), and falls with the grip (on ice
//! 0.10 - 0.25 of the dry slope, Svendenius 2007, Lund, p. 69, table 7.1), so the peak stays near
//! 15 % of slip: 0.15 - 0.25 on a dry road (UMTRI p. 34; Balderas and Fancher 1988 p. 53), 15 -
//! 20 % for bus tyres on smooth ice (Hjort et al. 2010, PIARC, p. 8; one truck tyre on ice peaked
//! at 4.8 %, VTI Saertryck 232 p. 12). A sliding tyre keeps 0.50 - 0.67 of the peak on a dry road
//! (UMTRI p. 34; Balderas and Fancher p. 53: 0.55) and 0.25 - 0.5 on ice (VTI 232 p. 12: 0.058
//! of 0.147; Hjort 2010 p. 8: below half).

use super::*;

/// A radial truck tyre's longitudinal slip stiffness on a dry road: newtons of pull per unit
/// slip per newton of load (Chalmers 2020 p. 17).
pub(super) const SLIP_STIFFNESS: f32 = 13.8;
/// The grip that slope belongs to (the default road's): on a road of less grip it falls in
/// proportion.
const MU_DRY: f32 = 0.85;
/// Below this speed (m/s) the slip is taken against it, not against the speed over the road:
/// a wheel that spins up from a standstill slips by its rim's speed over the road / `V_REF`.
/// A numerical normalisation at low speed (an estimate), not a property of the tyre: the slip
/// `(rim - v) / v` has no value at a standstill.
pub(super) const V_REF: f32 = 3.0;

/// What a sliding tyre keeps of its peak pull at grip `mu`: 0.6 on a dry road, 0.4 on ice.
fn slide_share(mu: f32) -> f32 {
    0.4 + 0.2 * ((mu - 0.15) / (0.7 - 0.15)).clamp(0.0, 1.0)
}

/// The curve at one grip: `B` and `A` of `sin(B (1 - exp(-|s| / A)))` and the slip of its peak.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Curve {
    mu: f32,
    b: f32,
    a: f32,
    peak: f32,
}

impl Curve {
    fn new(mu: f32) -> Self {
        let b = std::f32::consts::PI - slide_share(mu).asin();
        let a = b * MU_DRY / SLIP_STIFFNESS;
        let peak = -a * (1.0 - std::f32::consts::FRAC_PI_2 / b).ln();
        Curve { mu, b, a, peak }
    }

    /// The pull at slip `s` as a share of the grip (signed like `s`).
    fn at(self, s: f32) -> f32 {
        (self.b * (1.0 - (-s.abs() / self.a).exp())).sin() * sign(s)
    }

    /// The pull at slip `s` as a share of the grip, and its slope (per unit slip).
    fn with_slope(self, s: f32) -> (f32, f32) {
        let e = (-s.abs() / self.a).exp();
        let (sin, cos) = (self.b * (1.0 - e)).sin_cos();
        (sin * sign(s), cos * self.b / self.a * e)
    }
}

/// A tyre on the slip curve (realistic model): the rim's speed over the road at the last
/// substep, and the curve for the grip it last rolled on (worked out anew only when the grip
/// changes - its asin and ln cost more than the rest of the substep's tyre).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Slip {
    /// The rim's speed over the road (m/s), which the wheel keeps as the road's speed changes
    /// (see `follow`); NaN: take it from the wheel's turning.
    pub slide: f32,
    curve: Curve,
}

impl Default for Slip {
    fn default() -> Self {
        let curve = Curve {
            mu: f32::NAN,
            b: 0.0,
            a: 1.0,
            peak: 0.0,
        };
        Slip {
            slide: f32::NAN,
            curve,
        }
    }
}

impl Slip {
    fn curve(&mut self, mu: f32) -> Curve {
        if self.curve.mu != mu {
            self.curve = Curve::new(mu);
        }
        self.curve
    }
}

/// The tyre's pull along the road at slip `s` on a road of grip `mu`, as a share of its grip
/// (mu N, signed like `s`), and its slope (per unit slip).
pub(super) fn slip_curve(s: f32, mu: f32) -> (f32, f32) {
    Curve::new(mu).with_slope(s)
}

/// The slip at which the pull peaks on a road of grip `mu`.
pub(super) fn peak_slip(mu: f32) -> f32 {
    Curve::new(mu).peak
}

/// The slip of a rim turning at `rim` m/s over a road passing at `v` m/s.
fn slip(rim: f32, v: f32) -> f32 {
    (rim - v) / v.abs().max(V_REF)
}

/// The pull (N) of a tyre of grip `mu_n` turning at `spin` (rad/s, radius `r`) over a road
/// passing at `v`, and how it grows with the turning (N per rad/s).
fn pull(k: Curve, spin: f32, r: f32, v: f32, mu_n: f32) -> (f32, f32) {
    let (g, dg) = k.with_slope(slip(spin * r, v));
    (mu_n * g, mu_n * dg * r / v.abs().max(V_REF))
}

/// A wheel's turning (rad/s, radius `r`) once the road under it passes at `v`: it keeps its
/// rim's speed over the road, `slide` (NaN: as it turns now), and a locked wheel stands (one
/// its brake held at a standstill, its rim on the road, rolls off with the road). This is
/// Omsi.exe's own reading of a wheel: one that grips turns with the road whatever its inertia
/// ([`RigidWheel::advance_spin`]), and `[achse_inertia]` acts only on its slip - the scripts
/// carry the driveline. The `.bus` files' values are set for that: on the whole turning of
/// the wheel the default would weigh as about 1064 kg more per wheel and slow a bus pulling
/// away on ice by about a third. (A real tyre turns a wheel with the road within milliseconds.)
fn follow(spin: f32, slide: f32, r: f32, v: f32) -> f32 {
    if slide.is_nan() || (spin == 0.0 && slide != 0.0) {
        spin
    } else {
        (v + slide) / r
    }
}

impl RigidWheel {
    /// One substep of a wheel on the road in the realistic model: its turning by its drive and
    /// its brake against the tyre's pull, and that pull (N along the tyre). None while its brake
    /// holds it at a standstill: then it holds with the other standing tyres (`step_slice`).
    pub(super) fn roll(&mut self, c: &Contact, h: f32) -> Option<f32> {
        let r = self.radius.max(0.05);
        let mu_n = c.mu * c.grip;
        let held = self.spin == 0.0 && c.v_long.abs() <= STANDING && c.drive.abs() <= c.brake;
        self.locked = held;
        self.slipping = false;
        if held {
            self.slip.slide = 0.0;
            self.turn(h);
            return None;
        }
        let k = self.slip.curve(c.mu);
        let before = self.spin;
        self.spin = follow(self.spin, self.slip.slide, r, c.v_long);
        let (f, df) = pull(k, self.spin, r, c.v_long, mu_n);
        // what turns the wheel besides its brake; the brake holds it as dry friction
        let free = c.drive - f;
        if self.spin != 0.0 || free.abs() > c.brake {
            let dir = if before != 0.0 {
                sign(before)
            } else {
                sign(free)
            };
            // (implicit in the tyre's pull, which turns a wheel back to the road's speed within
            // a few milliseconds - faster than the substep)
            self.spin += h * self.inertia_inv * (free - dir * c.brake)
                / (1.0 + h * self.inertia_inv * df.max(0.0));
            if before != 0.0 && sign(before) != sign(self.spin) && c.brake > 0.0 {
                self.spin = 0.0;
            }
        }
        self.locked = self.spin == 0.0 && c.brake > 0.0;
        self.slip.slide = self.spin * r - c.v_long;
        let s = slip(self.spin * r, c.v_long);
        self.slipping = s.abs() > k.peak;
        self.turn(h);
        Some(mu_n * k.at(s))
    }

    /// What a tyre sliding past its peak keeps across (N), given its pull along the road
    /// `f_long` and the road's speed across (`v_lat`) and along (`v_long`) at the patch: a sliding
    /// patch pulls against its sliding, mostly along the tyre for a spinning or locked wheel.
    /// Unbounded for a tyre that has not passed its peak (the friction ellipse holds it).
    pub(super) fn sliding_across(&self, f_long: f32, v_lat: f32, v_long: f32) -> f32 {
        if !self.slipping {
            return f32::MAX;
        }
        let along = (self.spin * self.radius - v_long).abs().max(1e-3);
        f_long.abs() * v_lat.abs() / along
    }

    fn turn(&mut self, h: f32) {
        self.rpm = self.spin * 60.0 / std::f32::consts::TAU;
        self.rotation_deg = (self.rotation_deg + self.spin.to_degrees() * h).rem_euclid(360.0);
        self.turned += self.spin * h;
    }
}

impl CoupledPart {
    /// [`CoupledPart::drive_step`] in the realistic model: the part's driven wheels turn on the
    /// same slip curve as the body's own (see [`RigidWheel::roll`]).
    pub(super) fn drive_on_curve(&mut self, want: f32, friction: f32, v: f32, h: f32) -> f32 {
        let n = self.driven_wheels as f32;
        if n == 0.0 {
            return 0.0;
        }
        let r = self.radius.max(0.1);
        let mu_n = friction * self.driven_load / n;
        let k = self.slip.curve(friction);
        self.spin = follow(self.spin, self.slip.slide, r, v);
        let (f, df) = pull(k, self.spin, r, v, mu_n);
        self.spin += h * self.inertia_inv * (want - f) / (1.0 + h * self.inertia_inv * df.max(0.0));
        self.slip.slide = self.spin * r - v;
        let s = slip(self.spin * r, v);
        self.slipping = s.abs() > k.peak;
        mu_n * k.at(s) * n
    }
}
