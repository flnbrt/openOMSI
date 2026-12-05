//! The realistic model's strut damper: on the strut's travel rate, as a damper between a wheel
//! and a body works, not on the body's own speed.
//!
//! Omsi.exe's strut damps the body's upward speed where it acts (0x7e4899): a road that rises
//! under the wheel reaches the body through the spring alone, and the body is damped against
//! the world even while it follows a crest. A damper sits between the wheel and the body, so
//! with Realistic road physics it works on their relative speed. The strut has no wheel of its
//! own (OMSI's), so the wheel's motion is the road's as a wheel passes it on: the road under the
//! strut, measured in the body's frame (a steady grade the body stands on does not move it),
//! through the wheel on its tyre - a second-order low pass at the wheel's own frequency,
//! `sqrt((k_tyre + k_spring) / m_wheel)` with the strut's damper as its damping. A wheel follows
//! the road's long waves and lets the short ones (a few centimetres at the speed of a bus) go by
//! in its tyre; taken from the road itself, the damper struck the body with every stone and with
//! a kerb's whole step at once (the old wheel-on-tyre model behind `OMSI_TYRE_SUSPENSION`
//! carries the same wheel, `UNSPRUNG` of the corner's mass on a tyre of `TYRE_K`).
//!
//! The wheel hops at about 10 Hz under the MAN A21's front axle and 8 Hz under its rear one
//! (damped; its springs 269 / 301 kN/m and dampers 8.6 / 15.1 kN s/m), where buses measure
//! 10-13 Hz: the rear's twin tyres, twice one tyre's stiffness, are not known from the vehicle
//! file. The damper so sees a little less of the road at the rear than a real one does.

use super::*;

/// The wheel the realistic strut's damper works against (see the module).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct WheelHop {
    /// How far the road under the strut stands above the wheel's place on it (m).
    pub(super) lag: f32,
    /// The wheel's speed along the body's up, against the body's frame (m/s).
    pub(super) speed: f32,
}

impl RigidWheel {
    /// The wheel's speed (m/s, along the body's up) for the strut's damper, with Realistic road
    /// physics (0 without: OMSI's damper works on the body's speed alone): the road under the
    /// strut at travel `t` (`touch` the last substep's), the body's orientation, up, speed,
    /// turning (world) and centre of gravity, `k` the spring rate. 0 while the strut has no
    /// ground under it or has just found it again (the wheel stands on the road it lands on).
    pub(super) fn wheel_speed(
        &mut self,
        realistic: bool,
        t: Option<f32>,
        (rot, up, velocity, omega, cog): (Quat, Vec3, Vec3, Vec3, Vec3),
        k: f32,
        h: f32,
    ) -> f32 {
        if !realistic {
            return 0.0;
        }
        let (Some(t), Some(last)) = (t, self.touch) else {
            self.hop = WheelHop::default();
            return 0.0;
        };
        // the body's own upward speed at the strut's ground point
        let r_plane = rot.mul_vec3(Vec3::new(self.attach.x, self.attach.y, 0.0) - cog);
        let v_plane = (velocity + omega.cross(r_plane)).dot(up);
        // the road's own rise under the strut: the travel's change less the body's own motion
        let road = (t - last) / h + v_plane;
        let m = (self.rest_load / 9.81 * UNSPRUNG).max(40.0);
        let stiff = TYRE_K + k.max(0.0);
        let (w2, zeta_w) = (stiff / m, self.damper / m);
        // implicit Euler: the wheel's speed s and the road's lead e, e' = road - s,
        // s' = w2 e - (c / m) s; stable at any step
        let WheelHop { lag, speed } = self.hop;
        let s = (speed + h * w2 * (lag + h * road)) / (1.0 + h * h * w2 + h * zeta_w);
        self.hop = WheelHop {
            lag: lag + h * (road - s),
            speed: s,
        };
        s
    }
}
