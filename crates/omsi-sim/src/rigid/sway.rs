//! OMSI's damping of the body's sway, as the realistic model gives it: by as much a second as
//! Omsi.exe's frame damping (see `body_damping`), but as a damper does it, on the body's roll
//! and pitch against the road it stands on and not against the world.

use super::*;

impl RigidBody {
    /// Omsi.exe's damping of the body's pitch and roll over a frame of `dt` seconds (see
    /// `body_damping`), in OMSI 2's model. The realistic model gives the same damping as a
    /// damper does, against the wheels (`sway_damping`, each substep): taken from the body's
    /// turning against the world, it held the body back from a kerb under one side or a grade
    /// as it began as much as from rocking on its springs.
    pub(super) fn frame_damping(&mut self, dt: f32) {
        if !self.realistic {
            let k = body_damping(self.body_freq, dt);
            self.omega.x *= k;
            self.omega.y *= k;
        }
    }

    /// The tilt of the ground under the standing wheels across the body (body axes: x the
    /// slope along it, rising ahead; y across it, rising to the right), from where each tyre
    /// finds the road (the road's shape: kerbs, grades, a road that banks - not the realistic
    /// model's fine unevenness, which shakes the body through its tyres and springs), and the
    /// wheels it was taken over (a bit each). None with fewer than three wheels down.
    pub(super) fn road_tilt(&self) -> Option<(Vec2, u64)> {
        // ground = z0 + along y + across x, fitted by least squares over the wheels standing
        let (mut a, mut b) = ([[0.0f32; 3]; 3], [0.0f32; 3]);
        let (mut n, mut set) = (0, 0u64);
        let z0 = self.position.z;
        for (k, w) in self.wheels.iter().enumerate() {
            if !(w.on_ground && w.ground_seen) {
                continue;
            }
            let row = [1.0, w.attach.y - self.cog.y, w.attach.x - self.cog.x];
            let z = (w.ground_z - z0) as f32;
            for i in 0..3 {
                for j in 0..3 {
                    a[i][j] += row[i] * row[j];
                }
                b[i] += row[i] * z;
            }
            n += 1;
            set |= 1 << (k % 64);
        }
        if n < 3 {
            return None;
        }
        let m = Mat3::from_cols_array_2d(&a);
        if m.determinant().abs() < 1e-6 {
            return None;
        }
        let s = m.inverse().mul_vec3(Vec3::from(b));
        Some((Vec2::new(s.y, s.z), set))
    }

    /// The body's pitch and roll rate (rad/s, body frame: x pitch, y roll) against the road
    /// under it over the substep `h`: what a body rocking on its springs has, and one that
    /// follows the road's tilt (a kerb under one side, a grade that begins) does not. Keeps
    /// the road's tilt for the next substep.
    pub(super) fn sway_rate(&mut self, h: f32) -> Vec2 {
        let now = self.road_tilt();
        match (std::mem::replace(&mut self.road_tilt, now), now) {
            (Some((before, was)), Some((now, set))) if was == set => {
                self.sway_since(before, now, h)
            }
            // A wheel that lifts or comes down moves the plane fitted through the wheels
            // standing without the road under them turning, and with fewer than three down
            // there is none: the body's turning against the world, as Omsi.exe damps it.
            _ => Vec2::new(self.omega.x, self.omega.y),
        }
    }

    /// The body's pitch and roll rate against a road whose tilt went from `before` to `now`
    /// in `dt` seconds (see `road_tilt`).
    pub(super) fn sway_since(&self, before: Vec2, now: Vec2, dt: f32) -> Vec2 {
        // (a road rising ahead turns the body nose up, x; one rising to the right rolls it
        // to the left, -y)
        let road = (now - before) / dt.max(1e-4);
        Vec2::new(self.omega.x - road.x, self.omega.y + road.y)
    }

    /// The torque (body frame) that damps the body's sway on its springs in the realistic
    /// model: the decay a second Omsi.exe's frame damping gives this body, as a damper taken
    /// over the substep `h` implicitly (rate x lambda / (1 + lambda h)).
    pub(super) fn sway_damping(&mut self, h: f32) -> Vec3 {
        // (none in OMSI 2's model, nor for a vehicle whose own dampers are all it has,
        // `[body_damping_off]`; and no tilt kept from before for when it is turned on)
        if !self.realistic || self.own_damping {
            self.road_tilt = None;
            return Vec3::ZERO;
        }
        let rate = self.sway_rate(h);
        let lambda = -body_damping(self.body_freq, 1.0).ln();
        let c = lambda / (1.0 + lambda * h);
        Vec3::new(
            -c * self.inertia.x * rate.x,
            -c * self.inertia.y * rate.y,
            0.0,
        )
    }
}
