//! The towed parts' reaction on the body that pulls them, with Realistic road physics.
//!
//! The parts coupled behind the body (see [`CoupledPart`]) are speeded up and slowed down
//! through their coupling, so the reaction of their mass acts there, and a coupling under the
//! centre of gravity pitches the body by its height: an unbraked rear section pushing on its
//! joint holds the nose up against the dive, and pulling away it holds it down. The body's
//! step speeds the towed mass up with the body along its length, at its centre of gravity;
//! this adds the torque of that reaction where it is really coupled.

use super::*;

impl RigidBody {
    /// The body-frame torque (N m) of the towed parts' reaction when the train is speeded up
    /// along the body by `a_long` (m/s²); none without Realistic road physics.
    pub(super) fn towed_pitch(&self, a_long: f32) -> Vec3 {
        if !self.realistic {
            return Vec3::ZERO;
        }
        self.coupled
            .iter()
            .map(|d| (d.point - self.cog).cross(Vec3::Y * (-d.mass * a_long)))
            .sum()
    }
}
