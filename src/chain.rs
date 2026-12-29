//! A long jointed body with many legs, for the centipede. The joints follow
//! exactly where the head went, so its winding shows along the whole body, and
//! the legs step in a wave that runs along it.

use std::collections::VecDeque;
use std::ops::RangeInclusive;

use crate::gait::{Foot, GaitSpec, to_world};
use crate::math::*;

/// Joints including the head; every other joint carries a pair of legs.
const JOINTS: usize = 20;
/// Pieces the body is split into for collisions.
pub const SECTIONS: usize = 5;

pub struct Chain {
    pub joints: Vec<V2>,
    /// Where the head has been, latest first.
    path: VecDeque<V2>,
    /// Left and right foot of joint 1, then of joint 2 and so on.
    pub feet: Vec<Foot>,
    pub spacing: f32,
    size: f32,
    spec: GaitSpec,
    phase: f32,
}

impl Chain {
    pub fn new(size: f32) -> Chain {
        let spec = GaitSpec {
            stride: 0.62 * size,
            duty: 0.62,
            lift: 0.09 * size,
            max_swing: 0.11,
            legs: vec![],
        };
        let mut chain = Chain {
            joints: vec![],
            path: VecDeque::new(),
            feet: vec![],
            spacing: 0.18 * size,
            size,
            spec,
            phase: 0.0,
        };
        chain.lay(v2(-1e4, -1e4), 0.0);
        chain
    }

    pub fn len(&self) -> f32 {
        self.spacing * (JOINTS - 1) as f32
    }

    /// Stretches the body out straight behind the head.
    pub fn lay(&mut self, head: V2, heading: f32) {
        let back = -V2::from_angle(heading);
        self.joints = (0..JOINTS)
            .map(|j| head + back * (self.spacing * j as f32))
            .collect();
        let grain = self.grain();
        self.path = (1..=(1.3 * self.len() / grain) as usize)
            .map(|i| head + back * (grain * i as f32))
            .collect();
        self.feet = (0..2 * (JOINTS - 1))
            .map(|i| Foot::at(self.rest(i / 2 + 1, i % 2)))
            .collect();
    }

    /// Distance between recorded points of the path.
    fn grain(&self) -> f32 {
        0.25 * self.spacing
    }

    /// Records the head's way and lines the joints up along it.
    fn follow(&mut self, head: V2) {
        // Pushed back, the head must not leave a fold behind.
        while self.path.len() > 2 {
            let (a, b) = (self.path[0], self.path[1]);
            if (a - head).dot(b - a) >= 0.0 {
                break;
            }
            self.path.pop_front();
        }
        if (self.path[0] - head).len() >= self.grain() {
            self.path.push_front(head);
        }
        self.joints[0] = head;
        let (mut at, mut next, mut left) = (head, 0, self.spacing);
        let mut j = 1;
        while j < JOINTS {
            let Some(&p) = self.path.get(next) else {
                // Path too short: straight on from here.
                let back = -V2::from_angle(self.heading(j - 1));
                self.joints[j] = self.joints[j - 1] + back * self.spacing;
                self.path.push_back(self.joints[j]);
                (at, next, left) = (self.joints[j], self.path.len(), self.spacing);
                j += 1;
                continue;
            };
            let d = (p - at).len();
            if d < left {
                (at, left) = (p, left - d);
                next += 1;
            } else {
                at += (p - at) * (left / d);
                self.joints[j] = at;
                left = self.spacing;
                j += 1;
            }
        }
        self.path.truncate(next + 8);
    }

    /// Direction the body points in at a joint.
    pub fn heading(&self, j: usize) -> f32 {
        let j = j.max(1);
        (self.joints[j - 1] - self.joints[j]).angle()
    }

    /// Neutral foot position; front legs reach ahead, rear ones back.
    fn rest(&self, j: usize, side: usize) -> V2 {
        let u = j as f32 / (JOINTS - 1) as f32;
        let mut local = v2(0.20 - 0.38 * u, 0.36 + 0.06 * (u * 3.1).sin());
        if j == JOINTS - 1 {
            // The last pair is dragged along like a tail.
            local = v2(-0.62, 0.17);
        }
        local.y *= side as f32 * 2.0 - 1.0;
        to_world(self.joints[j], self.heading(j), local * self.size)
    }

    pub fn update(&mut self, head: V2, speed: f32, omega: f32, dt: f32) {
        self.follow(head);
        let ground_speed = speed + omega.abs() * self.size * 0.3;
        self.phase = (self.phase + ground_speed * dt / self.spec.stride).fract();
        let lead = self.spec.lead(speed);
        for i in 0..self.feet.len() {
            let (j, side) = (i / 2 + 1, i % 2);
            let phase = self.phase + j as f32 * 0.13 + side as f32 * 0.5;
            let rest = self.rest(j, side);
            let landing = rest + V2::from_angle(self.heading(j)) * lead;
            let foot = &mut self.feet[i];
            foot.step(&self.spec, phase, ground_speed, rest, landing, dt);
            foot.keep_reach(rest, 1.1 * self.spec.stride);
        }
    }

    pub fn section(k: usize) -> RangeInclusive<usize> {
        let n = JOINTS - 1;
        k * n / SECTIONS..=(k + 1) * n / SECTIONS
    }

    /// Moves a section aside, bending its neighbours along.
    pub fn shove(&mut self, section: usize, by: V2) {
        if by.len() == 0.0 {
            return;
        }
        let range = Chain::section(section);
        let (start, end) = (*range.start() as f32, *range.end() as f32);
        let weight = |j: f32| {
            let t = 1.0 - ((start - j).max(j - end) / 3.0).clamp(0.0, 1.0);
            t * t * (3.0 - 2.0 * t)
        };
        let (mut at, mut arc) = (self.joints[0], 0.0);
        for p in &mut self.path {
            arc += (*p - at).len();
            at = *p;
            *p += by * weight(arc / self.spacing);
        }
        for (j, p) in self.joints.iter_mut().enumerate() {
            *p += by * weight(j as f32);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn body_follows_the_winding_head() {
        let mut c = Chain::new(40.0);
        let track = |x: f32| v2(x, 8.0 * (x * std::f32::consts::TAU / 76.0).sin());
        c.lay(track(0.0), 0.0);
        for i in 0..2000 {
            c.update(track(i as f32 * 0.7), 42.0, 0.0, 1.0 / 60.0);
        }
        for p in &c.joints {
            assert!((p.y - track(p.x).y).abs() < 1.0, "{p:?} left the track");
        }
        for w in c.joints.windows(2) {
            assert!(((w[0] - w[1]).len() - c.spacing).abs() < 0.05 * c.spacing);
        }
    }
}
