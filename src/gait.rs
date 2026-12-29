//! Foot placement. Feet are stored in world space and stay planted while the
//! body moves over them; this is what makes the walking look real.

use crate::math::*;

pub struct LegSpec {
    /// Where the leg joins the body, in the body frame (forward, right).
    pub hip: V2,
    /// Neutral foot position in the body frame.
    pub rest: V2,
    /// Position in the gait cycle, 0..1.
    pub offset: f32,
}

pub struct GaitSpec {
    /// Distance the body travels in one full cycle.
    pub stride: f32,
    /// Fraction of the cycle a foot stays on the ground.
    pub duty: f32,
    pub lift: f32,
    pub max_swing: f32,
    pub legs: Vec<LegSpec>,
}

#[derive(Clone, Copy)]
pub struct Foot {
    pub pos: V2,
    pub z: f32,
    from: V2,
    swing: Option<f32>,
}

pub struct Gait {
    pub spec: GaitSpec,
    pub feet: Vec<Foot>,
    pub phase: f32,
}

pub fn to_world(p: V2, heading: f32, local: V2) -> V2 {
    let f = V2::from_angle(heading);
    p + f * local.x + f.perp() * local.y
}

impl Gait {
    pub fn new(spec: GaitSpec) -> Gait {
        let mut g = Gait {
            spec,
            feet: Vec::new(),
            phase: 0.0,
        };
        g.reset(v2(0.0, 0.0), 0.0);
        g
    }

    pub fn reset(&mut self, p: V2, heading: f32) {
        self.feet = self
            .spec
            .legs
            .iter()
            .map(|l| {
                let pos = to_world(p, heading, l.rest);
                Foot {
                    pos,
                    z: 0.0,
                    from: pos,
                    swing: None,
                }
            })
            .collect();
    }

    /// Moves the feet along when the whole critter is shoved.
    pub fn carry(&mut self, by: V2) {
        for f in &mut self.feet {
            f.pos += by;
            f.from += by;
        }
    }

    /// Drags along feet that a shove left too far behind.
    pub fn keep_reach(&mut self, p: V2, heading: f32) {
        let limit = 1.1 * self.spec.stride;
        for (leg, f) in self.spec.legs.iter().zip(&mut self.feet) {
            f.keep_reach(to_world(p, heading, leg.rest), limit);
        }
    }

    pub fn update(&mut self, p: V2, heading: f32, speed: f32, omega: f32, dt: f32) {
        let s = &self.spec;
        let reach = s.legs.first().map_or(0.0, |l| l.rest.len());
        // Turning on the spot needs steps as well.
        let ground_speed = speed + omega.abs() * reach * 0.7;
        self.phase = (self.phase + ground_speed * dt / s.stride).fract();
        let ahead = v2(s.lead(speed), 0.0);
        let turned = heading + omega * s.swing_time(ground_speed) * 0.5;
        for (leg, foot) in s.legs.iter().zip(&mut self.feet) {
            let rest = to_world(p, heading, leg.rest);
            // The foot lands ahead of its neutral spot, turned with the body.
            let landing = to_world(p, turned, leg.rest + ahead);
            foot.step(s, self.phase + leg.offset, ground_speed, rest, landing, dt);
        }
    }
}

impl GaitSpec {
    fn swing_time(&self, ground_speed: f32) -> f32 {
        ((1.0 - self.duty) * self.stride / ground_speed.max(1.0)).clamp(0.03, self.max_swing)
    }

    /// How far ahead of its neutral spot a foot should land.
    pub fn lead(&self, speed: f32) -> f32 {
        (0.5 * self.duty * self.stride).min(speed * 0.25)
    }
}

impl Foot {
    pub fn at(pos: V2) -> Foot {
        Foot {
            pos,
            z: 0.0,
            from: pos,
            swing: None,
        }
    }

    /// Stays planted until its turn in the gait cycle, then swings.
    pub fn step(
        &mut self,
        s: &GaitSpec,
        phase: f32,
        ground_speed: f32,
        rest: V2,
        landing: V2,
        dt: f32,
    ) {
        if self.swing.is_none() {
            let off = (self.pos - rest).len();
            let due = phase.fract() >= s.duty;
            if (due && off > 0.12 * s.stride) || off > 0.6 * s.stride {
                self.swing = Some(0.0);
                self.from = self.pos;
            }
        }
        if let Some(t) = self.swing {
            let t = (t + dt / s.swing_time(ground_speed)).min(1.0);
            self.pos = self.from.lerp(landing, t * t * (3.0 - 2.0 * t));
            self.z = (t * std::f32::consts::PI).sin() * s.lift;
            self.swing = (t < 1.0).then_some(t);
            if t >= 1.0 {
                self.z = 0.0;
            }
        }
    }

    /// Drags the foot along if it was left too far behind.
    pub fn keep_reach(&mut self, rest: V2, limit: f32) {
        let off = self.pos - rest;
        if off.len() > limit {
            let by = off.norm() * (limit - off.len());
            self.pos += by;
            self.from += by;
        }
    }
}
