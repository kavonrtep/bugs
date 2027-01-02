//! The fly: short dashes and cleaning on the ground, then off into the air.
//! In flight it goes straight and changes course in sudden, sharp turns, with
//! the body slipping sideways for a moment, as real flies do.

use std::f32::consts::TAU;

use crate::anatomy;
use crate::gait::Gait;
use crate::math::*;
use crate::sim::{Body, Habit};

/// Flying speed in body lengths per second.
const CRUISE: f32 = 17.0;
/// Seconds to crouch and spread the wings before the jump.
const CROUCH: f32 = 0.13;

enum Act {
    Away(f32),
    Stand(f32),
    /// Turning on the spot towards an angle.
    Turn(f32),
    Dash {
        left: f32,
        speed: f32,
        curve: f32,
    },
    Launch {
        t: f32,
        course: f32,
    },
    Air(Flight),
}

struct Flight {
    goal: V2,
    /// Points still to pass before heading for the goal.
    detours: u8,
    /// Landing at the goal, or leaving the screen there.
    lands: bool,
    course: f32,
    /// Seconds to the next sudden turn.
    straight: f32,
    height: f32,
    time: f32,
}

pub struct Fly {
    pub body: Body,
    act: Act,
    vel: V2,
    /// Height of the feet above the desktop, in pixels.
    pub z: f32,
    /// Leaning into turns, in radians.
    pub roll: f32,
    /// 0 with the feet planted, 1 with the legs tucked in.
    pub air: f32,
    /// Wings: 0 folded, 1 beating.
    pub spread: f32,
    pub clock: f32,
    /// Rubbing the front feet, or the hind feet and wings.
    pub front: Habit,
    pub rear: Habit,
    /// Seconds until it has had enough of walking about.
    stay: f32,
}

/// What a fly needs to know about the world.
pub struct Around<'a> {
    /// Random places: to land, to pass on the way, to leave.
    pub spot: V2,
    pub via: V2,
    pub exit: V2,
    /// Whether there is room to land.
    pub free: &'a dyn Fn(V2) -> bool,
    pub on_screen: &'a dyn Fn(V2, f32) -> bool,
    /// Something too close for comfort.
    pub threat: Option<V2>,
    /// Too many out, go home.
    pub leave: bool,
}

/// How far outside the screens a fly has to be for its shadow to be gone too.
pub fn clearance(size: f32) -> f32 {
    9.0 * size
}

impl Fly {
    pub fn new(size: f32, seed: f32, delay: f32) -> Fly {
        Fly {
            body: Body::new(size, seed, Gait::new(anatomy::fly_gait(size))),
            act: Act::Away(delay),
            vel: V2::default(),
            z: 0.0,
            roll: 0.0,
            air: 0.0,
            spread: 0.0,
            clock: seed,
            front: Habit::default(),
            rear: Habit::default(),
            stay: 0.0,
        }
    }

    pub fn visible(&self) -> bool {
        !matches!(self.act, Act::Away(_))
    }

    pub fn flying(&self) -> bool {
        matches!(self.act, Act::Air(_))
    }

    pub fn grounded(&self) -> bool {
        self.visible() && !self.flying()
    }

    /// Where it is, or is about to land.
    pub fn claim(&self) -> Option<V2> {
        match &self.act {
            Act::Away(_) => None,
            Act::Air(f) => f.lands.then_some(f.goal),
            _ => Some(self.body.pos),
        }
    }

    /// Takes off at once, away from `from`.
    pub fn startle(&mut self, from: V2) {
        if self.grounded() && !matches!(self.act, Act::Launch { .. }) {
            let away = self.body.pos - from;
            let course = if away.len() > 0.1 {
                away.angle()
            } else {
                self.body.heading
            };
            let t = CROUCH * 0.6;
            self.act = Act::Launch { t, course };
        }
    }

    pub fn step(&mut self, dt: f32, around: &Around, rng: &mut Rng) {
        self.clock += dt;
        let size = self.body.size;
        if let Some(from) = around.threat {
            self.startle(from);
        }
        let ease = |rate: f32| 1.0 - (-rate * dt).exp();
        let (mut speed, mut omega) = (0.0, 0.0);
        let mut spread = 0.0;
        match &mut self.act {
            Act::Away(t) => {
                *t -= dt;
                if around.leave {
                    *t = t.max(0.5);
                } else if *t <= 0.0 {
                    self.arrive(around, rng);
                }
                return;
            }
            Act::Air(_) => {
                self.fly(dt, around, rng);
                return;
            }
            Act::Launch { t, course } => {
                spread = 1.0;
                *t += dt;
                // Most of the turn happens before the jump.
                omega = (wrap(*course - self.body.heading) * 16.0).clamp(-14.0, 14.0);
                if *t >= CROUCH {
                    let course = *course;
                    self.take_off(course, around, rng);
                    return;
                }
            }
            Act::Stand(t) => {
                *t -= dt;
                if *t <= 0.0 {
                    self.act = self.next(around, rng);
                }
            }
            Act::Turn(a) => {
                let d = wrap(*a - self.body.heading);
                omega = (d * 14.0).clamp(-9.0, 9.0);
                if d.abs() < 0.1 {
                    self.act = Act::Stand(rng.range(0.05, 0.5));
                }
            }
            Act::Dash {
                left,
                speed: fast,
                curve,
            } => {
                *left -= dt;
                speed = *fast * size;
                omega = *curve;
                let ahead = self.body.pos + V2::from_angle(self.body.heading) * (size * 1.5);
                let edge = !(around.on_screen)(ahead, -size * 0.3);
                if edge || *left <= 0.0 {
                    self.act = Act::Stand(rng.range(0.1, 0.9));
                }
            }
        }
        self.stay -= dt;
        if !matches!(self.act, Act::Stand(_)) {
            self.front.stop();
            self.rear.stop();
        }
        self.front.update(dt);
        self.rear.update(dt);
        self.z -= self.z * ease(18.0);
        self.roll -= self.roll * ease(12.0);
        self.air = 0.0;
        self.spread += (spread - self.spread) * ease(if spread > 0.0 { 26.0 } else { 11.0 });
        self.body.advance(speed, omega, 28.0, dt);
    }

    /// What to do after standing for a while.
    fn next(&mut self, around: &Around, rng: &mut Rng) -> Act {
        let heading = self.body.heading;
        if self.stay <= 0.0 || around.leave {
            let course = heading + rng.gauss() * 0.5;
            return Act::Launch { t: 0.0, course };
        }
        let size = self.body.size;
        let ahead = self.body.pos + V2::from_angle(heading) * (size * 3.0);
        if !(around.on_screen)(ahead, -size * 0.3) {
            let inwards = (around.via - self.body.pos).angle();
            if wrap(inwards - heading).abs() > 0.2 {
                return Act::Turn(inwards);
            }
        }
        match rng.f() {
            x if x < 0.48 => Act::Dash {
                left: rng.range(0.12, 0.65),
                speed: rng.range(4.5, 8.5),
                curve: rng.gauss() * 1.6,
            },
            x if x < 0.72 => Act::Turn(heading + rng.gauss() * 1.3),
            x => {
                let t = rng.range(1.2, 3.6);
                let habit = if x < 0.89 {
                    &mut self.front
                } else {
                    &mut self.rear
                };
                habit.start(t - 0.3, 0.0);
                Act::Stand(t)
            }
        }
    }

    /// Flies in from outside the screen.
    fn arrive(&mut self, around: &Around, rng: &mut Rng) {
        let to = around.spot - around.exit;
        // Now and then it looks around before landing.
        let detours = rng.chance(0.15) as u8;
        let flight = self.flight(around, true, detours, to.angle(), rng);
        self.body.place(around.exit, to.angle());
        self.vel = to.norm() * (CRUISE * self.body.size);
        (self.z, self.air, self.spread) = (flight.height, 1.0, 1.0);
        self.act = Act::Air(flight);
    }

    fn take_off(&mut self, course: f32, around: &Around, rng: &mut Rng) {
        // Nearly always it leaves, rarely it only tries another place.
        let lands = !around.leave && rng.chance(0.1);
        let flight = self.flight(around, lands, 0, course, rng);
        // The jump itself.
        self.vel = V2::from_angle(course) * (5.0 * self.body.size);
        self.act = Act::Air(flight);
    }

    fn flight(&self, a: &Around, lands: bool, detours: u8, course: f32, rng: &mut Rng) -> Flight {
        Flight {
            goal: if detours > 0 {
                a.via
            } else if lands {
                a.spot
            } else {
                a.exit
            },
            detours,
            lands,
            course,
            straight: rng.range(0.25, 0.5),
            height: self.body.size * rng.range(3.0, 5.0),
            time: 0.0,
        }
    }

    fn fly(&mut self, dt: f32, around: &Around, rng: &mut Rng) {
        let size = self.body.size;
        let ease = |rate: f32| 1.0 - (-rate * dt).exp();
        let pos = self.body.pos;
        let Act::Air(f) = &mut self.act else { return };
        f.time += dt;
        if f.lands && (around.leave || f.time > 15.0) {
            (f.lands, f.detours, f.goal) = (false, 0, around.exit);
        }
        let mut to = f.goal - pos;
        if f.detours > 0 && to.len() < 6.0 * size {
            f.detours -= 1;
            f.goal = match (f.detours, f.lands) {
                (1.., _) => around.via,
                (0, true) => around.spot,
                (0, false) => around.exit,
            };
            to = f.goal - pos;
        }
        let landing = f.lands && f.detours == 0;
        if landing && to.len() < 7.0 * size && !(around.free)(f.goal) {
            // Somebody is there now: go round again.
            f.goal = around.spot;
            to = f.goal - pos;
        }
        let dist = to.len();
        if !f.lands && f.detours == 0 && !(around.on_screen)(pos, clearance(size) * 0.9) {
            self.act = Act::Away(rng.range(20.0, 60.0));
            return;
        }
        if landing && dist < 0.25 * size && self.z < 0.25 * size {
            self.body.place(pos, self.body.heading);
            self.air = 0.0;
            self.stay = rng.range(6.0, 20.0);
            self.act = Act::Stand(rng.range(0.3, 1.2));
            return;
        }

        // Straight on, then a sudden turn roughly towards the goal.
        let close = landing && dist < 11.0 * size;
        f.straight -= dt;
        if close {
            f.course += wrap(to.angle() - f.course) * ease(9.0);
        } else if f.straight <= 0.0 {
            f.straight = rng.range(0.18, 0.8);
            f.course = to.angle() + (rng.gauss() * 0.6).clamp(-1.3, 1.3);
            f.height = (f.height + rng.gauss() * 0.9 * size).clamp(2.5 * size, 5.5 * size);
        }
        let (mut speed, mut height) = (CRUISE * size, f.height);
        if landing {
            speed = speed.min(dist * 3.6 + 0.6 * size);
            height = height.min((dist - 0.2 * size).max(0.0) * 0.6);
        }
        let way = V2::from_angle(f.course);
        // It holds its heading at the end, when there is hardly any way to go.
        let turn = if landing && dist < 0.8 * size {
            0.0
        } else {
            wrap(f.course - self.body.heading)
        };
        let omega = (turn * 17.0).clamp(-20.0, 20.0);
        let b = &mut self.body;
        b.heading = wrap(b.heading + omega * dt);
        // The flight path follows the turn with a delay.
        self.vel = self.vel + (way * speed - self.vel) * ease(if close { 9.0 } else { 5.5 });
        b.pos += self.vel * dt;
        b.speed = self.vel.len();
        b.omega = omega;
        b.flex -= b.flex * ease(9.0);
        let bob = (self.clock * 2.1 * TAU).sin() * 0.12 * size * (height / size).min(1.0);
        let climb = (height + bob - self.z) * ease(if close { 7.0 } else { 4.5 });
        // No sudden leap when a landing is called off.
        self.z += climb.clamp(-18.0 * size * dt, 18.0 * size * dt);
        self.z = self.z.max(0.0);
        self.roll += ((omega * 0.045).clamp(-0.8, 0.8) - self.roll) * ease(16.0);
        self.air += (1.0 - self.air) * ease(11.0);
        self.spread += (1.0 - self.spread) * ease(30.0);
        self.front.stop();
        self.rear.stop();
        self.front.update(dt);
        self.rear.update(dt);
    }
}
