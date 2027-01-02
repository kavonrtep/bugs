//! Behaviour: where the critters go and how fast. All positions are in the
//! compositor's global logical coordinates, so critters walk between monitors.

use std::rc::Rc;

use std::f32::consts::TAU;

use crate::anatomy;
use crate::chain::{Chain, SECTIONS};
use crate::collide::{self, Kind, Solid};
use crate::fly::{self, Around, Fly};
use crate::gait::Gait;
use crate::math::*;
use crate::worm::{Home, Ledge, Terrain, Worm};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rect {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

impl Rect {
    fn contains(&self, p: V2, margin: f32) -> bool {
        p.x > self.x - margin
            && p.y > self.y - margin
            && p.x < self.x + self.w + margin
            && p.y < self.y + self.h + margin
    }
}

impl Rect {
    /// How far a point is outside; 0 within.
    pub fn distance(&self, p: V2) -> f32 {
        let dx = (self.x - p.x).max(p.x - self.x - self.w).max(0.0);
        let dy = (self.y - p.y).max(p.y - self.y - self.h).max(0.0);
        dx.hypot(dy)
    }

    /// The smallest distance of several points.
    fn nearest(&self, points: &[V2]) -> f32 {
        let distances = points.iter().map(|&p| self.distance(p));
        distances.fold(f32::INFINITY, f32::min)
    }

    pub fn perimeter(&self) -> f32 {
        2.0 * (self.w + self.h)
    }

    /// Point on the outline and the outward normal, clockwise from top left.
    pub fn border(&self, s: f32) -> (V2, V2) {
        let s = s.rem_euclid(self.perimeter());
        let (w, h) = (self.w, self.h);
        let corner = v2(self.x, self.y);
        if s < w {
            (corner + v2(s, 0.0), v2(0.0, -1.0))
        } else if s < w + h {
            (corner + v2(w, s - w), v2(1.0, 0.0))
        } else if s < 2.0 * w + h {
            (corner + v2(2.0 * w + h - s, h), v2(0.0, 1.0))
        } else {
            (corner + v2(0.0, self.perimeter() - s), v2(-1.0, 0.0))
        }
    }

    /// Outline position nearest to a point, and the distance to it.
    pub fn nearest_border(&self, p: V2) -> (f32, f32) {
        let u = (p.x - self.x).clamp(0.0, self.w);
        let v = (p.y - self.y).clamp(0.0, self.h);
        let (w, h) = (self.w, self.h);
        [u, w + v, 2.0 * w + h - u, self.perimeter() - v]
            .map(|s| (s, (self.border(s).0 - p).len()))
            .into_iter()
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap()
    }
}

/// A visible window; lists are ordered from bottom to top.
#[derive(Clone, Debug, PartialEq)]
pub struct Window {
    pub id: i64,
    pub rect: Rect,
}

/// A spot on a window's outline.
#[derive(Clone, Copy)]
struct Edge {
    window: i64,
    point: V2,
    normal: V2,
}

pub struct Trail {
    pts: Vec<V2>,
    step: f32,
}

impl Trail {
    fn len(&self) -> f32 {
        (self.pts.len() - 1) as f32 * self.step
    }

    /// Point and unit tangent at arc length `s`.
    fn at(&self, s: f32) -> (V2, V2) {
        let k = (s / self.step).clamp(0.0, (self.pts.len() - 1) as f32 - 0.001);
        let i = k as usize;
        let (a, b) = (self.pts[i], self.pts[i + 1]);
        (a.lerp(b, k.fract()), (b - a).norm())
    }

    /// Smooth curve through the control points, resampled to even spacing.
    fn through(ctrl: &[V2]) -> Trail {
        let get = |i: isize| ctrl[i.clamp(0, ctrl.len() as isize - 1) as usize];
        let mut raw = vec![];
        for i in 0..ctrl.len() as isize - 1 {
            let (a, b, c, d) = (get(i - 1), get(i), get(i + 1), get(i + 2));
            for k in 0..60 {
                let t = k as f32 / 60.0;
                let (t2, t3) = (t * t, t * t * t);
                raw.push(
                    (b * 2.0
                        + (c - a) * t
                        + (a * 2.0 - b * 5.0 + c * 4.0 - d) * t2
                        + (b * 3.0 - a - c * 3.0 + d) * t3)
                        * 0.5,
                );
            }
        }
        raw.push(get(ctrl.len() as isize - 1));
        let step = 6.0;
        let mut pts = vec![raw[0]];
        for &p in &raw[1..] {
            loop {
                let last = *pts.last().unwrap();
                let d = (p - last).len();
                if d < step {
                    break;
                }
                pts.push(last + (p - last) * (step / d));
            }
        }
        if pts.len() < 2 {
            pts.push(pts[0] + v2(step, 0.0));
        }
        Trail { pts, step }
    }
}

/// Movement state shared by all species.
pub struct Body {
    pub pos: V2,
    pub heading: f32,
    pub speed: f32,
    pub omega: f32,
    /// Smoothed turn rate: the body flexes into curves.
    pub flex: f32,
    pub size: f32,
    pub seed: f32,
    pub gait: Gait,
}

impl Body {
    pub fn new(size: f32, seed: f32, gait: Gait) -> Body {
        Body {
            pos: v2(-1e4, -1e4),
            heading: 0.0,
            speed: 0.0,
            omega: 0.0,
            flex: 0.0,
            size,
            seed,
            gait,
        }
    }

    pub fn place(&mut self, pos: V2, heading: f32) {
        self.pos = pos;
        self.heading = heading;
        self.speed = 0.0;
        self.omega = 0.0;
        self.gait.reset(pos, heading);
    }

    fn solid(&self, back: f32, front: f32, r: f32, kind: Kind) -> Solid {
        let f = V2::from_angle(self.heading) * self.size;
        Solid {
            owner: 0,
            part: 0,
            a: self.pos + f * back,
            b: self.pos + f * front,
            r: r * self.size,
            center: self.pos,
            heading: self.heading,
            size: self.size,
            give: 1.0 / (self.size * self.size),
            layer: 0,
            kind,
            moving: self.speed > 0.5 * self.size,
        }
    }

    fn pushed(&mut self, push: collide::Push, dt: f32) {
        // Fast enough to get out of the way of a running cockroach.
        let limit = 14.0 * self.size * dt;
        let len = push.shift.len();
        if len <= 0.0 {
            return;
        }
        let shift = push.shift * (limit / len).min(1.0);
        self.pos += shift;
        self.heading = wrap(self.heading + push.twist.clamp(-6.0 * dt, 6.0 * dt));
        // A nudge is walked off; in a hard shove the feet slide along.
        let walkable = 1.5 * self.size * dt;
        self.gait
            .carry(shift * (1.0 - walkable / shift.len().max(walkable)));
        self.gait.keep_reach(self.pos, self.heading);
    }

    /// `response` is how quickly speed and turn rate follow their targets.
    pub fn advance(&mut self, speed: f32, omega: f32, response: f32, dt: f32) {
        let k = 1.0 - (-response * dt).exp();
        self.speed += (speed - self.speed) * k;
        self.omega += (omega - self.omega) * k;
        self.heading = wrap(self.heading + self.omega * dt);
        self.pos += V2::from_angle(self.heading) * (self.speed * dt);
        self.flex += (self.omega - self.flex) * (1.0 - (-9.0 * dt).exp());
        self.gait
            .update(self.pos, self.heading, self.speed, self.omega, dt);
    }
}

/// A gesture made while standing still, blended in and out.
#[derive(Default)]
pub struct Habit {
    left: f32,
    /// 0..1, how far into the gesture.
    pub amount: f32,
    /// Which side does it: -1 or 1, or 0 for both.
    pub side: f32,
}

impl Habit {
    pub fn start(&mut self, seconds: f32, side: f32) {
        self.left = seconds;
        self.side = side;
    }

    pub fn stop(&mut self) {
        self.left = 0.0;
    }

    pub fn update(&mut self, dt: f32) {
        self.left -= dt;
        let target = if self.left > 0.0 { 1.0 } else { 0.0 };
        self.amount += (target - self.amount) * (1.0 - (-9.0 * dt).exp());
    }

    /// Strength of the gesture for a leg or antenna on the given side.
    pub fn on(&self, side: f32) -> f32 {
        if self.side * side < 0.0 {
            0.0
        } else {
            self.amount
        }
    }
}

enum Job {
    /// Following a trail in one direction (+1 or -1).
    Trail { trail: Rc<Trail>, s: f32, dir: f32 },
    /// Wandering alone, optionally heading back somewhere.
    Forage { goal: Option<V2>, until: f32 },
}

pub struct Ant {
    pub body: Body,
    job: Job,
    /// Seconds until it shows up; negative once active.
    delay: f32,
    pause: f32,
    next_pause: f32,
    greet_cooldown: f32,
    pace: f32,
    lateral: f32,
    wander: f32,
    fear: f32,
    forager: bool,
    /// Antenna animation clock, runs faster when excited.
    pub feel: f32,
    /// Cleaning an antenna with a front leg.
    pub groom: Habit,
    /// Size of the crumb being carried, 0 for none.
    pub crumb: f32,
    /// Seconds left following a window border; negative is a rest from it.
    hug: f32,
    hug_dir: f32,
    /// Seconds since a spider caught it.
    pub held: Option<f32>,
}

impl Ant {
    pub fn visible(&self) -> bool {
        self.delay <= 0.0
    }
}

enum Mood {
    Rest(f32),
    /// Rotating on the spot towards an angle.
    Turn(f32),
    Walk {
        goal: V2,
        burst: f32,
        gap: f32,
        fast: bool,
    },
    Away(f32),
    /// Sneaking up on ants.
    Stalk(f32),
    Pounce {
        prey: usize,
        t: f32,
        /// How far off the aim is.
        error: V2,
    },
    /// Under a window: go to an edge, creep half out, look around.
    Peek {
        edge: Edge,
        stage: u8,
        t: f32,
    },
}

pub struct Spider {
    pub body: Body,
    mood: Mood,
    pub clock: f32,
    /// Front legs lifted, feeling the air or threatening.
    pub raise: Habit,
    /// Index of the ant it has caught.
    prey: Option<usize>,
    /// Seconds until it wants to hunt again.
    sated: f32,
}

/// Cockroach or centipede: runs along edges, stops dead, hides under windows
/// and bolts when a spider comes close.
pub struct Runner {
    pub body: Body,
    mood: Mood,
    pub clock: f32,
    /// Pulling an antenna through the mouth.
    pub groom: Habit,
    /// The window it is under, or on its way to.
    under: Option<i64>,
    entered: bool,
    /// Area of that window, which covers the cockroach.
    pub cover: Option<Rect>,
    /// The long body of a centipede; `body` is then just its head.
    pub chain: Option<Chain>,
    /// Winding of a centipede: how far the head is turned off its course now,
    /// how far it goes, and the phase.
    sway: f32,
    sway_size: f32,
    sway_phase: f32,
}

pub struct World {
    pub ants: Vec<Ant>,
    /// Cockroaches first, then centipedes.
    pub runners: Vec<Runner>,
    pub worms: Vec<Worm>,
    pub flies: Vec<Fly>,
    roach_count: usize,
    pub spiders: Vec<Spider>,
    pub time: f32,
    rng: Rng,
    screens: Vec<Rect>,
    windows: Vec<Window>,
    trail: Option<Rc<Trail>>,
    trail_until: f32,
    /// Share of the critters allowed out, 0..1.
    activity: f32,
    #[cfg(test)]
    no_collisions: bool,
}

/// How many of `n` critters may be out; never drops a species entirely.
fn quota(n: usize, activity: f32) -> usize {
    (n as f32 * activity).ceil() as usize
}

pub struct Config {
    pub ants: usize,
    pub roaches: usize,
    pub centipedes: usize,
    pub worms: usize,
    pub flies: usize,
    pub spiders: usize,
    pub scale: f32,
    pub warm: f32,
    /// Share of the critters kept when on battery, 0..1.
    pub battery: f32,
    /// Frame rate limit on battery; 0 means none.
    pub battery_fps: f32,
    /// Behave as if on battery all the time.
    pub saver: bool,
    /// Strength of the light outline, 0..1.
    pub edge: f32,
}

impl World {
    pub fn new(cfg: &Config, seed: u64) -> World {
        let mut rng = Rng::new(seed);
        let ants = (0..cfg.ants)
            .map(|_| {
                let size = 27.0 * cfg.scale * rng.range(0.84, 1.16);
                Ant {
                    body: Body::new(size, rng.f() * 100.0, Gait::new(anatomy::ant_gait(size))),
                    job: Job::Forage {
                        goal: None,
                        until: 0.0,
                    },
                    delay: rng.range(0.0, 14.0),
                    pause: 0.0,
                    next_pause: rng.range(1.0, 8.0),
                    greet_cooldown: 0.0,
                    pace: rng.range(3.4, 5.2),
                    lateral: 0.0,
                    wander: 0.0,
                    fear: 0.0,
                    forager: rng.chance(0.4),
                    feel: rng.f() * 50.0,
                    groom: Habit::default(),
                    crumb: 0.0,
                    hug: -2.0,
                    hug_dir: 1.0,
                    held: None,
                }
            })
            .collect();
        let spiders = (0..cfg.spiders)
            .map(|i| {
                let size = 46.0 * cfg.scale * rng.range(0.85, 1.15);
                Spider {
                    body: Body::new(size, rng.f() * 100.0, Gait::new(anatomy::spider_gait(size))),
                    mood: Mood::Away(3.0 + 9.0 * i as f32),
                    clock: rng.f() * 50.0,
                    raise: Habit::default(),
                    prey: None,
                    sated: rng.range(4.0, 20.0),
                }
            })
            .collect();
        let runners = (0..cfg.roaches + cfg.centipedes)
            .map(|i| {
                let long = i >= cfg.roaches;
                let nth = if long { i - cfg.roaches } else { i };
                let size = cfg.scale * rng.range(0.8, 1.15) * if long { 40.0 } else { 60.0 };
                let mut gait = anatomy::roach_gait(size);
                if long {
                    gait.legs.clear(); // They are on the chain.
                }
                Runner {
                    body: Body::new(size, rng.f() * 100.0, Gait::new(gait)),
                    chain: long.then(|| Chain::new(size)),
                    sway: 0.0,
                    sway_size: 0.0,
                    sway_phase: 0.0,
                    mood: Mood::Away(1.5 + 6.0 * nth as f32),
                    clock: rng.f() * 50.0,
                    groom: Habit::default(),
                    under: None,
                    entered: false,
                    cover: None,
                }
            })
            .collect();
        let worms = (0..cfg.worms)
            .map(|i| {
                let len = 72.0 * cfg.scale * rng.range(0.8, 1.2);
                Worm::new(len, rng.f() * 100.0, 1.0 + 9.0 * i as f32)
            })
            .collect();
        let flies = (0..cfg.flies)
            .map(|i| {
                let size = 30.0 * cfg.scale * rng.range(0.88, 1.14);
                Fly::new(size, rng.f() * 100.0, 2.0 + 7.0 * i as f32)
            })
            .collect();
        World {
            ants,
            runners,
            worms,
            flies,
            roach_count: cfg.roaches,
            spiders,
            time: 0.0,
            rng,
            screens: vec![],
            windows: vec![],
            trail: None,
            trail_until: 0.0,
            activity: 1.0,
            #[cfg(test)]
            no_collisions: false,
        }
    }

    /// Lets only a share of the critters out. The surplus walks off by itself.
    pub fn set_activity(&mut self, activity: f32) {
        self.activity = activity;
    }

    pub fn set_screens(&mut self, screens: Vec<Rect>) {
        if screens != self.screens {
            self.screens = screens;
            self.trail = None;
        }
    }

    pub fn set_windows(&mut self, windows: Vec<Window>) {
        if windows != self.windows {
            // A fly takes off when the window below it moves or goes away.
            let below = |list: &[Window], p: V2| {
                let window = list.iter().rev().find(|w| w.rect.contains(p, 0.0));
                window.map(|w| (w.id, w.rect))
            };
            for fly in &mut self.flies {
                let p = fly.body.pos;
                if below(&self.windows, p) != below(&windows, p) {
                    fly.startle(p);
                }
            }
            self.windows = windows;
            // Ants find a new route soon; those under way finish the old one.
            let soon = self.time + self.rng.range(2.0, 6.0);
            self.trail_until = self.trail_until.min(soon);
        }
    }

    pub fn step(&mut self, dt: f32) {
        if self.screens.is_empty() {
            return;
        }
        self.time += dt;
        if self.trail.is_none() || self.time > self.trail_until {
            self.trail = Some(Rc::new(self.make_trail()));
            self.trail_until = self.time + self.rng.range(90.0, 240.0);
        }
        self.step_spiders(dt);
        self.step_runners(dt);
        self.step_worms(dt);
        self.step_ants(dt);
        self.step_flies(dt);
        #[cfg(test)]
        if self.no_collisions {
            return;
        }
        self.collide(dt);
    }

    /// The bodies that can bump into each other. Owners are numbered ants,
    /// runners, spiders, worms, flies.
    fn solids(&self) -> Vec<Solid> {
        let still = |mood: &Mood| matches!(mood, Mood::Rest(_));
        let mut out = vec![];
        let mut add = |owner, part, s: Solid| out.push(Solid { owner, part, ..s });
        let mut owner = 0;
        for a in &self.ants {
            if a.visible() && a.held.is_none() {
                let mut s = a.body.solid(-0.36, 0.34, 0.135, Kind::Ant);
                if a.pause > 0.0 {
                    s.give *= 0.4;
                }
                add(owner, 0, s);
            }
            owner += 1;
        }
        for r in &self.runners {
            owner += 1;
            if !r.visible() {
                continue;
            }
            let below = r.under.unwrap_or(0) + 1;
            let mut s = r.body.solid(-0.34, 0.30, 0.20, Kind::Runner);
            if still(&r.mood) {
                s.give *= 0.3;
            }
            if let Some(chain) = &r.chain {
                for k in 0..SECTIONS {
                    let joints = Chain::section(k);
                    s.a = chain.joints[*joints.start()];
                    s.b = chain.joints[*joints.end()];
                    s.center = s.a.lerp(s.b, 0.5);
                    s.heading = chain.heading(*joints.end());
                    s.r = 0.13 * r.body.size;
                    let inside = r.cover.is_some_and(|c| c.distance(s.center) == 0.0);
                    s.layer = if inside { below } else { 0 };
                    add(owner - 1, k, s);
                }
                continue;
            }
            if r.hidden() {
                s.layer = below;
                if matches!(r.mood, Mood::Peek { stage: 1.., .. }) {
                    // Only the head is out in the open, and it stays put.
                    s = r.body.solid(0.34, 0.34, 0.17, Kind::Runner);
                    s.give = 0.0;
                }
            }
            add(owner - 1, 0, s);
        }
        for sp in &self.spiders {
            if sp.visible() {
                let kind = match sp.mood {
                    Mood::Pounce { .. } => Kind::Pouncing,
                    _ => Kind::Spider,
                };
                let mut s = sp.body.solid(-0.38, 0.30, 0.24, kind);
                if still(&sp.mood) {
                    s.give *= 0.3;
                }
                add(owner, 0, s);
            }
            owner += 1;
        }
        for w in &self.worms {
            if w.visible() && !w.falling() && !w.hiding() {
                let [a, center, b] = w.outline();
                // It holds on to its edge; the others have to give way.
                let s = Solid {
                    owner,
                    part: 0,
                    a,
                    b,
                    r: 0.08 * w.len,
                    center,
                    heading: (b - a).angle(),
                    size: w.len,
                    give: 0.0,
                    layer: 0,
                    kind: Kind::Worm,
                    moving: false,
                };
                add(owner, 0, s);
            }
            owner += 1;
        }
        for f in &self.flies {
            if f.grounded() {
                add(owner, 0, f.body.solid(-0.38, 0.38, 0.17, Kind::Fly));
            }
            owner += 1;
        }
        out
    }

    fn collide(&mut self, dt: f32) {
        let solids = self.solids();
        let pushes = collide::separate(&solids, dt);
        let runners = self.ants.len();
        let spiders = runners + self.runners.len();
        let worms = spiders + self.spiders.len();
        let flies = worms + self.worms.len();
        for (s, push) in solids.iter().zip(pushes) {
            let i = s.owner;
            if i >= flies {
                self.flies[i - flies].body.pushed(push, dt);
            } else if i >= worms {
                continue;
            } else if i >= spiders {
                self.spiders[i - spiders].body.pushed(push, dt);
            } else if i >= runners {
                let r = &mut self.runners[i - runners];
                if let Some(chain) = &mut r.chain {
                    chain.shove(s.part, push.shift);
                }
                if s.part == 0 {
                    r.body.pushed(push, dt);
                }
            } else {
                self.ants[i].body.pushed(push, dt);
            }
        }
    }

    /// Where the big critters are and where they are heading, except one
    /// (numbered as in `solids`).
    fn occupied(&self, skip: usize) -> Vec<(V2, f32)> {
        let goal = |mood: &Mood| match mood {
            Mood::Walk { goal, .. } => Some(*goal),
            Mood::Peek { edge, .. } => Some(edge.point),
            _ => None,
        };
        let mut out = vec![];
        let mut owner = self.ants.len();
        for r in &self.runners {
            if r.visible() && owner != skip {
                let reach = r.body.size * 0.9;
                out.push((r.body.pos, reach));
                out.extend(goal(&r.mood).map(|g| (g, reach)));
                if let Some(chain) = &r.chain {
                    out.extend(chain.joints.iter().step_by(5).map(|&p| (p, reach * 0.6)));
                }
            }
            owner += 1;
        }
        for sp in &self.spiders {
            if sp.visible() && owner != skip {
                let reach = sp.body.size * 1.6;
                out.push((sp.body.pos, reach));
                out.extend(goal(&sp.mood).map(|g| (g, reach)));
            }
            owner += 1;
        }
        let worms = self.worms.iter().filter(|w| w.visible());
        out.extend(worms.map(|w| (w.outline()[1], w.len * 0.4)));
        out
    }

    fn step_flies(&mut self, dt: f32) {
        if self.flies.is_empty() {
            return;
        }
        let quota = quota(self.flies.len(), self.activity);
        let occupied = self.occupied(usize::MAX);
        let ants = self.ants.iter().filter(|a| a.visible());
        let ants: Vec<V2> = ants.map(|a| a.body.pos).collect();
        // Anything big that comes close, at the distance it is noticed.
        let spiders = self.spiders.iter().filter(|s| s.visible());
        let mut scary: Vec<(V2, f32)> = spiders.map(|s| (s.body.pos, s.body.size * 2.6)).collect();
        for r in self.runners.iter().filter(|r| r.visible() && !r.hidden()) {
            scary.extend(r.outline().iter().map(|&p| (p, r.body.size * 0.9)));
        }
        let mut flies = std::mem::take(&mut self.flies);
        for i in 0..flies.len() {
            let (pos, size) = (flies[i].body.pos, flies[i].body.size);
            let others = flies.iter().enumerate().filter(|(j, _)| *j != i);
            let others: Vec<V2> = others.filter_map(|(_, f)| f.claim()).collect();
            let apart = |list: &[V2], p: V2, d: f32| list.iter().all(|&q| (q - p).len() > d);
            let free = |p: V2| {
                is_free(p, size, &occupied)
                    && apart(&ants, p, 1.4 * size)
                    && apart(&others, p, 3.0 * size)
            };
            let mut spot = self.inside_point();
            for _ in 0..8 {
                if free(spot) {
                    break;
                }
                spot = self.inside_point();
            }
            let via = self.inside_point();
            // In and out by an edge close by, not across the whole screen.
            let near = if flies[i].visible() { pos } else { spot };
            let exit = self.exit_near(near, fly::clearance(size));
            let big = scary.iter().find(|&&(p, r)| (p - pos).len() < r);
            // An ant has to bump into it.
            let ant = || ants.iter().find(|&&p| (p - pos).len() < 0.75 * size);
            let threat = big.map(|t| t.0).or_else(|| ant().copied());
            let mut rng = std::mem::replace(&mut self.rng, Rng::new(0));
            let around = Around {
                spot,
                via,
                exit,
                free: &free,
                on_screen: &|p, margin| self.on_screen(p, margin),
                threat,
                leave: i >= quota,
            };
            flies[i].step(dt, &around, &mut rng);
            self.rng = rng;
        }
        self.flies = flies;
    }

    fn step_worms(&mut self, dt: f32) {
        let quota = quota(self.worms.len(), self.activity);
        // Spiders nearby and anything big running past.
        let spiders = self.spiders.iter().filter(|s| s.visible());
        let mut scary: Vec<(V2, f32)> = spiders.map(|s| (s.body.pos, s.body.size * 2.4)).collect();
        let runners = self.runners.iter().filter(|r| r.visible() && !r.hidden());
        let runners = runners.filter(|r| r.body.speed > 2.0 * r.body.size);
        scary.extend(runners.map(|r| (r.body.pos, r.body.size * 1.5)));

        let bodies: Vec<Option<[V2; 3]>> = self
            .worms
            .iter()
            .map(|w| w.visible().then(|| w.outline()))
            .collect();
        // Edges that can be stepped on; small windows are left alone.
        let longest = self.worms.iter().map(|w| w.len).fold(0.0, f32::max);
        let windows = self.windows.iter();
        let windows = windows.filter(|w| w.rect.w.min(w.rect.h) > 2.5 * longest);
        let homes = windows.map(|w| Home::Window(w.id));
        let homes = homes.chain((0..self.screens.len()).map(Home::Screen));
        let ledges: Vec<_> = homes.filter_map(|h| Some((h, self.ledge(h)?))).collect();
        let mut worms = std::mem::take(&mut self.worms);
        for (i, w) in worms.iter_mut().enumerate() {
            // Distance to the nearest of the other inchworms.
            let apart = |p: V2| {
                let others = bodies.iter().enumerate().filter(|(j, _)| *j != i);
                let points = others.filter_map(|(_, b)| *b).flatten();
                points.map(|q| (q - p).len()).fold(f32::INFINITY, f32::min)
            };
            if !w.visible() {
                w.delay -= dt;
                if i >= quota {
                    w.delay = w.delay.max(0.5);
                } else if w.visible() {
                    self.settle_worm(w);
                    let (spot, ..) = w.ledge.at(w.front());
                    if apart(spot) < 1.5 * w.len {
                        w.delay = 0.5; // Taken, try elsewhere.
                    }
                }
                continue;
            }
            // The window may have moved, or be gone.
            match self.ledge(w.home) {
                Some(ledge) => w.ledge = ledge,
                None => w.fall(),
            }
            let [rear, middle, front] = w.outline();
            let scared = scary.iter().any(|&(p, r)| (p - middle).len() < r);
            let leave = self.time > w.until || i >= quota;
            let mut rng = std::mem::replace(&mut self.rng, Rng::new(0));
            let (home, len) = (w.home, w.len);
            let ledge = w.ledge;
            let now = apart(ledge.at(w.front()).0);
            let ok = |on: Home, s: f32| {
                // Don't walk into another one; moving away is fine.
                let Some(edge) = (if on == home {
                    Some(ledge)
                } else {
                    self.ledge(on)
                }) else {
                    return false;
                };
                let next = apart(edge.at(s).0);
                let clear = next > 0.9 * len || (on == home && next >= now);
                clear && self.worm_can_walk(on, s, len)
            };
            let land = Terrain {
                ledges: &ledges,
                ok: &ok,
            };
            let stays = w.step(dt, scared, leave, &land, &mut rng);
            self.rng = rng;
            let seen = [rear, middle, front]
                .iter()
                .any(|&p| self.on_screen(p, w.len));
            if !stays || (w.falling() && !seen) {
                w.delay = self.rng.range(4.0, 16.0);
            }
        }
        self.worms = worms;
    }

    fn ledge(&self, home: Home) -> Option<Ledge> {
        match home {
            Home::Window(id) => {
                let window = self.windows.iter().find(|w| w.id == id)?;
                Some(Ledge {
                    rect: window.rect,
                    inside: false,
                })
            }
            Home::Screen(n) => {
                let rect = *self.screens.get(n)?;
                Some(Ledge { rect, inside: true })
            }
        }
    }

    /// Whether the edge is in view there, with room for the loop.
    fn worm_can_walk(&self, home: Home, s: f32, len: f32) -> bool {
        match home {
            Home::Window(id) => {
                let index = self.windows.iter().position(|w| w.id == id);
                index.is_some_and(|i| self.edge_at(i, s, len * 0.42).is_some())
            }
            Home::Screen(_) => true,
        }
    }

    /// Finds an edge for an inchworm to come out on.
    fn settle_worm(&mut self, w: &mut Worm) {
        let len = w.len;
        let mut home = None;
        if self.rng.chance(0.75) {
            let big = |w: &Window| w.rect.w.min(w.rect.h) > 2.5 * len;
            if let Some(e) = self.window_edge(None, len * 0.42, big) {
                home = Some((Home::Window(e.window), e.point));
            }
        }
        let (home, point) = home.unwrap_or_else(|| {
            let n = self.rng.index(self.screens.len());
            let rect = self.screens[n];
            let s = self.rng.f() * rect.perimeter();
            (Home::Screen(n), rect.border(s).0)
        });
        let ledge = self.ledge(home).unwrap();
        let s = ledge.rect.nearest_border(point).0;
        let dir = if self.rng.chance(0.5) { 1.0 } else { -1.0 };
        w.until = self.time + self.rng.range(120.0, 400.0);
        w.place(home, ledge, s, dir);
    }

    /// The nearest ant a spider could go after.
    fn nearest_prey(&self, from: V2) -> Option<(usize, f32)> {
        self.ants
            .iter()
            .enumerate()
            .filter(|(_, a)| a.visible() && a.held.is_none())
            .filter(|(_, a)| self.on_screen(a.body.pos, -20.0))
            .map(|(i, a)| (i, (a.body.pos - from).len()))
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }

    fn on_screen(&self, p: V2, margin: f32) -> bool {
        self.screens.iter().any(|r| r.contains(p, margin))
    }

    fn inside_point(&mut self) -> V2 {
        let r = self.screens[self.rng.index(self.screens.len())];
        v2(
            r.x + r.w * self.rng.range(0.08, 0.92),
            r.y + r.h * self.rng.range(0.08, 0.92),
        )
    }

    /// A point just outside the visible area, never in the middle of a
    /// neighbouring monitor.
    fn outside_point(&mut self, dist: f32) -> V2 {
        for _ in 0..50 {
            let r = self.screens[self.rng.index(self.screens.len())];
            let (u, v) = (self.rng.range(0.08, 0.92), self.rng.index(4));
            let p = match v {
                0 => v2(r.x + r.w * u, r.y - dist),
                1 => v2(r.x + r.w * u, r.y + r.h + dist),
                2 => v2(r.x - dist, r.y + r.h * u),
                _ => v2(r.x + r.w + dist, r.y + r.h * u),
            };
            if !self.on_screen(p, dist * 0.9) {
                return p;
            }
        }
        let r = self.screens[0];
        v2(r.x + r.w * 0.5, r.y - dist)
    }

    /// Whether another window lies over this spot of the given window.
    fn covered(&self, index: usize, p: V2) -> bool {
        self.windows[index + 1..]
            .iter()
            .any(|w| w.rect.contains(p, 0.0))
    }

    /// Checks that an outline spot can be seen, with `room` pixels of screen
    /// in front of it.
    fn edge_at(&self, index: usize, s: f32, room: f32) -> Option<Edge> {
        let w = &self.windows[index];
        let (point, normal) = w.rect.border(s);
        let open = self.on_screen(point + normal * room, 0.0)
            && self.on_screen(point - normal * 3.0, 0.0)
            && !self.covered(index, point + normal * 3.0)
            && !self.covered(index, point - normal * 3.0);
        open.then_some(Edge {
            window: w.id,
            point,
            normal,
        })
    }

    /// A random visible window edge; with `near`, one of the closer ones.
    /// `fits` can rule windows out.
    fn window_edge(
        &mut self,
        near: Option<V2>,
        room: f32,
        fits: impl Fn(&Window) -> bool,
    ) -> Option<Edge> {
        let mut best: Option<(f32, Edge)> = None;
        for _ in 0..8 {
            if self.windows.is_empty() {
                return None;
            }
            let i = self.rng.index(self.windows.len());
            let s = self.rng.f() * self.windows[i].rect.perimeter();
            if !fits(&self.windows[i]) {
                continue;
            }
            let Some(edge) = self.edge_at(i, s, room) else {
                continue;
            };
            let d = near.map_or(0.0, |p| (edge.point - p).len());
            if best.as_ref().is_none_or(|b| d < b.0) {
                best = Some((d, edge));
            }
        }
        best.map(|b| b.1)
    }

    /// The visible window border within `reach` of a point: its window's
    /// rectangle and the position along it.
    fn border_near(&self, p: V2, reach: f32) -> Option<(Rect, f32)> {
        for w in self.windows.iter().rev() {
            let (s, d) = w.rect.nearest_border(p);
            if d < reach {
                return Some((w.rect, s));
            }
            if w.rect.contains(p, 0.0) {
                break; // Whatever is below can't be seen here.
            }
        }
        None
    }

    /// A place to run to along window borders and screen edges.
    fn edge_point(&mut self, from: V2) -> V2 {
        if self.rng.chance(0.55) {
            // Further along the border it is already at, if any.
            if let Some((r, s)) = self.border_near(from, 45.0) {
                let normal = r.border(s).1;
                for _ in 0..4 {
                    let (p, n) = r.border(self.rng.f() * r.perimeter());
                    let p = p + n * self.rng.range(8.0, 22.0);
                    if n == normal && self.on_screen(p, 0.0) {
                        return p;
                    }
                }
            }
            if let Some(e) = self.window_edge(None, 25.0, |_| true) {
                return e.point + e.normal * self.rng.range(8.0, 22.0);
            }
        }
        self.screen_edge_point(from)
    }

    /// A point close to a screen edge. Usually further along the edge the
    /// critter is already near, so that it follows the edge.
    fn screen_edge_point(&mut self, from: V2) -> V2 {
        let here = self.screens.iter().copied().find(|r| r.contains(from, 0.0));
        let near = 90.0;
        let mut side = self.rng.index(4);
        let r = match here {
            Some(r) if self.rng.chance(0.85) => {
                let gaps = [
                    from.y - r.y,
                    r.y + r.h - from.y,
                    from.x - r.x,
                    r.x + r.w - from.x,
                ];
                if self.rng.chance(0.7) {
                    side = gaps.iter().position(|&g| g < near).unwrap_or(side);
                }
                r
            }
            _ => self.screens[self.rng.index(self.screens.len())],
        };
        let (u, inset) = (self.rng.range(0.03, 0.97), self.rng.range(22.0, 50.0));
        match side {
            0 => v2(r.x + r.w * u, r.y + inset),
            1 => v2(r.x + r.w * u, r.y + r.h - inset),
            2 => v2(r.x + inset, r.y + r.h * u),
            _ => v2(r.x + r.w - inset, r.y + r.h * u),
        }
    }

    /// Appends a winding path from the last point to `to`.
    fn wind(&mut self, ctrl: &mut Vec<V2>, to: V2) {
        let from = *ctrl.last().unwrap();
        let d = to - from;
        let n = (d.len() / 170.0).ceil().max(1.0);
        let side = d.norm().perp();
        for k in 1..n as i32 {
            let bend = self.rng.gauss() * d.len().min(700.0) * 0.07;
            ctrl.push(from.lerp(to, k as f32 / n) + side * bend);
        }
        ctrl.push(to);
    }

    /// The nearest of a few random points outside the screens.
    fn exit_near(&mut self, p: V2, dist: f32) -> V2 {
        let options: Vec<V2> = (0..5).map(|_| self.outside_point(dist)).collect();
        let far = |q: &V2| (*q - p).len();
        options
            .into_iter()
            .min_by(|a, b| far(a).total_cmp(&far(b)))
            .unwrap()
    }

    /// A trail that follows a window border for a good part of its way.
    fn make_border_trail(&mut self) -> Option<Trail> {
        let start = self.window_edge(None, 12.0, |w| w.rect.w.min(w.rect.h) > 120.0)?;
        let index = self.windows.iter().position(|w| w.id == start.window)?;
        let rect = self.windows[index].rect;
        let s0 = rect.nearest_border(start.point).0;
        let run = rect.perimeter() * self.rng.range(0.25, 0.65);
        let dir = if self.rng.chance(0.5) { 1.0 } else { -1.0 };
        let mut along = vec![];
        let mut done = 0.0;
        while done < run {
            let Some(e) = self.edge_at(index, s0 + dir * done, 12.0) else {
                break;
            };
            along.push(e.point + e.normal * (3.0 + self.rng.gauss() * 2.5));
            done += 70.0;
        }
        if along.len() < 4 {
            return None;
        }
        let entry = self.exit_near(along[0], 50.0);
        let mut ctrl = vec![entry];
        self.wind(&mut ctrl, along[0]);
        ctrl.extend(&along[1..]);
        let exit = self.exit_near(*along.last().unwrap(), 50.0);
        self.wind(&mut ctrl, exit);
        Some(Trail::through(&ctrl))
    }

    fn make_trail(&mut self) -> Trail {
        if self.rng.chance(0.8) {
            for _ in 0..6 {
                if let Some(trail) = self.make_border_trail() {
                    return trail;
                }
            }
        }
        let a = self.outside_point(50.0);
        let mut b = self.outside_point(50.0);
        for _ in 0..20 {
            if (b - a).len() > 900.0 {
                break;
            }
            b = self.outside_point(50.0);
        }
        let side = (b - a).norm().perp();
        let bend = (b - a).len() * 0.13;
        let mut ctrl = vec![a];
        for k in 1..5 {
            let p = a.lerp(b, k as f32 / 5.0) + side * (self.rng.gauss() * bend);
            ctrl.push(p);
        }
        ctrl.push(b);
        Trail::through(&ctrl)
    }

    fn spawn_ant(&mut self, i: usize) {
        let forager = self.ants[i].forager;
        if forager {
            let pos = self.outside_point(30.0);
            let goal = self.inside_point();
            let until = self.time + self.rng.range(30.0, 120.0);
            let crumb = self.random_crumb(0.12);
            let a = &mut self.ants[i];
            a.crumb = crumb;
            a.body.place(pos, (goal - pos).angle());
            a.job = Job::Forage {
                goal: Some(goal),
                until,
            };
        } else {
            let trail = self.trail.clone().unwrap();
            let dir = if self.rng.chance(0.5) { 1.0 } else { -1.0 };
            let s = if dir > 0.0 { 0.0 } else { trail.len() };
            let (p, t) = trail.at(s);
            // Food travels one way, towards the nest.
            let crumb = self.random_crumb(if dir < 0.0 { 0.45 } else { 0.0 });
            let a = &mut self.ants[i];
            a.crumb = crumb;
            a.body.place(p, (t * dir).angle());
            a.job = Job::Trail { trail, s, dir };
        }
    }

    fn random_crumb(&mut self, chance: f32) -> f32 {
        if self.rng.chance(chance) {
            self.rng.range(0.09, 0.17)
        } else {
            0.0
        }
    }

    fn step_ants(&mut self, dt: f32) {
        let mut others: Vec<(V2, f32, bool)> = self
            .ants
            .iter()
            .map(|a| (a.body.pos, a.body.heading, a.visible() && a.held.is_none()))
            .collect();
        let mut threats: Vec<(V2, f32, f32)> = self
            .spiders
            .iter()
            .filter(|s| !matches!(s.mood, Mood::Away(_)))
            .map(|s| match s.mood {
                // Ants don't notice it sneaking up.
                Mood::Stalk(_) => (s.body.pos, s.body.size * 0.6, 0.0),
                _ => (s.body.pos, s.body.size, s.body.speed),
            })
            .collect();
        // Ants only step aside for the others.
        let roaches = self.runners.iter().filter(|r| r.visible() && !r.hidden());
        for r in roaches {
            let speed = r.body.speed;
            match &r.chain {
                Some(chain) => {
                    let joints = chain.joints.iter().step_by(3);
                    threats.extend(joints.map(|&p| (p, r.body.size * 0.26, speed)));
                }
                None => threats.push((r.body.pos, r.body.size * 0.36, speed)),
            }
        }
        for w in self.worms.iter().filter(|w| w.visible()) {
            threats.extend(w.outline().map(|p| (p, w.len * 0.13, 0.0)));
        }
        for f in self.flies.iter().filter(|f| f.grounded()) {
            threats.push((f.body.pos, f.body.size * 0.36, 0.0));
        }
        let quota = quota(self.ants.len(), self.activity);

        for i in 0..self.ants.len() {
            if let Some(t) = &mut self.ants[i].held {
                *t += dt; // The spider moves it.
                continue;
            }
            if self.ants[i].delay > 0.0 {
                self.ants[i].delay -= dt;
                if i >= quota {
                    // Stay home, but be ready when activity picks up again.
                    self.ants[i].delay = self.ants[i].delay.max(0.5);
                } else if self.ants[i].delay <= 0.0 {
                    self.spawn_ant(i);
                    // Wait if another ant still stands at the start.
                    let body = &self.ants[i].body;
                    let (pos, heading, near) = (body.pos, body.heading, body.size * 1.3);
                    if others.iter().any(|o| o.2 && (o.0 - pos).len() < near) {
                        self.ants[i].delay = 0.4;
                    } else {
                        others[i] = (pos, heading, true);
                    }
                }
                continue;
            }
            let on_screen = self.on_screen(self.ants[i].body.pos, 20.0);
            let border = self.border_near(self.ants[i].body.pos, self.ants[i].body.size);
            let far_out = !self.on_screen(self.ants[i].body.pos, 300.0);
            let (rand_in, rand_out) = (self.inside_point(), self.outside_point(60.0));
            let (time, rng) = (self.time, &mut self.rng);
            let ant = &mut self.ants[i];
            let size = ant.body.size;
            let pos = ant.body.pos;
            let fwd = V2::from_angle(ant.body.heading);

            // Noise that drifts smoothly instead of jittering every frame.
            let kick = dt.sqrt();
            ant.wander += -ant.wander * 1.6 * dt + rng.gauss() * 2.6 * kick;
            ant.lateral += -ant.lateral * 0.7 * dt + rng.gauss() * size * 0.42 * kick;

            let mut finished = far_out;
            // Where the ant wants to get in the longer run.
            let mut course = None;
            let mut desired = match &mut ant.job {
                Job::Trail { trail, s, dir } => {
                    let (here, tangent) = trail.at(*s);
                    let along = (pos - here).dot(tangent).clamp(-20.0, 20.0);
                    *s = (*s + along).clamp(0.0, trail.len());
                    finished |= if *dir > 0.0 {
                        *s > trail.len() - 4.0
                    } else {
                        *s < 4.0
                    };
                    let (p, t) = trail.at(*s + *dir * size * 1.6);
                    course = Some((trail.at(*s + *dir * size * 11.0).0 - pos).angle());
                    // Two-way traffic mostly keeps to its own side.
                    let lane = ant.lateral + size * 0.22 * *dir;
                    Some(((p + t.perp() * lane) - pos).angle())
                }
                Job::Forage { goal, until } => {
                    if i >= quota {
                        *until = until.min(time);
                    }
                    if goal.is_none() && !on_screen {
                        if time > *until {
                            finished = true;
                        } else {
                            *goal = Some(rand_in);
                        }
                    }
                    if goal.is_none() && time > *until {
                        *goal = Some(rand_out);
                    }
                    if goal.is_some_and(|g| (g - pos).len() < 60.0) {
                        *goal = None;
                    }
                    // Now and then follow a window border for a while.
                    ant.hug -= dt;
                    match (*goal, border) {
                        (Some(g), _) => Some((g - pos).angle()),
                        (None, Some((r, s))) => {
                            if ant.hug < -2.5 {
                                let (_, n) = r.border(s);
                                ant.hug = rng.range(-2.0, 11.0);
                                ant.hug_dir = if fwd.dot(n.perp()) > 0.0 { 1.0 } else { -1.0 };
                            }
                            let ahead = r.border(s + ant.hug_dir * size * 1.4).0;
                            (ant.hug > 0.0).then(|| (ahead - pos).angle())
                        }
                        _ => None,
                    }
                }
            };
            if finished {
                ant.delay = rng.range(0.3, 6.0);
                ant.body.pos = v2(-1e4, -1e4);
                continue;
            }

            let mut target = ant.pace * size;
            let mut omega = ant.wander * if desired.is_some() { 0.7 } else { 1.0 };

            // Run from anything big, especially when it moves.
            ant.fear = (ant.fear - dt * 0.8).max(0.0);
            for &(sp, ssize, sspeed) in &threats {
                let away = pos - sp;
                let radius = ssize * if sspeed > 30.0 { 3.6 } else { 2.5 };
                if away.len() < radius {
                    let out = away.norm();
                    let mut flee = out;
                    if sspeed > 30.0 {
                        ant.fear = 1.0;
                    } else {
                        // It sits still: walk around it, on the side that
                        // leads where the ant was going.
                        let wish = course.or(desired).map_or(fwd, V2::from_angle);
                        let around = out.perp();
                        let around = if around.dot(wish) < 0.0 {
                            -around
                        } else {
                            around
                        };
                        let depth = 1.0 - away.len() / radius;
                        flee = around + out * (depth * 2.5);
                        ant.fear = ant.fear.max(0.4);
                    }
                    desired = Some(flee.angle());
                    ant.pause = 0.0;
                }
            }
            target *= 1.0 + 0.8 * ant.fear;

            // Meet and avoid other ants.
            ant.greet_cooldown -= dt;
            for (j, &(p, h, visible)) in others.iter().enumerate() {
                let d = p - pos;
                let dist = d.len();
                if j == i || !visible || dist > size * 1.25 || dist < 0.01 {
                    continue;
                }
                let ahead = d.dot(fwd) / dist;
                if ahead > 0.2 {
                    let side = d.dot(fwd.perp());
                    let push = 1.0 - dist / (size * 1.25);
                    omega -= if side >= 0.0 { 9.0 } else { -9.0 } * push;
                    target *= 1.0 - 0.6 * push;
                    let head_on = fwd.dot(V2::from_angle(h)) < -0.3;
                    if head_on && ahead > 0.7 && ant.greet_cooldown <= 0.0 && ant.fear < 0.1 {
                        ant.greet_cooldown = 2.5;
                        if rng.chance(0.45) {
                            ant.pause = rng.range(0.2, 0.7);
                        }
                    }
                }
            }

            // Stop-and-go.
            if ant.pause > 0.0 {
                ant.pause -= dt;
                target = 0.0;
                omega *= 0.12;
                desired = None;
            } else {
                ant.next_pause -= dt;
                if ant.next_pause <= 0.0 && ant.fear < 0.1 {
                    let forager = ant.forager;
                    ant.pause = rng.range(0.15, if forager { 1.6 } else { 0.5 });
                    ant.next_pause = if forager {
                        rng.range(0.8, 5.0)
                    } else {
                        rng.range(4.0, 16.0)
                    };
                    if forager && ant.crumb == 0.0 && rng.chance(0.35) {
                        ant.pause = rng.range(1.6, 3.8);
                        let side = if rng.chance(0.5) { 1.0 } else { -1.0 };
                        ant.groom.start(ant.pause - 0.35, side);
                    }
                    // Foragers often set off in a new direction.
                    if forager {
                        ant.wander += rng.gauss() * 2.5;
                    }
                }
            }

            if ant.pause <= 0.0 {
                ant.groom.left = 0.0;
            }
            ant.groom.update(dt);
            if let Some(a) = desired {
                omega += (wrap(a - ant.body.heading) * 6.5).clamp(-8.0, 8.0);
            }
            // Slow down in tight turns.
            target *= 1.0 / (1.0 + 0.07 * omega.abs());
            ant.feel += dt * if ant.pause > 0.0 { 1.7 } else { 1.0 };
            ant.body.advance(target, omega, 14.0, dt);
        }
    }

    fn step_spiders(&mut self, dt: f32) {
        let quota = quota(self.spiders.len(), self.activity);
        let roaches: Vec<V2> = self
            .runners
            .iter()
            .filter(|r| r.visible() && !r.hidden())
            .map(|r| r.body.pos)
            .collect();
        for i in 0..self.spiders.len() {
            let (here, size) = (self.spiders[i].body.pos, self.spiders[i].body.size);
            let mut rand_in = self.inside_point();
            let rand_out = self.outside_point(size * 3.0);
            // Spiders like to sit on window borders.
            if self.rng.chance(0.45) {
                let edge = self.window_edge(None, 30.0, |_| true);
                rand_in = edge.map_or(rand_in, |e| e.point);
            }
            let occupied = self.occupied(self.ants.len() + self.runners.len() + i);
            for _ in 0..5 {
                if is_free(rand_in, size * 1.6, &occupied) {
                    break;
                }
                rand_in = self.inside_point();
            }
            let on_screen = self.on_screen(here, size * 1.7);
            let target = self.nearest_prey(here);
            let rng = &mut self.rng;
            let sp = &mut self.spiders[i];
            let ants = &mut self.ants;
            sp.clock += dt;
            sp.sated -= dt;
            let mut response = 11.0;
            let (mut speed, mut omega) = (0.0, 0.0);
            if matches!(sp.mood, Mood::Rest(_)) {
                // Threaten a cockroach that comes close.
                let near = |p: &V2| (*p - sp.body.pos).len() < size * 4.5;
                if sp.prey.is_none() && roaches.iter().any(near) {
                    sp.raise.start(0.6, 0.0);
                }
            } else {
                sp.raise.left = 0.0;
            }
            sp.raise.update(dt);
            let walk = |goal, fast| Mood::Walk {
                goal,
                burst: 0.6,
                gap: 0.0,
                fast,
            };

            match &mut sp.mood {
                Mood::Away(t) => {
                    *t -= dt;
                    if *t <= 0.0 && i < quota {
                        sp.body.place(rand_out, (rand_in - rand_out).angle());
                        sp.mood = walk(rand_in, false);
                    }
                    continue;
                }
                Mood::Rest(t) => {
                    *t -= dt;
                    let hungry = sp.prey.is_none() && sp.sated <= 0.0 && i < quota;
                    let reach = size * if *t <= 0.0 { 9.0 } else { 4.5 };
                    if hungry && target.is_some_and(|(_, d)| d < reach) {
                        sp.mood = Mood::Stalk(0.0);
                    } else if *t <= 0.0 {
                        sp.mood = match rng.f() {
                            // Take the catch home.
                            _ if sp.prey.is_some() => walk(rand_out, false),
                            _ if i >= quota => walk(rand_out, false),
                            x if x < 0.35 => Mood::Turn(sp.body.heading + rng.gauss() * 1.1),
                            x if x < 0.88 => walk(rand_in, rng.chance(0.25)),
                            _ => walk(rand_out, rng.chance(0.5)),
                        };
                    }
                }
                Mood::Peek { .. } => sp.mood = Mood::Rest(1.0),
                Mood::Stalk(t) => {
                    *t += dt;
                    match target {
                        Some((prey, dist)) if dist < size * 11.0 && *t < 14.0 => {
                            let to = ants[prey].body.pos - here;
                            let turn = wrap(to.angle() - sp.body.heading);
                            omega = (turn * 6.0).clamp(-4.5, 4.5);
                            // Creeps, freezes, creeps on.
                            let creep = (sp.clock * 3.1).sin() + (sp.clock * 1.3).sin() > -0.5;
                            if creep {
                                speed = size * if dist > size * 5.0 { 3.4 } else { 1.3 };
                                speed *= (1.0 - turn.abs()).clamp(0.0, 1.0);
                            }
                            if dist < size * 3.3 && turn.abs() < 0.3 {
                                let miss = if rng.chance(0.3) { size } else { 0.0 };
                                let side = if rng.chance(0.5) { miss } else { -miss };
                                let error = to.norm().perp() * side;
                                sp.mood = Mood::Pounce {
                                    prey,
                                    t: 0.0,
                                    error,
                                };
                            }
                        }
                        _ => sp.mood = Mood::Rest(rng.range(0.5, 3.0)),
                    }
                }
                Mood::Pounce { prey, t, error } => {
                    *t += dt;
                    response = 26.0;
                    let ant = &mut ants[*prey];
                    let turn = wrap((ant.body.pos + *error - here).angle() - sp.body.heading);
                    omega = (turn * 14.0).clamp(-12.0, 12.0);
                    speed = size * 19.0 * (1.2 - turn.abs()).clamp(0.0, 1.0);
                    let mouth = here + V2::from_angle(sp.body.heading) * (size * 0.55);
                    let free = ant.visible() && ant.held.is_none();
                    if free && (mouth - ant.body.pos).len() < size * 0.45 {
                        ant.held = Some(0.0);
                        sp.prey = Some(*prey);
                        sp.sated = rng.range(25.0, 70.0);
                        sp.mood = Mood::Rest(rng.range(3.0, 6.5));
                    } else if *t > 0.32 || !free {
                        sp.sated = rng.range(5.0, 14.0);
                        sp.mood = Mood::Rest(rng.range(0.6, 2.5));
                    }
                }
                Mood::Turn(a) => {
                    let d = wrap(*a - sp.body.heading);
                    omega = (d * 7.0).clamp(-3.2, 3.2);
                    if d.abs() < 0.06 {
                        sp.mood = Mood::Rest(rng.range(0.4, 5.0));
                    }
                }
                Mood::Walk {
                    goal,
                    burst,
                    gap,
                    fast,
                } => {
                    let to = *goal - sp.body.pos;
                    let turn = wrap(to.angle() - sp.body.heading);
                    if *gap > 0.0 {
                        *gap -= dt;
                    } else {
                        *burst -= dt;
                        omega = (turn * 4.0).clamp(-4.0, 4.0)
                            + avoid(&sp.body, &occupied, *goal)
                            + (sp.clock * 1.9 + sp.body.seed).sin() * 0.5;
                        speed = size * if *fast { 9.0 } else { 3.6 };
                        speed *= (1.2 - turn.abs()).clamp(0.05, 1.0);
                        if *burst <= 0.0 {
                            *burst = rng.range(0.4, 2.4);
                            *gap = rng.range(0.08, 0.9);
                        }
                    }
                    if to.len() < size {
                        sp.mood = if on_screen {
                            let rest = rng.range(2.0, 14.0);
                            if rng.chance(0.5) {
                                let side = [-1.0, 0.0, 1.0][rng.index(3)];
                                sp.raise.start(rest * rng.range(0.3, 0.8), side);
                            }
                            Mood::Rest(rest)
                        } else {
                            if let Some(ant) = sp.prey.take() {
                                let ant = &mut ants[ant];
                                ant.held = None;
                                ant.delay = rng.range(8.0, 20.0);
                                ant.body.pos = v2(-1e4, -1e4);
                            }
                            Mood::Away(rng.range(8.0, 40.0))
                        };
                    }
                }
            }
            sp.body.advance(speed, omega, response, dt);
            if let Some(ant) = sp.prey {
                // Held crosswise in the jaws.
                let ant = &mut ants[ant].body;
                let mouth = sp.body.pos + V2::from_angle(sp.body.heading) * (size * 0.6);
                let k = 1.0 - (-14.0 * dt).exp();
                ant.pos = ant.pos.lerp(mouth, k);
                let angle = sp.body.heading + 1.35;
                ant.heading = wrap(ant.heading + wrap(angle - ant.heading) * k);
                (ant.speed, ant.omega, ant.flex) = (0.0, 0.0, 0.0);
            }
        }
    }
}

impl World {
    fn step_runners(&mut self, dt: f32) {
        let roach_quota = quota(self.roach_count, self.activity);
        let long_quota = quota(self.runners.len() - self.roach_count, self.activity);
        let spiders: Vec<(V2, f32)> = self
            .spiders
            .iter()
            .filter(|s| s.visible())
            .map(|s| (s.body.pos, s.body.size))
            .collect();
        for i in 0..self.runners.len() {
            // Whether there is room for it among its own kind.
            let allowed = match i.checked_sub(self.roach_count) {
                None => i < roach_quota,
                Some(n) => n < long_quota,
            };
            let pos = self.runners[i].body.pos;
            let size = self.runners[i].body.size;
            // A centipede's long body needs more room everywhere.
            let tail = self.runners[i].chain.as_ref().map_or(0.0, |c| c.len());
            let outline = self.runners[i].outline();
            let occupied = self.occupied(self.ants.len() + i);
            let (mut rand_edge, mut rand_in) = (self.edge_point(pos), self.inside_point());
            for _ in 0..5 {
                if !is_free(rand_edge, size * 0.9, &occupied) {
                    rand_edge = self.edge_point(pos);
                }
                if !is_free(rand_in, size * 0.9, &occupied) {
                    rand_in = self.inside_point();
                }
            }
            let rand_out = self.outside_point(size * 3.0 + tail);
            let on_screen = self.on_screen(pos, size * 1.8 + tail);
            // It may only slip under a window it is clear of, antennae
            // included, or parts of it would vanish at once.
            let clear = size * 1.8;
            let hideout = self.window_edge(Some(pos), size * 1.4, |w| {
                w.rect.w.min(w.rect.h) > size * 3.5 + tail * 1.3
                    && outline.iter().all(|&p| w.rect.distance(p) > clear)
            });
            let under = self.runners[i].under;
            let lookout =
                under.and_then(|id| self.window_edge(Some(pos), size * 1.4, |w| w.id == id));
            // Not where another one is already.
            let spare = |e: &Edge| is_free(e.point, size * 0.4, &occupied);
            let (hideout, lookout) = (hideout.filter(spare), lookout.filter(spare));
            let cover = under.and_then(|id| self.windows.iter().find(|w| w.id == id));
            let cover = cover.map(|w| w.rect);
            let rng = &mut self.rng;
            let r = &mut self.runners[i];
            r.clock += dt;
            let (mut speed, mut omega) = (0.0, 0.0);
            // A centipede is slower and winds along; its head sits further
            // forward on the body.
            let long = r.chain.is_some();
            let (walk, sprint, weave) = if long {
                (2.8, 7.5, 0.0)
            } else {
                (3.2, 11.0, 0.9)
            };
            let mut winding = 0.0;
            let peek_at = size * if long { 0.15 } else { -0.34 };
            let run = |goal, fast| Mood::Walk {
                goal,
                burst: 0.8,
                gap: 0.0,
                fast,
            };

            let was_hidden = r.cover.is_some_and(|c| c.nearest(&outline) == 0.0);
            r.cover = cover;
            if r.under.is_some() && cover.is_none() {
                // The window closed or moved to another workspace: exposed!
                r.under = None;
                if was_hidden {
                    r.mood = run(rand_edge, true);
                }
            }
            if let Some(c) = cover {
                let d = c.nearest(&outline);
                r.entered |= d == 0.0;
                if d > clear && (r.entered || matches!(r.mood, Mood::Rest(_))) {
                    r.under = None;
                    r.cover = None;
                }
            }
            let hidden = r.hidden();
            // Deep enough that nothing sticks out.
            let deep = |e: &Edge| e.point - e.normal * (size * 1.4 + tail);

            // A spider nearby: bolt, preferably under a window.
            let scared = spiders.iter().any(|&(p, s)| (p - pos).len() < s * 2.6);
            match &r.mood {
                Mood::Away(_) | Mood::Walk { fast: true, .. } => {}
                Mood::Peek {
                    edge, stage: 1.., ..
                } if scared => r.mood = run(deep(edge), true),
                _ if !scared || hidden => {}
                _ => match &hideout {
                    Some(e) if r.under.is_none() => {
                        r.under = Some(e.window);
                        r.entered = false;
                        r.mood = run(deep(e), true);
                    }
                    _ => r.mood = run(rand_edge, true),
                },
            }
            if !matches!(r.mood, Mood::Rest(_)) {
                r.groom.left = 0.0;
            }
            r.groom.update(dt);

            match &mut r.mood {
                Mood::Away(t) => {
                    *t -= dt;
                    if *t <= 0.0 && allowed {
                        let heading = (rand_edge - rand_out).angle();
                        r.body.place(rand_out, heading);
                        if let Some(chain) = &mut r.chain {
                            chain.lay(rand_out, heading);
                            (r.sway, r.sway_size) = (0.0, 0.0);
                        }
                        r.mood = run(rand_edge, true);
                    }
                    continue;
                }
                Mood::Stalk(_) | Mood::Pounce { .. } => r.mood = Mood::Rest(1.0),
                Mood::Rest(t) => {
                    *t -= dt;
                    if *t <= 0.0 {
                        r.mood = match rng.f() {
                            _ if !allowed => run(rand_out, true),
                            x if hidden => match lookout {
                                Some(edge) if x < 0.7 => Mood::Peek {
                                    edge,
                                    stage: 0,
                                    t: 0.0,
                                },
                                _ => run(rand_edge, true),
                            },
                            x if x < 0.22 => Mood::Turn(r.body.heading + rng.gauss() * 0.8),
                            x if x < 0.52 && r.under.is_none() && hideout.is_some() => {
                                let e = hideout.unwrap();
                                r.under = Some(e.window);
                                r.entered = false;
                                run(deep(&e), rng.chance(0.6))
                            }
                            x if x < 0.78 => run(rand_edge, rng.chance(0.5)),
                            x if x < 0.90 => run(rand_in, rng.chance(0.7)),
                            _ => run(rand_out, true),
                        };
                    }
                }
                Mood::Peek { edge, stage, t } => {
                    // Position relative to the edge, negative is inside.
                    let out = (pos - edge.point).dot(edge.normal);
                    let (goal, fastest) = match stage {
                        0 => (deep(edge), size * 3.0),
                        _ => (
                            edge.point + edge.normal * (size * 2.0),
                            size * if out < -size { 3.0 } else { 0.7 },
                        ),
                    };
                    let to = goal - pos;
                    let turn = wrap(to.angle() - r.body.heading);
                    *t += dt;
                    if *stage < 2 {
                        omega = (turn * 8.0).clamp(-7.0, 7.0);
                        speed = fastest * (1.0 - turn.abs()).clamp(0.0, 1.0);
                    }
                    match stage {
                        0 if to.len() < size * 0.35 => (*stage, *t) = (1, 0.0),
                        // Head and antennae are out.
                        1 if out > peek_at => (*stage, *t) = (2, -rng.range(2.0, 7.0)),
                        2 if *t > 0.0 => {
                            r.mood = if rng.chance(0.6) {
                                run(rand_edge, rng.chance(0.6))
                            } else {
                                run(deep(edge), true)
                            }
                        }
                        0 | 1 if *t > 8.0 => r.mood = Mood::Rest(0.5),
                        _ => {}
                    }
                }
                Mood::Turn(a) => {
                    let d = wrap(*a - r.body.heading);
                    omega = (d * 9.0).clamp(-5.0, 5.0);
                    if d.abs() < 0.06 {
                        r.mood = Mood::Rest(rng.range(0.3, 3.0));
                    }
                }
                Mood::Walk {
                    goal,
                    burst,
                    gap,
                    fast,
                } => {
                    let to = *goal - pos;
                    let turn = wrap(to.angle() - (r.body.heading - r.sway));
                    winding = SWAY;
                    if *gap > 0.0 {
                        *gap -= dt;
                    } else {
                        *burst -= dt;
                        omega = (turn * 9.0).clamp(-10.0, 10.0)
                            + 2.0 * avoid(&r.body, &occupied, *goal)
                            + (r.clock * 5.3 + r.body.seed).sin() * weave;
                        speed = size * if *fast { sprint } else { walk };
                        speed *= (1.25 - turn.abs()).clamp(0.06, 1.0);
                        // Don't overshoot and circle the goal.
                        speed = speed.min(to.len() * 6.0 + size);
                        if *burst <= 0.0 {
                            *burst = rng.range(0.3, 1.6);
                            *gap = rng.range(0.1, 1.2);
                        }
                    }
                    if to.len() < size * 0.7 {
                        r.mood = if on_screen {
                            let rest = rng.range(0.8, 9.0);
                            if rest > 2.0 && !hidden && rng.chance(0.5) {
                                let side = if rng.chance(0.5) { 1.0 } else { -1.0 };
                                r.groom.start(rest * 0.8, side);
                            }
                            Mood::Rest(rest)
                        } else {
                            Mood::Away(rng.range(5.0, 25.0))
                        };
                    }
                }
            }
            // Quick response: they start and stop abruptly.
            r.body.advance(speed, omega, 20.0, dt);
            if let Some(chain) = &mut r.chain {
                // Tied to the distance, so that the body always shows the same
                // number of waves, however fast it goes.
                let way = r.body.speed * dt / chain.len();
                r.sway_phase = (r.sway_phase + way * WAVES * TAU) % TAU;
                r.sway_size += (winding - r.sway_size) * (1.0 - (-6.0 * way).exp());
                let sway = r.sway_size * r.sway_phase.sin();
                r.body.heading = wrap(r.body.heading + sway - r.sway);
                r.sway = sway;
                chain.update(r.body.pos, r.body.speed, r.body.omega, dt);
            }
        }
    }
}

/// Waves along a walking centipede, and how far its head swings, in radians.
const WAVES: f32 = 1.8;
const SWAY: f32 = 0.75;

fn is_free(p: V2, r: f32, occupied: &[(V2, f32)]) -> bool {
    occupied.iter().all(|&(q, s)| (p - q).len() > r + s)
}

/// Turn rate that steers around whatever stands in the way.
fn avoid(body: &Body, occupied: &[(V2, f32)], goal: V2) -> f32 {
    let fwd = V2::from_angle(body.heading);
    let mut omega = 0.0;
    for &(p, r) in occupied {
        let d = p - body.pos;
        let (dist, reach) = (d.len(), r + body.size * 1.5);
        // Things beyond the goal don't matter.
        let relevant = dist < reach && dist < (goal - body.pos).len();
        if relevant && dist > 0.01 && d.dot(fwd) / dist > 0.25 {
            let side = if d.dot(fwd.perp()) >= 0.0 { -1.0 } else { 1.0 };
            omega += side * 7.0 * (1.0 - dist / reach);
        }
    }
    omega
}

impl Runner {
    /// Points along the whole body.
    fn outline(&self) -> Vec<V2> {
        match &self.chain {
            Some(chain) => chain.joints.clone(),
            None => vec![self.body.pos],
        }
    }

    /// Its middle is under a window; at most the head peeks out.
    pub fn hidden(&self) -> bool {
        self.cover.is_some_and(|c| c.distance(self.body.pos) == 0.0)
    }

    pub fn visible(&self) -> bool {
        !matches!(self.mood, Mood::Away(_))
    }
}

impl Spider {
    pub fn visible(&self) -> bool {
        !matches!(self.mood, Mood::Away(_))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn battery_thins_out_the_crowd() {
        let cfg = Config {
            ants: 40,
            roaches: 5,
            spiders: 5,
            scale: 1.0,
            warm: 0.0,
            battery: 0.4,
            battery_fps: 0.0,
            saver: false,
            centipedes: 0,
            worms: 0,
            flies: 0,
            edge: 0.0,
        };
        let mut w = World::new(&cfg, 3);
        w.set_screens(vec![Rect {
            x: 0.0,
            y: 0.0,
            w: 1920.0,
            h: 1200.0,
        }]);
        let peak = |w: &mut World, activity: f32| {
            w.set_activity(activity);
            // Give the surplus time to leave, or the rest time to arrive.
            (0..60 * 240).for_each(|_| w.step(1.0 / 60.0));
            let mut max = [0; 3];
            for _ in 0..60 * 120 {
                w.step(1.0 / 60.0);
                let now = [
                    w.ants.iter().filter(|a| a.visible()).count(),
                    w.runners.iter().filter(|a| a.visible()).count(),
                    w.spiders.iter().filter(|a| a.visible()).count(),
                ];
                (0..3).for_each(|k| max[k] = max[k].max(now[k]));
            }
            max
        };
        let low = peak(&mut w, cfg.battery);
        assert!(low[0] <= 16 && low[1] <= 2 && low[2] <= 2, "{low:?}");
        let full = peak(&mut w, 1.0);
        assert!(full[0] > 25 && full[1] > 2 && full[2] > 2, "{full:?}");
        let low = peak(&mut w, cfg.battery);
        assert!(low[0] <= 16 && low[1] <= 2 && low[2] <= 2, "{low:?}");
    }

    #[test]
    fn roaches_hide_under_windows_without_popping() {
        let cfg = Config {
            ants: 30,
            roaches: 6,
            spiders: 1,
            scale: 1.0,
            warm: 0.0,
            battery: 1.0,
            battery_fps: 0.0,
            saver: false,
            centipedes: 3,
            worms: 0,
            flies: 0,
            edge: 0.0,
        };
        let mut w = World::new(&cfg, 11);
        w.set_screens(vec![Rect {
            x: 0.0,
            y: 0.0,
            w: 1920.0,
            h: 1200.0,
        }]);
        let window = |id, x, y, w, h| Window {
            id,
            rect: Rect { x, y, w, h },
        };
        let layout = vec![
            window(1, 0.0, 0.0, 960.0, 1200.0),
            window(2, 960.0, 0.0, 960.0, 1200.0),
            window(3, 600.0, 300.0, 700.0, 500.0),
        ];
        w.set_windows(layout);
        let (mut hidden, mut peeking, mut bordering, mut ants) = (0, 0, 0, 0);
        for _ in 0..60 * 600 {
            let before: Vec<_> = w.runners.iter().map(|r| r.cover).collect();
            w.step(1.0 / 60.0);
            for (r, before) in w.runners.iter().zip(before) {
                // Clipping may only start or stop well away from the window.
                if r.visible() && r.cover != before {
                    for c in [r.cover, before].into_iter().flatten() {
                        assert!(c.nearest(&r.outline()) > r.body.size * 1.6);
                    }
                }
                hidden += r.hidden() as usize;
                peeking += matches!(r.mood, Mood::Peek { stage: 2, .. }) as usize;
            }
            for a in w.ants.iter().filter(|a| w.on_screen(a.body.pos, 0.0)) {
                ants += 1;
                bordering += w.border_near(a.body.pos, 20.0).is_some() as usize;
            }
        }
        let share = bordering as f32 / ants as f32;
        println!("hidden {hidden}, peeking {peeking} frames; {share:.2} of ants at borders");
        assert!(hidden > 2000 && peeking > 500 && share > 0.15);

        // Wait until one hides, then close every window: it must run.
        while !w.runners.iter().any(|r| r.hidden()) {
            w.step(1.0 / 60.0);
        }
        w.set_windows(vec![]);
        w.step(1.0 / 60.0);
        assert!(w.runners.iter().all(|r| r.cover.is_none()));
        assert!(
            w.runners
                .iter()
                .any(|r| matches!(r.mood, Mood::Walk { fast: true, .. }))
        );
    }

    #[test]
    fn trail_flows_around_a_resting_spider() {
        let cfg = Config {
            ants: 60,
            roaches: 0,
            spiders: 1,
            scale: 1.0,
            warm: 0.0,
            battery: 1.0,
            battery_fps: 0.0,
            saver: false,
            centipedes: 0,
            worms: 0,
            flies: 0,
            edge: 0.0,
        };
        let mut w = World::new(&cfg, 5);
        w.set_screens(vec![Rect {
            x: 0.0,
            y: 0.0,
            w: 1920.0,
            h: 1200.0,
        }]);
        w.ants.iter_mut().for_each(|a| a.forager = false);
        w.step(0.01);
        w.trail_until = 1e9;
        let trail = w.trail.clone().unwrap();
        let spot = trail.at(trail.len() / 2.0).0;
        w.spiders[0].body.place(spot, 0.0);
        w.spiders[0].mood = Mood::Rest(1e9);
        let (mut near, mut all) = (0, 0);
        for i in 0..60 * 180 {
            w.step(1.0 / 60.0);
            if i > 60 * 60 {
                let out = w.ants.iter().filter(|a| a.visible());
                all += out.clone().count();
                near += out.filter(|a| (a.body.pos - spot).len() < 250.0).count();
            }
        }
        // Even flow would put about 500 px of the trail's length in there.
        let even = 500.0 / trail.len();
        let share = near as f32 / all as f32;
        println!("near the spider: {share:.2} of ants, even flow {even:.2}");
        assert!(share < even * 1.6);
    }

    fn quick(ants: usize, roaches: usize, spiders: usize) -> Config {
        Config {
            ants,
            roaches,
            spiders,
            scale: 1.0,
            warm: 0.0,
            battery: 1.0,
            battery_fps: 0.0,
            saver: false,
            centipedes: 0,
            worms: 0,
            flies: 0,
            edge: 0.0,
        }
    }

    #[test]
    fn spiders_catch_ants_and_carry_them_off() {
        let mut w = World::new(&quick(40, 0, 1), 21);
        w.set_screens(vec![Rect {
            x: 0.0,
            y: 0.0,
            w: 1920.0,
            h: 1200.0,
        }]);
        let (mut pounces, mut caught, mut freed, mut before) = (0, 0, 0, (false, 0));
        for _ in 0..60 * 1200 {
            w.step(1.0 / 60.0);
            let pounce = matches!(w.spiders[0].mood, Mood::Pounce { .. });
            let held = w.ants.iter().filter(|a| a.held.is_some()).count();
            assert!(held <= 1 && (held == 1) == w.spiders[0].prey.is_some());
            pounces += (pounce && !before.0) as usize;
            caught += (held > before.1) as usize;
            freed += (held < before.1) as usize;
            before = (pounce, held);
        }
        println!("20 minutes: {pounces} pounces, {caught} caught, {freed} carried off");
        assert!(caught >= 4 && pounces > caught && caught - freed <= 1);
    }

    #[test]
    fn bodies_stay_apart() {
        // Average number of clearly overlapping pairs per frame.
        let run = |off: bool| {
            let mut cfg = quick(60, 4, 3);
            (cfg.centipedes, cfg.worms, cfg.flies) = (3, 3, 4);
            let mut w = World::new(&cfg, 9);
            w.no_collisions = off;
            w.set_screens(vec![Rect {
                x: 0.0,
                y: 0.0,
                w: 1920.0,
                h: 1200.0,
            }]);
            let rect = Rect {
                x: 500.0,
                y: 300.0,
                w: 800.0,
                h: 500.0,
            };
            w.set_windows(vec![Window { id: 1, rect }]);
            let (mut pairs, frames) = (0, 60 * 300);
            for _ in 0..frames {
                w.step(1.0 / 60.0);
                let all: Vec<_> = w.solids();
                for (i, a) in all.iter().enumerate() {
                    let deep = |b| collide::overlap(a, b).is_some_and(|depth| depth > 0.3);
                    pairs += all[i + 1..].iter().filter(|b| deep(b)).count();
                }
            }
            pairs as f32 / frames as f32
        };
        let (off, on) = (run(true), run(false));
        println!("overlapping pairs per frame: {off:.2} before, {on:.3} now");
        assert!(on < off * 0.1 && on < 0.15);
    }

    #[test]
    fn inchworms_get_around() {
        let rect = |x: f32, y: f32, w: f32, h: f32| Rect { x, y, w, h };
        let run = |windows: Vec<Rect>| {
            let mut cfg = quick(0, 0, 0);
            cfg.worms = 1;
            let mut w = World::new(&cfg, 3);
            w.set_screens(vec![rect(0.0, 0.0, 1920.0, 1080.0)]);
            let windows = windows.into_iter().zip(1..);
            w.set_windows(windows.map(|(rect, id)| Window { id, rect }).collect());
            // Per outing: number of different sides of windows and screen.
            let (mut sides, mut outings, mut seen) = (0, 0, vec![]);
            for _ in 0..60 * 3600 {
                w.step(1.0 / 60.0);
                let worm = &w.worms[0];
                if !worm.visible() {
                    outings += !seen.is_empty() as usize;
                    sides += seen.len();
                    seen.clear();
                    continue;
                }
                let (_, up, _) = worm.ledge.at(worm.front());
                let side = (worm.home, up.x as i32, up.y as i32);
                if !seen.contains(&side) {
                    seen.push(side);
                }
            }
            sides as f32 / outings as f32
        };
        let float = run(vec![rect(500.0, 300.0, 800.0, 450.0)]);
        let tiles = run(vec![
            rect(0.0, 0.0, 960.0, 1080.0),
            rect(960.0, 0.0, 960.0, 540.0),
            rect(960.0, 540.0, 960.0, 540.0),
        ]);
        println!("inchworm sides per outing: {float:.1} floating, {tiles:.1} tiled");
        assert!(float > 2.0 && tiles > 2.0);
    }

    #[test]
    fn centipedes_wind_along_their_whole_body() {
        let mut cfg = quick(0, 0, 0);
        cfg.centipedes = 1;
        let mut w = World::new(&cfg, 5);
        w.set_screens(vec![Rect {
            x: 0.0,
            y: 0.0,
            w: 1920.0,
            h: 1200.0,
        }]);
        // Bends to alternating sides, front to tail, while on the move.
        let (mut frames, mut bends, mut tail) = (0, 0, 0.0);
        for _ in 0..60 * 600 {
            w.step(1.0 / 60.0);
            let r = &w.runners[0];
            let walks = matches!(r.mood, Mood::Walk { .. });
            if !walks || r.body.speed < 2.0 * r.body.size {
                continue;
            }
            let c = r.chain.as_ref().unwrap();
            let n = c.joints.len();
            let bend: Vec<f32> = (2..n)
                .map(|j| wrap(c.heading(j) - c.heading(j - 1)))
                .collect();
            let mut side = 0.0f32;
            for &b in bend.iter().filter(|b| b.abs() > 0.05) {
                bends += (b.signum() != side) as usize;
                side = b.signum();
            }
            tail += bend[n - 8..].iter().fold(0.0f32, |m, b| m.max(b.abs()));
            frames += 1;
        }
        let (bends, tail) = (bends as f32 / frames as f32, tail / frames as f32);
        println!("centipede: {bends:.1} alternating bends, {tail:.2} rad at the tail");
        assert!(frames > 1000 && bends > 2.5 && tail > 0.15);
    }

    #[test]
    fn flies_come_walk_and_leave() {
        let mut cfg = quick(40, 2, 1);
        cfg.flies = 2;
        let mut w = World::new(&cfg, 11);
        let screen = Rect {
            x: 0.0,
            y: 0.0,
            w: 1920.0,
            h: 1200.0,
        };
        w.set_screens(vec![screen]);
        let (mut landings, mut visits, mut ground, mut air, mut away) = (0, 0, 0, 0, 0);
        let (mut jump, mut drop) = (0.0f32, 0.0f32);
        let frames = 60 * 1200;
        for _ in 0..frames {
            let state = |f: &Fly| (f.visible(), f.grounded(), f.body.pos, f.z);
            let before: Vec<_> = w.flies.iter().map(state).collect();
            w.step(1.0 / 60.0);
            for (f, (seen, stood, pos, z)) in w.flies.iter().zip(before) {
                let size = f.body.size;
                assert!(f.body.pos.x.is_finite() && f.body.heading.is_finite() && f.z >= 0.0);
                if seen && f.visible() {
                    jump = jump.max((f.body.pos - pos).len() / size);
                    drop = drop.max((f.z - z).abs() / size);
                }
                // It comes and goes out of sight, shadow included.
                if seen != f.visible() {
                    assert!(!w.on_screen(f.body.pos, 7.0 * size));
                }
                if f.grounded() {
                    assert!(w.on_screen(f.body.pos, 0.0));
                }
                landings += (!stood && f.grounded()) as usize;
                visits += (!seen && f.visible()) as usize;
                ground += f.grounded() as usize;
                air += f.flying() as usize;
                away += !f.visible() as usize;
            }
        }
        let share = |n: usize| n as f32 / (2 * frames) as f32;
        let (stay, flight) = (
            ground as f32 / 60.0 / landings as f32,
            air as f32 / 60.0 / (landings + visits) as f32,
        );
        println!(
            "2 flies, 20 minutes: {visits} visits, {landings} landings of {stay:.1} s, \
             flights of {flight:.1} s; walking {:.2}, flying {:.2}, away {:.2}; \
             largest step {jump:.2} along, {drop:.2} up, in body lengths",
            share(ground),
            share(air),
            share(away)
        );
        assert!(visits > 20 && landings + 2 >= visits && stay > 3.0);
        assert!(flight < 3.0 && away > ground);
        assert!(jump < 0.4 && drop < 0.4);
    }

    #[test]
    fn flies_take_off_when_disturbed() {
        let mut cfg = quick(0, 0, 0);
        cfg.flies = 1;
        let mut w = World::new(&cfg, 4);
        let rect = Rect {
            x: 0.0,
            y: 0.0,
            w: 1920.0,
            h: 1200.0,
        };
        w.set_screens(vec![rect]);
        w.set_windows(vec![Window { id: 1, rect }]);
        let mut steps = 0;
        while !w.flies[0].grounded() {
            w.step(1.0 / 60.0);
            steps += 1;
            assert!(steps < 60 * 60);
        }
        w.set_windows(vec![]);
        (0..15).for_each(|_| w.step(1.0 / 60.0));
        assert!(w.flies[0].flying());
        // With no room for it on battery it goes, and stays away.
        w.set_activity(0.0);
        (0..60 * 30).for_each(|_| w.step(1.0 / 60.0));
        for _ in 0..60 * 120 {
            w.step(1.0 / 60.0);
            assert!(!w.flies[0].visible());
        }
    }

    #[test]
    fn long_run_stays_sane() {
        let cfg = Config {
            ants: 40,
            roaches: 3,
            spiders: 2,
            scale: 1.0,
            warm: 0.0,
            battery: 1.0,
            battery_fps: 0.0,
            saver: false,
            centipedes: 2,
            worms: 2,
            flies: 2,
            edge: 0.0,
        };
        let mut w = World::new(&cfg, 7);
        w.set_screens(vec![
            Rect {
                x: 0.0,
                y: 0.0,
                w: 1920.0,
                h: 1080.0,
            },
            Rect {
                x: 1920.0,
                y: 0.0,
                w: 1920.0,
                h: 1200.0,
            },
        ]);
        let (mut ant_seen, mut roach_seen, mut spider_seen) = (0usize, 0usize, 0usize);
        for _ in 0..60 * 600 {
            w.step(1.0 / 60.0);
            let bodies = w
                .ants
                .iter()
                .filter(|a| a.visible() && a.held.is_none())
                .map(|a| &a.body);
            let bodies = bodies.chain(w.spiders.iter().filter(|s| s.visible()).map(|s| &s.body));
            let bodies = bodies.chain(w.runners.iter().filter(|r| r.visible()).map(|r| &r.body));
            for b in bodies {
                assert!(b.pos.x.is_finite() && b.heading.is_finite());
                for (f, l) in b.gait.feet.iter().zip(&b.gait.spec.legs) {
                    let rest = crate::gait::to_world(b.pos, b.heading, l.rest);
                    let off = (f.pos - rest).len();
                    assert!(off < b.gait.spec.stride * 1.6, "leg overstretched: {off}");
                }
            }
            ant_seen += w
                .ants
                .iter()
                .filter(|a| w.on_screen(a.body.pos, 0.0))
                .count();
            roach_seen += w
                .runners
                .iter()
                .filter(|r| w.on_screen(r.body.pos, 0.0))
                .count();
            spider_seen += w
                .spiders
                .iter()
                .filter(|s| w.on_screen(s.body.pos, 0.0))
                .count();
        }
        let frames = 60.0 * 600.0;
        let ants = ant_seen as f32 / frames;
        let spiders = spider_seen as f32 / frames;
        let roaches = roach_seen as f32 / frames;
        println!("average on screen: {ants:.1} ants, {roaches:.2} roaches, {spiders:.2} spiders");
        assert!(roaches > 1.0 && ants > 20.0 && spiders > 0.8);
    }
}
