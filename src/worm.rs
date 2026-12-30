//! Inchworm, seen from the side. It lives on edges only: around a window or
//! along the inside of a screen. The rear grips next to the front, which
//! pushes the middle up into a loop, then the front stretches ahead until the
//! body lies flat. Where another edge is close it reaches over and climbs on.

use std::f32::consts::PI;

use crate::math::*;
use crate::sim::Rect;

/// What it is walking on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Home {
    Window(i64),
    Screen(usize),
}

#[derive(Clone, Copy, PartialEq)]
pub struct Ledge {
    pub rect: Rect,
    /// Standing on the inner side, as on a screen edge.
    pub inside: bool,
}

impl Ledge {
    /// Point, "up" and direction of growing `s` at a position on the edge.
    pub fn at(&self, s: f32) -> (V2, V2, V2) {
        let (p, out) = self.rect.border(s);
        (p, if self.inside { -out } else { out }, out.perp())
    }

    /// Direction of growing `s`, given the way up.
    fn along(&self, up: V2) -> V2 {
        up.perp() * if self.inside { -1.0 } else { 1.0 }
    }

    /// Where the resting body of an inchworm runs at a position on the edge,
    /// and the way up. Corners are rounded off by a quarter circle.
    fn ground(&self, s: f32, len: f32) -> (V2, V2) {
        let (rect, inside) = (self.rect, self.inside);
        let height = 1.5 * RADIUS * len;
        // Border on each side of a corner that belongs to the bend.
        let bend = len * if inside { 0.22 } else { 0.06 };
        let round = rect.perimeter();
        let s = s.rem_euclid(round);
        for corner in [0.0, rect.w, rect.w + rect.h, round - rect.h, round] {
            let c = s - corner;
            if c.abs() < bend {
                let (before, after) = (rect.border(corner - bend), rect.border(corner + bend));
                let turn = (c / bend + 1.0) * PI / 4.0;
                let out = before.1 * turn.cos() + after.1 * turn.sin();
                let center = before.0 - before.1 * bend;
                return if inside {
                    (center + out * (bend - height), -out)
                } else {
                    (center + out * (bend + height), out)
                };
            }
        }
        let (p, up, _) = self.at(s);
        (p + up * height, up)
    }
}

/// What there is to walk on.
pub struct Terrain<'a> {
    pub ledges: &'a [(Home, Ledge)],
    /// Whether a spot on an edge can be walked on.
    pub ok: &'a dyn Fn(Home, f32) -> bool,
}

/// A foothold on another edge, and the direction to go on in.
#[derive(Clone, Copy)]
struct Hop {
    home: Home,
    ledge: Ledge,
    s: f32,
    dir: f32,
    /// The edges meet at an angle instead of running side by side.
    junction: bool,
}

/// On the way from one edge to another.
struct Crossing {
    from: (Home, Ledge),
    to: Hop,
    /// Body at the start, and stretched between both edges.
    start: Vec<V2>,
    bridge: Vec<V2>,
    /// The way up in the middle of the bridge and on the new edge.
    ups: [V2; 2],
    belly: [f32; 2],
}

enum Stage {
    /// Climbing out from behind the edge.
    Emerge,
    /// Disappearing behind it again.
    Sink,
    /// Pulling the rear up to the front.
    Gather {
        from: f32,
    },
    /// Stretching the front to a new spot; `high` when swinging right over
    /// to turn round.
    Reach {
        from: f32,
        lift: V2,
        to: f32,
        high: bool,
        belly: f32,
    },
    /// Standing on the rear, swaying about for a foothold.
    Search {
        lift: V2,
        time: f32,
    },
    /// Frightened: a stiff twig.
    Freeze {
        lift: V2,
        time: f32,
    },
    Rest(f32),
    /// Putting the front on another edge.
    Over,
    /// Pulling the rear after it.
    Follow,
    /// Lost its hold.
    Fall {
        speed: f32,
    },
}

pub struct Worm {
    pub len: f32,
    pub seed: f32,
    /// Seconds until it shows up.
    pub delay: f32,
    pub until: f32,
    pub home: Home,
    pub ledge: Ledge,
    /// Which side of the body has the legs, as a factor for `perp`. Passes
    /// through 0 while it twists round. Rear and front.
    belly: [f32; 2],
    /// Where rear and front hold on, measured along the edge.
    rear: f32,
    front: f32,
    /// Offset of the front end from its place on the edge.
    lift: V2,
    dir: f32,
    /// 0 out in the open, 1 completely behind the edge.
    sunk: f32,
    crossing: Option<Crossing>,
    /// Steps since it changed to this edge.
    steps: u32,
    stage: Stage,
    t: f32,
    /// Centre line from rear to front, worked out once per step.
    curve: Vec<V2>,
}

/// Distance between the ends when stretched and when looped up.
const STRETCHED: f32 = 1.0;
const GATHERED: f32 = 0.54;
/// Part at each end that stays flat on the edge while the middle rises.
const FLAT: f32 = 0.15;
/// Thickness of the body.
const RADIUS: f32 = 0.050;
/// Pieces of the drawn body.
const N: usize = 18;

fn smooth(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Seconds for each half of a crossing.
const OVER: f32 = 1.2;
const FOLLOW: f32 = 1.0;

/// Side of the legs when they point down, away from "up".
fn belly_side(ledge: &Ledge, s: f32, dir: f32) -> f32 {
    let (_, up, along) = ledge.at(s);
    if (along * dir).perp().dot(up) < 0.0 {
        1.0
    } else {
        -1.0
    }
}

/// Brings a line to the given length: bends it upwards if it is too short,
/// draws it in towards the point `hold` if it is too long.
fn fit(line: Vec<V2>, up: V2, len: f32, hold: usize) -> Vec<V2> {
    let now = length(&line);
    if now > len {
        let fixed = line[hold];
        return line
            .iter()
            .map(|&p| fixed + (p - fixed) * (len / now))
            .collect();
    }
    let last = (line.len() - 1) as f32;
    let bent = |loft: f32| -> Vec<V2> {
        let arch = |i: usize| (i as f32 / last * PI).sin().powi(2) * loft;
        line.iter()
            .enumerate()
            .map(|(i, &p)| p + up * arch(i))
            .collect()
    };
    let (mut low, mut high) = (0.0, len);
    for _ in 0..12 {
        let mid = 0.5 * (low + high);
        if length(&bent(mid)) < len {
            low = mid;
        } else {
            high = mid;
        }
    }
    evenly(&bent(low))
}

impl Worm {
    pub fn new(len: f32, seed: f32, delay: f32) -> Worm {
        let rect = Rect {
            x: 0.0,
            y: 0.0,
            w: 1.0,
            h: 1.0,
        };
        Worm {
            len,
            seed,
            delay,
            until: 0.0,
            home: Home::Screen(0),
            ledge: Ledge {
                rect,
                inside: false,
            },
            belly: [1.0; 2],
            rear: 0.0,
            front: 0.0,
            lift: V2::default(),
            dir: 1.0,
            sunk: 1.0,
            crossing: None,
            steps: 0,
            stage: Stage::Emerge,
            t: 0.0,
            curve: vec![V2::default(); N + 1],
        }
    }

    pub fn visible(&self) -> bool {
        self.delay <= 0.0
    }

    /// Where the front end holds on, measured along the edge.
    pub fn front(&self) -> f32 {
        self.front
    }

    pub fn falling(&self) -> bool {
        matches!(self.stage, Stage::Fall { .. })
    }

    /// Between two edges.
    pub fn crossing(&self) -> bool {
        self.crossing.is_some()
    }

    /// See `belly`, at a place from rear (0) to front (1).
    pub fn belly_at(&self, u: f32) -> f32 {
        self.belly[0] + (self.belly[1] - self.belly[0]) * u
    }

    /// Thickness is given by the radius.
    pub fn radius(&self) -> f32 {
        RADIUS * self.len
    }

    pub fn curve(&self) -> &[V2] {
        &self.curve
    }

    /// Both ends and the middle.
    pub fn outline(&self) -> [V2; 3] {
        let c = &self.curve;
        [c[0], c[c.len() / 2], c[c.len() - 1]]
    }

    pub fn place(&mut self, home: Home, ledge: Ledge, s: f32, dir: f32) {
        (self.home, self.ledge, self.dir) = (home, ledge, dir);
        self.front = s;
        self.rear = s - dir * GATHERED * self.len;
        self.lift = V2::default();
        self.sunk = 1.0;
        self.crossing = None;
        self.steps = 0;
        self.belly = [belly_side(&self.ledge, self.front, self.dir); 2];
        self.enter(Stage::Emerge);
        self.curve = self.shape();
    }

    pub fn fall(&mut self) {
        if !self.falling() {
            self.crossing = None;
            self.enter(Stage::Fall { speed: 0.0 });
        }
    }

    fn enter(&mut self, stage: Stage) {
        self.stage = stage;
        self.t = 0.0;
    }

    /// The next stretch: ahead if the edge goes on, over to another edge,
    /// back, or behind the edge if there is no way at all.
    fn go(&mut self, land: &Terrain, rng: &mut Rng) {
        let (home, rear, len) = (self.home, self.rear, self.len);
        let open = |way: f32| (1..=3).all(|k| (land.ok)(home, rear + way * k as f32 / 3.0));
        // Shorter steps where the edge ends soon.
        let ahead = [1.0, 0.85, 0.72].map(|k| self.dir * k * STRETCHED * len);
        let ahead = ahead.into_iter().find(|&way| open(way));
        let back = -self.dir * STRETCHED * len;
        self.steps += 1;
        if let Some(hop) = self.find_hop(land, rng) {
            let chance = match ahead {
                None => 0.9,
                _ if self.steps < 4 => 0.0,
                _ if hop.junction => 0.3,
                _ => 0.08,
            };
            if rng.chance(chance) {
                self.cross(hop);
                return;
            }
        }
        let (way, high) = match ahead {
            Some(way) if !(rng.chance(0.01) && open(back)) => (way, false),
            _ if open(back) => (back, true),
            _ => {
                self.enter(Stage::Sink);
                return;
            }
        };
        self.dir = way.signum();
        // Corners take up some of the length.
        let mut to = rear + way;
        while length(&self.path(to)) > 1.005 * len {
            to -= self.dir * 0.04 * len;
        }
        self.enter(Stage::Reach {
            from: self.front,
            lift: self.lift,
            to,
            high,
            belly: self.belly[0],
        });
    }

    /// Looks for a foothold on another edge within reach of the front.
    fn find_hop(&self, land: &Terrain, rng: &mut Rng) -> Option<Hop> {
        let len = self.len;
        let (foot, up) = self.ledge.ground(self.rear, len);
        let heading = self.ledge.along(up) * self.dir;
        let mut best: Option<(f32, Hop)> = None;
        for &(home, ledge) in land.ledges.iter().filter(|l| l.0 != self.home) {
            let (near, distance) = ledge.rect.nearest_border(foot);
            if distance > len {
                continue;
            }
            for k in -6..=6 {
                let s = near + k as f32 * 0.15 * len;
                let (p, up) = ledge.ground(s, len);
                let (way, along) = (p - foot, ledge.along(up));
                let far = way.len() / len;
                if !(0.45..=0.92).contains(&far) {
                    continue;
                }
                let way = way.norm();
                let dir = if way.dot(along) < 0.0 { -1.0 } else { 1.0 };
                // Neither doubling back nor landing square on the edge.
                if way.dot(heading) < -0.2 || way.dot(along).abs() < 0.25 {
                    continue;
                }
                let spots = [0.0, -GATHERED, 0.5];
                if !spots.iter().all(|x| (land.ok)(home, s + dir * x * len)) {
                    continue;
                }
                let twist = belly_side(&ledge, s, dir) * self.belly[1] < 0.0;
                let score = 0.3 * rng.f() - (far - 0.8).abs() - if twist { 0.3 } else { 0.0 };
                if best.as_ref().is_none_or(|b| score > b.0) {
                    let junction = heading.dot(along).abs() < 0.7;
                    let hop = Hop {
                        home,
                        ledge,
                        s,
                        dir,
                        junction,
                    };
                    best = Some((score, hop));
                }
            }
        }
        best.map(|b| b.1)
    }

    fn cross(&mut self, to: Hop) {
        let len = self.len;
        let (a, up_a) = self.ledge.ground(self.rear, len);
        let (b, up_b) = to.ledge.ground(to.s, len);
        let reach = 0.35 * (b - a).len();
        let a1 = a + self.ledge.along(up_a) * (self.dir * reach);
        let b1 = b - to.ledge.along(up_b) * (to.dir * reach);
        let line = (0..=N).map(|i| {
            let t = i as f32 / N as f32;
            let (p, q, r) = (a.lerp(a1, t), a1.lerp(b1, t), b1.lerp(b, t));
            p.lerp(q, t).lerp(q.lerp(r, t), t)
        });
        let mut up = up_a + up_b;
        if up.len() < 0.5 {
            // Edges facing each other.
            up = (b - a).perp();
            up = if up.dot(up_a) < 0.0 { -up } else { up };
        }
        let up = up.norm();
        self.crossing = Some(Crossing {
            from: (self.home, self.ledge),
            to,
            start: self.curve.clone(),
            bridge: fit(line.collect(), up, len, 0),
            ups: [up, up_b],
            belly: [self.belly[0], belly_side(&to.ledge, to.s, to.dir)],
        });
        self.enter(Stage::Over);
    }

    /// Centre line while crossing.
    fn crossing_shape(&self, c: &Crossing) -> Vec<V2> {
        let over = matches!(self.stage, Stage::Over);
        let e = smooth(self.t / if over { OVER } else { FOLLOW });
        let arc = (e * PI).sin() * self.len;
        let (from, to, up, hold) = if over {
            (&c.start, c.bridge.clone(), c.ups[0], 0)
        } else {
            // Turned evenly, or the loop would flip over at once.
            let old = c.ups[0].angle();
            let up = V2::from_angle(old + wrap(c.ups[1].angle() - old) * e);
            (&c.bridge, self.shape(), up, N)
        };
        let line = from.iter().zip(&to).enumerate().map(|(i, (a, b))| {
            let u = i as f32 / N as f32;
            // The end that moves is lifted off its edge.
            let lift = if over {
                0.12 * smooth(u)
            } else {
                0.10 * smooth(1.0 - u)
            };
            a.lerp(*b, e) + up * (arc * lift)
        });
        fit(line.collect(), up, self.len, hold)
    }

    /// Returns false once it is gone from view.
    pub fn step(
        &mut self,
        dt: f32,
        scared: bool,
        leave: bool,
        land: &Terrain,
        rng: &mut Rng,
    ) -> bool {
        if let Some(c) = &self.crossing {
            // One of the windows moved or closed.
            let there = |e: (Home, Ledge)| land.ledges.contains(&e);
            if !there(c.from) || !there((c.to.home, c.to.ledge)) {
                self.fall();
            }
        }
        let stays = self.act(dt, scared, leave, land, rng);
        if let Stage::Fall { speed } = self.stage {
            for p in &mut self.curve {
                p.y += speed * dt;
            }
        } else {
            self.curve = match &self.crossing {
                Some(c) => self.crossing_shape(c),
                None => self.shape(),
            };
        }
        stays
    }

    fn act(&mut self, dt: f32, scared: bool, leave: bool, land: &Terrain, rng: &mut Rng) -> bool {
        self.t += dt;
        let (t, len) = (self.t, self.len);
        // Offset that holds the front end up at an angle to the edge.
        let raised = |w: &Worm, angle: f32| {
            let (foot, up, along) = w.ledge.at(w.rear);
            let to = foot + (along * (w.dir * angle.cos()) + up * angle.sin()) * (0.90 * len);
            to - w.ledge.at(w.front).0
        };
        if scared
            && matches!(
                self.stage,
                Stage::Reach { high: false, .. } | Stage::Search { .. }
            )
        {
            let (lift, time) = (self.lift, rng.range(3.0, 7.0));
            self.enter(Stage::Freeze { lift, time });
        }
        match self.stage {
            Stage::Emerge => {
                self.sunk = 1.0 - smooth(t / 2.4);
                if t > 2.6 {
                    self.go(land, rng);
                }
            }
            Stage::Sink => {
                self.sunk = smooth(t / 1.8);
                return t < 1.8;
            }
            Stage::Gather { from } => {
                let e = smooth((t - 0.1) / 0.6);
                self.rear = from + (self.front - self.dir * GATHERED * len - from) * e;
                if t > 0.75 {
                    self.gathered(leave, land, rng);
                }
            }
            Stage::Over => {
                let c = self.crossing.as_ref().unwrap();
                let (to, [old, new]) = (c.to, c.belly);
                self.belly[1] = old + (new - old) * smooth(t / OVER * 1.3 - 0.2);
                if t > OVER {
                    (self.home, self.ledge) = (to.home, to.ledge);
                    (self.front, self.dir) = (to.s, to.dir);
                    self.rear = to.s - to.dir * GATHERED * len;
                    self.lift = V2::default();
                    self.steps = 0;
                    self.enter(Stage::Follow);
                }
            }
            Stage::Follow => {
                let [old, new] = self.crossing.as_ref().unwrap().belly;
                self.belly[0] = old + (new - old) * smooth(t / FOLLOW);
                if t > FOLLOW {
                    self.belly = [new; 2];
                    self.crossing = None;
                    self.gathered(leave, land, rng);
                }
            }
            Stage::Reach {
                from,
                lift,
                to,
                high,
                belly,
            } => {
                let time = if high { 1.9 } else { 0.65 };
                let e = smooth(t / time);
                self.front = from + (to - from) * e;
                let (_, up, _) = self.ledge.at(self.rear);
                let arc = (e * PI).sin() * if high { 0.62 } else { 0.05 };
                self.lift = lift * (1.0 - e) + up * (arc * len);
                if high {
                    // Twists over so that the legs come down first.
                    let side = belly_side(&self.ledge, self.front, self.dir);
                    self.belly = [belly + (side - belly) * smooth(t / time * 1.4 - 0.2); 2];
                }
                if t > time {
                    self.lift = V2::default();
                    self.belly = [belly_side(&self.ledge, self.front, self.dir); 2];
                    self.enter(Stage::Gather { from: self.rear });
                }
            }
            Stage::Search { lift, time } => {
                let angle = 1.05 + 0.50 * (t * 2.3).sin() + 0.14 * (t * 5.1).sin();
                self.lift = lift.lerp(raised(self, angle), smooth(t / 0.7));
                if t > time {
                    self.go(land, rng);
                }
            }
            Stage::Freeze { lift, time } => {
                self.lift = lift.lerp(raised(self, 0.85), smooth(t / 0.35));
                if t > time {
                    if scared {
                        self.t = 0.35; // Not yet.
                    } else {
                        self.go(land, rng);
                    }
                }
            }
            Stage::Rest(time) => {
                if t > time {
                    self.go(land, rng);
                }
            }
            Stage::Fall { speed } => {
                self.stage = Stage::Fall {
                    speed: speed + 1500.0 * dt,
                };
            }
        }
        true
    }

    /// Rear pulled up, what next?
    fn gathered(&mut self, leave: bool, land: &Terrain, rng: &mut Rng) {
        let lift = self.lift;
        match rng.f() {
            _ if leave || !(land.ok)(self.home, self.front) => self.enter(Stage::Sink),
            x if x < 0.10 => {
                let time = rng.range(1.6, 3.6);
                self.enter(Stage::Search { lift, time });
            }
            x if x < 0.16 => self.enter(Stage::Rest(rng.range(0.5, 3.0))),
            _ => self.go(land, rng),
        }
    }

    /// The line along the edge from the rear to a place for the front.
    fn path(&self, front: f32) -> Vec<V2> {
        let at = |i: usize| self.rear + (front - self.rear) * i as f32 / N as f32;
        (0..=N)
            .map(|i| self.ledge.ground(at(i), self.len).0)
            .collect()
    }

    /// Climbing out or sinking away, so partly behind the edge.
    pub fn hiding(&self) -> bool {
        self.sunk > 0.0
    }

    /// Works out the centre line. The body keeps its length, so the
    /// closer the ends, the higher the loop.
    fn shape(&self) -> Vec<V2> {
        let len = self.len;
        let span = self.front - self.rear;
        let (_, up) = self.ledge.ground(self.rear + 0.5 * span, len);
        let shift = up * (-0.8 * len * self.sunk);
        // Walking, both ends lie flat and only the middle rises; when the
        // front is up in the air the whole body bends.
        let raised = smooth((self.lift.len() / len - 0.06) / 0.25);
        let flat = (FLAT * (1.0 - raised)).min(0.28 * span.abs() / len);
        const FINE: usize = 48;
        // Place along the span and within the loop, both 0..1.
        let spread = |i: usize| {
            let u = i as f32 / FINE as f32;
            let t = ((u - flat) / (1.0 - 2.0 * flat)).clamp(0.0, 1.0);
            let end = flat * len / span.abs().max(1e-3);
            let x = if u < flat {
                end * u / flat
            } else if u > 1.0 - flat {
                1.0 - end * (1.0 - u) / flat
            } else {
                end + (1.0 - 2.0 * end) * t
            };
            (u, x, t)
        };
        let ground: Vec<(V2, f32, f32)> = (0..=FINE)
            .map(|i| {
                let (u, x, t) = spread(i);
                (self.ledge.ground(self.rear + span * x, len).0 + shift, u, t)
            })
            .collect();
        // The front can't be further away than the body is long.
        let lifted = |k: f32| -> Vec<V2> {
            let up = |&(p, u, _): &(V2, f32, f32)| p + self.lift * (k * smooth(u));
            ground.iter().map(up).collect()
        };
        let mut reach = 1.0;
        if length(&lifted(1.0)) > len {
            let mut low = 0.0;
            for _ in 0..12 {
                let mid = 0.5 * (low + reach);
                if length(&lifted(mid)) > len {
                    reach = mid;
                } else {
                    low = mid;
                }
            }
        }
        let base: Vec<(V2, f32)> = lifted(reach)
            .into_iter()
            .zip(&ground)
            .map(|(p, g)| (p, g.2))
            .collect();
        // The loop is a little wider above than at its foot.
        let along = self.ledge.along(up);
        let bulge = along * (-0.08 * (span / (0.2 * len)).clamp(-1.0, 1.0));
        // The body never passes through its edge: it presses against the next
        // wall in a corner of the screen, and against a window's outside.
        let solid = self.sunk == 0.0;
        let (r, gap) = (self.ledge.rect, self.radius());
        let keep_in = |p: V2| {
            if !solid {
                return p;
            }
            if self.ledge.inside {
                return v2(
                    p.x.clamp(r.x + gap, r.x + r.w - gap),
                    p.y.clamp(r.y + gap, r.y + r.h - gap),
                );
            }
            let near = v2(p.x.clamp(r.x, r.x + r.w), p.y.clamp(r.y, r.y + r.h));
            let d = (p - near).len();
            if d >= gap {
                p
            } else if d > 0.0 {
                near + (p - near) * (gap / d)
            } else {
                let (q, out) = r.border(r.nearest_border(p).0);
                q + out * gap
            }
        };
        let points = |loft: f32| -> Vec<V2> {
            let arch = |t: f32| up * (t * PI).sin().powi(2) + bulge * (t * 2.0 * PI).sin();
            let bent = base.iter().map(|&(p, t)| p + arch(t) * loft);
            bent.map(keep_in).collect()
        };
        let (mut low, mut high) = (0.0, len);
        for _ in 0..12 {
            let mid = 0.5 * (low + high);
            if length(&points(mid)) < len {
                low = mid;
            } else {
                high = mid;
            }
        }
        evenly(&points(low))
    }
}

/// The same line as `N` pieces of equal length.
fn evenly(pts: &[V2]) -> Vec<V2> {
    let piece = length(pts) / N as f32;
    let mut out = vec![pts[0]];
    let mut arc = 0.0;
    for w in pts.windows(2) {
        let d = (w[1] - w[0]).len();
        while out.len() < N && d > 0.0 && arc + d >= piece * out.len() as f32 {
            out.push(w[0].lerp(w[1], (piece * out.len() as f32 - arc) / d));
        }
        arc += d;
    }
    out.resize(N + 1, pts[pts.len() - 1]);
    out
}

fn length(pts: &[V2]) -> f32 {
    pts.windows(2).map(|w| (w[1] - w[0]).len()).sum()
}

#[cfg(test)]
mod tests {
    use super::*;

    const FREE: Terrain = Terrain {
        ledges: &[],
        ok: &|_, _| true,
    };

    fn worm(rect: Rect, inside: bool) -> Worm {
        let mut w = Worm::new(70.0, 0.3, 0.0);
        w.place(Home::Window(1), Ledge { rect, inside }, 200.0, 1.0);
        w
    }

    #[test]
    fn walks_round_corners_on_the_edge() {
        let rect = Rect {
            x: 100.0,
            y: 100.0,
            w: 500.0,
            h: 300.0,
        };
        for inside in [false, true] {
            let mut rng = Rng::new(4);
            let mut w = worm(rect, inside);
            let (mut low, mut high) = (w.front, w.front);
            let (mut short, mut long) = (f32::MAX, 0.0f32);
            for _ in 0..60 * 600 {
                assert!(w.step(1.0 / 60.0, false, false, &FREE, &mut rng));
                (low, high) = (low.min(w.front), high.max(w.front));
                if w.sunk > 0.0 {
                    continue;
                }
                let c = w.curve();
                (short, long) = (short.min(length(c)), long.max(length(c)));
                assert!((length(c) - 70.0).abs() < 7.0, "length {}", length(c));
                // Never on the wrong side of the edge.
                for p in c {
                    let within = rect.distance(*p) == 0.0;
                    assert!(within == inside, "{p:?} inside: {inside}");
                }
            }
            println!("inchworm length {short:.1}..{long:.1} of 70, inside: {inside}");
            println!("inchworm covered {:.0} px of edge", high - low);
            assert!(high - low > 1600.0, "never got all the way round");
        }
    }

    #[test]
    fn lies_flat_then_lifts_only_its_middle() {
        let rect = Rect {
            x: 0.0,
            y: 0.0,
            w: 9000.0,
            h: 300.0,
        };
        let mut rng = Rng::new(3);
        let mut w = worm(rect, false);
        w.place(w.home, w.ledge, 4500.0, 1.0);
        let (mut flat, mut humps) = (0, 0);
        for _ in 0..60 * 60 {
            w.step(1.0 / 60.0, false, false, &FREE, &mut rng);
            let Stage::Gather { .. } = w.stage else {
                continue;
            };
            // Height above the resting line, in body lengths.
            let rest = 1.5 * w.radius();
            let up: Vec<f32> = w.curve().iter().map(|p| (-p.y - rest) / w.len).collect();
            if w.t < 0.1 {
                assert!(up.iter().all(|h| h.abs() < 0.03), "not flat: {up:?}");
                flat += 1;
            }
            assert!(
                up[..3].iter().chain(&up[N - 2..]).all(|h| h.abs() < 0.03),
                "{up:?}"
            );
            if w.t > 0.72 {
                assert!(up[N / 2] > 0.22, "no hump: {up:?}");
                humps += 1;
            }
        }
        assert!(flat > 50 && humps > 20, "{flat} {humps}");
    }

    #[test]
    fn turns_back_where_the_edge_ends() {
        let mut rng = Rng::new(8);
        let mut w = worm(
            Rect {
                x: 0.0,
                y: 0.0,
                w: 900.0,
                h: 300.0,
            },
            false,
        );
        let mut turns = 0;
        for _ in 0..60 * 300 {
            let dir = w.dir;
            let ok = |_: Home, s: f32| (50.0..500.0).contains(&s);
            let land = Terrain {
                ledges: &[],
                ok: &ok,
            };
            assert!(w.step(1.0 / 60.0, false, false, &land, &mut rng));
            turns += (w.dir != dir) as usize;
            assert!((40.0..510.0).contains(&w.front));
        }
        assert!(turns > 4);
    }

    #[test]
    fn steps_over_to_a_close_edge() {
        // Two windows side by side on a screen, close to its bottom.
        let r = |x: f32, y: f32, w: f32, h: f32| Rect { x, y, w, h };
        let window = |rect| Ledge {
            rect,
            inside: false,
        };
        let screen = Ledge {
            rect: r(0.0, 0.0, 1000.0, 600.0),
            inside: true,
        };
        let ledges = [
            (Home::Window(1), window(r(100.0, 200.0, 380.0, 380.0))),
            (Home::Window(2), window(r(500.0, 200.0, 380.0, 380.0))),
            (Home::Screen(0), screen),
        ];
        // No room below the windows.
        let ok = |home: Home, s: f32| {
            let ledge = ledges.iter().find(|l| l.0 == home).unwrap().1;
            let (p, up, _) = ledge.at(s);
            ledge.inside || screen.rect.distance(p + up * 35.0) == 0.0
        };
        let land = Terrain {
            ledges: &ledges,
            ok: &ok,
        };
        let mut rng = Rng::new(6);
        let mut w = Worm::new(70.0, 0.3, 0.0);
        w.place(Home::Window(1), ledges[0].1, 200.0, 1.0);
        let (mut visits, mut home) = ([0; 3], w.home);
        let (mut jump, mut short, mut long) = (0.0f32, f32::MAX, 0.0f32);
        for _ in 0..60 * 1800 {
            let before = w.curve().to_vec();
            if !w.step(1.0 / 60.0, false, false, &land, &mut rng) {
                w.place(Home::Window(1), ledges[0].1, 200.0, 1.0);
                home = w.home;
                continue;
            }
            for (a, b) in before.iter().zip(w.curve()) {
                jump = jump.max((*a - *b).len());
            }
            if w.crossing() {
                let l = length(w.curve());
                (short, long) = (short.min(l), long.max(l));
            }
            if w.home != home {
                home = w.home;
                visits[ledges.iter().position(|l| l.0 == home).unwrap()] += 1;
            }
        }
        println!("inchworm crossed to {visits:?}, length {short:.1}..{long:.1} of 70");
        println!("inchworm moves at most {jump:.1} px per frame");
        assert!(visits.iter().all(|&n| n >= 3), "{visits:?}");
        assert!(short > 63.0 && long < 72.0 && jump < 7.0);
    }
}
