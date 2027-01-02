//! Turns a critter's pose into shaded primitives. Proportions are fractions
//! of body length; x is forward, y is to the right, z is height.

use crate::chain::Chain;
use crate::fly::Fly;
use crate::gait::{GaitSpec, LegSpec, to_world};
use crate::math::*;
use crate::sim::{Ant, Body, Rect, Runner, Spider};
use crate::worm::Worm;

/// One instanced primitive; the layout matches the vertex attributes.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Prim {
    p0: V2,
    p1: V2,
    r0: f32,
    r1: f32,
    z0: f32,
    z1: f32,
    color: [f32; 3],
    material: f32,
    seed: f32,
    hair: f32,
    gloss: f32,
    /// 0 = tapered capsule from p0 to p1, 1 = ellipsoid at p0 with its long
    /// half-axis ending at p1, half-width r0 and egg-shape factor r1.
    kind: f32,
    /// Corners of the window covering it; empty (min > max) for none.
    cover: [f32; 4],
}

/// Added to `kind`: cut off at the covering window, but not darkened by it.
const UNSHADED: f32 = 2.0;

const UNCOVERED: [f32; 4] = [1.0, 1.0, 0.0, 0.0];

fn mix(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

const CHITIN: f32 = 0.0;
const GASTER: f32 = 1.0;
const SPIDER_LEG: f32 = 2.0;
const CARAPACE: f32 = 3.0;
const ABDOMEN: f32 = 4.0;
const WINGS: f32 = 5.0;
const PRONOTUM: f32 = 6.0;
const CRUMB: f32 = 7.0;
const CATERPILLAR: f32 = 8.0;
const PLATE: f32 = 9.0;
const CLEAR_WING: f32 = 10.0;
/// A wing beating too fast to see.
const WING_BLUR: f32 = 11.0;
const FLY_THORAX: f32 = 12.0;
const FLY_ABDOMEN: f32 = 13.0;

type Color = [f32; 3];

fn tint(c: Color, k: f32) -> Color {
    c.map(|v| v * k)
}

pub fn ant_gait(l: f32) -> GaitSpec {
    let mut legs = vec![];
    for side in [-1.0, 1.0] {
        let other = if side > 0.0 { 0.5 } else { 0.0 };
        for (i, (hx, fx, fy)) in [(0.17, 0.47, 0.29), (0.08, 0.05, 0.42), (0.0, -0.35, 0.37)]
            .into_iter()
            .enumerate()
        {
            legs.push(LegSpec {
                hip: v2(hx, 0.045 * side) * l,
                rest: v2(fx, fy * side) * l,
                // Alternating tripod: front and rear of one side with the
                // middle of the other. Slightly out of step, as in real ants.
                offset: (other + 0.5 * (i % 2) as f32 + 0.03 * i as f32).fract(),
            });
        }
    }
    GaitSpec {
        stride: 0.68 * l,
        duty: 0.6,
        lift: 0.09 * l,
        max_swing: 0.13,
        legs,
    }
}

pub fn spider_gait(l: f32) -> GaitSpec {
    let mut legs = vec![];
    for side in [-1.0, 1.0] {
        let other = if side > 0.0 { 0.5 } else { 0.0 };
        for (i, (hx, angle, reach)) in [
            (0.36, 24.0, 1.62),
            (0.29, 58.0, 1.38),
            (0.20, 104.0, 1.18),
            (0.12, 140.0, 1.42),
        ]
        .into_iter()
        .enumerate()
        {
            let dir = V2::from_angle(f32::to_radians(angle));
            legs.push(LegSpec {
                hip: v2(hx, 0.13 * side) * l,
                rest: v2(0.22 + dir.x * reach, dir.y * reach * side) * l,
                offset: (other + 0.5 * (i % 2) as f32 + 0.06 * i as f32).fract(),
            });
        }
    }
    GaitSpec {
        stride: 0.9 * l,
        duty: 0.62,
        lift: 0.22 * l,
        max_swing: 0.2,
        legs,
    }
}

pub fn roach_gait(l: f32) -> GaitSpec {
    let mut legs = vec![];
    for side in [-1.0, 1.0] {
        let other = if side > 0.0 { 0.5 } else { 0.0 };
        for (i, (hx, fx, fy)) in [(0.24, 0.50, 0.30), (0.12, 0.02, 0.43), (0.0, -0.44, 0.40)]
            .into_iter()
            .enumerate()
        {
            legs.push(LegSpec {
                hip: v2(hx, 0.08 * side) * l,
                rest: v2(fx, fy * side) * l,
                offset: (other + 0.5 * (i % 2) as f32 + 0.02 * i as f32).fract(),
            });
        }
    }
    GaitSpec {
        stride: 0.75 * l,
        duty: 0.56,
        lift: 0.05 * l,
        max_swing: 0.12,
        legs,
    }
}

pub fn fly_gait(l: f32) -> GaitSpec {
    let mut legs = vec![];
    for side in [-1.0, 1.0] {
        let other = if side > 0.0 { 0.5 } else { 0.0 };
        for (i, (hx, fx, fy)) in [(0.22, 0.52, 0.30), (0.12, 0.08, 0.47), (0.03, -0.42, 0.36)]
            .into_iter()
            .enumerate()
        {
            legs.push(LegSpec {
                hip: v2(hx, 0.09 * side) * l,
                rest: v2(fx, fy * side) * l,
                offset: (other + 0.5 * (i % 2) as f32 + 0.03 * i as f32).fract(),
            });
        }
    }
    GaitSpec {
        stride: 0.8 * l,
        duty: 0.58,
        lift: 0.08 * l,
        max_swing: 0.09,
        legs,
    }
}

struct Pen<'a> {
    out: &'a mut Vec<Prim>,
    seed: f32,
}

type P3 = (V2, f32);

impl Pen<'_> {
    fn limb(&mut self, a: P3, b: P3, r: (f32, f32), color: Color, material: f32, hair: f32) {
        self.out.push(Prim {
            p0: a.0,
            p1: b.0,
            r0: r.0,
            r1: r.1,
            z0: a.1,
            z1: b.1,
            color,
            material,
            seed: self.seed,
            hair,
            gloss: match material {
                SPIDER_LEG => 0.25,
                CATERPILLAR => 0.3,
                _ => 0.7,
            },
            kind: 0.0,
            cover: UNCOVERED,
        });
    }

    #[allow(clippy::too_many_arguments)]
    fn blob(
        &mut self,
        c: P3,
        dir: f32,
        half: (f32, f32),
        egg: f32,
        color: Color,
        material: f32,
        hair: f32,
        gloss: f32,
    ) {
        self.out.push(Prim {
            p0: c.0,
            p1: c.0 + V2::from_angle(dir) * half.0,
            r0: half.1,
            r1: egg,
            z0: c.1,
            z1: c.1,
            color,
            material,
            seed: self.seed,
            hair,
            gloss,
            kind: 1.0,
            cover: UNCOVERED,
        });
    }
}

/// Knee position for a two-segment leg, bending up and sideways.
fn knee(hip: P3, end: P3, a: f32, b: f32, side_dir: V2, splay: f32) -> P3 {
    let flat = end.0 - hip.0;
    let dz = end.1 - hip.1;
    let d = (flat.dot(flat) + dz * dz).sqrt().max(0.01);
    // Stretch the bones when the foot is out of reach rather than detach it.
    let k = (d / (a + b) * 1.001).max(1.0);
    let (a, b) = (a * k, b * k);
    let along = ((d * d + a * a - b * b) / (2.0 * d)).clamp(-a, a);
    let h = (a * a - along * along).max(0.0).sqrt();
    let mut out = flat.norm().perp();
    if out.dot(side_dir) < 0.0 {
        out = -out;
    }
    let up = (1.0 - splay * splay).sqrt();
    let t = along / d;
    (
        hip.0 + flat * t + out * (h * splay),
        hip.1 + dz * t + h * up,
    )
}

pub fn draw_ant(ant: &Ant, out: &mut Vec<Prim>) {
    let b = &ant.body;
    let l = b.size;
    let mut pen = Pen { out, seed: b.seed };
    // Red wood ant: dark head and gaster, rusty thorax. Readable on both dark
    // and light windows.
    let vary = 0.85 + 0.3 * (b.seed * 7.31).fract();
    let dark = tint([0.105, 0.062, 0.045], vary);
    let rust = tint([0.40, 0.155, 0.065], vary);
    let leg_color = tint([0.235, 0.105, 0.055], vary);

    // The body sways very slightly with each tripod step.
    let sway = (b.gait.phase * std::f32::consts::TAU).sin() * (b.speed / (4.0 * l)).min(1.0);
    let heading = b.heading + sway * 0.035;
    let at = |x: f32, y: f32, z: f32| (to_world(b.pos, heading, v2(x, y) * l), z * l);

    for (i, (leg, foot)) in b.gait.spec.legs.iter().zip(&b.gait.feet).enumerate() {
        let side = if i < 3 { -1.0 } else { 1.0 };
        let hip = (to_world(b.pos, heading, leg.hip), 0.13 * l);
        // Cleaning: the front foot strokes along the antenna.
        let k = if i % 3 == 0 { ant.groom.on(side) } else { 0.0 };
        let stroke = (ant.feel * 7.0).sin();
        let (up, _) = at(0.52 + 0.07 * stroke, (0.10 + 0.02 * stroke) * side, 0.0);
        let mut foot3 = (foot.pos.lerp(up, k), mix(foot.z, 0.13 * l, k));
        if let Some(t) = ant.held {
            // Caught: kicks wildly, then curls up with a last twitch or two.
            let n = i as f32;
            let kick = (-t * 0.7).exp() + 0.25 * ((t * 1.9).sin() - 0.8).max(0.0) * 5.0;
            let (kx, ky) = ((t * 31.0 + n * 2.1).sin(), (t * 27.0 + n * 1.3).cos());
            let curl = leg.rest * ((0.62 + 0.38 * (-t * 0.5).exp()) / l);
            let p = curl + v2(kx, ky) * (0.09 * kick.min(1.0));
            let grip = (t * 8.0).min(1.0);
            foot3 = (foot.pos.lerp(at(p.x, p.y, 0.0).0, grip), 0.16 * l * grip);
        }
        let inward = (hip.0 - foot3.0).norm();
        let ankle = (foot3.0 + inward * (0.13 * l), foot3.1 + 0.045 * l);
        let (femur, tibia) = [(0.25, 0.22), (0.23, 0.21), (0.29, 0.29)][i % 3];
        // Front knees point out, middle ones slightly back, rear ones out.
        let f = V2::from_angle(heading);
        let side_dir = if i % 3 == 1 { -f } else { f.perp() * side };
        let k = knee(hip, ankle, femur * l, tibia * l, side_dir, 0.62);
        pen.limb(hip, k, (0.027 * l, 0.019 * l), leg_color, CHITIN, 0.0);
        pen.limb(k, ankle, (0.019 * l, 0.013 * l), leg_color, CHITIN, 0.0);
        pen.limb(
            ankle,
            foot3,
            (0.012 * l, 0.009 * l),
            tint(leg_color, 0.85),
            CHITIN,
            0.0,
        );
    }

    // Gaster trails behind in turns, the head leads into them.
    let bend = (b.flex * 0.055).clamp(-0.4, 0.4);
    let waist = at(-0.10, 0.0, 0.11);
    let tail_dir = heading + bend;
    let gaster = (waist.0 - V2::from_angle(tail_dir) * (0.225 * l), 0.14 * l);
    let neck = at(0.24, 0.0, 0.14);
    let look = heading + bend * 1.3 + (ant.feel * 1.3 + b.seed).sin() * 0.06;
    let head = |x: f32, y: f32, z: f32| (to_world(neck.0, look, v2(x, y) * l), z * l);

    // Antennae: a stiff scape, an elbow, then a flexible tip that keeps tapping.
    for side in [-1.0f32, 1.0] {
        let t = ant.feel * 8.0 + side * 1.4 + b.seed;
        let base = head(0.19, 0.045 * side, 0.14);
        let k = ant.groom.on(side);
        let a = look + side * mix(0.85 + 0.16 * (t * 0.61).sin(), 0.45, k);
        let elbow = (base.0 + V2::from_angle(a) * (0.16 * l), 0.17 * l);
        pen.limb(base, elbow, (0.013 * l, 0.012 * l), leg_color, CHITIN, 0.0);
        let wave = 0.28 + 0.24 * t.sin() + 0.1 * (t * 1.73).sin();
        let mut dir = look + side * mix(wave, -0.35 + 0.25 * (ant.feel * 7.0).sin(), k);
        let mut p = elbow;
        for k in 0..3 {
            let next = (
                p.0 + V2::from_angle(dir) * (0.083 * l),
                (0.17 - 0.045 * (k + 1) as f32 * (0.75 + 0.25 * (t * 0.9).sin())) * l,
            );
            pen.limb(p, next, (0.011 * l, 0.012 * l), leg_color, CHITIN, 0.0);
            dir -= side * 0.13;
            p = next;
        }
    }

    // Mandibles.
    for side in [-1.0f32, 1.0] {
        let tip = head(0.265, 0.012 * side, 0.10);
        pen.limb(
            head(0.20, 0.05 * side, 0.12),
            tip,
            (0.021 * l, 0.009 * l),
            rust,
            CHITIN,
            0.0,
        );
    }

    pen.blob(
        gaster,
        tail_dir,
        (0.195 * l, 0.135 * l),
        0.10,
        dark,
        GASTER,
        0.02 * l,
        0.9,
    );
    pen.blob(
        waist,
        heading,
        (0.035 * l, 0.045 * l),
        0.0,
        rust,
        CHITIN,
        0.0,
        0.5,
    );
    pen.blob(
        at(-0.005, 0.0, 0.14),
        heading,
        (0.10 * l, 0.058 * l),
        0.1,
        rust,
        CHITIN,
        0.0,
        0.5,
    );
    pen.blob(
        at(0.145, 0.0, 0.16),
        heading,
        (0.115 * l, 0.076 * l),
        0.12,
        rust,
        CHITIN,
        0.0,
        0.6,
    );
    // The head is broadest at the back.
    pen.blob(
        head(0.105, 0.0, 0.15),
        look,
        (0.128 * l, 0.115 * l),
        -0.2,
        dark,
        CHITIN,
        0.0,
        0.8,
    );
    for side in [-1.0f32, 1.0] {
        let eye = head(0.115, 0.086 * side, 0.18);
        pen.blob(
            eye,
            look,
            (0.026 * l, 0.019 * l),
            0.0,
            [0.01; 3],
            CHITIN,
            0.0,
            1.4,
        );
    }
    if ant.crumb > 0.0 {
        let hold = head(0.27 + ant.crumb * 0.8, 0.0, 0.17);
        draw_crumb(ant, hold, look, &mut pen);
    }
}

fn draw_crumb(ant: &Ant, at: P3, dir: f32, pen: &mut Pen) {
    let l = ant.body.size;
    let r = ant.crumb * l;
    // Bread, a bit of leaf, or something unidentifiable.
    let pick = (ant.body.seed * 3.77).fract();
    let color = match pick {
        x if x < 0.5 => [0.72, 0.56, 0.33],
        x if x < 0.8 => [0.27, 0.40, 0.12],
        _ => [0.62, 0.58, 0.52],
    };
    let half = (r * 1.15, r * (0.7 + 0.4 * pick));
    pen.blob(at, dir + 0.9 * pick, half, 0.15, color, CRUMB, 0.0, 0.05);
}

pub fn draw_runner(runner: &Runner, out: &mut Vec<Prim>) {
    let first = out.len();
    match &runner.chain {
        Some(chain) => draw_centipede(runner, chain, out),
        None => draw_roach(runner, out),
    }
    if let Some(Rect { x, y, w, h }) = runner.cover {
        for prim in &mut out[first..] {
            prim.cover = [x, y, x + w, y + h];
        }
    }
}

fn draw_centipede(runner: &Runner, chain: &Chain, out: &mut Vec<Prim>) {
    let b = &runner.body;
    let l = b.size;
    let mut pen = Pen { out, seed: b.seed };
    let vary = 0.88 + 0.24 * (b.seed * 4.31).fract();
    let plate = tint([0.40, 0.165, 0.05], vary);
    let head_color = tint([0.46, 0.12, 0.035], vary);
    let leg_color = tint([0.68, 0.38, 0.09], vary);
    let last = chain.joints.len() - 1;
    let high = 0.10 * l;

    for (i, foot) in chain.feet.iter().enumerate() {
        let j = i / 2 + 1;
        let side = (i % 2) as f32 * 2.0 - 1.0;
        let dir = chain.heading(j);
        let hip = (
            to_world(chain.joints[j], dir, v2(0.0, 0.085 * side) * l),
            0.07 * l,
        );
        // The trailing last pair is longer and thicker.
        let (long, thick) = if j == last { (1.55, 1.35) } else { (1.0, 1.0) };
        let end = (foot.pos, foot.z);
        let bend = V2::from_angle(dir) * if j * 2 < last { 1.0 } else { -1.0 };
        let k = knee(hip, end, 0.20 * l * long, 0.24 * l * long, bend, 0.75);
        let shin = (k.0.lerp(end.0, 0.6), k.1 + (end.1 - k.1) * 0.6);
        let r = |a: f32, b: f32| (a * l * thick, b * l * thick);
        pen.limb(hip, k, r(0.030, 0.024), leg_color, CHITIN, 0.0);
        pen.limb(k, shin, r(0.024, 0.016), leg_color, CHITIN, 0.0);
        pen.limb(
            shin,
            end,
            r(0.016, 0.006),
            tint(leg_color, 0.55),
            CHITIN,
            0.0,
        );
    }

    let look = b.heading + (b.flex * 0.03).clamp(-0.3, 0.3);
    let head = |x: f32, y: f32, z: f32| (to_world(b.pos, look, v2(x, y) * l), z * l);
    let still = 1.0 - (b.speed / (3.0 * l)).min(1.0);
    for side in [-1.0f32, 1.0] {
        let t = runner.clock * 5.0 + side * 1.7 + b.seed;
        let mut p = head(0.19, 0.055 * side, 0.09);
        let mut dir = look + side * (0.50 + 0.22 * t.sin() + 0.18 * still * (t * 0.43).sin());
        for n in 0..8 {
            let u = n as f32 / 8.0;
            let z = (0.09 + 0.06 * (u * 3.1).sin() - 0.06 * u) * l;
            let next = (p.0 + V2::from_angle(dir) * (0.10 * l), z);
            let r = |u: f32| (0.021 - 0.013 * u) * l;
            pen.limb(p, next, (r(u), r(u + 0.12)), leg_color, CHITIN, 0.0);
            dir += side * 0.05 + 0.10 * (t * 1.3 - u * 5.0).sin();
            p = next;
        }
        // Venom claws curving in below the head.
        let (c0, c1) = (
            head(0.10, 0.12 * side, 0.06),
            head(0.21, 0.085 * side, 0.05),
        );
        let tip = head(0.265, 0.025 * side, 0.05);
        pen.limb(c0, c1, (0.036 * l, 0.028 * l), head_color, CHITIN, 0.0);
        pen.limb(
            c1,
            tip,
            (0.026 * l, 0.007 * l),
            tint(head_color, 0.35),
            CHITIN,
            0.0,
        );
    }

    // Plates from the tail forward, each overlapping the one behind it.
    for j in (1..=last).rev() {
        let u = j as f32 / last as f32;
        let mid = chain.joints[j - 1].lerp(chain.joints[j], 0.5);
        // Broad in the middle, slimmer at both ends.
        let wide = (0.105 + 0.022 * (u * 3.1).sin() - 0.022 * u) * l;
        let color = tint(plate, if j % 2 == 0 { 0.86 } else { 1.0 });
        let half = (chain.spacing * 0.72, wide);
        pen.blob(
            (mid, high),
            chain.heading(j),
            half,
            0.0,
            color,
            PLATE,
            0.0,
            0.8,
        );
    }
    pen.blob(
        head(0.10, 0.0, 0.11),
        look,
        (0.125 * l, 0.115 * l),
        0.0,
        head_color,
        CHITIN,
        0.0,
        0.9,
    );
    for side in [-1.0f32, 1.0] {
        let eye = head(0.165, 0.062 * side, 0.15);
        pen.blob(
            eye,
            look,
            (0.018 * l, 0.014 * l),
            0.0,
            [0.01; 3],
            CHITIN,
            0.0,
            1.4,
        );
    }
}

/// The one critter seen from the side, standing on an edge.
pub fn draw_worm(worm: &Worm, out: &mut Vec<Prim>) {
    let first = out.len();
    let l = worm.len;
    let mut pen = Pen {
        out,
        seed: worm.seed,
    };
    let pick = (worm.seed * 6.13).fract();
    // Mostly green, some look like a twig.
    let skin = if pick < 0.7 {
        tint([0.36, 0.55, 0.13], 0.85 + 0.4 * pick)
    } else {
        [0.42, 0.30, 0.17]
    };
    let radius = worm.radius();
    let z = 0.09 * l;
    let curve = worm.curve();
    let n = curve.len() - 1;
    let dir = |i: usize| (curve[(i + 1).min(n)] - curve[i.saturating_sub(1)]).angle();
    let side = |i: usize| worm.belly_at(i as f32 / n as f32);

    // Three small pointed legs behind the head, two stout grippers at the
    // rear, all on the belly side.
    for (i, lean, reach, thick, shade) in [
        (n, 0.10, 0.85, 0.013, 0.55),
        (n - 1, 0.25, 0.80, 0.013, 0.55),
        (n - 2, 0.35, 0.75, 0.013, 0.55),
        (3, 0.10, 0.62, 0.030, 0.88),
        (0, 0.15, 0.62, 0.032, 0.88),
    ] {
        let belly = side(i);
        let along = V2::from_angle(dir(i));
        let down = along.perp() * belly;
        let hip = curve[i] + down * (0.55 * radius);
        let foot = curve[i] + (down * (1.0 + 0.6 * reach) + along * (lean * belly.abs())) * radius;
        let thin = if i > 3 { 0.35 } else { 0.95 };
        let r = (thick * l, thick * thin * l);
        pen.limb((hip, z), (foot, z), r, tint(skin, shade), CHITIN, 0.0);
    }

    for i in 0..n {
        let plump = |i: usize| 1.0 - 0.16 * ((i as f32 / n as f32 - 0.45).abs() * 2.0).powi(2);
        let r = (radius * plump(i), radius * plump(i + 1));
        pen.limb((curve[i], z), (curve[i + 1], z), r, skin, CATERPILLAR, 0.0);
        // The shader needs to know which side is the belly.
        pen.out.last_mut().unwrap().seed = side(i);
    }

    let look = dir(n);
    let belly = side(n);
    let head = |x: f32, y: f32| (to_world(curve[n], look, v2(x, y * belly) * l), z);
    let head_color = tint([skin[0] * 1.15, skin[1] * 0.85, skin[2]], 0.8);
    let half = (0.046 * l, 0.049 * l);
    pen.blob(
        head(0.028, 0.004),
        look,
        half,
        0.0,
        head_color,
        CHITIN,
        0.0,
        0.5,
    );
    pen.blob(
        head(0.046, 0.010),
        look,
        (0.009 * l, 0.009 * l),
        0.0,
        [0.01; 3],
        CHITIN,
        0.0,
        1.4,
    );
    let jaw = (head(0.055, 0.030), head(0.070, 0.042));
    pen.limb(
        jaw.0,
        jaw.1,
        (0.014 * l, 0.008 * l),
        tint(head_color, 0.5),
        CHITIN,
        0.0,
    );

    // Behind its window's edge it can't be seen.
    if !worm.ledge.inside && !worm.falling() && !worm.crossing() {
        let Rect { x, y, w, h } = worm.ledge.rect;
        for prim in &mut out[first..] {
            prim.cover = [x, y, x + w, y + h];
            prim.kind += UNSHADED;
        }
    }
}

fn draw_roach(roach: &Runner, out: &mut Vec<Prim>) {
    let b = &roach.body;
    let l = b.size;
    let mut pen = Pen { out, seed: b.seed };
    let vary = 0.85 + 0.3 * (b.seed * 5.17).fract();
    let wing = tint([0.36, 0.145, 0.05], vary);
    let leg_color = tint([0.34, 0.15, 0.06], vary);
    let dark = tint([0.12, 0.05, 0.025], vary);

    let running = (b.speed / (4.0 * l)).min(1.0);
    let sway = (b.gait.phase * std::f32::consts::TAU).sin() * running;
    let heading = b.heading + sway * 0.04;
    let at = |x: f32, y: f32, z: f32| (to_world(b.pos, heading, v2(x, y) * l), z * l);
    let f = V2::from_angle(heading);

    // Flat, sprawling legs with spines on the shins.
    for (i, (leg, foot)) in b.gait.spec.legs.iter().zip(&b.gait.feet).enumerate() {
        let side = if i < 3 { -1.0 } else { 1.0 };
        let hip = (to_world(b.pos, heading, leg.hip), 0.08 * l);
        // Cleaning: the front foot holds the antenna to the mouth.
        let k = if i % 3 == 0 {
            roach.groom.on(side)
        } else {
            0.0
        };
        let pull = 0.03 * (roach.clock * 6.0).sin();
        let hold = at(0.56 + pull, 0.07 * side, 0.0).0;
        let foot3 = (foot.pos.lerp(hold, k), mix(foot.z, 0.07 * l, k));
        let inward = (hip.0 - foot3.0).norm();
        let ankle = (foot3.0 + inward * (0.15 * l), foot3.1 + 0.03 * l);
        let (femur, tibia) = [(0.22, 0.18), (0.21, 0.21), (0.27, 0.33)][i % 3];
        let side_dir = if i % 3 == 1 { -f } else { f.perp() * side };
        let k = knee(hip, ankle, femur * l, tibia * l, side_dir, 0.85);
        pen.limb(hip, k, (0.034 * l, 0.024 * l), leg_color, CHITIN, 0.0);
        pen.limb(
            k,
            ankle,
            (0.019 * l, 0.012 * l),
            tint(leg_color, 0.85),
            CHITIN,
            0.04 * l,
        );
        pen.limb(ankle, foot3, (0.010 * l, 0.006 * l), leg_color, CHITIN, 0.0);
    }

    let bend = (b.flex * 0.02).clamp(-0.15, 0.15);
    let tail = heading + bend;
    let body = |x: f32, y: f32| to_world(b.pos, tail, v2(x, y) * l);
    let look = heading - bend + (roach.clock * 0.9 + b.seed).sin() * 0.05;

    // Whip-like antennae, sweeping slowly at rest and swept back by speed.
    for side in [-1.0f32, 1.0] {
        let t = roach.clock * 2.3 + side * 1.9 + b.seed;
        let mut p = at(0.45, 0.045 * side, 0.09);
        let swing = 0.22 * t.sin() + 0.13 * (t * 2.3).sin();
        // Cleaning bends the antenna into a loop that passes the mouth.
        let k = roach.groom.on(side);
        let tug = 0.05 * (roach.clock * 6.0).sin();
        let mut dir = look + side * mix(0.42 + swing + 0.12 * running, 1.25, k);
        let segments = 9;
        for n in 0..segments {
            let u = n as f32 / segments as f32;
            let next = (
                p.0 + V2::from_angle(dir) * (0.115 * l),
                (0.09 + 0.05 * (u * 3.1).sin() - 0.05 * u) * l,
            );
            let r = |u: f32| (0.0095 - 0.005 * u) * l;
            pen.limb(
                p,
                next,
                (r(u), r(u + 0.11)),
                tint(leg_color, 0.8),
                CHITIN,
                0.0,
            );
            let free = side * (0.05 + 0.07 * running) + 0.07 * (t * 1.4 - u * 4.0).sin();
            dir += mix(free, -side * (0.52 + tug) * (1.0 - u * 0.6), k);
            p = next;
        }
        // Cerci at the tail.
        let (c0, c1) = (body(-0.43, 0.07 * side), body(-0.54, 0.125 * side));
        pen.limb(
            (c0, 0.07 * l),
            (c1, 0.06 * l),
            (0.02 * l, 0.007 * l),
            dark,
            CHITIN,
            0.0,
        );
    }

    pen.blob(
        at(0.405, 0.0, 0.08),
        look,
        (0.075 * l, 0.082 * l),
        0.0,
        dark,
        CHITIN,
        0.0,
        0.8,
    );
    for side in [-1.0f32, 1.0] {
        let eye = at(0.425, 0.062 * side, 0.10);
        pen.blob(
            eye,
            look,
            (0.03 * l, 0.02 * l),
            0.0,
            [0.01; 3],
            CHITIN,
            0.0,
            1.4,
        );
    }
    // Abdomen peeking out from under the wings.
    let belly = (body(-0.10, 0.0), 0.08 * l);
    pen.blob(
        belly,
        tail,
        (0.375 * l, 0.196 * l),
        0.0,
        dark,
        GASTER,
        0.0,
        0.6,
    );
    let wings = (body(-0.105, 0.0), 0.12 * l);
    pen.blob(
        wings,
        tail,
        (0.405 * l, 0.180 * l),
        0.08,
        wing,
        WINGS,
        0.0,
        0.9,
    );
    let shield = at(0.275, 0.0, 0.14);
    pen.blob(
        shield,
        heading,
        (0.135 * l, 0.172 * l),
        -0.12,
        wing,
        PRONOTUM,
        0.0,
        1.0,
    );
}

pub fn draw_spider(sp: &Spider, out: &mut Vec<Prim>) {
    let b: &Body = &sp.body;
    let l = b.size;
    let mut pen = Pen { out, seed: b.seed };
    let brown = [0.27, 0.185, 0.115];
    let leg_color = [0.30, 0.205, 0.125];

    let moving = (b.speed / (3.0 * l)).min(1.0);
    let sway = (b.gait.phase * std::f32::consts::TAU).sin() * moving;
    let heading = b.heading + sway * 0.03;
    // Slow breathing while at rest.
    let breathe = 1.0 + 0.012 * (sp.clock * 2.2).sin();
    let at = |x: f32, y: f32, z: f32| (to_world(b.pos, heading, v2(x, y) * l), z * l);

    let f = V2::from_angle(heading);
    for (i, (leg, foot)) in b.gait.spec.legs.iter().zip(&b.gait.feet).enumerate() {
        let row = i % 4;
        let hip = (to_world(b.pos, heading, leg.hip), 0.26 * l);
        let reach = leg.rest.len();
        // Front legs lifted high, slowly feeling the air.
        let side = if i < 4 { -1.0 } else { 1.0 };
        let lift = if row == 0 { sp.raise.on(side) } else { 0.0 };
        let t = sp.clock * 2.6 + side * 0.8;
        let air = at(
            1.38 + 0.07 * t.sin(),
            side * (0.42 + 0.09 * (t * 0.7).cos()),
            0.0,
        )
        .0;
        let height = (0.72 + 0.10 * (t * 1.3).sin()) * l;
        let foot3 = (foot.pos.lerp(air, lift), mix(foot.z, height, lift));
        let inward = (hip.0 - foot3.0).norm();
        let ankle = (
            foot3.0 + inward * (0.27 * reach),
            foot3.1 + mix(0.17, 0.02, lift) * l,
        );
        let side_dir = if row < 2 { f } else { -f };
        let k = knee(hip, ankle, 0.46 * reach, 0.42 * reach, side_dir, 0.36);
        // Hide the knee joint under a short patella.
        let past = (k.0.lerp(ankle.0, 0.22), k.1 + (ankle.1 - k.1) * 0.1);
        let hair = 0.055 * l;
        let m = SPIDER_LEG;
        pen.limb(
            ankle,
            foot3,
            (0.021 * l, 0.012 * l),
            tint(leg_color, 0.8),
            m,
            hair * 0.5,
        );
        pen.limb(past, ankle, (0.034 * l, 0.022 * l), leg_color, m, hair);
        pen.limb(
            k,
            past,
            (0.038 * l, 0.036 * l),
            tint(leg_color, 0.85),
            m,
            hair,
        );
        pen.limb(
            hip,
            k,
            (0.047 * l, 0.039 * l),
            tint(leg_color, 1.05),
            m,
            hair,
        );
    }

    // Pedipalps feel around in front.
    for side in [-1.0f32, 1.0] {
        let t = sp.clock * 3.1 + side * 1.1;
        let tap = t.sin() * (t * 0.37).sin().max(0.0);
        let elbow = at(0.56, 0.12 * side, 0.26);
        let tip = at(0.68, (0.075 + 0.015 * tap) * side, 0.08 + 0.06 * tap);
        let base = at(0.42, 0.07 * side, 0.2);
        pen.limb(
            base,
            elbow,
            (0.027 * l, 0.025 * l),
            leg_color,
            SPIDER_LEG,
            0.03 * l,
        );
        pen.limb(
            elbow,
            tip,
            (0.025 * l, 0.030 * l),
            tint(leg_color, 0.8),
            SPIDER_LEG,
            0.04 * l,
        );
        // Chelicerae.
        let c = (at(0.42, 0.045 * side, 0.18), at(0.52, 0.04 * side, 0.12));
        pen.limb(
            c.0,
            c.1,
            (0.045 * l, 0.03 * l),
            tint(brown, 0.5),
            CHITIN,
            0.0,
        );
    }

    let bend = (b.flex * 0.06).clamp(-0.25, 0.25);
    let waist = at(0.05, 0.0, 0.26);
    let tail = heading + bend;
    let abdomen = (waist.0 - V2::from_angle(tail) * (0.30 * l), 0.30 * l);
    // Spinnerets.
    for side in [-1.0f32, 1.0] {
        let p = to_world(abdomen.0, tail, v2(-0.29, 0.03 * side) * l);
        let q = to_world(abdomen.0, tail, v2(-0.37, 0.045 * side) * l);
        pen.limb(
            (p, 0.2 * l),
            (q, 0.18 * l),
            (0.022 * l, 0.012 * l),
            brown,
            SPIDER_LEG,
            0.0,
        );
    }
    let half = (0.325 * l * breathe, 0.215 * l * breathe);
    pen.blob(abdomen, tail, half, -0.12, brown, ABDOMEN, 0.05 * l, 0.22);
    let carapace = at(0.235, 0.0, 0.28);
    pen.blob(
        carapace,
        heading,
        (0.225 * l, 0.178 * l),
        -0.2,
        brown,
        CARAPACE,
        0.03 * l,
        0.4,
    );
    // Eight eyes in two rows.
    for side in [-1.0f32, 1.0] {
        for (x, y, r) in [
            (0.425, 0.022, 0.017),
            (0.415, 0.06, 0.012),
            (0.385, 0.03, 0.019),
            (0.365, 0.075, 0.016),
        ] {
            let eye = at(x, y * side, 0.34);
            pen.blob(
                eye,
                heading,
                (r * l, r * l),
                0.0,
                [0.01; 3],
                CHITIN,
                0.0,
                1.6,
            );
        }
    }
}

pub fn draw_fly(fly: &Fly, out: &mut Vec<Prim>) {
    let b = &fly.body;
    let mut pen = Pen { out, seed: b.seed };
    // Closer to the eye when high up.
    let grow = 1.0 + 0.09 * fly.z / b.size;
    let l = b.size * grow;
    let pick = (b.seed * 8.37).fract();
    // Grey house flies, and now and then a greenbottle.
    let green = pick > 0.65;
    let (chest, belly, shine) = if green {
        ([0.07, 0.34, 0.13], [0.09, 0.37, 0.12], 1.5)
    } else {
        let vary = 0.85 + 0.45 * pick;
        (
            tint([0.30, 0.29, 0.27], vary),
            tint([0.34, 0.29, 0.20], vary),
            0.35,
        )
    };
    let leg_color = [0.085, 0.07, 0.06];
    let eye_color = [0.36, 0.055, 0.03];

    let (sin, cos) = fly.roll.sin_cos();
    let at = |x: f32, y: f32, z: f32| {
        // Leaning over lifts one side.
        let (y, up) = (y * cos + (z - 0.15) * sin, (z - 0.15) * cos - y * sin);
        let p = to_world(b.pos, b.heading, v2(x, y) * l);
        (p, fly.z + (0.15 + up).max(0.01) * l)
    };
    let f = V2::from_angle(b.heading);

    // Near the ground the legs reach down, in flight they are drawn in.
    let near = (fly.z / (2.2 * b.size)).clamp(0.0, 1.0);
    let tuck = near * near * (3.0 - 2.0 * near);
    let rub = (fly.clock * 27.0).sin();
    for (i, (leg, foot)) in b.gait.spec.legs.iter().zip(&b.gait.feet).enumerate() {
        let row = i % 3;
        let side = if i < 3 { -1.0 } else { 1.0 };
        let home = leg.hip * (1.0 / b.size);
        let hip = at(home.x, home.y, 0.11);
        let rest = leg.rest * (1.0 / b.size);
        let folded = [v2(0.40, 0.13), v2(0.03, 0.27), v2(-0.34, 0.19)][row];
        let hang = rest.lerp(v2(folded.x, folded.y * side), tuck);
        let pose = at(hang.x, hang.y, 0.05 * tuck);
        let mut end = (foot.pos.lerp(pose.0, fly.air), mix(foot.z, pose.1, fly.air));
        // Cleaning: the two feet slide along each other.
        let (k, hold) = match row {
            0 => (
                fly.front.amount,
                at(0.62 + 0.045 * rub * side, 0.022 * side, 0.08),
            ),
            2 => (
                fly.rear.amount,
                at(-0.60 + 0.05 * rub * side, 0.024 * side, 0.06),
            ),
            _ => (0.0, end),
        };
        end = (end.0.lerp(hold.0, k), mix(end.1, hold.1, k));
        let inward = (hip.0 - end.0).norm();
        let ankle = (end.0 + inward * (0.14 * l), end.1 + 0.035 * l);
        let (femur, tibia) = [(0.20, 0.19), (0.21, 0.21), (0.25, 0.26)][row];
        let side_dir = if row == 1 { -f } else { f.perp() * side };
        let k = knee(hip, ankle, femur * l, tibia * l, side_dir, 0.7);
        let hair = 0.03 * l;
        pen.limb(hip, k, (0.027 * l, 0.020 * l), leg_color, CHITIN, hair);
        pen.limb(k, ankle, (0.018 * l, 0.012 * l), leg_color, CHITIN, hair);
        pen.limb(ankle, end, (0.011 * l, 0.009 * l), leg_color, CHITIN, 0.0);
    }

    // The head turns a little on its own, and nods while it is cleaned.
    let nod = 0.012 * rub * fly.front.amount;
    let turn = 0.10 * (fly.clock * 1.1).sin() * (fly.clock * 0.43).sin() * (1.0 - fly.air);
    let head = |x: f32, y: f32, z: f32| {
        let p = V2::from_angle(turn);
        let (x, y) = (x * p.x - y * p.y, x * p.y + y * p.x);
        at(0.335 + nod + x, y, z)
    };
    let look = b.heading + turn;
    for side in [-1.0f32, 1.0] {
        let (base, tip) = (
            head(0.10, 0.025 * side, 0.17),
            head(0.155, 0.045 * side, 0.15),
        );
        pen.limb(base, tip, (0.016 * l, 0.008 * l), leg_color, CHITIN, 0.0);
    }

    let tail = b.heading + (b.flex * 0.02).clamp(-0.15, 0.15);
    let long = (0.235 * l, 0.172 * l * (0.75 + 0.25 * cos));
    let hair = 0.045 * l;
    pen.blob(
        at(-0.215, 0.0, 0.14),
        tail,
        long,
        0.10,
        belly,
        FLY_ABDOMEN,
        hair,
        shine,
    );
    pen.blob(
        at(-0.045, 0.0, 0.20),
        b.heading,
        (0.075 * l, 0.085 * l),
        0.0,
        tint(chest, 0.8),
        CHITIN,
        hair,
        shine,
    );
    pen.blob(
        at(0.12, 0.0, 0.19),
        b.heading,
        (0.185 * l, 0.165 * l),
        -0.05,
        chest,
        FLY_THORAX,
        hair,
        shine,
    );
    pen.blob(
        head(0.03, 0.0, 0.17),
        look,
        (0.095 * l, 0.135 * l),
        0.0,
        [0.20, 0.18, 0.15],
        CHITIN,
        0.0,
        0.4,
    );
    for side in [-1.0f32, 1.0] {
        pen.blob(
            head(0.035, 0.088 * side, 0.19),
            look + 0.25 * side,
            (0.095 * l, 0.074 * l),
            0.0,
            eye_color,
            CHITIN,
            0.0,
            1.1,
        );
    }

    // Wings last, as they lie on top. Angles are off the forward direction.
    let twitch = ((fly.clock * 1.7 + b.seed).sin() - 0.96).max(0.0) * 5.0;
    for side in [-1.0f32, 1.0] {
        let hinge = at(0.10, 0.125 * side, 0.24);
        let mut wing = |angle: f32, size: (f32, f32), color, material, seed: f32| {
            let (half, wide) = (size.0 * l, size.1 * l);
            let flat = V2::from_angle(angle);
            // Foreshortened when leaning.
            let dir = v2(flat.x, flat.y * side * cos).angle() + b.heading;
            let mid = hinge.0 + V2::from_angle(dir) * half;
            pen.seed = seed;
            let c = (mid, hinge.1);
            pen.blob(c, dir, (half, wide), 0.22, color, material, 0.0, 0.5);
        };
        if fly.spread < 0.6 {
            let angle = 2.90 - 0.25 * twitch - 1.6 * fly.spread;
            // The sign tells the shader which edge is the leading one.
            wing(
                angle,
                (0.37, 0.145),
                [0.62, 0.60, 0.55],
                CLEAR_WING,
                side * (1.0 + b.seed),
            );
        } else {
            for n in 0..8 {
                let sweep = n as f32 / 7.0;
                let flicker = (fly.clock * 97.0 + n as f32 * 2.1 + side).sin();
                wing(
                    1.02 + 1.15 * sweep,
                    (0.36, 0.135),
                    tint([0.74, 0.73, 0.70], 0.9 + 0.25 * flicker),
                    WING_BLUR,
                    0.0,
                );
            }
        }
    }
}
