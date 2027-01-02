//! Keeps bodies apart. Each body is a capsule along its spine; legs and
//! antennae may still cross, as they do in real crowds.

use crate::math::*;

#[derive(Clone, Copy)]
pub struct Solid {
    /// Which critter it belongs to, and which piece of it.
    pub owner: usize,
    pub part: usize,
    /// Ends of the spine.
    pub a: V2,
    pub b: V2,
    pub r: f32,
    pub center: V2,
    pub heading: f32,
    pub size: f32,
    /// How easily it gives way; 0 for not at all.
    pub give: f32,
    /// Only solids in the same layer touch: 0 is on top of the windows,
    /// anything else is under that window.
    pub layer: i64,
    pub kind: Kind,
    pub moving: bool,
}

#[derive(Clone, Copy, PartialEq)]
pub enum Kind {
    Ant,
    Runner,
    Spider,
    Worm,
    Fly,
    /// Mid-pounce; passes over ants.
    Pouncing,
}

#[derive(Clone, Copy, Default)]
pub struct Push {
    pub shift: V2,
    pub twist: f32,
}

/// Nearest points of two line segments.
fn nearest(p1: V2, q1: V2, p2: V2, q2: V2) -> (V2, V2) {
    let on = |p: V2, a: V2, b: V2| {
        let d = b - a;
        let t = (p - a).dot(d) / d.dot(d).max(1e-6);
        a + d * t.clamp(0.0, 1.0)
    };
    // Crossing spines: use the crossing point.
    let (d1, d2, r) = (q1 - p1, q2 - p2, p2 - p1);
    let cross = |a: V2, b: V2| a.x * b.y - a.y * b.x;
    let den = cross(d1, d2);
    if den.abs() > 1e-4 {
        let (t, u) = (cross(r, d2) / den, cross(r, d1) / den);
        if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
            let c = p1 + d1 * t;
            return (c, c);
        }
    }
    // Otherwise one of the four ends is involved.
    [
        (p1, on(p1, p2, q2)),
        (q1, on(q1, p2, q2)),
        (on(p2, p1, q1), p2),
        (on(q2, p1, q1), q2),
    ]
    .into_iter()
    .min_by(|x, y| (x.0 - x.1).len().total_cmp(&(y.0 - y.1).len()))
    .unwrap()
}

fn touches(a: &Solid, b: &Solid) -> bool {
    use Kind::*;
    a.owner != b.owner
        && a.layer == b.layer
        && !matches!((a.kind, b.kind), (Ant, Pouncing) | (Pouncing, Ant))
}

/// How deep two bodies overlap, 0..1 of their combined half-widths.
#[cfg(test)]
pub fn overlap(a: &Solid, b: &Solid) -> Option<f32> {
    contact(a, b, a.r + b.r).map(|c| c.0)
}

/// Depth (0..1 of `reach`) and contact points of spines closer than `reach`.
fn contact(a: &Solid, b: &Solid, reach: f32) -> Option<(f32, V2, V2)> {
    if !touches(a, b) {
        return None;
    }
    if (a.center - b.center).len() > reach + 0.5 * (a.size + b.size) {
        return None;
    }
    let (p, q) = nearest(a.a, a.b, b.a, b.b);
    let gap = (p - q).len();
    (gap < reach).then_some((1.0 - gap / reach, p, q))
}

/// Works out how each body has to move to come apart smoothly.
pub fn separate(solids: &[Solid], dt: f32) -> Vec<Push> {
    let mut push = vec![Push::default(); solids.len()];
    let rate = 1.0 - (-35.0 * dt).exp();
    for i in 0..solids.len() {
        for j in i + 1..solids.len() {
            let (a, b) = (&solids[i], &solids[j]);
            let give = a.give + b.give;
            if give <= 0.0 {
                continue;
            }
            // Bodies react a little before they touch.
            let reach = (a.r + b.r) * 1.35;
            let Some((depth, p, q)) = contact(a, b, reach) else {
                continue;
            };
            let apart = if (q - p).len() > 0.05 {
                q - p
            } else {
                b.center - a.center
            };
            let n = apart.norm();
            let amount = depth * reach * rate;
            for (k, me, n, at) in [(i, a, n, p), (j, b, -n, q)] {
                let share = me.give / give;
                let mut shift = n * (-amount * share);
                // Head-on: both step to their own right.
                let fwd = V2::from_angle(me.heading);
                if me.moving && fwd.dot(n) > 0.5 {
                    shift += fwd.perp() * (amount * share * 0.8);
                }
                let arm = at - me.center;
                let torque = arm.x * shift.y - arm.y * shift.x;
                push[k].shift += shift;
                push[k].twist += torque * 2.5 / (me.size * me.size);
            }
        }
    }
    push
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nearest_points() {
        let (p, q) = nearest(v2(0.0, 0.0), v2(10.0, 0.0), v2(5.0, 3.0), v2(5.0, 9.0));
        assert_eq!((p, q), (v2(5.0, 0.0), v2(5.0, 3.0)));
        let (p, q) = nearest(v2(0.0, 0.0), v2(10.0, 0.0), v2(5.0, -3.0), v2(5.0, 9.0));
        assert!((p - q).len() < 1e-4 && (p - v2(5.0, 0.0)).len() < 1e-4);
    }
}
