//! Instantaneous kinematics, loop detection, fixed bodies, and null-space solver.

use std::collections::HashMap;

use crate::joints::JointLink;
use crate::math::{v3, V3};
use crate::pose::{body_poses, Pose};

#[derive(Clone, Debug, PartialEq)]
pub enum Mobility {
    /// Can turn or slide.
    Free,
    /// Cannot move: the other joints of its loop (`by`, indices into the joints) hold it.
    Locked { by: Vec<usize> },
    /// Has no travel by design (a slider with no range: the modded half block offset).
    Fixed,
}

/// Each joint's mobility (`joints`: every joint, loops included, `model::all_joint_links`) with
/// the bodies at `poses` (empty: as built). The first body of each group of jointed bodies stays
/// put; the check is on velocities (instantaneous), so it holds at this pose only.
pub fn mobility(joints: &[JointLink], n_bodies: usize, poses: &[Pose]) -> Vec<Mobility> {
    mobility_basis(joints, n_bodies, poses, None).0
}

/// `mobility`, with the motions the joints allow (a basis, 6 twist values per moving body) and
/// each body's first column in them (None: a fixed body). `fixed`: the bodies that stay put, else
/// the first of each group.
pub(super) fn mobility_basis(joints: &[JointLink], n_bodies: usize, poses: &[Pose], held: Option<&[bool]>) -> (Vec<Mobility>, Vec<Vec<f64>>, Vec<Option<usize>>) {
    let pose = |b: usize| poses.get(b).copied().unwrap_or(Pose::IDENTITY);
    let fixed = |j: &JointLink| j.slide && j.travel.1 - j.travel.0 < 1e-9;
    // One fixed body per group of jointed bodies: the lowest-numbered one no joint carries.
    let mut group: Vec<usize> = (0..n_bodies).collect();
    fn root(g: &mut [usize], b: usize) -> usize {
        if g[b] != b {
            g[b] = root(g, g[b]);
        }
        g[b]
    }
    for j in joints.iter().filter(|j| j.parent < n_bodies && j.child < n_bodies) {
        let (a, b) = (root(&mut group, j.parent), root(&mut group, j.child));
        group[a.max(b)] = a.min(b);
    }
    let carried = |b: usize| joints.iter().any(|j| j.child == b);
    let mut anchor = vec![usize::MAX; n_bodies];
    for b in 0..n_bodies {
        let r = root(&mut group, b);
        let better = anchor[r] == usize::MAX || (carried(anchor[r]) && !carried(b));
        if better {
            anchor[r] = b;
        }
    }
    let mut col = vec![None; n_bodies];
    let mut n = 0;
    for (b, c) in col.iter_mut().enumerate() {
        let held = held.map_or(anchor[root(&mut group, b)] == b, |f| f.get(b).copied().unwrap_or(false));
        if !held {
            *c = Some(n);
            n += 6;
        }
    }
    // Rows on the body twists (ω, v at the origin): the child's minus the parent's.
    let row = |j: &JointLink, w: V3, v: V3| -> Vec<f64> {
        let mut r = vec![0.0; n];
        for (b, s) in [(j.child, 1.0), (j.parent, -1.0)] {
            if let Some(c) = col.get(b).copied().flatten() {
                for k in 0..3 {
                    r[c + k] += s * w.get(k);
                    r[c + 3 + k] += s * v.get(k);
                }
            }
        }
        r
    };
    let frame = |j: &JointLink| {
        let t = pose(j.parent);
        let (q, a) = (t.apply(j.point), t.dir(j.axis).norm());
        let e1 = if a.x.abs() < 0.9 { a.cross(v3(1.0, 0.0, 0.0)) } else { a.cross(v3(0.0, 1.0, 0.0)) }.norm();
        (q, a, e1, a.cross(e1))
    };
    let turn = |j: &JointLink, e: V3| row(j, e, V3::ZERO);
    let shift = |j: &JointLink, q: V3, e: V3| row(j, q.cross(e), e);
    let axes = [v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), v3(0.0, 0.0, 1.0)];
    let mut rows = Vec::new();
    for j in joints {
        let (q, _, e1, e2) = frame(j);
        if fixed(j) {
            rows.extend(axes.iter().map(|&e| turn(j, e)).chain(axes.iter().map(|&e| shift(j, q, e))));
        } else if j.slide {
            rows.extend(axes.iter().map(|&e| turn(j, e)).chain([shift(j, q, e1), shift(j, q, e2)]));
        } else {
            rows.extend([turn(j, e1), turn(j, e2)].into_iter().chain(axes.iter().map(|&e| shift(j, q, e))));
        }
    }
    let free = null_space(rows, n);
    let m = joints
        .iter()
        .enumerate()
        .map(|(i, j)| {
            if fixed(j) {
                return Mobility::Fixed;
            }
            // Between two fixed bodies (both chosen fixed).
            if j.parent != j.child && [j.parent, j.child].iter().all(|&b| col.get(b).is_some_and(|c| c.is_none())) {
                return Mobility::Locked { by: loop_mates(joints, i) };
            }
            let (q, a, _, _) = frame(j);
            let rate = if j.slide { shift(j, q, a) } else { turn(j, a) };
            let size = rate.iter().map(|v| v * v).sum::<f64>().sqrt();
            let moves = free.iter().any(|x| {
                let d: f64 = rate.iter().zip(x).map(|(r, x)| r * x).sum();
                d.abs() > 1e-7 * size * x.iter().map(|v| v * v).sum::<f64>().sqrt()
            });
            if size == 0.0 || moves {
                Mobility::Free
            } else {
                Mobility::Locked { by: loop_mates(joints, i) }
            }
        })
        .collect();
    (m, free, col)
}

/// Each body's mechanism (`usize::MAX` for a fixed body): the bodies joined to each other, not
/// through a fixed one (each door, each landing gear, a crank with its rod and piston). Fixed
/// bodies are the ones `tree` places nothing on, and the ones welded (`joints::welds`).
pub fn mechanisms(tree: &[JointLink], all: &[JointLink], n_bodies: usize) -> Vec<usize> {
    let moving: Vec<bool> = fixed_bodies(tree, all, n_bodies).into_iter().map(|f| !f).collect();
    let mut up: Vec<usize> = (0..n_bodies).collect();
    fn root(g: &mut [usize], b: usize) -> usize {
        if g[b] != b {
            g[b] = root(g, g[b]);
        }
        g[b]
    }
    for j in all.iter().filter(|j| j.parent < n_bodies && j.child < n_bodies && moving[j.parent] && moving[j.child]) {
        let (a, b) = (root(&mut up, j.parent), root(&mut up, j.child));
        up[a.max(b)] = a.min(b);
    }
    let mut ids = HashMap::new();
    (0..n_bodies)
        .map(|b| if moving[b] { let r = root(&mut up, b); let n = ids.len(); *ids.entry(r).or_insert(n) } else { usize::MAX })
        .collect()
}

/// The bodies that stay put: those `tree` places nothing on and those `all` welds.
pub fn fixed_bodies(tree: &[JointLink], all: &[JointLink], n_bodies: usize) -> Vec<bool> {
    (0..n_bodies).map(|b| !tree.iter().any(|j| j.child == b) || all.iter().any(|j| j.comp == crate::joints::WELD && j.child == b)).collect()
}

/// Which joints (`edges`: the two bodies each joins) are on a closed loop: their bodies stay joined
/// without them. Two joints between the same two bodies are a loop too.
pub fn on_loops(edges: &[(usize, usize)]) -> Vec<bool> {
    (0..edges.len())
        .map(|e| {
            let (a, b) = edges[e];
            let mut seen = vec![a];
            let mut k = 0;
            while let Some(&x) = seen.get(k) {
                for (i, &(p, q)) in edges.iter().enumerate() {
                    for (u, v) in [(p, q), (q, p)] {
                        if i != e && u == x && !seen.contains(&v) {
                            seen.push(v);
                        }
                    }
                }
                k += 1;
            }
            a != b && seen.contains(&b)
        })
        .collect()
}

/// Degrees of freedom of each mechanism (`mech_of`, `mechanisms`) in a basis of allowed motions.
pub(super) fn dofs(basis: &[Vec<f64>], col: &[Option<usize>], mech_of: &[usize], n_mech: usize) -> Vec<usize> {
    (0..n_mech)
        .map(|m| {
            let cols: Vec<usize> = (0..mech_of.len()).filter(|&b| mech_of[b] == m).filter_map(|b| col.get(b).copied().flatten()).flat_map(|c| c..c + 6).collect();
            let rows: Vec<Vec<f64>> = basis.iter().map(|x| cols.iter().map(|&c| x[c]).collect()).collect();
            // The rank of the motions seen on this mechanism's bodies.
            cols.len() - null_space(rows, cols.len()).len()
        })
        .collect()
}

/// `mobility` at the pose `settings` of `tree`, and also a little way along each joint's travel:
/// at a dead centre (a crank in line with its rod) the first-order check holds a joint that
/// moves as soon as the rest does. A joint free at any of those poses is free.
/// Also each mechanism's degrees of freedom (`mechanisms`), the fewest seen at those poses (a
/// dead centre can show more).
pub fn mobility_near(tree: &[JointLink], all: &[JointLink], n_bodies: usize, settings: &[f64]) -> (Vec<Mobility>, Vec<usize>) {
    let mech_of = mechanisms(tree, all, n_bodies);
    let n_mech = mech_of.iter().filter(|&&m| m != usize::MAX).max().map_or(0, |m| m + 1);
    let fixed = fixed_bodies(tree, all, n_bodies);
    let (mut m, basis, col) = mobility_basis(all, n_bodies, &body_poses(tree, n_bodies, &|i, _| settings[i]), Some(&fixed));
    let mut dof = dofs(&basis, &col, &mech_of, n_mech);
    let loops: Vec<usize> = all.iter().filter(|l| !tree.iter().any(|t| t.comp == l.comp)).flat_map(|l| [l.parent, l.child]).collect();
    let on_loop = crate::pose::above(tree, loops.iter().copied());
    // Whether each joint on a loop really moves: a step each way, the rest of its loops following.
    // A linkage stretched straight (two links as long as the gap between their pivots) passes the
    // first-order check but cannot move at all.
    let mut moves = vec![true; tree.len()];
    for &t in on_loop.iter().take(24) {
        moves[t] = false;
        let step = if tree[t].slide { 0.02 } else { 0.05 };
        for d in [step, -step] {
            if !(tree[t].travel.0..=tree[t].travel.1).contains(&(settings[t] + d)) {
                continue;
            }
            let mut s = settings.to_vec();
            s[t] += d;
            let rest: Vec<usize> = on_loop.iter().copied().filter(|&i| i != t).collect();
            if crate::pose::settle(tree, all, n_bodies, &mut s, &rest, &|_, _| {}) > crate::pose::JAM {
                continue; // cannot move that way: the loop does not close
            }
            moves[t] = true;
            let (there, basis, col) = mobility_basis(all, n_bodies, &body_poses(tree, n_bodies, &|i, _| s[i]), Some(&fixed));
            for (a, b) in m.iter_mut().zip(there) {
                if b == Mobility::Free {
                    *a = Mobility::Free;
                }
            }
            for (a, b) in dof.iter_mut().zip(dofs(&basis, &col, &mech_of, n_mech)) {
                *a = (*a).min(b);
            }
        }
        // Held both ways (two tracks side by side whose travels point opposite ways).
        if let Some(a) = all.iter().position(|l| l.comp == tree[t].comp).filter(|_| !moves[t]) {
            m[a] = Mobility::Locked { by: loop_mates(all, a) };
        }
    }
    // A mechanism none of whose looped joints can move is rigid.
    for (k, d) in dof.iter_mut().enumerate() {
        let looped: Vec<usize> = on_loop.iter().copied().filter(|&t| mech_of.get(tree[t].child) == Some(&k)).collect();
        if !looped.is_empty() && looped.iter().all(|&t| !moves[t]) {
            *d = 0;
            for (i, j) in all.iter().enumerate() {
                if [j.parent, j.child].iter().any(|&b| mech_of.get(b) == Some(&k)) {
                    m[i] = Mobility::Locked { by: loop_mates(all, i) };
                }
            }
        }
    }
    (m, dof)
}

/// The joints that share a simple cycle (biconnected component) with joint `i`.
/// Independent loops meeting at a single body (e.g. multiple dual-pivot doors on the main hull)
/// stay in separate components.
pub(super) fn loop_mates(joints: &[JointLink], i: usize) -> Vec<usize> {
    let Some(ji) = joints.get(i) else { return Vec::new() };
    if ji.parent == ji.child {
        return Vec::new();
    }
    let n = joints.iter().map(|j| j.parent.max(j.child) + 1).max().unwrap_or(0);
    let mut adj: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n];
    for (e, j) in joints.iter().enumerate() {
        if j.parent != j.child {
            adj[j.parent].push((e, j.child));
            adj[j.child].push((e, j.parent));
        }
    }
    let mut disc = vec![usize::MAX; n];
    let mut low = vec![0usize; n];
    let mut pushed = vec![false; joints.len()];
    let mut stack = Vec::new();
    let mut comps = Vec::new();
    let mut timer = 0usize;
    #[allow(clippy::too_many_arguments)]
    fn dfs(
        u: usize,
        parent_edge: usize,
        adj: &[Vec<(usize, usize)>],
        disc: &mut [usize],
        low: &mut [usize],
        pushed: &mut [bool],
        stack: &mut Vec<usize>,
        comps: &mut Vec<Vec<usize>>,
        timer: &mut usize,
    ) {
        disc[u] = *timer;
        low[u] = *timer;
        *timer += 1;
        for &(e, v) in &adj[u] {
            if e == parent_edge {
                continue;
            }
            if disc[v] == usize::MAX {
                pushed[e] = true;
                stack.push(e);
                dfs(v, e, adj, disc, low, pushed, stack, comps, timer);
                low[u] = low[u].min(low[v]);
                if low[v] >= disc[u] {
                    let mut comp = Vec::new();
                    while let Some(top) = stack.pop() {
                        comp.push(top);
                        if top == e {
                            break;
                        }
                    }
                    comps.push(comp);
                }
            } else if !pushed[e] && disc[v] < disc[u] {
                pushed[e] = true;
                stack.push(e);
                low[u] = low[u].min(disc[v]);
            }
        }
    }
    dfs(ji.parent, usize::MAX, &adj, &mut disc, &mut low, &mut pushed, &mut stack, &mut comps, &mut timer);
    if !stack.is_empty() {
        comps.push(std::mem::take(&mut stack));
    }
    let mut mates: Vec<usize> = comps
        .into_iter()
        .find(|c| c.contains(&i))
        .unwrap_or_default()
        .into_iter()
        .filter(|&e| e != i)
        .collect();
    mates.sort_unstable();
    mates
}

/// A basis of the null space of `rows` (each `n` long): the motions every row allows.
fn null_space(mut a: Vec<Vec<f64>>, n: usize) -> Vec<Vec<f64>> {
    let tol = 1e-9 * a.iter().flatten().fold(1.0f64, |m, v| m.max(v.abs()));
    let mut pivots = Vec::new();
    let mut r = 0;
    for c in 0..n {
        if r == a.len() {
            break;
        }
        let Some(p) = (r..a.len()).max_by(|&x, &y| a[x][c].abs().total_cmp(&a[y][c].abs())) else { break };
        if a[p][c].abs() < tol {
            continue;
        }
        a.swap(r, p);
        let d = a[r][c];
        a[r].iter_mut().for_each(|v| *v /= d);
        let pivot = a[r].clone();
        for (i, row) in a.iter_mut().enumerate() {
            let f = row[c];
            if i != r && f != 0.0 {
                row.iter_mut().zip(&pivot).for_each(|(v, p)| *v -= f * p);
            }
        }
        pivots.push(c);
        r += 1;
    }
    (0..n)
        .filter(|c| !pivots.contains(c))
        .map(|f| {
            let mut x = vec![0.0; n];
            x[f] = 1.0;
            for (i, &pc) in pivots.iter().enumerate() {
                x[pc] = -a[i][f];
            }
            x
        })
        .collect()
}
