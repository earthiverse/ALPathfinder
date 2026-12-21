use petgraph::graph::NodeIndex;
use petgraph::visit::EdgeRef;
use rustc_hash::{FxBuildHasher, FxHashMap, FxHashSet};
use spade::handles::{FixedFaceHandle, InnerTag};
use spade::{Point2, PositionInTriangulation, Triangulation};
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet, VecDeque};

use crate::PathNode;
use crate::pathfinding::{
    HeuristicTarget, TOWN_WARP_COST, build_path, get_edge_cost, path_travel_cost, simplify_path,
};
use crate::state::{Cdt, Edge, PathfinderState};
use crate::walkability::{can_walk_segment_on_grid, is_walkable_face_handle, is_walkable_grid};

#[inline]
fn point_to_tuple(p: Point2<f32>) -> (f64, f64) {
    (p.x as f64, p.y as f64)
}

#[inline]
fn dist_sq_f64(a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    dx * dx + dy * dy
}

#[inline]
fn dist_f64(a: (f64, f64), b: (f64, f64)) -> f64 {
    dist_sq_f64(a, b).sqrt()
}

#[inline]
fn cross_f64(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

fn point_in_triangle_f64(p: (f64, f64), a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> bool {
    let d1 = cross_f64(a, b, p);
    let d2 = cross_f64(b, c, p);
    let d3 = cross_f64(c, a, p);
    let has_neg = d1 < -1e-9 || d2 < -1e-9 || d3 < -1e-9;
    let has_pos = d1 > 1e-9 || d2 > 1e-9 || d3 > 1e-9;
    !(has_neg && has_pos)
}

fn closest_point_on_segment_f64(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    let abx = b.0 - a.0;
    let aby = b.1 - a.1;
    let len_sq = abx * abx + aby * aby;
    if len_sq <= 1e-12 {
        return a;
    }
    let t = (((p.0 - a.0) * abx + (p.1 - a.1) * aby) / len_sq).clamp(0.0, 1.0);
    (a.0 + t * abx, a.1 + t * aby)
}

fn dist_sq_point_to_segment_f64(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    dist_sq_f64(p, closest_point_on_segment_f64(p, a, b))
}

fn closest_point_on_triangle_f64(
    p: (f64, f64),
    a: (f64, f64),
    b: (f64, f64),
    c: (f64, f64),
) -> (f64, f64) {
    // Compute exact distance across all three edges instead of spade's FaceHandle::distance_2,
    // which returns on the first right-side edge and can mismeasure skinny obtuse triangles.
    if point_in_triangle_f64(p, a, b, c) {
        return p;
    }
    let candidates = [
        closest_point_on_segment_f64(p, a, b),
        closest_point_on_segment_f64(p, b, c),
        closest_point_on_segment_f64(p, c, a),
    ];
    candidates
        .into_iter()
        .min_by(|&q1, &q2| {
            dist_sq_f64(p, q1)
                .partial_cmp(&dist_sq_f64(p, q2))
                .unwrap_or(Ordering::Equal)
        })
        .unwrap()
}

fn point_toward_target_within(from: Point2<f32>, target: Point2<f32>, radius: f32) -> Point2<f32> {
    let fx = from.x as f64;
    let fy = from.y as f64;
    let tx = target.x as f64;
    let ty = target.y as f64;
    let r = radius as f64;
    let dx = fx - tx;
    let dy = fy - ty;
    let dist = (dx * dx + dy * dy).sqrt();
    if dist <= r || dist == 0.0 {
        return from;
    }
    let inv = 1.0 / dist;
    let ux = dx * inv;
    let uy = dy * inv;
    let mut q = Point2::new((tx + r * ux) as f32, (ty + r * uy) as f32);

    // f64->f32 rounding can leave |q - target| slightly above radius.
    let mut eps = 1e-6_f64;
    while dist_f64(point_to_tuple(q), (tx, ty)) > r && eps < 1.0 {
        let r_in = (r * (1.0 - eps)).max(0.0);
        q = Point2::new((tx + r_in * ux) as f32, (ty + r_in * uy) as f32);
        eps *= 4.0;
    }
    q
}

fn closest_point_on_segment_in_disk_f64(
    from: (f64, f64),
    a: (f64, f64),
    b: (f64, f64),
    target: (f64, f64),
    radius: f64,
) -> Option<(f64, f64, f64)> {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let fx = a.0 - target.0;
    let fy = a.1 - target.1;
    let c2 = dx * dx + dy * dy;
    let c0 = fx * fx + fy * fy - radius * radius;

    if c2 <= 1e-12 {
        if c0 <= 1e-7 * radius.max(1.0) {
            return Some((a.0, a.1, dist_sq_f64(a, from)));
        }
        return None;
    }

    let b_half = fx * dx + fy * dy;
    let disc = b_half * b_half - c2 * c0;
    if disc < -1e-7 * c2 {
        return None;
    }

    let sqrt_disc = disc.max(0.0).sqrt();
    let t0 = (-b_half - sqrt_disc) / c2;
    let t1 = (-b_half + sqrt_disc) / c2;
    let t_lo = t0.max(0.0);
    let t_hi = t1.min(1.0);
    if t_lo > t_hi + 1e-9 {
        return None;
    }
    let t_hi = t_hi.max(t_lo);

    let t_proj = ((from.0 - a.0) * dx + (from.1 - a.1) * dy) / c2;
    let t_best = t_proj.clamp(t_lo, t_hi);
    let q = (a.0 + t_best * dx, a.1 + t_best * dy);
    Some((q.0, q.1, dist_sq_f64(q, from)))
}

fn is_valid_within_point(grid: &Cdt, q: Point2<f32>, target: (f64, f64), radius: f64) -> bool {
    dist_f64(point_to_tuple(q), target) <= radius
        && is_walkable_grid(grid, q.x, q.y)
        && is_walkable_grid(grid, q.x.trunc(), q.y.trunc())
}

fn ensure_walkable_in_disk(
    grid: &Cdt,
    face: FixedFaceHandle<InnerTag>,
    qx: f64,
    qy: f64,
    target: (f64, f64),
    radius: f64,
) -> Option<Point2<f32>> {
    let q = Point2::new(qx as f32, qy as f32);
    if is_valid_within_point(grid, q, target, radius) {
        return Some(q);
    }

    let [p0, p1, p2] = grid.face(face).positions();
    let anchor = closest_point_on_triangle_f64(
        target,
        point_to_tuple(p0),
        point_to_tuple(p1),
        point_to_tuple(p2),
    );
    let center = point_to_tuple(grid.face(face).center());

    // Pull slightly toward the disk/triangle anchor or face interior if f32 rounding pushed q out.
    for toward in [anchor, center] {
        for s in [1e-5_f64, 1e-4, 1e-3, 1e-2, 0.1, 1.0] {
            let candidate = Point2::new(
                (qx + s * (toward.0 - qx)) as f32,
                (qy + s * (toward.1 - qy)) as f32,
            );
            if is_valid_within_point(grid, candidate, target, radius) {
                return Some(candidate);
            }
        }
    }

    None
}

fn closest_point_in_face_and_disk(
    grid: &Cdt,
    face: FixedFaceHandle<InnerTag>,
    from: Point2<f32>,
    target: Point2<f32>,
    radius: f32,
) -> Option<(Point2<f32>, f32)> {
    let [p0, p1, p2] = grid.face(face).positions();
    let v0 = point_to_tuple(p0);
    let v1 = point_to_tuple(p1);
    let v2 = point_to_tuple(p2);
    let from_t = point_to_tuple(from);
    let target_t = point_to_tuple(target);
    let r = radius as f64;

    if point_in_triangle_f64(from_t, v0, v1, v2)
        && dist_f64(from_t, target_t) <= r
        && let Some(q) = ensure_walkable_in_disk(grid, face, from_t.0, from_t.1, target_t, r)
    {
        return Some((q, dist_f64(from_t, point_to_tuple(q)) as f32));
    }

    let p_arc = point_toward_target_within(from, target, radius);
    let p_arc_t = point_to_tuple(p_arc);
    if point_in_triangle_f64(p_arc_t, v0, v1, v2)
        && let Some(q) = ensure_walkable_in_disk(grid, face, p_arc_t.0, p_arc_t.1, target_t, r)
    {
        return Some((q, dist_f64(from_t, point_to_tuple(q)) as f32));
    }

    let mut best_raw: Option<(f64, f64, f64)> = None;
    for (a, b) in [(v0, v1), (v1, v2), (v2, v0)] {
        if let Some((qx, qy, d2)) = closest_point_on_segment_in_disk_f64(from_t, a, b, target_t, r)
            && best_raw.is_none_or(|(_, _, best_d2)| d2 < best_d2)
        {
            best_raw = Some((qx, qy, d2));
        }
    }

    let (qx, qy, _) = best_raw?;
    let q = ensure_walkable_in_disk(grid, face, qx, qy, target_t, r)?;
    Some((q, dist_f64(from_t, point_to_tuple(q)) as f32))
}

// Local disk face search

fn collect_walkable_faces_in_disk(
    grid: &Cdt,
    target: Point2<f32>,
    radius: f32,
) -> Vec<FixedFaceHandle<InnerTag>> {
    if grid.all_vertices_on_line() {
        return Vec::new();
    }

    let target_t = point_to_tuple(target);
    let r_pad_sq = (radius as f64 + 1e-4).powi(2);

    let mut queue: VecDeque<FixedFaceHandle<InnerTag>> = VecDeque::new();
    let mut visited: FxHashSet<FixedFaceHandle<InnerTag>> = HashSet::with_hasher(FxBuildHasher);

    let mut push_face = |face: Option<FixedFaceHandle<InnerTag>>| {
        if let Some(f) = face
            && visited.insert(f)
        {
            queue.push_back(f);
        }
    };

    match grid.locate(target) {
        PositionInTriangulation::OnFace(face) => push_face(Some(face)),
        PositionInTriangulation::OnEdge(edge) => {
            let e = grid.directed_edge(edge);
            push_face(e.face().as_inner().map(|f| f.fix()));
            push_face(e.rev().face().as_inner().map(|f| f.fix()));
        }
        PositionInTriangulation::OnVertex(vertex) => {
            for out in grid.vertex(vertex).out_edges() {
                push_face(out.face().as_inner().map(|f| f.fix()));
            }
        }
        PositionInTriangulation::OutsideOfConvexHull(_) => {
            for edge in grid.convex_hull() {
                if dist_sq_point_to_segment_f64(
                    target_t,
                    point_to_tuple(edge.from().position()),
                    point_to_tuple(edge.to().position()),
                ) <= r_pad_sq
                {
                    push_face(
                        edge.face()
                            .as_inner()
                            .or_else(|| edge.rev().face().as_inner())
                            .map(|f| f.fix()),
                    );
                }
            }
        }
        PositionInTriangulation::NoTriangulation => return Vec::new(),
    }

    let mut walkable = Vec::new();
    while let Some(face) = queue.pop_front() {
        if is_walkable_face_handle(grid, face) {
            walkable.push(face);
        }

        // Cross constraint edges too so walls near target do not hide walkable faces beyond them.
        for edge in grid.face(face).adjacent_edges() {
            let Some(neighbor) = edge.rev().face().as_inner().map(|f| f.fix()) else {
                continue;
            };
            if visited.contains(&neighbor) {
                continue;
            }
            if dist_sq_point_to_segment_f64(
                target_t,
                point_to_tuple(edge.from().position()),
                point_to_tuple(edge.to().position()),
            ) <= r_pad_sq
                && visited.insert(neighbor)
            {
                queue.push_back(neighbor);
            }
        }
    }

    walkable
}

// Multi-goal A* with virtual goal

#[derive(Copy, Clone, Debug)]
struct QueueState {
    f_score: f32,
    g_score: f32,
    node: Option<NodeIndex>,
}

impl PartialEq for QueueState {
    fn eq(&self, other: &Self) -> bool {
        self.f_score.to_bits() == other.f_score.to_bits() && self.node == other.node
    }
}

impl Eq for QueueState {}

impl Ord for QueueState {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f_score
            .total_cmp(&self.f_score)
            .then_with(|| other.g_score.total_cmp(&self.g_score))
    }
}

impl PartialOrd for QueueState {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl PathfinderState {
    #[allow(clippy::too_many_arguments)]
    fn astar_within(
        &self,
        start: NodeIndex,
        end_map_id: usize,
        target: Point2<f32>,
        radius: f32,
        base_speed: f32,
        start_or_end_is_bank: bool,
        avoided_map_vec: &[bool],
        avoid_town: bool,
        terminal_goals: &FxHashMap<NodeIndex, (f32, Point2<f32>)>,
    ) -> Option<(f32, Vec<NodeIndex>, Point2<f32>)> {
        let graph = &self.graph;
        let start_map_id = graph[start].map_id;
        let heuristic_target = HeuristicTarget {
            map_id: end_map_id,
            point: target,
            radius,
            base_speed,
            is_bank_endpoint: start_or_end_is_bank,
            can_use_town: !avoid_town,
            no_town_map_id: Some(start_map_id),
        };
        let heuristic_fn = |node_idx: NodeIndex| -> f32 {
            let current = &graph[node_idx];
            self.estimate_to_goal(current.map_id, current.point, &heuristic_target)
        };

        let mut open = BinaryHeap::new();
        let mut g_scores: FxHashMap<Option<NodeIndex>, f32> = HashMap::with_hasher(FxBuildHasher);
        let mut came_from: FxHashMap<Option<NodeIndex>, NodeIndex> =
            HashMap::with_hasher(FxBuildHasher);

        g_scores.insert(Some(start), 0.0);
        open.push(QueueState {
            f_score: heuristic_fn(start),
            g_score: 0.0,
            node: Some(start),
        });

        while let Some(QueueState { g_score, node, .. }) = open.pop() {
            if g_scores.get(&node).is_some_and(|&best| g_score > best) {
                continue;
            }

            let Some(u) = node else {
                let mut path = Vec::new();
                let mut cur = came_from[&None];
                let (_, goal_point) = terminal_goals[&cur];
                loop {
                    path.push(cur);
                    if cur == start {
                        break;
                    }
                    cur = came_from[&Some(cur)];
                }
                path.reverse();
                return Some((g_score, path, goal_point));
            };

            if let Some(&(term_cost, _)) = terminal_goals.get(&u) {
                let total_cost = g_score + term_cost;
                if g_scores.get(&None).is_none_or(|&best| total_cost < best) {
                    g_scores.insert(None, total_cost);
                    came_from.insert(None, u);
                    open.push(QueueState {
                        f_score: total_cost,
                        g_score: total_cost,
                        node: None,
                    });
                }
            }

            for edge in graph.edges(u) {
                if matches!(edge.weight(), Edge::Town)
                    && (avoid_town || graph[u].map_id == start_map_id)
                {
                    continue;
                }
                let v = edge.target();
                if avoided_map_vec
                    .get(graph[v].map_id)
                    .copied()
                    .unwrap_or(false)
                {
                    continue;
                }

                let edge_cost = get_edge_cost(
                    edge.weight(),
                    edge.source(),
                    edge.target(),
                    graph,
                    base_speed,
                    start_or_end_is_bank,
                    &self.maps,
                );
                let next_g = g_score + edge_cost;
                if g_scores.get(&Some(v)).is_none_or(|&best| next_g < best) {
                    g_scores.insert(Some(v), next_g);
                    came_from.insert(Some(v), u);
                    open.push(QueueState {
                        f_score: next_g + heuristic_fn(v),
                        g_score: next_g,
                        node: Some(v),
                    });
                }
            }
        }

        None
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn get_path_within(
        &self,
        map_from_name: &str,
        x_from: f32,
        y_from: f32,
        map_to_name: &str,
        x_to: f32,
        y_to: f32,
        radius: f32,
        base_speed: f32,
        avoid_maps: &[String],
        avoid_town: bool,
    ) -> Option<Vec<PathNode>> {
        if !x_from.is_finite() || !y_from.is_finite() || !x_to.is_finite() || !y_to.is_finite() {
            return None;
        }

        let start_map_id = *self.map_indices.get(map_from_name)?;
        let end_map_id = *self.map_indices.get(map_to_name)?;
        let start_grid = self.grid_by_id(start_map_id)?;
        let end_grid = self.grid_by_id(end_map_id)?;

        if !self.is_map_reachable(start_map_id, end_map_id) {
            return None;
        }

        if !is_walkable_grid(start_grid, x_from.trunc(), y_from.trunc()) {
            return None;
        }

        let from = Point2::new(x_from, y_from);
        let target = Point2::new(x_to, y_to);

        if start_map_id == end_map_id
            && dist_f64(point_to_tuple(from), point_to_tuple(target)) <= radius as f64
        {
            return Some(vec![move_node(map_from_name, from)]);
        }

        let walkable_faces = collect_walkable_faces_in_disk(end_grid, target, radius);
        let mut terminal_goals: FxHashMap<NodeIndex, (f32, Point2<f32>)> =
            HashMap::with_hasher(FxBuildHasher);

        let update_terminal = |terminal_goals: &mut FxHashMap<NodeIndex, (f32, Point2<f32>)>,
                               node_index: NodeIndex,
                               cost: f32,
                               pt: Point2<f32>| {
            if terminal_goals
                .get(&node_index)
                .is_none_or(|&(best_cost, _)| cost < best_cost)
            {
                terminal_goals.insert(node_index, (cost, pt));
            }
        };

        for &face in &walkable_faces {
            for v in end_grid.face(face).vertices() {
                if let Some((q, dist)) =
                    closest_point_in_face_and_disk(end_grid, face, v.position(), target, radius)
                {
                    update_terminal(
                        &mut terminal_goals,
                        v.data().node_index,
                        dist / base_speed,
                        q,
                    );
                }
            }
        }

        if end_grid.all_vertices_on_line() {
            let target_t = point_to_tuple(target);
            for v in end_grid.vertices() {
                let pos = v.position();
                if dist_f64(point_to_tuple(pos), target_t) <= radius as f64 {
                    update_terminal(&mut terminal_goals, v.data().node_index, 0.0, pos);
                }
            }
            for edge in end_grid.undirected_edges() {
                if !edge.data().data().reachable {
                    continue;
                }
                let [v0, v1] = edge.vertices();
                let a = point_to_tuple(v0.position());
                let b = point_to_tuple(v1.position());
                for v in [v0, v1] {
                    if let Some((qx, qy, d2)) = closest_point_on_segment_in_disk_f64(
                        point_to_tuple(v.position()),
                        a,
                        b,
                        target_t,
                        radius as f64,
                    ) {
                        let q = Point2::new(qx as f32, qy as f32);
                        if is_valid_within_point(end_grid, q, target_t, radius as f64) {
                            update_terminal(
                                &mut terminal_goals,
                                v.data().node_index,
                                d2.sqrt() as f32 / base_speed,
                                q,
                            );
                        }
                    }
                }
            }
        }

        if self.cheat_paths.iter().any(|cp| cp.map == map_to_name)
            && let Some(nodes_for_map) = self.map_by_id(end_map_id).map(|m| m.nodes.as_slice())
        {
            let target_t = point_to_tuple(target);
            for &idx in nodes_for_map {
                let pos = self.graph[idx].point;
                if is_valid_within_point(end_grid, pos, target_t, radius as f64) {
                    update_terminal(&mut terminal_goals, idx, 0.0, pos);
                }
            }
        }

        // Direct same-map shortcut
        let mut direct_best: Option<(f32, Point2<f32>)> = None;
        if start_map_id == end_map_id {
            if let Some((d, pt)) =
                find_direct_within_point(start_grid, &walkable_faces, from, target, radius)
            {
                let cost = d as f32 / base_speed;
                let min_possible = (dist_f64(point_to_tuple(from), point_to_tuple(target))
                    - radius as f64)
                    .max(0.0);
                // Only skip A* when the direct walk achieves the straight-line lower bound.
                if (avoid_town || cost < TOWN_WARP_COST) && d <= min_possible + 1e-3 {
                    return Some(vec![move_node(map_to_name, pt)]);
                }
                direct_best = Some((cost, pt));
            } else if walkable_faces.is_empty() && is_walkable_grid(start_grid, from.x, from.y) {
                for &(_, pt) in terminal_goals.values() {
                    let cost =
                        dist_f64(point_to_tuple(from), point_to_tuple(pt)) as f32 / base_speed;
                    if direct_best.is_none_or(|(best_cost, _)| cost < best_cost)
                        && can_walk_segment_on_grid(start_grid, from, pt)
                    {
                        direct_best = Some((cost, pt));
                    }
                }
            }
        }

        if terminal_goals.is_empty() && direct_best.is_none() {
            return None;
        }

        // Graph search and town-warp comparison
        let Some(start_node) = self.find_closest_node(map_from_name, x_from, y_from) else {
            return direct_best.map(|(_, pt)| vec![move_node(map_to_name, pt)]);
        };

        let start_or_end_is_bank = self.map_is_bank(start_map_id) || self.map_is_bank(end_map_id);
        let avoided_map_vec = self.build_avoided_map_vec(avoid_maps);

        let finalize_candidate = |nodes: &[NodeIndex],
                                  goal_point: Point2<f32>,
                                  town_warp_first: bool|
         -> (f32, Vec<PathNode>) {
            let built = build_path(
                self,
                nodes,
                map_to_name,
                goal_point.x,
                goal_point.y,
                base_speed,
                start_or_end_is_bank,
                town_warp_first,
                avoid_town,
            );
            let simplified = simplify_path(self, &built, map_from_name, from);
            let refined = refine_within_path(
                end_grid,
                simplified,
                &walkable_faces,
                map_to_name,
                target,
                radius,
            );
            let cost = path_travel_cost(
                self,
                &refined,
                map_from_name,
                from,
                base_speed,
                start_or_end_is_bank,
            );
            (cost, refined)
        };

        let mut best_candidate: Option<(f32, Vec<PathNode>)> =
            direct_best.map(|(cost, pt)| (cost, vec![move_node(map_to_name, pt)]));

        let walk_search = self.astar_within(
            start_node,
            end_map_id,
            target,
            radius,
            base_speed,
            start_or_end_is_bank,
            &avoided_map_vec,
            avoid_town,
            &terminal_goals,
        );
        if let Some((_raw_cost, ref walk_nodes, goal_point)) = walk_search {
            let (walk_cost, walk_path) = finalize_candidate(walk_nodes, goal_point, false);
            if best_candidate
                .as_ref()
                .is_none_or(|(best_cost, _)| walk_cost < *best_cost)
            {
                best_candidate = Some((walk_cost, walk_path));
            }
        }

        if !avoid_town
            && let Some(town_spawn) = self.map_by_id(start_map_id).and_then(|m| m.town_spawn)
        {
            let cur_cost = best_candidate.as_ref().map(|(c, _)| *c).unwrap_or(f32::MAX);
            if TOWN_WARP_COST < cur_cost {
                let town_search = if town_spawn == start_node {
                    walk_search
                } else {
                    self.astar_within(
                        town_spawn,
                        end_map_id,
                        target,
                        radius,
                        base_speed,
                        start_or_end_is_bank,
                        &avoided_map_vec,
                        avoid_town,
                        &terminal_goals,
                    )
                };
                if let Some((_from_town_cost, town_nodes, goal_point)) = town_search {
                    let (town_cost, town_path) = finalize_candidate(&town_nodes, goal_point, true);
                    if town_cost < cur_cost {
                        best_candidate = Some((town_cost, town_path));
                    }
                }
            }
        }

        best_candidate.map(|(_, path)| path)
    }
}

#[inline]
fn move_node(map_name: &str, pt: Point2<f32>) -> PathNode {
    PathNode {
        map: map_name.to_string(),
        x: pt.x,
        y: pt.y,
        method: "move",
        spawn: None,
        key: None,
    }
}

fn find_direct_within_point(
    grid: &Cdt,
    walkable_faces: &[FixedFaceHandle<InnerTag>],
    from: Point2<f32>,
    target: Point2<f32>,
    radius: f32,
) -> Option<(f64, Point2<f32>)> {
    if !is_walkable_grid(grid, from.x, from.y) {
        return None;
    }

    let from_t = point_to_tuple(from);
    let target_t = point_to_tuple(target);
    let p_arc = point_toward_target_within(from, target, radius);
    if dist_f64(point_to_tuple(p_arc), target_t) <= radius as f64
        && is_walkable_grid(grid, p_arc.x.trunc(), p_arc.y.trunc())
        && can_walk_segment_on_grid(grid, from, p_arc)
    {
        return Some((dist_f64(from_t, point_to_tuple(p_arc)), p_arc));
    }

    let mut best: Option<(f64, Point2<f32>)> = None;
    for &face in walkable_faces {
        if let Some((q, dist)) = closest_point_in_face_and_disk(grid, face, from, target, radius) {
            let d = dist as f64;
            if best.is_none_or(|(best_d, _)| d < best_d) && can_walk_segment_on_grid(grid, from, q)
            {
                best = Some((d, q));
            }
        }
    }
    best
}

fn refine_within_path(
    end_grid: &Cdt,
    mut path: Vec<PathNode>,
    walkable_faces: &[FixedFaceHandle<InnerTag>],
    map_to_name: &str,
    target: Point2<f32>,
    radius: f32,
) -> Vec<PathNode> {
    if path.is_empty() {
        return path;
    }

    // Never shortcut before the final map transition or town warp.
    let stretch_start = path.iter().rposition(|n| n.method != "move").unwrap_or(0);

    let target_t = point_to_tuple(target);
    let r = radius as f64;

    for i in stretch_start..path.len() {
        if path[i].map != map_to_name {
            continue;
        }
        let node_pt = Point2::new(path[i].x, path[i].y);
        let node_t = point_to_tuple(node_pt);

        if dist_f64(node_t, target_t) <= r {
            path.truncate(i + 1);
            return path;
        }

        let rem_dist: f64 = path[i..]
            .windows(2)
            .map(|w| {
                dist_f64(
                    (w[0].x as f64, w[0].y as f64),
                    (w[1].x as f64, w[1].y as f64),
                )
            })
            .sum();

        if let Some((q_dist, q)) =
            find_direct_within_point(end_grid, walkable_faces, node_pt, target, radius)
            && (q_dist + 1e-3 < rem_dist || (q_dist <= rem_dist + 1e-3 && i + 2 < path.len()))
        {
            path.truncate(i + 1);
            if q != node_pt {
                path.push(move_node(map_to_name, q));
            }
            return path;
        }
    }

    path
}
