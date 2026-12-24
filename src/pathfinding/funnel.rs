use spade::handles::{FixedDirectedEdgeHandle, FixedFaceHandle, InnerTag};
use spade::{Point2, Triangulation};
use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::geometry::{dist_points_f32, point_to_f64};
use crate::state::{Cdt, MapData, PathfinderState};
use crate::walkability::{
    can_walk_segment_on_grid, for_each_seed_face_at_point, is_walkable_face_handle,
    is_walkable_grid,
};
use crate::within::closest_point_in_face_and_disk;

#[derive(Copy, Clone, Debug)]
struct NavQueueState {
    f_score: f32,
    g_score: f32,
    edge: Option<FixedDirectedEdgeHandle>,
}

impl PartialEq for NavQueueState {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}

impl Eq for NavQueueState {}

impl Ord for NavQueueState {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f_score
            .total_cmp(&self.f_score)
            .then_with(|| other.g_score.total_cmp(&self.g_score))
            .then_with(|| {
                let a = self.edge.map_or(usize::MAX, |e| e.index());
                let b = other.edge.map_or(usize::MAX, |e| e.index());
                a.cmp(&b)
            })
    }
}

impl PartialOrd for NavQueueState {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[derive(Default)]
pub(crate) struct NavmeshScratch {
    generation: u32,
    edge_seen_gen: Vec<u32>,
    edge_g_scores: Vec<f32>,
    edge_entry_points: Vec<Point2<f32>>,
    edge_came_from: Vec<Option<FixedDirectedEdgeHandle>>,
    start_face_gen: Vec<u32>,
    goal_face_gen: Vec<u32>,
    open: BinaryHeap<NavQueueState>,
}

impl NavmeshScratch {
    pub(crate) fn clear_and_shrink(&mut self) {
        self.generation = 0;
        self.edge_seen_gen = Vec::new();
        self.edge_g_scores = Vec::new();
        self.edge_entry_points = Vec::new();
        self.edge_came_from = Vec::new();
        self.start_face_gen = Vec::new();
        self.goal_face_gen = Vec::new();
        self.open = BinaryHeap::new();
    }

    fn begin_search(&mut self, edge_bound: usize, face_bound: usize) -> u32 {
        let edge_shrink_limit = edge_bound.max(4096) * 4;
        if self.edge_seen_gen.capacity() > edge_shrink_limit {
            let target = edge_bound.max(1024);
            self.edge_seen_gen.truncate(target);
            self.edge_seen_gen.shrink_to(target);
            self.edge_g_scores.truncate(target);
            self.edge_g_scores.shrink_to(target);
            self.edge_entry_points.truncate(target);
            self.edge_entry_points.shrink_to(target);
            self.edge_came_from.truncate(target);
            self.edge_came_from.shrink_to(target);
        }
        let face_shrink_limit = face_bound.max(2048) * 4;
        if self.start_face_gen.capacity() > face_shrink_limit {
            let target = face_bound.max(512);
            self.start_face_gen.truncate(target);
            self.start_face_gen.shrink_to(target);
            self.goal_face_gen.truncate(target);
            self.goal_face_gen.shrink_to(target);
        }

        if self.edge_seen_gen.len() < edge_bound {
            self.edge_seen_gen.resize(edge_bound, 0);
            self.edge_g_scores.resize(edge_bound, 0.0);
            self.edge_entry_points
                .resize(edge_bound, Point2::new(0.0, 0.0));
            self.edge_came_from.resize(edge_bound, None);
        }
        if self.start_face_gen.len() < face_bound {
            self.start_face_gen.resize(face_bound, 0);
            self.goal_face_gen.resize(face_bound, 0);
        }

        self.open.clear();
        self.generation = self.generation.wrapping_add(1);
        if self.generation == 0 {
            self.edge_seen_gen.fill(0);
            self.start_face_gen.fill(0);
            self.goal_face_gen.fill(0);
            self.generation = 1;
        }
        self.generation
    }

    #[inline]
    fn ensure_edge_slot(&mut self, idx: usize) {
        if idx >= self.edge_seen_gen.len() {
            let new_len = (idx + 1).next_power_of_two();
            self.edge_seen_gen.resize(new_len, 0);
            self.edge_g_scores.resize(new_len, 0.0);
            self.edge_entry_points
                .resize(new_len, Point2::new(0.0, 0.0));
            self.edge_came_from.resize(new_len, None);
        }
    }

    #[inline]
    fn ensure_face_slot(&mut self, idx: usize) {
        if idx >= self.start_face_gen.len() {
            let new_len = (idx + 1).next_power_of_two();
            self.start_face_gen.resize(new_len, 0);
            self.goal_face_gen.resize(new_len, 0);
        }
    }

    #[inline]
    fn is_start_face(&self, face: FixedFaceHandle<InnerTag>, generation: u32) -> bool {
        self.start_face_gen
            .get(face.index())
            .is_some_and(|&g| g == generation)
    }

    #[inline]
    fn is_goal_face(&self, face: FixedFaceHandle<InnerTag>, generation: u32) -> bool {
        self.goal_face_gen
            .get(face.index())
            .is_some_and(|&g| g == generation)
    }

    #[inline]
    fn relax_edge(
        &mut self,
        generation: u32,
        in_edge: FixedDirectedEdgeHandle,
        entry_point: Point2<f32>,
        next_g: f32,
        heuristic_dist: f32,
        parent: Option<FixedDirectedEdgeHandle>,
    ) {
        let idx = in_edge.index();
        self.ensure_edge_slot(idx);
        if self.edge_seen_gen[idx] != generation || next_g < self.edge_g_scores[idx] {
            self.edge_seen_gen[idx] = generation;
            self.edge_g_scores[idx] = next_g;
            self.edge_entry_points[idx] = entry_point;
            self.edge_came_from[idx] = parent;
            self.open.push(NavQueueState {
                f_score: next_g + heuristic_dist,
                g_score: next_g,
                edge: Some(in_edge),
            });
        }
    }
}

#[inline]
fn triarea2_f64(a: Point2<f32>, b: Point2<f32>, c: Point2<f32>) -> f64 {
    let ax = a.x as f64;
    let ay = a.y as f64;
    let bx = b.x as f64;
    let by = b.y as f64;
    let cx = c.x as f64;
    let cy = c.y as f64;
    (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
}

/// Computes the point on segment AB minimizing dist(from, q) + dist(q, toward).
/// Uses Heron's reflection principle so both opposite-side and same-side cases stay exact.
#[inline]
fn optimal_portal_crossing(
    from: Point2<f32>,
    a: Point2<f32>,
    b: Point2<f32>,
    toward: Point2<f32>,
) -> Point2<f32> {
    let (ax, ay) = point_to_f64(a);
    let (bx, by) = point_to_f64(b);
    let dx = bx - ax;
    let dy = by - ay;
    let len_sq = dx * dx + dy * dy;
    if len_sq == 0.0 {
        return a;
    }

    let (px, py) = point_to_f64(from);
    let (gx, gy) = point_to_f64(toward);

    let tp = ((px - ax) * dx + (py - ay) * dy) / len_sq;
    let tg = ((gx - ax) * dx + (gy - ay) * dy) / len_sq;

    let sp = ((px - ax) * dy - (py - ay) * dx).abs();
    let sg = ((gx - ax) * dy - (gy - ay) * dx).abs();
    let denom = sp + sg;

    let t = if denom == 0.0 {
        tp.clamp(0.0, 1.0)
    } else {
        ((sg * tp + sp * tg) / denom).clamp(0.0, 1.0)
    };

    Point2::new((ax + t * dx) as f32, (ay + t * dy) as f32)
}

/// Pulls a triangle-corridor portal sequence taut into the shortest Euclidean polyline.
/// Each portal `(left, right)` must be ordered with `left` counter-clockwise from `right`
/// when looking from the previous triangle into the next triangle.
pub(super) fn funnel_corridor(
    start: Point2<f32>,
    goal: Point2<f32>,
    portals: &[(Point2<f32>, Point2<f32>)],
) -> Vec<Point2<f32>> {
    if start == goal {
        return vec![goal];
    }
    if portals.is_empty() {
        return vec![start, goal];
    }

    let mut all_portals: Vec<(Point2<f32>, Point2<f32>)> = Vec::with_capacity(portals.len() + 2);
    all_portals.push((start, start));
    all_portals.extend_from_slice(portals);
    all_portals.push((goal, goal));

    let mut waypoints: Vec<Point2<f32>> = Vec::with_capacity(8);
    waypoints.push(start);

    let mut portal_apex = start;
    let mut portal_left = start;
    let mut portal_right = start;
    let mut left_index = 0usize;
    let mut right_index = 0usize;

    let mut i = 1usize;
    while i < all_portals.len() {
        let (left, right) = all_portals[i];

        // Try tightening the right side of the funnel
        if right != portal_apex && triarea2_f64(portal_apex, portal_right, right) >= 0.0 {
            if portal_apex == portal_left || triarea2_f64(portal_apex, portal_left, right) < 0.0 {
                portal_right = right;
                right_index = i;
            } else {
                // Right crossed over left: commit left corner and restart the funnel there
                if waypoints.last() != Some(&portal_left) {
                    waypoints.push(portal_left);
                }
                portal_apex = portal_left;
                let apex_index = left_index;
                portal_left = portal_apex;
                portal_right = portal_apex;
                left_index = apex_index;
                right_index = apex_index;
                i = apex_index + 1;
                continue;
            }
        }

        // Try tightening the left side of the funnel
        if left != portal_apex && triarea2_f64(portal_apex, portal_left, left) <= 0.0 {
            if portal_apex == portal_right || triarea2_f64(portal_apex, portal_right, left) > 0.0 {
                portal_left = left;
                left_index = i;
            } else {
                // Left crossed over right: commit right corner and restart the funnel there
                if waypoints.last() != Some(&portal_right) {
                    waypoints.push(portal_right);
                }
                portal_apex = portal_right;
                let apex_index = right_index;
                portal_left = portal_apex;
                portal_right = portal_apex;
                left_index = apex_index;
                right_index = apex_index;
                i = apex_index + 1;
                continue;
            }
        }

        i += 1;
    }

    if waypoints.last() != Some(&goal) {
        waypoints.push(goal);
    }

    waypoints
}

#[inline]
fn walkable_portal_neighbor(
    grid: &Cdt,
    out_edge: FixedDirectedEdgeHandle,
) -> Option<(FixedDirectedEdgeHandle, FixedFaceHandle<InnerTag>)> {
    let edge = grid.directed_edge(out_edge);
    let undirected = edge.as_undirected();
    let data = undirected.data();
    if data.is_constraint_edge() || !data.data().reachable {
        return None;
    }
    let rev = edge.rev();
    let neighbor_face = rev.face().as_inner()?.fix();
    if !is_walkable_face_handle(grid, neighbor_face) {
        return None;
    }
    Some((rev.fix(), neighbor_face))
}

fn reconstruct_portals(
    grid: &Cdt,
    scratch: &NavmeshScratch,
    last_edge: FixedDirectedEdgeHandle,
) -> Vec<(Point2<f32>, Point2<f32>)> {
    let mut portals: Vec<(Point2<f32>, Point2<f32>)> = Vec::new();
    let mut cur = Some(last_edge);
    while let Some(in_edge) = cur {
        let e = grid.directed_edge(in_edge);
        // in_edge runs CCW around the entered face, so from() is left and to() is right
        portals.push((e.from().position(), e.to().position()));
        cur = scratch.edge_came_from[in_edge.index()];
    }
    portals.reverse();
    portals
}

fn find_corridor_internal(
    state: &PathfinderState,
    grid: &Cdt,
    start: Point2<f32>,
    target: Point2<f32>,
    goal_radius: f32,
    goal_faces: &[FixedFaceHandle<InnerTag>],
) -> Option<Vec<Point2<f32>>> {
    if grid.all_vertices_on_line() || goal_faces.is_empty() {
        return None;
    }
    if !is_walkable_grid(grid, start.x, start.y) {
        return None;
    }

    let mut locked = state.navmesh_scratch.try_lock().ok();
    let mut fallback = if locked.is_none() {
        Some(NavmeshScratch::default())
    } else {
        None
    };
    let scratch = match locked.as_deref_mut() {
        Some(s) => s,
        None => fallback.as_mut().unwrap(),
    };

    let generation = scratch.begin_search(grid.num_directed_edges(), grid.num_inner_faces());

    // Mark all walkable goal faces
    for &face in goal_faces {
        if !is_walkable_face_handle(grid, face) {
            continue;
        }
        scratch.ensure_face_slot(face.index());
        scratch.goal_face_gen[face.index()] = generation;
    }

    // Collect walkable start faces around start
    let mut start_faces: Vec<FixedFaceHandle<InnerTag>> = Vec::with_capacity(4);
    for_each_seed_face_at_point(grid, start, 0.0, |face, _| {
        if is_walkable_face_handle(grid, face) {
            scratch.ensure_face_slot(face.index());
            if scratch.start_face_gen[face.index()] != generation {
                scratch.start_face_gen[face.index()] = generation;
                start_faces.push(face);
            }
        }
    });
    if start_faces.is_empty() {
        return None;
    }

    // Check if any start face is already a goal face (single-triangle walk)
    if goal_radius == 0.0 {
        if start_faces
            .iter()
            .any(|&f| scratch.is_goal_face(f, generation))
        {
            return Some(vec![start, target]);
        }
    } else {
        let mut best_in_start: Option<(f32, Point2<f32>)> = None;
        for &face in &start_faces {
            if !scratch.is_goal_face(face, generation) {
                continue;
            }
            if let Some((q, dist)) =
                closest_point_in_face_and_disk(grid, face, start, target, goal_radius)
                && best_in_start.is_none_or(|(best_d, _)| dist < best_d)
            {
                best_in_start = Some((dist, q));
            }
        }
        if let Some((_, q)) = best_in_start {
            return Some(if q == start { vec![q] } else { vec![start, q] });
        }
    }

    let heuristic_from =
        |pt: Point2<f32>| -> f32 { (dist_points_f32(pt, target) - goal_radius).max(0.0) };

    // Seed all walkable boundary edges leaving the start faces
    for &start_face in &start_faces {
        for out_edge in grid.face(start_face).adjacent_edges() {
            let Some((in_edge, neighbor_face)) = walkable_portal_neighbor(grid, out_edge.fix())
            else {
                continue;
            };
            if scratch.is_start_face(neighbor_face, generation) {
                continue;
            }
            let a = out_edge.from().position();
            let b = out_edge.to().position();
            let cross = optimal_portal_crossing(start, a, b, target);
            let step = dist_points_f32(start, cross);
            scratch.relax_edge(
                generation,
                in_edge,
                cross,
                step,
                heuristic_from(cross),
                None,
            );
        }
    }

    let mut best_goal_dist = f32::INFINITY;
    let mut best_goal_edge: Option<FixedDirectedEdgeHandle> = None;
    let mut best_goal_point = target;

    while let Some(NavQueueState { g_score, edge, .. }) = scratch.open.pop() {
        let Some(in_edge) = edge else {
            if g_score > best_goal_dist {
                continue;
            }
            let last_edge = best_goal_edge?;
            let portals = reconstruct_portals(grid, scratch, last_edge);
            return Some(funnel_corridor(start, best_goal_point, &portals));
        };

        let edge_idx = in_edge.index();
        if scratch.edge_seen_gen[edge_idx] == generation
            && g_score > scratch.edge_g_scores[edge_idx]
        {
            continue;
        }

        let entry_pt = scratch.edge_entry_points[edge_idx];
        let dir_edge = grid.directed_edge(in_edge);
        let Some(cur_face) = dir_edge.face().as_inner() else {
            continue;
        };
        let cur_face_handle = cur_face.fix();

        if scratch.is_goal_face(cur_face_handle, generation) {
            let terminal = if goal_radius == 0.0 {
                Some((target, dist_points_f32(entry_pt, target)))
            } else {
                closest_point_in_face_and_disk(grid, cur_face_handle, entry_pt, target, goal_radius)
            };
            if let Some((goal_pt, rem_dist)) = terminal {
                let total = g_score + rem_dist;
                if total < best_goal_dist {
                    best_goal_dist = total;
                    best_goal_edge = Some(in_edge);
                    best_goal_point = goal_pt;
                    scratch.open.push(NavQueueState {
                        f_score: total,
                        g_score: total,
                        edge: None,
                    });
                }
            }
        }

        // Expand the other two edges of this triangle
        for next_out in [dir_edge.next(), dir_edge.prev()] {
            let Some((next_in, neighbor_face)) = walkable_portal_neighbor(grid, next_out.fix())
            else {
                continue;
            };
            if scratch.is_start_face(neighbor_face, generation) {
                continue;
            }
            let a = next_out.from().position();
            let b = next_out.to().position();
            let cross = optimal_portal_crossing(entry_pt, a, b, target);
            let next_g = g_score + dist_points_f32(entry_pt, cross);
            scratch.relax_edge(
                generation,
                next_in,
                cross,
                next_g,
                heuristic_from(cross),
                Some(in_edge),
            );
        }
    }

    None
}

/// Finds a walkable shortest Euclidean path on a single map between `start` and `goal`
/// using triangle-corridor A* and the Simple Stupid Funnel Algorithm.
pub(super) fn find_corridor_path(
    state: &PathfinderState,
    map_data: &MapData,
    start: Point2<f32>,
    goal: Point2<f32>,
) -> Option<Vec<Point2<f32>>> {
    let grid = &map_data.grid;
    if grid.all_vertices_on_line() {
        return None;
    }
    if can_walk_segment_on_grid(grid, start, goal) {
        return Some(if start == goal {
            vec![goal]
        } else {
            vec![start, goal]
        });
    }
    if !is_walkable_grid(grid, goal.x, goal.y) {
        return None;
    }

    let mut goal_faces: Vec<FixedFaceHandle<InnerTag>> = Vec::with_capacity(4);
    for_each_seed_face_at_point(grid, goal, 0.0, |face, _| {
        if is_walkable_face_handle(grid, face) && !goal_faces.contains(&face) {
            goal_faces.push(face);
        }
    });

    find_corridor_internal(state, grid, start, goal, 0.0, &goal_faces)
}

/// Finds a walkable shortest Euclidean path on a single map from `start` to within `radius`
/// of `target`, stopping at the closest walkable point in the target disk.
pub(crate) fn find_corridor_within_path(
    state: &PathfinderState,
    map_data: &MapData,
    start: Point2<f32>,
    target: Point2<f32>,
    radius: f32,
    walkable_faces: &[FixedFaceHandle<InnerTag>],
) -> Option<Vec<Point2<f32>>> {
    find_corridor_internal(state, &map_data.grid, start, target, radius, walkable_faces)
}

/// Computes total Euclidean length of a polyline starting from `origin`.
pub(crate) fn polyline_length(origin: Point2<f32>, points: &[Point2<f32>]) -> f32 {
    let mut total = 0.0_f32;
    let mut prev = origin;
    for &pt in points {
        total += dist_points_f32(prev, pt);
        prev = pt;
    }
    total
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn funnel_straight_corridor_skips_intermediate_portals() {
        let start = Point2::new(0.0, 0.0);
        let goal = Point2::new(30.0, 0.0);
        let portals = [
            (Point2::new(10.0, 5.0), Point2::new(10.0, -5.0)),
            (Point2::new(20.0, 5.0), Point2::new(20.0, -5.0)),
        ];
        assert_eq!(funnel_corridor(start, goal, &portals), vec![start, goal]);
    }

    #[test]
    fn funnel_bends_tightly_around_s_curve_corners() {
        let start = Point2::new(0.0, 0.0);
        let goal = Point2::new(30.0, 0.0);
        // Corridor forces path up around left corner (10, 5), then down around right corner (20, -5)
        let portals = [
            (Point2::new(10.0, 15.0), Point2::new(10.0, 5.0)),
            (Point2::new(20.0, -5.0), Point2::new(20.0, -15.0)),
        ];
        assert_eq!(
            funnel_corridor(start, goal, &portals),
            vec![start, Point2::new(10.0, 5.0), Point2::new(20.0, -5.0), goal]
        );
    }

    #[test]
    fn funnel_handles_start_sharing_portal_vertex() {
        let start = Point2::new(0.0, 0.0);
        let goal = Point2::new(20.0, -15.0);
        // Portal 1 has left == start and right == (10, 0); Portal 2 bends around (10, 0)
        let portals = [
            (Point2::new(0.0, 0.0), Point2::new(10.0, 0.0)),
            (Point2::new(20.0, -10.0), Point2::new(10.0, -5.0)),
        ];
        assert_eq!(
            funnel_corridor(start, goal, &portals),
            vec![start, Point2::new(10.0, 0.0), goal]
        );
    }

    #[test]
    fn optimal_portal_crossing_handles_opposite_and_same_side() {
        let a = Point2::new(0.0, 0.0);
        let b = Point2::new(10.0, 0.0);

        // Opposite sides: straight intersection at (2, 0)
        let q1 = optimal_portal_crossing(Point2::new(0.0, 2.0), a, b, Point2::new(4.0, -2.0));
        assert!((q1.x - 2.0).abs() < 1e-5 && q1.y.abs() < 1e-5);

        // Same side: Heron reflection at (2, 0)
        let q2 = optimal_portal_crossing(Point2::new(0.0, 2.0), a, b, Point2::new(4.0, 2.0));
        assert!((q2.x - 2.0).abs() < 1e-5 && q2.y.abs() < 1e-5);

        // Clamps to corner endpoint B = (10, 0) when goal lies past B
        let q3 = optimal_portal_crossing(Point2::new(5.0, 1.0), a, b, Point2::new(20.0, -1.0));
        assert!((q3.x - 10.0).abs() < 1e-5 && q3.y.abs() < 1e-5);
    }
}
