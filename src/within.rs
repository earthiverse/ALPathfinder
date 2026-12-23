use petgraph::graph::NodeIndex;
use rustc_hash::{FxBuildHasher, FxHashMap, FxHashSet};
use spade::handles::{FixedFaceHandle, InnerTag};
use spade::{Point2, PositionInTriangulation, Triangulation};
use std::collections::{HashMap, HashSet, VecDeque};

use crate::PathNode;
use crate::geometry::{
    closest_point_on_segment_in_disk_f64, closest_point_on_triangle_f64, dist_f64,
    dist_sq_point_to_segment_f64, is_point_in_triangle_f64, point_to_f64,
    point_toward_target_within,
};
use crate::pathfinding::{
    HeuristicTarget, ResolvedPathOptions, TOWN_WARP_COST, TravelCostRules, build_path,
    path_travel_cost, simplify_path,
};
use crate::state::{Cdt, MapPoint, PathfinderState};
use crate::walkability::{can_walk_segment_on_grid, is_walkable_face_handle, is_walkable_grid};

fn is_valid_within_point(grid: &Cdt, q: Point2<f32>, target: (f64, f64), radius: f64) -> bool {
    dist_f64(point_to_f64(q), target) <= radius && is_walkable_grid(grid, q.x, q.y)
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
    let anchor =
        closest_point_on_triangle_f64(target, point_to_f64(p0), point_to_f64(p1), point_to_f64(p2));
    let center = point_to_f64(grid.face(face).center());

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
    let v0 = point_to_f64(p0);
    let v1 = point_to_f64(p1);
    let v2 = point_to_f64(p2);
    let from_t = point_to_f64(from);
    let target_t = point_to_f64(target);
    let r = radius as f64;

    if is_point_in_triangle_f64(from_t, v0, v1, v2)
        && dist_f64(from_t, target_t) <= r
        && let Some(q) = ensure_walkable_in_disk(grid, face, from_t.0, from_t.1, target_t, r)
    {
        return Some((q, dist_f64(from_t, point_to_f64(q)) as f32));
    }

    let p_arc = point_toward_target_within(from, target, radius);
    let p_arc_t = point_to_f64(p_arc);
    if is_point_in_triangle_f64(p_arc_t, v0, v1, v2)
        && let Some(q) = ensure_walkable_in_disk(grid, face, p_arc_t.0, p_arc_t.1, target_t, r)
    {
        return Some((q, dist_f64(from_t, point_to_f64(q)) as f32));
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
    Some((q, dist_f64(from_t, point_to_f64(q)) as f32))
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

    let target_t = point_to_f64(target);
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
                    point_to_f64(edge.from().position()),
                    point_to_f64(edge.to().position()),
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
                point_to_f64(edge.from().position()),
                point_to_f64(edge.to().position()),
            ) <= r_pad_sq
                && visited.insert(neighbor)
            {
                queue.push_back(neighbor);
            }
        }
    }

    walkable
}

impl PathfinderState {
    pub(crate) fn get_path_within(
        &self,
        from: MapPoint<'_>,
        to: MapPoint<'_>,
        radius: f32,
        opts: &ResolvedPathOptions<'_>,
    ) -> Option<Vec<PathNode>> {
        if !from.is_finite() || !to.is_finite() {
            return None;
        }

        let start_map_id = *self.map_indices.get(from.map)?;
        let end_map_id = *self.map_indices.get(to.map)?;
        let start_grid = self.grid_by_id(start_map_id)?;
        let end_grid = self.grid_by_id(end_map_id)?;

        if !self.is_map_reachable(start_map_id, end_map_id) {
            return None;
        }

        if !is_walkable_grid(start_grid, from.point.x, from.point.y) {
            return None;
        }

        if start_map_id == end_map_id
            && dist_f64(point_to_f64(from.point), point_to_f64(to.point)) <= radius as f64
        {
            return Some(vec![move_node(from)]);
        }

        let walkable_faces = collect_walkable_faces_in_disk(end_grid, to.point, radius);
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
                    closest_point_in_face_and_disk(end_grid, face, v.position(), to.point, radius)
                {
                    update_terminal(
                        &mut terminal_goals,
                        v.data().node_index,
                        dist / opts.base_speed,
                        q,
                    );
                }
            }
        }

        if end_grid.all_vertices_on_line() {
            let target_t = point_to_f64(to.point);
            for v in end_grid.vertices() {
                let pos = v.position();
                if dist_f64(point_to_f64(pos), target_t) <= radius as f64 {
                    update_terminal(&mut terminal_goals, v.data().node_index, 0.0, pos);
                }
            }
            for edge in end_grid.undirected_edges() {
                if !edge.data().data().reachable {
                    continue;
                }
                let [v0, v1] = edge.vertices();
                let a = point_to_f64(v0.position());
                let b = point_to_f64(v1.position());
                for v in [v0, v1] {
                    if let Some((qx, qy, d2)) = closest_point_on_segment_in_disk_f64(
                        point_to_f64(v.position()),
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
                                d2.sqrt() as f32 / opts.base_speed,
                                q,
                            );
                        }
                    }
                }
            }
        }

        if let Some(cheat_nodes) = self.map_by_id(end_map_id).map(|m| m.cheat_nodes.as_slice()) {
            let target_t = point_to_f64(to.point);
            for &idx in cheat_nodes {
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
                find_direct_within_point(start_grid, &walkable_faces, from.point, to.point, radius)
            {
                let cost = d as f32 / opts.base_speed;
                let min_possible = (dist_f64(point_to_f64(from.point), point_to_f64(to.point))
                    - radius as f64)
                    .max(0.0);
                // Only skip A* when the direct walk achieves the straight-line lower bound.
                if (opts.is_town_avoided || cost < TOWN_WARP_COST) && d <= min_possible + 1e-3 {
                    return Some(vec![move_node(MapPoint {
                        map: to.map,
                        point: pt,
                    })]);
                }
                direct_best = Some((cost, pt));
            } else if walkable_faces.is_empty()
                && is_walkable_grid(start_grid, from.point.x, from.point.y)
            {
                for &(_, pt) in terminal_goals.values() {
                    let cost = dist_f64(point_to_f64(from.point), point_to_f64(pt)) as f32
                        / opts.base_speed;
                    if direct_best.is_none_or(|(best_cost, _)| cost < best_cost)
                        && can_walk_segment_on_grid(start_grid, from.point, pt)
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
        let start_anchors = self.find_walkable_anchors(from);
        if start_anchors.is_empty() {
            return direct_best.map(|(_, pt)| {
                vec![move_node(MapPoint {
                    map: to.map,
                    point: pt,
                })]
            });
        }

        let walk_starts: Vec<(NodeIndex, f32)> = start_anchors
            .into_iter()
            .map(|(idx, dist)| (idx, dist / opts.base_speed))
            .collect();
        let is_bank_endpoint = self.map_is_bank(start_map_id) || self.map_is_bank(end_map_id);
        let cost_rules = TravelCostRules {
            base_speed: opts.base_speed,
            is_bank_endpoint,
            is_town_avoided: opts.is_town_avoided,
        };
        let avoided_map_vec = self.build_avoided_map_vec(opts.avoid_maps);
        let heuristic_target = HeuristicTarget {
            map_id: end_map_id,
            point: to.point,
            radius,
            base_speed: opts.base_speed,
            is_bank_endpoint,
            can_use_town: !opts.is_town_avoided,
            no_town_map_id: Some(start_map_id),
        };

        let finalize_candidate = |nodes: &[NodeIndex],
                                  goal_point: Point2<f32>,
                                  has_initial_town_warp: bool|
         -> (f32, Vec<PathNode>) {
            let goal = MapPoint {
                map: to.map,
                point: goal_point,
            };
            let built = build_path(self, nodes, goal, cost_rules, has_initial_town_warp);
            let simplified = simplify_path(self, &built, from);
            let refined = refine_within_path(end_grid, simplified, &walkable_faces, to, radius);
            let cost = path_travel_cost(self, &refined, from, cost_rules);
            (cost, refined)
        };

        let mut best_candidate: Option<(f32, Vec<PathNode>)> = direct_best.map(|(cost, pt)| {
            (
                cost,
                vec![move_node(MapPoint {
                    map: to.map,
                    point: pt,
                })],
            )
        });

        let walk_search = self.astar_multi(
            &walk_starts,
            &heuristic_target,
            &avoided_map_vec,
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

        if !opts.is_town_avoided
            && let Some(town_spawn) = self.map_by_id(start_map_id).and_then(|m| m.town_spawn)
        {
            let cur_cost = best_candidate.as_ref().map(|(c, _)| *c).unwrap_or(f32::MAX);
            if TOWN_WARP_COST < cur_cost {
                let town_search = if walk_starts.len() == 1 && walk_starts[0].0 == town_spawn {
                    walk_search
                } else {
                    self.astar_multi(
                        &[(town_spawn, 0.0)],
                        &heuristic_target,
                        &avoided_map_vec,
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
fn move_node(target: MapPoint<'_>) -> PathNode {
    PathNode {
        map: target.map.to_string(),
        x: target.point.x,
        y: target.point.y,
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

    let from_t = point_to_f64(from);
    let target_t = point_to_f64(target);
    let p_arc = point_toward_target_within(from, target, radius);
    if dist_f64(point_to_f64(p_arc), target_t) <= radius as f64
        && can_walk_segment_on_grid(grid, from, p_arc)
    {
        return Some((dist_f64(from_t, point_to_f64(p_arc)), p_arc));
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
    target: MapPoint<'_>,
    radius: f32,
) -> Vec<PathNode> {
    if path.is_empty() {
        return path;
    }

    // Never shortcut before the final map transition or town warp.
    let stretch_start = path.iter().rposition(|n| n.method != "move").unwrap_or(0);

    let target_t = point_to_f64(target.point);
    let r = radius as f64;

    for i in stretch_start..path.len() {
        if path[i].map != target.map {
            continue;
        }
        let node_pt = Point2::new(path[i].x, path[i].y);
        let node_t = point_to_f64(node_pt);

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
            find_direct_within_point(end_grid, walkable_faces, node_pt, target.point, radius)
            && (q_dist + 1e-3 < rem_dist || (q_dist <= rem_dist + 1e-3 && i + 2 < path.len()))
        {
            path.truncate(i + 1);
            if q != node_pt {
                path.push(move_node(MapPoint {
                    map: target.map,
                    point: q,
                }));
            }
            return path;
        }
    }

    path
}
