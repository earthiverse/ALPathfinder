use rustc_hash::{FxBuildHasher, FxHashSet};
use spade::handles::{FixedFaceHandle, InnerTag};
use spade::{Point2, Triangulation};
use std::collections::{HashSet, VecDeque};

use crate::geometry::{
    closest_point_on_segment_in_disk_f64, closest_point_on_triangle_f64, dist_f64,
    dist_sq_point_to_segment_f64, is_point_in_triangle_f64, point_to_f64,
    point_toward_target_within,
};
use crate::pathfinding::{
    DirectCandidate, ResolvedEndpoints, ResolvedPathOptions, TerminalGoal,
    find_corridor_within_path, move_node, polyline_length, waypoints_to_move_nodes,
};
use crate::state::{Cdt, MapData, MapPoint, NodeId, PathfinderState, TOWN_WARP_COST};
use crate::walkability::{
    can_walk_segment_on_grid, for_each_seed_face_at_point, is_cheat_segment_on_map,
    is_walkable_face_handle, is_walkable_grid,
};
use crate::{PathMethod, PathNode};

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

pub(crate) fn closest_point_in_face_and_disk(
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

    let has_triangulation = for_each_seed_face_at_point(grid, target, r_pad_sq, |face, _| {
        if visited.insert(face) {
            queue.push_back(face);
        }
    });
    if !has_triangulation {
        return Vec::new();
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
        endpoints: ResolvedEndpoints<'_>,
        radius: f32,
        opts: &ResolvedPathOptions<'_>,
    ) -> Option<Vec<PathNode>> {
        let ResolvedEndpoints {
            from,
            to,
            start_map_id,
            end_map_id,
            must_reenter_target_map,
        } = endpoints;
        let start_grid = self.grid_by_id(start_map_id)?;
        let end_grid = self.grid_by_id(end_map_id)?;

        if !is_walkable_grid(start_grid, from.point.x, from.point.y) {
            return None;
        }

        if !must_reenter_target_map
            && start_map_id == end_map_id
            && dist_f64(point_to_f64(from.point), point_to_f64(to.point)) <= radius as f64
        {
            return Some(vec![move_node(from)]);
        }

        let walkable_faces = collect_walkable_faces_in_disk(end_grid, to.point, radius);
        let mut terminal_goals: Vec<TerminalGoal> = Vec::with_capacity(walkable_faces.len() * 3);

        for &face in &walkable_faces {
            for v in end_grid.face(face).vertices() {
                if let Some((q, dist)) =
                    closest_point_in_face_and_disk(end_grid, face, v.position(), to.point, radius)
                {
                    terminal_goals.push(TerminalGoal {
                        node: NodeId::new(end_map_id, v.data().local_node),
                        cost: dist / opts.base_speed,
                        point: q,
                    });
                }
            }
        }

        if end_grid.all_vertices_on_line() {
            let target_t = point_to_f64(to.point);
            for v in end_grid.vertices() {
                let pos = v.position();
                if dist_f64(point_to_f64(pos), target_t) <= radius as f64 {
                    terminal_goals.push(TerminalGoal {
                        node: NodeId::new(end_map_id, v.data().local_node),
                        cost: 0.0,
                        point: pos,
                    });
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
                            terminal_goals.push(TerminalGoal {
                                node: NodeId::new(end_map_id, v.data().local_node),
                                cost: d2.sqrt() as f32 / opts.base_speed,
                                point: q,
                            });
                        }
                    }
                }
            }
        }

        if let Some(end_map) = self.map_by_id(end_map_id) {
            let target_t = point_to_f64(to.point);
            for &local in &end_map.cheat_nodes {
                let pos = end_map.nodes[local as usize].point;
                if is_valid_within_point(end_grid, pos, target_t, radius as f64) {
                    terminal_goals.push(TerminalGoal {
                        node: NodeId::new(end_map_id, local),
                        cost: 0.0,
                        point: pos,
                    });
                }
            }
        }

        // Direct same-map shortcut and navmesh corridor path
        let mut direct_best: Option<(f32, Vec<PathNode>)> = None;
        let mut has_corridor_opt = false;
        if !must_reenter_target_map && start_map_id == end_map_id {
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
                direct_best = Some((
                    cost,
                    vec![move_node(MapPoint {
                        map: to.map,
                        point: pt,
                    })],
                ));
            } else if walkable_faces.is_empty()
                && is_walkable_grid(start_grid, from.point.x, from.point.y)
            {
                for goal in &terminal_goals {
                    let pt = goal.point;
                    let cost = dist_f64(point_to_f64(from.point), point_to_f64(pt)) as f32
                        / opts.base_speed;
                    if direct_best
                        .as_ref()
                        .is_none_or(|(best_cost, _)| cost < *best_cost)
                        && can_walk_segment_on_grid(start_grid, from.point, pt)
                    {
                        direct_best = Some((
                            cost,
                            vec![move_node(MapPoint {
                                map: to.map,
                                point: pt,
                            })],
                        ));
                    }
                }
            }

            if let Some(start_map) = self.map_by_id(start_map_id)
                && let Some(waypoints) = find_corridor_within_path(
                    self,
                    start_map,
                    from.point,
                    to.point,
                    radius,
                    &walkable_faces,
                )
            {
                let corridor_cost = polyline_length(from.point, &waypoints) / opts.base_speed;
                if direct_best
                    .as_ref()
                    .is_none_or(|(best_cost, _)| corridor_cost < *best_cost)
                {
                    let nodes = waypoints_to_move_nodes(to.map, from.point, &waypoints);
                    direct_best = Some((corridor_cost, nodes));
                }
                has_corridor_opt = true;
            }
        }

        let direct_candidate = direct_best.map(|(cost, path)| DirectCandidate {
            cost,
            path,
            is_corridor_optimum: has_corridor_opt,
        });

        let end_map = self.map_by_id(end_map_id)?;
        self.search_and_select_path(
            endpoints,
            radius,
            opts,
            &terminal_goals,
            direct_candidate,
            |path| refine_within_path(self, end_map, path, &walkable_faces, to, radius),
        )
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
    state: &PathfinderState,
    end_map: &MapData,
    mut path: Vec<PathNode>,
    walkable_faces: &[FixedFaceHandle<InnerTag>],
    target: MapPoint<'_>,
    radius: f32,
) -> Vec<PathNode> {
    if path.is_empty() {
        return path;
    }

    let end_grid = &end_map.grid;
    // Never shortcut before the final map transition or town warp.
    let stretch_start = path
        .iter()
        .rposition(|n| n.method != PathMethod::Move)
        .unwrap_or(0);

    // Try replacing the final walking leg after a transition with a funnel corridor into the disk
    if stretch_start + 1 < path.len()
        && path[stretch_start].method != PathMethod::Move
        && path[stretch_start].map == target.map
    {
        let anchor = Point2::new(path[stretch_start].x, path[stretch_start].y);
        let tail = &path[stretch_start..];
        let tail_has_cheat = tail.windows(2).any(|w| {
            is_cheat_segment_on_map(
                end_map,
                Point2::new(w[0].x, w[0].y),
                Point2::new(w[1].x, w[1].y),
            )
        });
        if !tail_has_cheat {
            let tail_len: f32 = tail
                .windows(2)
                .map(|w| {
                    dist_f64(
                        (w[0].x as f64, w[0].y as f64),
                        (w[1].x as f64, w[1].y as f64),
                    ) as f32
                })
                .sum();
            if let Some(waypoints) = find_corridor_within_path(
                state,
                end_map,
                anchor,
                target.point,
                radius,
                walkable_faces,
            ) {
                let funnel_len = polyline_length(anchor, &waypoints);
                let new_nodes = waypoints_to_move_nodes(target.map, anchor, &waypoints);
                if funnel_len + 1e-4 < tail_len
                    || (funnel_len <= tail_len + 1e-4 && new_nodes.len() < tail.len() - 1)
                {
                    path.truncate(stretch_start + 1);
                    if !(new_nodes.len() == 1
                        && new_nodes[0].x == anchor.x
                        && new_nodes[0].y == anchor.y)
                    {
                        path.extend(new_nodes);
                    }
                    return path;
                }
            }
        }
    }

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
