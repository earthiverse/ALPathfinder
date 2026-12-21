use petgraph::stable_graph::{NodeIndex, StableGraph};
use petgraph::visit::EdgeRef;
use rustc_hash::{FxBuildHasher, FxHashMap, FxHashSet};
use spade::handles::FixedVertexHandle;
use spade::{FloatTriangulation, Point2, PositionInTriangulation, Triangulation};
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use crate::state::{BANK_PENALTY, Edge, MapData, Node, PathfinderState, point_key};
use crate::walkability::{is_walkable_face_handle, is_walkable_vertex_handle};
use crate::{PathNode, PathOptions};

pub(crate) const TOWN_WARP_COST: f32 = 3.812;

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

#[derive(Clone, Copy)]
pub(crate) struct HeuristicTarget {
    pub(crate) map_id: usize,
    pub(crate) point: Point2<f32>,
    pub(crate) radius: f32,
    pub(crate) base_speed: f32,
    pub(crate) is_bank_endpoint: bool,
    pub(crate) can_use_town: bool,
    pub(crate) no_town_map_id: Option<usize>,
}

#[inline]
pub(crate) fn get_edge_cost(
    weight: &Edge,
    source: NodeIndex,
    target: NodeIndex,
    graph: &StableGraph<Node, Edge>,
    base_speed: f32,
    start_or_end_is_bank: bool,
    maps: &[Option<MapData>],
) -> f32 {
    match weight {
        Edge::Walk(dist) => *dist / base_speed,
        Edge::Transport(_) => 3.2,
        Edge::Town => TOWN_WARP_COST,
        Edge::Door(_) => {
            let mut cost = 0.812;
            if start_or_end_is_bank {
                return cost;
            }
            let source_is_bank = maps
                .get(graph[source].map_id)
                .and_then(Option::as_ref)
                .is_some_and(|m| m.is_bank);
            let target_is_bank = maps
                .get(graph[target].map_id)
                .and_then(Option::as_ref)
                .is_some_and(|m| m.is_bank);
            if !source_is_bank && target_is_bank {
                cost += BANK_PENALTY;
            }
            cost
        }
        Edge::Enter(_) => 0.812,
        Edge::Leave(_) => 0.812,
    }
}

impl PathfinderState {
    pub(crate) fn find_closest_node(&self, map_name: &str, x: f32, y: f32) -> Option<NodeIndex> {
        if !x.is_finite() || !y.is_finite() {
            return None;
        }

        let target_map_id = *self.map_indices.get(map_name)?;
        let map_data = self.map_by_id(target_map_id)?;
        let nodes_for_map = &map_data.nodes;
        if nodes_for_map.is_empty() {
            return None;
        }
        let grid = &map_data.grid;

        let tx = x.trunc();
        let ty = y.trunc();
        let tx_i32 = tx as i32;
        let ty_i32 = ty as i32;
        let query_point = Point2::new(x, y);

        let local_vertices: [Option<FixedVertexHandle>; 3] = match grid.locate(Point2::new(tx, ty))
        {
            PositionInTriangulation::OnVertex(v) => {
                if !is_walkable_vertex_handle(grid, v) {
                    return None;
                }
                [Some(v), None, None]
            }
            PositionInTriangulation::OnEdge(edge) => {
                if !grid
                    .undirected_edge(edge.as_undirected())
                    .data()
                    .data()
                    .reachable
                {
                    return None;
                }
                let e = grid.directed_edge(edge);
                [Some(e.from().fix()), Some(e.to().fix()), None]
            }
            PositionInTriangulation::OnFace(face) => {
                if !is_walkable_face_handle(grid, face) {
                    return None;
                }
                let verts = grid.face(face).vertices();
                [
                    Some(verts[0].fix()),
                    Some(verts[1].fix()),
                    Some(verts[2].fix()),
                ]
            }
            PositionInTriangulation::OutsideOfConvexHull(_)
            | PositionInTriangulation::NoTriangulation => return None,
        };

        let try_candidate =
            |best: &mut Option<(NodeIndex, f32)>, node_index: NodeIndex, pos: Point2<f32>| {
                let dx = pos.x - x;
                let dy = pos.y - y;
                let dist_sq = dx * dx + dy * dy;
                if best.is_some_and(|(_, best_d2)| dist_sq >= best_d2) {
                    return;
                }
                if self.can_walk_path_on_grid(
                    grid,
                    map_name,
                    pos.x.trunc() as i32,
                    pos.y.trunc() as i32,
                    tx_i32,
                    ty_i32,
                ) {
                    *best = Some((node_index, dist_sq));
                }
            };

        let mut best: Option<(NodeIndex, f32)> = None;
        for v_handle in local_vertices.into_iter().flatten() {
            let v = grid.vertex(v_handle);
            try_candidate(&mut best, v.data().node_index, v.position());
        }

        if let Some((best_idx, best_d2)) = best {
            if best_d2 == 0.0 {
                return Some(best_idx);
            }

            for v in grid.get_vertices_in_circle(query_point, best_d2) {
                try_candidate(&mut best, v.data().node_index, v.position());
            }

            let cur_d2 = best.unwrap().1;
            let has_closer_cheat_endpoint = self.cheat_paths.iter().any(|cp| {
                cp.map == map_name && {
                    let d1 = (cp.x1 - x) * (cp.x1 - x) + (cp.y1 - y) * (cp.y1 - y);
                    let d2 = (cp.x2 - x) * (cp.x2 - x) + (cp.y2 - y) * (cp.y2 - y);
                    d1 < cur_d2 || d2 < cur_d2
                }
            });

            if has_closer_cheat_endpoint {
                // Cheat path endpoints live in map_nodes rather than the CDT.
                for &idx in nodes_for_map {
                    try_candidate(&mut best, idx, self.graph[idx].point);
                }
            }

            return best.map(|(idx, _)| idx);
        }

        // Fallback if none of the local vertices are directly walkable
        for &idx in nodes_for_map {
            try_candidate(&mut best, idx, self.graph[idx].point);
        }

        best.map(|(idx, _)| idx)
    }

    pub(crate) fn find_walkable_anchors(
        &self,
        map_name: &str,
        x: f32,
        y: f32,
    ) -> Vec<(NodeIndex, f32)> {
        if !x.is_finite() || !y.is_finite() {
            return Vec::new();
        }

        let Some(&target_map_id) = self.map_indices.get(map_name) else {
            return Vec::new();
        };
        let Some(map_data) = self.map_by_id(target_map_id) else {
            return Vec::new();
        };
        let nodes_for_map = &map_data.nodes;
        if nodes_for_map.is_empty() {
            return Vec::new();
        }
        let grid = &map_data.grid;

        let tx = x.trunc();
        let ty = y.trunc();
        let tx_i32 = tx as i32;
        let ty_i32 = ty as i32;
        let query_point = Point2::new(x, y);

        let local_vertices: [Option<FixedVertexHandle>; 3] = match grid.locate(Point2::new(tx, ty))
        {
            PositionInTriangulation::OnVertex(v) => {
                if !is_walkable_vertex_handle(grid, v) {
                    return Vec::new();
                }
                [Some(v), None, None]
            }
            PositionInTriangulation::OnEdge(edge) => {
                if !grid
                    .undirected_edge(edge.as_undirected())
                    .data()
                    .data()
                    .reachable
                {
                    return Vec::new();
                }
                let e = grid.directed_edge(edge);
                [Some(e.from().fix()), Some(e.to().fix()), None]
            }
            PositionInTriangulation::OnFace(face) => {
                if !is_walkable_face_handle(grid, face) {
                    return Vec::new();
                }
                let verts = grid.face(face).vertices();
                [
                    Some(verts[0].fix()),
                    Some(verts[1].fix()),
                    Some(verts[2].fix()),
                ]
            }
            PositionInTriangulation::OutsideOfConvexHull(_)
            | PositionInTriangulation::NoTriangulation => return Vec::new(),
        };

        let mut anchors: Vec<(NodeIndex, f32)> = Vec::with_capacity(4);
        let mut min_d2 = f32::INFINITY;

        let try_push = |anchors: &mut Vec<(NodeIndex, f32)>,
                        min_d2: &mut f32,
                        node_index: NodeIndex,
                        pos: Point2<f32>| {
            if anchors.iter().any(|&(idx, _)| idx == node_index) {
                return;
            }
            if !self.can_walk_path_on_grid(
                grid,
                map_name,
                pos.x.trunc() as i32,
                pos.y.trunc() as i32,
                tx_i32,
                ty_i32,
            ) {
                return;
            }
            let dx_f64 = (pos.x as f64) - (x as f64);
            let dy_f64 = (pos.y as f64) - (y as f64);
            let dist = (dx_f64 * dx_f64 + dy_f64 * dy_f64).sqrt() as f32;
            let dx = pos.x - x;
            let dy = pos.y - y;
            let d2 = dx * dx + dy * dy;
            if d2 < *min_d2 {
                *min_d2 = d2;
            }
            anchors.push((node_index, dist));
        };

        for v_handle in local_vertices.into_iter().flatten() {
            let v = grid.vertex(v_handle);
            let pos = v.position();
            let node_index = v.data().node_index;
            if pos.x == x
                && pos.y == y
                && self.can_walk_path_on_grid(
                    grid,
                    map_name,
                    pos.x.trunc() as i32,
                    pos.y.trunc() as i32,
                    tx_i32,
                    ty_i32,
                )
            {
                return vec![(node_index, 0.0)];
            }
            try_push(&mut anchors, &mut min_d2, node_index, pos);
        }

        if min_d2.is_finite() && min_d2 > 0.0 {
            let search_radius_sq = min_d2;
            for v in grid.get_vertices_in_circle(query_point, search_radius_sq) {
                try_push(&mut anchors, &mut min_d2, v.data().node_index, v.position());
            }
        }

        // Include walkable cheat-path endpoints on this map since they are not stored in the CDT
        let has_map_cheats = self.cheat_paths.iter().any(|cp| cp.map == map_name);
        if has_map_cheats {
            for &idx in nodes_for_map {
                let pos = self.graph[idx].point;
                let key = point_key(pos);
                let is_cheat_endpoint = self.cheat_paths.iter().any(|cp| {
                    cp.map == map_name
                        && (point_key(Point2::new(cp.x1, cp.y1)) == key
                            || point_key(Point2::new(cp.x2, cp.y2)) == key)
                });
                if is_cheat_endpoint {
                    try_push(&mut anchors, &mut min_d2, idx, pos);
                }
            }
        }

        if anchors.is_empty()
            && let Some(idx) = self.find_closest_node(map_name, x, y)
        {
            let pos = self.graph[idx].point;
            let dx = (pos.x as f64) - (x as f64);
            let dy = (pos.y as f64) - (y as f64);
            let dist = (dx * dx + dy * dy).sqrt() as f32;
            anchors.push((idx, dist));
        }

        anchors
    }

    pub(crate) fn astar_multi(
        &self,
        starts: &[(NodeIndex, f32)],
        heuristic_target: &HeuristicTarget,
        avoided_map_vec: &[bool],
        terminal_goals: &FxHashMap<NodeIndex, (f32, Point2<f32>)>,
    ) -> Option<(f32, Vec<NodeIndex>, Point2<f32>)> {
        if starts.is_empty() || terminal_goals.is_empty() {
            return None;
        }

        let graph = &self.graph;
        let heuristic_fn = |node_idx: NodeIndex| -> f32 {
            let current = &graph[node_idx];
            self.estimate_to_goal(current.map_id, current.point, heuristic_target)
        };

        let mut open = BinaryHeap::new();
        let mut g_scores: FxHashMap<Option<NodeIndex>, f32> = HashMap::with_hasher(FxBuildHasher);
        let mut came_from: FxHashMap<Option<NodeIndex>, NodeIndex> =
            HashMap::with_hasher(FxBuildHasher);

        for &(start_idx, initial_g) in starts {
            if g_scores
                .get(&Some(start_idx))
                .is_none_or(|&best| initial_g < best)
            {
                g_scores.insert(Some(start_idx), initial_g);
                open.push(QueueState {
                    f_score: initial_g + heuristic_fn(start_idx),
                    g_score: initial_g,
                    node: Some(start_idx),
                });
            }
        }

        while let Some(QueueState { g_score, node, .. }) = open.pop() {
            if g_scores.get(&node).is_some_and(|&best| g_score > best) {
                continue;
            }

            let Some(u) = node else {
                let mut path = Vec::new();
                let mut cur = came_from[&None];
                let (_, goal_point) = terminal_goals[&cur];
                path.push(cur);
                while let Some(&prev) = came_from.get(&Some(cur)) {
                    cur = prev;
                    path.push(cur);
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
                    && (!heuristic_target.can_use_town
                        || heuristic_target.no_town_map_id == Some(graph[u].map_id))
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
                    heuristic_target.base_speed,
                    heuristic_target.is_bank_endpoint,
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

    pub(crate) fn is_map_reachable(&self, start_map_id: usize, end_map_id: usize) -> bool {
        if start_map_id == end_map_id {
            return true;
        }
        let map_count = self.maps.len();
        start_map_id < map_count
            && end_map_id < map_count
            && !self.map_distances[start_map_id * map_count + end_map_id].is_infinite()
    }

    pub(crate) fn build_avoided_map_vec(&self, avoid_maps: &[String]) -> Vec<bool> {
        let avoided_map_name_set: FxHashSet<&str> = avoid_maps.iter().map(String::as_str).collect();
        self.maps
            .iter()
            .map(|m| {
                m.as_ref()
                    .is_some_and(|md| avoided_map_name_set.contains(md.name.as_str()))
            })
            .collect()
    }

    fn town_point_for_map(&self, map_id: usize, target: &HeuristicTarget) -> Option<Point2<f32>> {
        if !target.can_use_town || target.no_town_map_id == Some(map_id) {
            return None;
        }
        let town_node = self.map_by_id(map_id)?.town_spawn?;
        Some(self.graph[town_node].point)
    }

    fn min_same_map_portal_cost(
        &self,
        map_id: usize,
        current_point: Point2<f32>,
        town_point: Option<Point2<f32>>,
        target: &HeuristicTarget,
    ) -> f32 {
        let Some(exits) = self.map_by_id(map_id).map(|m| m.exits.as_slice()) else {
            return f32::INFINITY;
        };

        let mut min_portal = f32::INFINITY;
        for exit in exits {
            if exit.target_map_id != map_id {
                continue;
            }
            let mut walk_cost = exit.reach.min_walk_distance(current_point) / target.base_speed;
            if let Some(tp) = town_point {
                let via_town =
                    TOWN_WARP_COST + exit.reach.min_walk_distance(tp) / target.base_speed;
                walk_cost = walk_cost.min(via_town);
            }
            let penalty = if !target.is_bank_endpoint && exit.has_bank_penalty {
                BANK_PENALTY
            } else {
                0.0
            };
            min_portal = min_portal.min(walk_cost + exit.cost + penalty);
        }
        min_portal
    }

    fn min_exit_detour_cost(
        &self,
        current_map_id: usize,
        current_point: Point2<f32>,
        target: &HeuristicTarget,
    ) -> Option<f32> {
        let map_count = self.maps.len();
        if current_map_id >= map_count || target.map_id >= map_count {
            return None;
        }
        let exits = self.map_by_id(current_map_id)?.exits.as_slice();
        let town_point = self.town_point_for_map(current_map_id, target);
        let portal_cap =
            self.min_same_map_portal_cost(current_map_id, current_point, town_point, target);

        let mut min_h = f32::INFINITY;
        for exit in exits {
            if exit.target_map_id >= map_count {
                continue;
            }
            let rem = self.map_distances[exit.target_map_id * map_count + target.map_id];
            if rem.is_infinite() {
                continue;
            }

            let mut reach_cost = exit.reach.min_walk_distance(current_point) / target.base_speed;
            if let Some(tp) = town_point {
                let via_town =
                    TOWN_WARP_COST + exit.reach.min_walk_distance(tp) / target.base_speed;
                reach_cost = reach_cost.min(via_town);
            }
            // Cap walk time to a cross-map exit if a same-map portal can teleport closer first
            if exit.target_map_id != current_map_id {
                reach_cost = reach_cost.min(portal_cap);
            }

            let penalty = if !target.is_bank_endpoint && exit.has_bank_penalty {
                BANK_PENALTY
            } else {
                0.0
            };
            let h = reach_cost + exit.cost + penalty + rem;
            if h < min_h {
                min_h = h;
            }
        }

        min_h.is_finite().then_some(min_h)
    }

    pub(crate) fn estimate_to_goal(
        &self,
        current_map_id: usize,
        current_point: Point2<f32>,
        target: &HeuristicTarget,
    ) -> f32 {
        if current_map_id != target.map_id {
            return self
                .min_exit_detour_cost(current_map_id, current_point, target)
                .unwrap_or(0.0);
        }

        let walk_to_disk = |pt: Point2<f32>| -> f32 {
            let dx = (target.point.x as f64) - (pt.x as f64);
            let dy = (target.point.y as f64) - (pt.y as f64);
            let dist = (dx * dx + dy * dy).sqrt() as f32;
            (dist - target.radius).max(0.0) / target.base_speed
        };

        let mut min_h = walk_to_disk(current_point);
        if let Some(tp) = self.town_point_for_map(current_map_id, target) {
            min_h = min_h.min(TOWN_WARP_COST + walk_to_disk(tp));
        }
        if let Some(detour) = self.min_exit_detour_cost(current_map_id, current_point, target) {
            min_h = min_h.min(detour);
        }
        min_h
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn get_path_nodes(
        &self,
        map_from_name: &str,
        x_from: f32,
        y_from: f32,
        map_to_name: &str,
        x_to: f32,
        y_to: f32,
        options: Option<&PathOptions>,
    ) -> Option<Vec<PathNode>> {
        if !x_from.is_finite() || !y_from.is_finite() || !x_to.is_finite() || !y_to.is_finite() {
            return None;
        }

        let base_speed = options
            .and_then(|o| o.speed)
            .filter(|&s| s.is_finite() && s > 0.0)
            .unwrap_or(50.0);
        let avoid_maps: &[String] = options.and_then(|o| o.avoid_maps.as_deref()).unwrap_or(&[]);
        let avoid_town = options.and_then(|o| o.avoid_town).unwrap_or(false);

        if avoid_maps
            .iter()
            .any(|m| m == map_from_name || m == map_to_name)
        {
            return None;
        }

        if let Some(radius) = options.and_then(|o| o.get_within)
            && radius.is_finite()
            && radius > 0.0
        {
            return self.get_path_within(
                map_from_name,
                x_from,
                y_from,
                map_to_name,
                x_to,
                y_to,
                radius,
                base_speed,
                avoid_maps,
                avoid_town,
            );
        }

        let origin_point = Point2::new(x_from, y_from);
        let direct_dist =
            (((x_to as f64) - (x_from as f64)).hypot((y_to as f64) - (y_from as f64))) as f32;
        let direct_cost = direct_dist / base_speed;
        let mut best_candidate: Option<(f32, Vec<PathNode>)> = None;

        if map_from_name == map_to_name
            && self.can_walk_path(
                map_from_name,
                x_from as i32,
                y_from as i32,
                x_to as i32,
                y_to as i32,
            )
        {
            let direct_path = vec![PathNode {
                map: map_to_name.to_string(),
                x: x_to,
                y: y_to,
                method: "move",
                spawn: None,
                key: None,
            }];
            if avoid_town || direct_cost < TOWN_WARP_COST {
                // Direct walk is unobstructed and faster than any town warp
                return Some(direct_path);
            }
            best_candidate = Some((direct_cost, direct_path));
        }

        let start_map_id = *self.map_indices.get(map_from_name)?;
        let end_map_id = *self.map_indices.get(map_to_name)?;

        if !self.is_map_reachable(start_map_id, end_map_id) {
            return None;
        }

        let start_anchors = self.find_walkable_anchors(map_from_name, x_from, y_from);
        if start_anchors.is_empty() {
            return best_candidate.map(|(_, path)| path);
        }
        let end_anchors = self.find_walkable_anchors(map_to_name, x_to, y_to);
        if end_anchors.is_empty() {
            return best_candidate.map(|(_, path)| path);
        }

        let walk_starts: Vec<(NodeIndex, f32)> = start_anchors
            .into_iter()
            .map(|(idx, dist)| (idx, dist / base_speed))
            .collect();
        let goal_point = Point2::new(x_to, y_to);
        let mut terminal_goals: FxHashMap<NodeIndex, (f32, Point2<f32>)> =
            HashMap::with_hasher(FxBuildHasher);
        for (idx, dist) in end_anchors {
            terminal_goals.insert(idx, (dist / base_speed, goal_point));
        }

        let start_or_end_is_bank = self.map_is_bank(start_map_id) || self.map_is_bank(end_map_id);
        let avoided_map_vec = self.build_avoided_map_vec(avoid_maps);
        let heuristic_target = HeuristicTarget {
            map_id: end_map_id,
            point: goal_point,
            radius: 0.0,
            base_speed,
            is_bank_endpoint: start_or_end_is_bank,
            can_use_town: !avoid_town,
            no_town_map_id: Some(start_map_id),
        };

        // Build and score the simplified walk path across all visible start and target anchors
        let walk_search = self.astar_multi(
            &walk_starts,
            &heuristic_target,
            &avoided_map_vec,
            &terminal_goals,
        );
        if let Some((_raw_cost, ref walk_nodes, _)) = walk_search {
            let built = build_path(
                self,
                walk_nodes,
                map_to_name,
                x_to,
                y_to,
                base_speed,
                start_or_end_is_bank,
                false,
                avoid_town,
            );
            let simplified = simplify_path(self, &built, map_from_name, origin_point);
            let walk_cost = path_travel_cost(
                self,
                &simplified,
                map_from_name,
                origin_point,
                base_speed,
                start_or_end_is_bank,
            );
            if best_candidate
                .as_ref()
                .is_none_or(|(best_cost, _)| walk_cost < *best_cost)
            {
                best_candidate = Some((walk_cost, simplified));
            }
        }

        // Compare town warping directly from the caller's start coordinates against the simplified walk
        if !avoid_town
            && let Some(town_spawn) = self.map_by_id(start_map_id).and_then(|m| m.town_spawn)
        {
            let cur_best_cost = best_candidate
                .as_ref()
                .map(|(cost, _)| *cost)
                .unwrap_or(f32::MAX);

            if TOWN_WARP_COST < cur_best_cost {
                let town_nodes_opt = if walk_starts.len() == 1 && walk_starts[0].0 == town_spawn {
                    walk_search.map(|(_, nodes, _)| nodes)
                } else {
                    self.astar_multi(
                        &[(town_spawn, 0.0)],
                        &heuristic_target,
                        &avoided_map_vec,
                        &terminal_goals,
                    )
                    .map(|(_, nodes, _)| nodes)
                };

                if let Some(town_nodes) = town_nodes_opt {
                    let built = build_path(
                        self,
                        &town_nodes,
                        map_to_name,
                        x_to,
                        y_to,
                        base_speed,
                        start_or_end_is_bank,
                        true,
                        avoid_town,
                    );
                    let simplified = simplify_path(self, &built, map_from_name, origin_point);
                    let town_cost = path_travel_cost(
                        self,
                        &simplified,
                        map_from_name,
                        origin_point,
                        base_speed,
                        start_or_end_is_bank,
                    );
                    if town_cost < cur_best_cost {
                        best_candidate = Some((town_cost, simplified));
                    }
                }
            }
        }

        best_candidate.map(|(_, path)| path)
    }
}

pub(crate) fn path_travel_cost(
    state: &PathfinderState,
    path: &[PathNode],
    origin_map: &str,
    origin_point: Point2<f32>,
    base_speed: f32,
    start_or_end_is_bank: bool,
) -> f32 {
    let mut total = 0.0_f32;
    let mut cur_map = origin_map;
    let mut cur_x = origin_point.x;
    let mut cur_y = origin_point.y;

    for node in path {
        let step_cost = match node.method {
            "move" => {
                let dx = (node.x as f64) - (cur_x as f64);
                let dy = (node.y as f64) - (cur_y as f64);
                ((dx * dx + dy * dy).sqrt() as f32) / base_speed
            }
            "town" => TOWN_WARP_COST,
            "transport" => 3.2,
            "door" => {
                let mut cost = 0.812;
                if !start_or_end_is_bank {
                    let source_is_bank = state
                        .map_indices
                        .get(cur_map)
                        .is_some_and(|&id| state.map_is_bank(id));
                    let target_is_bank = state
                        .map_indices
                        .get(node.map.as_str())
                        .is_some_and(|&id| state.map_is_bank(id));
                    if !source_is_bank && target_is_bank {
                        cost += BANK_PENALTY;
                    }
                }
                cost
            }
            "enter" | "leave" => 0.812,
            _ => 0.0,
        };
        total += step_cost;
        cur_map = node.map.as_str();
        cur_x = node.x;
        cur_y = node.y;
    }

    total
}

pub(crate) fn simplify_path(
    state: &PathfinderState,
    path: &[PathNode],
    origin_map: &str,
    origin_point: Point2<f32>,
) -> Vec<PathNode> {
    if path.is_empty() {
        return vec![];
    }

    let mut lead_moves = 0;
    while lead_moves < path.len()
        && path[lead_moves].method == "move"
        && path[lead_moves].map == origin_map
    {
        lead_moves += 1;
    }

    let start_index = if lead_moves == 0 {
        0
    } else if path
        .get(lead_moves)
        .is_some_and(|n| n.method == "town" || n.method == "leave")
    {
        // Skip walking on the starting map right before a town warp or map leave
        lead_moves
    } else {
        let mut furthest_from_origin = 0;
        if lead_moves > 1
            && let Some(grid) = state.grid_by_name(origin_map)
        {
            let from_x = origin_point.x as i32;
            let from_y = origin_point.y as i32;
            for j in (1..lead_moves).rev() {
                let to_node = &path[j];
                if state.can_walk_path_on_grid(
                    grid,
                    origin_map,
                    from_x,
                    from_y,
                    to_node.x as i32,
                    to_node.y as i32,
                ) {
                    furthest_from_origin = j;
                    break;
                }
            }
        }

        let first = &path[furthest_from_origin];
        if furthest_from_origin + 1 < path.len()
            && first.x == origin_point.x
            && first.y == origin_point.y
            && first.map == origin_map
        {
            // Omit a zero-distance move at the start when another step follows
            furthest_from_origin + 1
        } else {
            furthest_from_origin
        }
    };

    let mut simplified = vec![path[start_index].clone()];

    let mut i = start_index;
    while i < path.len() - 1 {
        // Find the furthest node we can walk to directly from simplified's last node
        let from_node = simplified.last().unwrap();

        let mut walk_end = i;
        while walk_end + 1 < path.len()
            && path[walk_end + 1].method == "move"
            && path[walk_end + 1].map == from_node.map
        {
            walk_end += 1;
        }

        let mut furthest = i + 1;
        if walk_end > i + 1
            && let Some(grid) = state.grid_by_name(&from_node.map)
        {
            let from_x = from_node.x as i32;
            let from_y = from_node.y as i32;
            for j in (i + 2..=walk_end).rev() {
                let to_node = &path[j];
                if state.can_walk_path_on_grid(
                    grid,
                    &from_node.map,
                    from_x,
                    from_y,
                    to_node.x as i32,
                    to_node.y as i32,
                ) {
                    furthest = j;
                    break;
                }
            }
        }

        let mut next_node = path[furthest].clone();

        // If we skipped nodes, we are just moving to this node directly
        if furthest > i + 1 {
            next_node.method = "move";
            next_node.spawn = None;
            next_node.key = None;
        }
        simplified.push(next_node);
        i = furthest;
    }

    simplified
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn build_path(
    state: &PathfinderState,
    path: &[NodeIndex],
    map_to_name: &str,
    x_to: f32,
    y_to: f32,
    base_speed: f32,
    start_or_end_is_bank: bool,
    town_warp_first: bool,
    avoid_town: bool,
) -> Vec<PathNode> {
    let graph = &state.graph;
    let mut path_nodes: Vec<PathNode> = path
        .iter()
        .enumerate()
        .map(|(i, &idx)| {
            let node = &graph[idx];

            // Get the method from the edge leading TO this node
            let edge = if i == 0 {
                town_warp_first.then_some(&Edge::Town)
            } else {
                graph
                    .edges_connecting(path[i - 1], idx)
                    .filter(|e| !avoid_town || !matches!(e.weight(), Edge::Town))
                    .min_by(|e1, e2| {
                        let c1 = get_edge_cost(
                            e1.weight(),
                            e1.source(),
                            e1.target(),
                            graph,
                            base_speed,
                            start_or_end_is_bank,
                            &state.maps,
                        );
                        let c2 = get_edge_cost(
                            e2.weight(),
                            e2.source(),
                            e2.target(),
                            graph,
                            base_speed,
                            start_or_end_is_bank,
                            &state.maps,
                        );
                        c1.partial_cmp(&c2).unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .map(|e| e.weight())
            };

            PathNode {
                map: state
                    .map_by_id(node.map_id)
                    .map(|m| m.name.clone())
                    .unwrap_or_default(),
                x: node.point.x,
                y: node.point.y,
                method: match edge {
                    Some(Edge::Town) => "town",
                    Some(Edge::Door(_)) => "door",
                    Some(Edge::Transport(_)) => "transport",
                    Some(Edge::Enter(_)) => "enter",
                    Some(Edge::Leave(_)) => "leave",
                    _ => "move",
                },
                spawn: match edge {
                    Some(Edge::Door(spawn) | Edge::Transport(spawn) | Edge::Leave(spawn)) => {
                        Some(*spawn)
                    }
                    Some(Edge::Enter(data)) => Some(data.0),
                    _ => None,
                },
                key: match edge {
                    Some(Edge::Enter(data)) => data.1.clone(),
                    _ => None,
                },
            }
        })
        .collect();

    // Add the final node
    if path_nodes
        .last()
        .is_none_or(|n| n.x != x_to || n.y != y_to || n.map != map_to_name)
    {
        path_nodes.push(PathNode {
            map: map_to_name.to_string(),
            x: x_to,
            y: y_to,
            method: "move",
            spawn: None,
            key: None,
        });
    }

    path_nodes
}
