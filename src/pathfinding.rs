use petgraph::stable_graph::{NodeIndex, StableGraph};
use petgraph::visit::{EdgeRef, NodeIndexable};
use rustc_hash::FxHashSet;
use spade::handles::FixedVertexHandle;
use spade::{FloatTriangulation, Point2, PositionInTriangulation, Triangulation};
use std::cell::RefCell;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::geometry::dist_points_f32;
use crate::state::{
    BANK_PENALTY, DEFAULT_SPEED, DOOR_COST, ENTER_COST, Edge, LEAVE_COST, MapData, MapPoint, Node,
    PathfinderState, TOWN_WARP_COST, TRANSPORT_COST,
};
use crate::walkability::{can_walk_on_map, is_walkable_face_handle, is_walkable_vertex_handle};
use crate::{PathNode, PathOptions};

const NO_PARENT: u32 = u32::MAX;
const VIRTUAL_GOAL: u32 = u32::MAX;

#[derive(Clone, Copy, Debug)]
struct SearchStart {
    node: NodeIndex,
    cost: f32,
    is_town_warp: bool,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct TerminalGoal {
    pub(crate) node: NodeIndex,
    pub(crate) cost: f32,
    pub(crate) point: Point2<f32>,
}

#[derive(Clone, Copy)]
pub(crate) struct ResolvedEndpoints<'a> {
    pub(crate) from: MapPoint<'a>,
    pub(crate) to: MapPoint<'a>,
    pub(crate) start_map_id: usize,
    pub(crate) end_map_id: usize,
    pub(crate) must_reenter_target_map: bool,
}

struct AstarResult {
    nodes: Vec<NodeIndex>,
    goal_point: Point2<f32>,
    has_initial_town_warp: bool,
}

#[derive(Copy, Clone, Debug)]
struct QueueState {
    f_score: f32,
    g_score: f32,
    node_raw: u32,
}

impl PartialEq for QueueState {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}

impl Eq for QueueState {}

impl Ord for QueueState {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f_score
            .total_cmp(&self.f_score)
            .then_with(|| other.g_score.total_cmp(&self.g_score))
            .then_with(|| self.node_raw.cmp(&other.node_raw))
    }
}

impl PartialOrd for QueueState {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[derive(Default)]
struct AstarScratch {
    generation: u32,
    seen_generation: Vec<u32>,
    g_scores: Vec<f32>,
    came_from: Vec<u32>,
    started_with_town: Vec<bool>,
    goal_generation: Vec<u32>,
    goal_costs: Vec<f32>,
    goal_points: Vec<Point2<f32>>,
    open: BinaryHeap<QueueState>,
}

impl AstarScratch {
    fn begin_search(&mut self, state_bound: usize, node_bound: usize) -> u32 {
        if self.seen_generation.len() < state_bound {
            self.seen_generation.resize(state_bound, 0);
            self.g_scores.resize(state_bound, 0.0);
            self.came_from.resize(state_bound, NO_PARENT);
            self.started_with_town.resize(state_bound, false);
        }
        if self.goal_generation.len() < node_bound {
            self.goal_generation.resize(node_bound, 0);
            self.goal_costs.resize(node_bound, 0.0);
            self.goal_points.resize(node_bound, Point2::new(0.0, 0.0));
        }

        self.open.clear();
        self.generation = self.generation.wrapping_add(1);
        if self.generation == 0 {
            // Reset stamps on u32 wraparound so 0 always marks unvisited slots
            self.seen_generation.fill(0);
            self.goal_generation.fill(0);
            self.generation = 1;
        }
        self.generation
    }
}

thread_local! {
    // Keep scratch buffers per-thread so Pathfinder queries stay &self and thread-safe without locking
    static ASTAR_SCRATCH: RefCell<AstarScratch> = RefCell::new(AstarScratch::default());
}

#[derive(Clone, Copy)]
struct HeuristicTarget<'a> {
    map_id: usize,
    point: Point2<f32>,
    radius: f32,
    base_speed: f32,
    is_bank_endpoint: bool,
    can_use_town: bool,
    no_town_map_id: Option<usize>,
    allowed_keys: Option<&'a FxHashSet<&'a str>>,
    must_reenter_target_map: bool,
}

pub(crate) struct ResolvedPathOptions<'a> {
    pub(crate) base_speed: f32,
    pub(crate) avoid_maps: &'a [String],
    pub(crate) is_town_avoided: bool,
    pub(crate) within_radius: Option<f32>,
    pub(crate) allowed_keys: Option<FxHashSet<&'a str>>,
    pub(crate) from_instance: Option<&'a str>,
    pub(crate) to_instance: Option<&'a str>,
}

impl<'a> ResolvedPathOptions<'a> {
    fn from_options(options: Option<&'a PathOptions>) -> Self {
        let base_speed = options
            .and_then(|o| o.speed)
            .filter(|&s| s.is_finite() && s > 0.0)
            .unwrap_or(DEFAULT_SPEED);
        let avoid_maps = options.and_then(|o| o.avoid_maps.as_deref()).unwrap_or(&[]);
        let is_town_avoided = options.and_then(|o| o.avoid_town).unwrap_or(false);
        let within_radius = options
            .and_then(|o| o.get_within)
            .filter(|&r| r.is_finite() && r > 0.0);
        let allowed_keys = options
            .and_then(|o| o.keys.as_deref())
            .map(|keys| keys.iter().map(String::as_str).collect());
        let from_instance = options.and_then(|o| o.from_instance.as_deref());
        let to_instance = options.and_then(|o| o.to_instance.as_deref());

        Self {
            base_speed,
            avoid_maps,
            is_town_avoided,
            within_radius,
            allowed_keys,
            from_instance,
            to_instance,
        }
    }
}

#[inline]
fn normalize_instance<'a>(instance: Option<&'a str>, map_name: &str) -> Option<&'a str> {
    // Empty strings and values equal to the map name represent the default map space
    instance.filter(|&id| !id.is_empty() && id != map_name)
}

#[derive(Clone, Copy)]
struct TravelCostRules<'a> {
    base_speed: f32,
    is_bank_endpoint: bool,
    is_town_avoided: bool,
    allowed_keys: Option<&'a FxHashSet<&'a str>>,
}

#[inline]
fn is_enter_key_allowed(
    required_key: Option<&str>,
    allowed_keys: Option<&FxHashSet<&str>>,
) -> bool {
    // Omitting options.keys allows all key doors for backwards compatibility
    let Some(keys) = allowed_keys else {
        return true;
    };
    required_key.is_some_and(|key| keys.contains(key))
}

#[inline]
pub(crate) fn move_node(target: MapPoint<'_>) -> PathNode {
    PathNode {
        map: target.map.to_string(),
        x: target.point.x,
        y: target.point.y,
        method: "move",
        spawn: None,
        key: None,
    }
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
        Edge::Hub => 0.0,
        Edge::Transport(_) => TRANSPORT_COST,
        Edge::Town => TOWN_WARP_COST,
        Edge::Door(_) => {
            let mut cost = DOOR_COST;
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
        Edge::Enter(_) => ENTER_COST,
        Edge::Leave(_) => LEAVE_COST,
    }
}

impl PathfinderState {
    pub(crate) fn find_closest_node(&self, query: MapPoint<'_>) -> Option<NodeIndex> {
        if !query.is_finite() {
            return None;
        }

        let target_map_id = *self.map_indices.get(query.map)?;
        let map_data = self.map_by_id(target_map_id)?;
        let nodes_for_map = &map_data.nodes;
        if nodes_for_map.is_empty() {
            return None;
        }
        let grid = &map_data.grid;
        let query_point = query.point;

        let local_vertices: [Option<FixedVertexHandle>; 3] = match grid.locate(query_point) {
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
                let dx = pos.x - query_point.x;
                let dy = pos.y - query_point.y;
                let dist_sq = dx * dx + dy * dy;
                if best.is_some_and(|(_, best_d2)| dist_sq >= best_d2) {
                    return;
                }
                if can_walk_on_map(map_data, pos, query_point) {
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

            // Cheat-path endpoints live in cheat_nodes rather than the CDT
            for &idx in &map_data.cheat_nodes {
                try_candidate(&mut best, idx, self.graph[idx].point);
            }

            return best.map(|(idx, _)| idx);
        }

        // Fallback if none of the local vertices are directly walkable
        for &idx in nodes_for_map {
            try_candidate(&mut best, idx, self.graph[idx].point);
        }

        best.map(|(idx, _)| idx)
    }

    pub(crate) fn find_walkable_anchors(&self, query: MapPoint<'_>) -> Vec<(NodeIndex, f32)> {
        if !query.is_finite() {
            return Vec::new();
        }

        let Some(&target_map_id) = self.map_indices.get(query.map) else {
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
        let query_point = query.point;

        let local_vertices: [Option<FixedVertexHandle>; 3] = match grid.locate(query_point) {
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
            if !can_walk_on_map(map_data, pos, query_point) {
                return;
            }
            let dist = dist_points_f32(pos, query_point);
            let dx = pos.x - query_point.x;
            let dy = pos.y - query_point.y;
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
            if pos == query_point && can_walk_on_map(map_data, pos, query_point) {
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
        for &idx in &map_data.cheat_nodes {
            try_push(&mut anchors, &mut min_d2, idx, self.graph[idx].point);
        }

        if anchors.is_empty()
            && let Some(idx) = self.find_closest_node(query)
        {
            let pos = self.graph[idx].point;
            let dist = dist_points_f32(pos, query_point);
            anchors.push((idx, dist));
        }

        anchors
    }

    fn collect_search_starts(
        &self,
        from: MapPoint<'_>,
        start_map_id: usize,
        base_speed: f32,
        is_town_avoided: bool,
    ) -> Vec<SearchStart> {
        let start_anchors = self.find_walkable_anchors(from);
        if start_anchors.is_empty() {
            return Vec::new();
        }

        let mut starts: Vec<SearchStart> = Vec::with_capacity(start_anchors.len() + 2);
        for (node, dist) in start_anchors {
            starts.push(SearchStart {
                node,
                cost: dist / base_speed,
                is_town_warp: false,
            });
        }

        if let Some(map_data) = self.map_by_id(start_map_id) {
            if !is_town_avoided && let Some(town_spawn) = map_data.town_spawn {
                starts.push(SearchStart {
                    node: town_spawn,
                    cost: TOWN_WARP_COST,
                    is_town_warp: true,
                });
            }

            let leave_hub = map_data
                .outgoing_links
                .iter()
                .find_map(|link| matches!(link.edge, Edge::Leave(_)).then_some(link.hub_node));
            if let Some(hub_node) = leave_hub {
                // Seed leave directly from the start map so leaving never pays a walk to spawn 0
                starts.push(SearchStart {
                    node: hub_node,
                    cost: 0.0,
                    is_town_warp: false,
                });
            }
        }

        starts
    }

    fn astar_multi(
        &self,
        starts: &[SearchStart],
        heuristic_target: &HeuristicTarget<'_>,
        avoided_map_vec: &[bool],
        terminal_goals: &[TerminalGoal],
    ) -> Option<AstarResult> {
        if starts.is_empty() || terminal_goals.is_empty() {
            return None;
        }

        let graph = &self.graph;
        let node_bound = graph.node_bound();
        if node_bound == 0 {
            return None;
        }
        // Reserve a second state layer [node_bound..2*node_bound) when start and goal are in
        // different instances of the same map so exiting does not collide with re-entry scores
        let state_bound = if heuristic_target.must_reenter_target_map {
            node_bound * 2
        } else {
            node_bound
        };
        let start_offset = if heuristic_target.must_reenter_target_map {
            node_bound
        } else {
            0
        };

        let heuristic_fn = |node_idx: NodeIndex, is_before_exit: bool| -> f32 {
            let current = &graph[node_idx];
            if is_before_exit {
                let mut pre_exit_target = *heuristic_target;
                pre_exit_target.no_town_map_id = Some(current.map_id);
                return self
                    .min_exit_detour_cost(current.map_id, current.point, &pre_exit_target, true)
                    .unwrap_or(0.0);
            }
            self.estimate_to_goal(current.map_id, current.point, heuristic_target)
        };

        ASTAR_SCRATCH.with_borrow_mut(|scratch| {
            let generation = scratch.begin_search(state_bound, node_bound);

            let mut has_valid_goal = false;
            for goal in terminal_goals {
                let idx = goal.node.index();
                if idx >= node_bound {
                    continue;
                }
                has_valid_goal = true;
                if scratch.goal_generation[idx] != generation || goal.cost < scratch.goal_costs[idx]
                {
                    scratch.goal_generation[idx] = generation;
                    scratch.goal_costs[idx] = goal.cost;
                    scratch.goal_points[idx] = goal.point;
                }
            }
            if !has_valid_goal {
                return None;
            }

            for start in starts {
                let node_idx = start.node.index();
                if node_idx >= node_bound {
                    continue;
                }
                let slot = start_offset + node_idx;
                if scratch.seen_generation[slot] != generation
                    || start.cost < scratch.g_scores[slot]
                {
                    scratch.seen_generation[slot] = generation;
                    scratch.g_scores[slot] = start.cost;
                    scratch.came_from[slot] = NO_PARENT;
                    scratch.started_with_town[slot] = start.is_town_warp;
                    let is_before_exit = heuristic_target.must_reenter_target_map;
                    scratch.open.push(QueueState {
                        f_score: start.cost + heuristic_fn(start.node, is_before_exit),
                        g_score: start.cost,
                        node_raw: slot as u32,
                    });
                }
            }

            let mut best_goal_g = f32::INFINITY;
            let mut best_goal_parent: Option<NodeIndex> = None;

            while let Some(QueueState {
                g_score, node_raw, ..
            }) = scratch.open.pop()
            {
                if node_raw == VIRTUAL_GOAL {
                    if g_score > best_goal_g {
                        continue;
                    }
                    let goal_node = best_goal_parent?;
                    let goal_point = scratch.goal_points[goal_node.index()];
                    let mut nodes = Vec::new();
                    let mut cur_raw = goal_node.index() as u32;
                    let mut root_slot = goal_node.index();
                    while cur_raw != NO_PARENT {
                        let cur_slot = cur_raw as usize;
                        root_slot = cur_slot;
                        let node_idx = if cur_slot >= node_bound {
                            cur_slot - node_bound
                        } else {
                            cur_slot
                        };
                        nodes.push(NodeIndex::new(node_idx));
                        cur_raw = scratch.came_from[cur_slot];
                    }
                    let has_initial_town_warp = scratch.started_with_town[root_slot];
                    nodes.reverse();
                    return Some(AstarResult {
                        nodes,
                        goal_point,
                        has_initial_town_warp,
                    });
                }

                let u_slot = node_raw as usize;
                if scratch.seen_generation[u_slot] == generation
                    && g_score > scratch.g_scores[u_slot]
                {
                    continue;
                }
                let is_before_exit = u_slot >= node_bound;
                let u_node_idx = if is_before_exit {
                    u_slot - node_bound
                } else {
                    u_slot
                };
                let u = NodeIndex::new(u_node_idx);

                if !is_before_exit && scratch.goal_generation[u_node_idx] == generation {
                    let total_cost = g_score + scratch.goal_costs[u_node_idx];
                    if total_cost < best_goal_g {
                        best_goal_g = total_cost;
                        best_goal_parent = Some(u);
                        scratch.open.push(QueueState {
                            f_score: total_cost,
                            g_score: total_cost,
                            node_raw: VIRTUAL_GOAL,
                        });
                    }
                }

                for edge in graph.edges(u) {
                    if matches!(edge.weight(), Edge::Town)
                        && (!heuristic_target.can_use_town
                            || is_before_exit
                            || heuristic_target.no_town_map_id == Some(graph[u].map_id))
                    {
                        continue;
                    }
                    if let Edge::Enter(data) = edge.weight()
                        && !is_enter_key_allowed(data.1.as_deref(), heuristic_target.allowed_keys)
                    {
                        continue;
                    }
                    let v = edge.target();
                    let v_map_id = graph[v].map_id;
                    if avoided_map_vec.get(v_map_id).copied().unwrap_or(false) {
                        continue;
                    }
                    if !self.is_map_reachable(v_map_id, heuristic_target.map_id) {
                        // Skip dead-end maps that have no route to the destination map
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
                    let next_before_exit = is_before_exit
                        && v_map_id == heuristic_target.map_id
                        && !matches!(edge.weight(), Edge::Enter(_));
                    let v_slot = if next_before_exit {
                        node_bound + v.index()
                    } else {
                        v.index()
                    };
                    if scratch.seen_generation[v_slot] != generation
                        || next_g < scratch.g_scores[v_slot]
                    {
                        scratch.seen_generation[v_slot] = generation;
                        scratch.g_scores[v_slot] = next_g;
                        scratch.came_from[v_slot] = u_slot as u32;
                        scratch.open.push(QueueState {
                            f_score: next_g + heuristic_fn(v, next_before_exit),
                            g_score: next_g,
                            node_raw: v_slot as u32,
                        });
                    }
                }
            }

            None
        })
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

    fn build_avoided_map_vec(&self, avoid_maps: &[String]) -> Vec<bool> {
        if avoid_maps.is_empty() {
            return Vec::new();
        }
        let avoided_map_name_set: FxHashSet<&str> = avoid_maps.iter().map(String::as_str).collect();
        self.maps
            .iter()
            .map(|m| {
                m.as_ref()
                    .is_some_and(|md| avoided_map_name_set.contains(md.name.as_str()))
            })
            .collect()
    }

    fn town_point_for_map(
        &self,
        map_id: usize,
        target: &HeuristicTarget<'_>,
    ) -> Option<Point2<f32>> {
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
        target: &HeuristicTarget<'_>,
    ) -> f32 {
        let Some(exits) = self.map_by_id(map_id).map(|m| m.exits.as_slice()) else {
            return f32::INFINITY;
        };

        let mut min_portal = f32::INFINITY;
        for exit in exits {
            if exit.target_map_id != map_id || !exit.key_gate.is_allowed(target.allowed_keys) {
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
        target: &HeuristicTarget<'_>,
        require_instance_exit: bool,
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
            if exit.target_map_id >= map_count || !exit.key_gate.is_allowed(target.allowed_keys) {
                continue;
            }
            if require_instance_exit
                && exit.target_map_id == current_map_id
                && matches!(exit.key_gate, crate::state::KeyGate::Unlocked)
            {
                // Plain same-map doors stay in the starting instance and are already covered by portal_cap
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

    fn estimate_to_goal(
        &self,
        current_map_id: usize,
        current_point: Point2<f32>,
        target: &HeuristicTarget<'_>,
    ) -> f32 {
        if current_map_id != target.map_id {
            return self
                .min_exit_detour_cost(current_map_id, current_point, target, false)
                .unwrap_or(0.0);
        }

        let walk_to_disk = |pt: Point2<f32>| -> f32 {
            let dist = dist_points_f32(pt, target.point);
            (dist - target.radius).max(0.0) / target.base_speed
        };

        let mut min_h = walk_to_disk(current_point);
        if let Some(tp) = self.town_point_for_map(current_map_id, target) {
            min_h = min_h.min(TOWN_WARP_COST + walk_to_disk(tp));
        }
        if let Some(detour) =
            self.min_exit_detour_cost(current_map_id, current_point, target, false)
        {
            min_h = min_h.min(detour);
        }
        min_h
    }

    pub(crate) fn search_and_select_path<F>(
        &self,
        endpoints: ResolvedEndpoints<'_>,
        radius: f32,
        opts: &ResolvedPathOptions<'_>,
        terminal_goals: &[TerminalGoal],
        direct_best: Option<(f32, Point2<f32>)>,
        refine: F,
    ) -> Option<Vec<PathNode>>
    where
        F: FnOnce(Vec<PathNode>) -> Vec<PathNode>,
    {
        let mut best_candidate: Option<(f32, Vec<PathNode>)> = direct_best.map(|(cost, pt)| {
            let direct_target = MapPoint {
                map: endpoints.to.map,
                point: pt,
            };
            (cost, vec![move_node(direct_target)])
        });

        if terminal_goals.is_empty() {
            return best_candidate.map(|(_, path)| path);
        }

        let starts = self.collect_search_starts(
            endpoints.from,
            endpoints.start_map_id,
            opts.base_speed,
            opts.is_town_avoided,
        );
        if starts.is_empty() {
            return best_candidate.map(|(_, path)| path);
        }

        let is_bank_endpoint =
            self.map_is_bank(endpoints.start_map_id) || self.map_is_bank(endpoints.end_map_id);
        let cost_rules = TravelCostRules {
            base_speed: opts.base_speed,
            is_bank_endpoint,
            is_town_avoided: opts.is_town_avoided,
            allowed_keys: opts.allowed_keys.as_ref(),
        };
        let avoided_map_vec = self.build_avoided_map_vec(opts.avoid_maps);
        let no_town_map_id = if endpoints.must_reenter_target_map {
            // Allow town warp inside the target instance after re-entering from another map
            None
        } else {
            Some(endpoints.start_map_id)
        };
        let heuristic_target = HeuristicTarget {
            map_id: endpoints.end_map_id,
            point: endpoints.to.point,
            radius,
            base_speed: opts.base_speed,
            is_bank_endpoint,
            can_use_town: !opts.is_town_avoided,
            no_town_map_id,
            allowed_keys: opts.allowed_keys.as_ref(),
            must_reenter_target_map: endpoints.must_reenter_target_map,
        };

        // Run one multi-source search covering walk anchors, initial town warp, and map leave
        if let Some(search) =
            self.astar_multi(&starts, &heuristic_target, &avoided_map_vec, terminal_goals)
        {
            let goal = MapPoint {
                map: endpoints.to.map,
                point: search.goal_point,
            };
            let built = build_path(
                self,
                &search.nodes,
                goal,
                cost_rules,
                search.has_initial_town_warp,
            );
            let simplified = simplify_path(self, &built, endpoints.from);
            let candidate_path = refine(simplified);
            let candidate_cost =
                path_travel_cost(self, &candidate_path, endpoints.from, cost_rules);
            if best_candidate
                .as_ref()
                .is_none_or(|(best_cost, _)| candidate_cost < *best_cost)
            {
                best_candidate = Some((candidate_cost, candidate_path));
            }
        }

        best_candidate.map(|(_, path)| path)
    }

    pub(crate) fn get_path_nodes(
        &self,
        from: MapPoint<'_>,
        to: MapPoint<'_>,
        options: Option<&PathOptions>,
    ) -> Option<Vec<PathNode>> {
        if !from.is_finite() || !to.is_finite() {
            return None;
        }

        let resolved = ResolvedPathOptions::from_options(options);
        if resolved
            .avoid_maps
            .iter()
            .any(|m| m == from.map || m == to.map)
        {
            return None;
        }

        let start_map_id = *self.map_indices.get(from.map)?;
        let end_map_id = *self.map_indices.get(to.map)?;
        if !self.is_map_reachable(start_map_id, end_map_id) {
            return None;
        }

        let has_explicit_target_instance = resolved.to_instance.is_some_and(|id| !id.is_empty());
        let must_reenter_target_map = start_map_id == end_map_id
            && has_explicit_target_instance
            && normalize_instance(resolved.from_instance, from.map)
                != normalize_instance(resolved.to_instance, to.map);

        let endpoints = ResolvedEndpoints {
            from,
            to,
            start_map_id,
            end_map_id,
            must_reenter_target_map,
        };

        if let Some(radius) = resolved.within_radius {
            return self.get_path_within(endpoints, radius, &resolved);
        }

        let mut direct_best: Option<(f32, Point2<f32>)> = None;
        if !must_reenter_target_map
            && start_map_id == end_map_id
            && self.can_walk_path(from.map, from.point.x, from.point.y, to.point.x, to.point.y)
        {
            let direct_cost = dist_points_f32(from.point, to.point) / resolved.base_speed;
            if resolved.is_town_avoided || direct_cost < TOWN_WARP_COST {
                // Direct walk is unobstructed and faster than any town warp
                return Some(vec![move_node(to)]);
            }
            direct_best = Some((direct_cost, to.point));
        }

        let end_anchors = self.find_walkable_anchors(to);
        let terminal_goals: Vec<TerminalGoal> = end_anchors
            .into_iter()
            .map(|(node, dist)| TerminalGoal {
                node,
                cost: dist / resolved.base_speed,
                point: to.point,
            })
            .collect();

        self.search_and_select_path(
            endpoints,
            0.0,
            &resolved,
            &terminal_goals,
            direct_best,
            std::convert::identity,
        )
    }
}

fn path_travel_cost(
    state: &PathfinderState,
    path: &[PathNode],
    origin: MapPoint<'_>,
    rules: TravelCostRules<'_>,
) -> f32 {
    let mut total = 0.0_f32;
    let mut cur_map = origin.map;
    let mut cur_point = origin.point;

    for node in path {
        let step_cost = match node.method {
            "move" => {
                let step_dist = dist_points_f32(cur_point, Point2::new(node.x, node.y));
                step_dist / rules.base_speed
            }
            "town" => TOWN_WARP_COST,
            "transport" => TRANSPORT_COST,
            "door" => {
                let mut cost = DOOR_COST;
                if !rules.is_bank_endpoint {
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
            "enter" => ENTER_COST,
            "leave" => LEAVE_COST,
            _ => 0.0,
        };
        total += step_cost;
        cur_map = node.map.as_str();
        cur_point = Point2::new(node.x, node.y);
    }

    total
}

fn simplify_path(
    state: &PathfinderState,
    path: &[PathNode],
    origin: MapPoint<'_>,
) -> Vec<PathNode> {
    if path.is_empty() {
        return vec![];
    }

    let mut lead_moves = 0;
    while lead_moves < path.len()
        && path[lead_moves].method == "move"
        && path[lead_moves].map == origin.map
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
            && let Some(map_data) = state.map_by_name(origin.map)
        {
            for j in (1..lead_moves).rev() {
                let to_node = &path[j];
                let to_point = Point2::new(to_node.x, to_node.y);
                if can_walk_on_map(map_data, origin.point, to_point) {
                    furthest_from_origin = j;
                    break;
                }
            }
        }

        let first = &path[furthest_from_origin];
        if furthest_from_origin + 1 < path.len()
            && first.x == origin.point.x
            && first.y == origin.point.y
            && first.map == origin.map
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
            && let Some(map_data) = state.map_by_name(&from_node.map)
        {
            let from_point = Point2::new(from_node.x, from_node.y);
            for j in (i + 2..=walk_end).rev() {
                let to_node = &path[j];
                let to_point = Point2::new(to_node.x, to_node.y);
                if can_walk_on_map(map_data, from_point, to_point) {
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

fn build_path(
    state: &PathfinderState,
    path: &[NodeIndex],
    destination: MapPoint<'_>,
    rules: TravelCostRules<'_>,
    has_initial_town_warp: bool,
) -> Vec<PathNode> {
    let graph = &state.graph;
    let mut path_nodes: Vec<PathNode> = Vec::with_capacity(path.len() + 1);
    for (i, &idx) in path.iter().enumerate() {
        let node = &graph[idx];
        if node.is_hub {
            // Skip zero-cost exit hubs so the next transition step reads its edge directly from the hub
            continue;
        }

        // Get the method from the edge leading TO this node
        let edge = if i == 0 {
            has_initial_town_warp.then_some(&Edge::Town)
        } else {
            graph
                .edges_connecting(path[i - 1], idx)
                .filter(|e| !rules.is_town_avoided || !matches!(e.weight(), Edge::Town))
                .filter(|e| match e.weight() {
                    Edge::Enter(data) => {
                        is_enter_key_allowed(data.1.as_deref(), rules.allowed_keys)
                    }
                    _ => true,
                })
                .min_by(|e1, e2| {
                    let c1 = get_edge_cost(
                        e1.weight(),
                        e1.source(),
                        e1.target(),
                        graph,
                        rules.base_speed,
                        rules.is_bank_endpoint,
                        &state.maps,
                    );
                    let c2 = get_edge_cost(
                        e2.weight(),
                        e2.source(),
                        e2.target(),
                        graph,
                        rules.base_speed,
                        rules.is_bank_endpoint,
                        &state.maps,
                    );
                    c1.total_cmp(&c2)
                })
                .map(|e| e.weight())
        };

        path_nodes.push(PathNode {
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
        });
    }

    // Add the final node
    if path_nodes.last().is_none_or(|n| {
        n.x != destination.point.x || n.y != destination.point.y || n.map != destination.map
    }) {
        path_nodes.push(move_node(destination));
    }

    path_nodes
}
