use petgraph::stable_graph::{EdgeIndex, NodeIndex, StableGraph};
use petgraph::visit::{EdgeRef, NodeIndexable};
use rustc_hash::FxHashSet;
use spade::handles::FixedVertexHandle;
use spade::{FloatTriangulation, Point2, PositionInTriangulation, Triangulation};
use std::cell::RefCell;
use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::ops::Range;

use crate::geometry::dist_points_f32;
use crate::state::{
    BANK_PENALTY, DEFAULT_SPEED, DOOR_COST, ENTER_COST, Edge, ExitReach, KeyGate, LEAVE_COST,
    MapData, MapPoint, Node, PathfinderState, TOWN_WARP_COST, TRANSPORT_COST,
};
use crate::walkability::{can_walk_on_map, is_walkable_face_handle, is_walkable_vertex_handle};
use crate::{PathMethod, PathNode, PathOptions};

const NO_PARENT: u32 = u32::MAX;
const NO_EDGE: u32 = u32::MAX;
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
    steps: Vec<(NodeIndex, Option<EdgeIndex>)>,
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
    came_from_edge: Vec<u32>,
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
            self.came_from_edge.resize(state_bound, NO_EDGE);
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
struct ActiveExit {
    reach: ExitReach,
    after_exit_cost: f32,
}

#[derive(Clone)]
struct MapHeuristic {
    is_reachable: bool,
    town_bound: f32,
    min_exit_base: f32,
    exits: Range<usize>,
}

impl Default for MapHeuristic {
    fn default() -> Self {
        Self {
            is_reachable: false,
            town_bound: f32::INFINITY,
            min_exit_base: f32::INFINITY,
            exits: 0..0,
        }
    }
}

#[derive(Copy, Clone)]
struct SpawnQueueEntry {
    cost: f32,
    slot: usize,
}

impl PartialEq for SpawnQueueEntry {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}

impl Eq for SpawnQueueEntry {}

impl Ord for SpawnQueueEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .cost
            .total_cmp(&self.cost)
            .then_with(|| self.slot.cmp(&other.slot))
    }
}

impl PartialOrd for SpawnQueueEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

struct QueryHeuristic {
    target_map_id: usize,
    target_point: Point2<f32>,
    target_radius: f32,
    inv_speed: f32,
    maps: Vec<MapHeuristic>,
    active_exits: Vec<ActiveExit>,
    pre_exit_exits: Vec<ActiveExit>,
}

impl QueryHeuristic {
    fn build(
        state: &PathfinderState,
        endpoints: ResolvedEndpoints<'_>,
        radius: f32,
        rules: &SearchRules<'_>,
        avoided_map_vec: &[bool],
    ) -> Self {
        let map_count = state.maps.len();
        let inv_speed = 1.0 / rules.base_speed;
        let target_map_id = endpoints.end_map_id;
        let target_point = endpoints.to.point;
        let is_bank_endpoint = rules.is_bank_endpoint;
        let can_use_town = rules.can_use_town;
        let no_town_map_id = rules.no_town_map_id;
        let allowed_keys = rules.allowed_keys;

        // Lay out all loaded maps' spawns in flat arrays for a fast reverse Dijkstra pass
        let mut spawn_offsets = vec![0usize; map_count];
        let mut spawn_counts = vec![0usize; map_count];
        let mut spawn_points: Vec<Point2<f32>> = Vec::new();
        let mut spawn_map_ids: Vec<usize> = Vec::new();

        for (map_id, map_opt) in state.maps.iter().enumerate() {
            spawn_offsets[map_id] = spawn_points.len();
            if avoided_map_vec.get(map_id).copied().unwrap_or(false) {
                continue;
            }
            let Some(map_data) = map_opt else {
                continue;
            };
            spawn_counts[map_id] = map_data.spawn_nodes.len();
            for &node_idx in &map_data.spawn_nodes {
                spawn_points.push(state.graph[node_idx].point);
                spawn_map_ids.push(map_id);
            }
        }

        let total_spawns = spawn_points.len();
        let mut incoming: Vec<Vec<(usize, usize)>> = vec![Vec::new(); total_spawns];
        for (from_map_id, map_opt) in state.maps.iter().enumerate() {
            if avoided_map_vec.get(from_map_id).copied().unwrap_or(false) {
                continue;
            }
            let Some(map_data) = map_opt else {
                continue;
            };
            for (exit_idx, exit) in map_data.exits.iter().enumerate() {
                if exit.target_map_id >= map_count
                    || avoided_map_vec
                        .get(exit.target_map_id)
                        .copied()
                        .unwrap_or(false)
                    || exit.target_spawn >= spawn_counts[exit.target_map_id]
                    || !exit.key_gate.is_allowed(allowed_keys)
                {
                    continue;
                }
                let dest_slot = spawn_offsets[exit.target_map_id] + exit.target_spawn;
                incoming[dest_slot].push((from_map_id, exit_idx));
            }
        }

        // Seed reverse Dijkstra from every spawn on the target map using Euclidean walk lower bounds
        let mut spawn_dist = vec![f32::INFINITY; total_spawns];
        let mut heap: BinaryHeap<SpawnQueueEntry> = BinaryHeap::new();

        let walk_to_disk = |pt: Point2<f32>| -> f32 {
            (dist_points_f32(pt, target_point) - radius).max(0.0) * inv_speed
        };

        if target_map_id < map_count
            && !avoided_map_vec.get(target_map_id).copied().unwrap_or(false)
        {
            let start_slot = spawn_offsets[target_map_id];
            let count = spawn_counts[target_map_id];
            for slot in start_slot..start_slot + count {
                let cost = walk_to_disk(spawn_points[slot]);
                spawn_dist[slot] = cost;
                heap.push(SpawnQueueEntry { cost, slot });
            }
        }

        while let Some(SpawnQueueEntry { cost: d_to, slot }) = heap.pop() {
            if d_to > spawn_dist[slot] {
                continue;
            }
            let to_map_id = spawn_map_ids[slot];
            let to_point = spawn_points[slot];
            let to_local_spawn = slot - spawn_offsets[to_map_id];

            // Relax other spawns on the same map via direct Euclidean walk or town warp to spawn 0
            let can_town_to_slot = to_local_spawn == 0
                && can_use_town
                && no_town_map_id != Some(to_map_id)
                && state
                    .map_by_id(to_map_id)
                    .is_some_and(|m| m.town_spawn.is_some());
            let map_start = spawn_offsets[to_map_id];
            let map_end = map_start + spawn_counts[to_map_id];
            for from_slot in map_start..map_end {
                if from_slot == slot {
                    continue;
                }
                let walk = dist_points_f32(spawn_points[from_slot], to_point) * inv_speed;
                let step = if can_town_to_slot {
                    walk.min(TOWN_WARP_COST)
                } else {
                    walk
                };
                let next = d_to + step;
                if next < spawn_dist[from_slot] {
                    spawn_dist[from_slot] = next;
                    heap.push(SpawnQueueEntry {
                        cost: next,
                        slot: from_slot,
                    });
                }
            }

            // Relax spawns on maps that have an allowed exit landing on this spawn
            for &(from_map_id, exit_idx) in &incoming[slot] {
                let Some(from_map) = state.map_by_id(from_map_id) else {
                    continue;
                };
                let exit = &from_map.exits[exit_idx];
                let penalty = if !is_bank_endpoint && exit.has_bank_penalty {
                    BANK_PENALTY
                } else {
                    0.0
                };
                let after_exit = exit.cost + penalty + d_to;
                let from_start = spawn_offsets[from_map_id];
                let from_end = from_start + spawn_counts[from_map_id];
                for from_slot in from_start..from_end {
                    let reach_walk =
                        exit.reach.min_walk_distance(spawn_points[from_slot]) * inv_speed;
                    let next = after_exit + reach_walk;
                    if next < spawn_dist[from_slot] {
                        spawn_dist[from_slot] = next;
                        heap.push(SpawnQueueEntry {
                            cost: next,
                            slot: from_slot,
                        });
                    }
                }
            }
        }

        // Precompute per-map sorted active exits, town warp bounds, and reachability flags
        let mut maps = vec![MapHeuristic::default(); map_count];
        let mut active_exits: Vec<ActiveExit> = Vec::new();

        for (map_id, map_opt) in state.maps.iter().enumerate() {
            if avoided_map_vec.get(map_id).copied().unwrap_or(false) {
                continue;
            }
            let Some(map_data) = map_opt else {
                continue;
            };
            let exits_start = active_exits.len();
            for exit in &map_data.exits {
                if exit.target_map_id >= map_count
                    || avoided_map_vec
                        .get(exit.target_map_id)
                        .copied()
                        .unwrap_or(false)
                    || exit.target_spawn >= spawn_counts[exit.target_map_id]
                    || !exit.key_gate.is_allowed(allowed_keys)
                {
                    continue;
                }
                let dest_slot = spawn_offsets[exit.target_map_id] + exit.target_spawn;
                let rem = spawn_dist[dest_slot];
                if rem.is_infinite() {
                    continue;
                }
                let penalty = if !is_bank_endpoint && exit.has_bank_penalty {
                    BANK_PENALTY
                } else {
                    0.0
                };
                active_exits.push(ActiveExit {
                    reach: exit.reach,
                    after_exit_cost: exit.cost + penalty + rem,
                });
            }
            let exits_end = active_exits.len();
            active_exits[exits_start..exits_end]
                .sort_unstable_by(|a, b| a.after_exit_cost.total_cmp(&b.after_exit_cost));

            let min_exit_base = if exits_start < exits_end {
                active_exits[exits_start].after_exit_cost
            } else {
                f32::INFINITY
            };
            let town_bound = if can_use_town
                && no_town_map_id != Some(map_id)
                && map_data.town_spawn.is_some()
                && spawn_counts[map_id] > 0
            {
                let d0 = spawn_dist[spawn_offsets[map_id]];
                if d0.is_finite() {
                    TOWN_WARP_COST + d0
                } else {
                    f32::INFINITY
                }
            } else {
                f32::INFINITY
            };
            let is_reachable = map_id == target_map_id || min_exit_base.is_finite();

            maps[map_id] = MapHeuristic {
                is_reachable,
                town_bound,
                min_exit_base,
                exits: exits_start..exits_end,
            };
        }

        // Compute pre-exit lower bounds when start and goal sit in distinct instances of the same map
        let mut pre_exit_exits: Vec<ActiveExit> = Vec::new();
        if endpoints.must_reenter_target_map
            && target_map_id < map_count
            && let Some(target_map) = state.map_by_id(target_map_id)
        {
            let count = spawn_counts[target_map_id];
            let base = spawn_offsets[target_map_id];
            let mut pre_spawn_dist = vec![f32::INFINITY; count];
            let mut pre_heap: BinaryHeap<SpawnQueueEntry> = BinaryHeap::new();
            let mut plain_same_map_exits: Vec<usize> = Vec::new();

            for (exit_idx, exit) in target_map.exits.iter().enumerate() {
                if exit.target_map_id >= map_count
                    || avoided_map_vec
                        .get(exit.target_map_id)
                        .copied()
                        .unwrap_or(false)
                    || exit.target_spawn >= spawn_counts[exit.target_map_id]
                    || !exit.key_gate.is_allowed(allowed_keys)
                {
                    continue;
                }
                if exit.target_map_id == target_map_id && matches!(exit.key_gate, KeyGate::Unlocked)
                {
                    plain_same_map_exits.push(exit_idx);
                    continue;
                }
                let dest_slot = spawn_offsets[exit.target_map_id] + exit.target_spawn;
                let rem = spawn_dist[dest_slot];
                if rem.is_infinite() {
                    continue;
                }
                let penalty = if !is_bank_endpoint && exit.has_bank_penalty {
                    BANK_PENALTY
                } else {
                    0.0
                };
                let after_exit = exit.cost + penalty + rem;
                pre_exit_exits.push(ActiveExit {
                    reach: exit.reach,
                    after_exit_cost: after_exit,
                });
                for local_s in 0..count {
                    let next = after_exit
                        + exit.reach.min_walk_distance(spawn_points[base + local_s]) * inv_speed;
                    if next < pre_spawn_dist[local_s] {
                        pre_spawn_dist[local_s] = next;
                        pre_heap.push(SpawnQueueEntry {
                            cost: next,
                            slot: local_s,
                        });
                    }
                }
            }

            // Allow plain same-map portals and walking inside the starting instance to reach an exit
            if !plain_same_map_exits.is_empty() {
                while let Some(SpawnQueueEntry { cost: d_to, slot }) = pre_heap.pop() {
                    if d_to > pre_spawn_dist[slot] {
                        continue;
                    }
                    for other_s in 0..count {
                        if other_s == slot {
                            continue;
                        }
                        let next = d_to
                            + dist_points_f32(
                                spawn_points[base + other_s],
                                spawn_points[base + slot],
                            ) * inv_speed;
                        if next < pre_spawn_dist[other_s] {
                            pre_spawn_dist[other_s] = next;
                            pre_heap.push(SpawnQueueEntry {
                                cost: next,
                                slot: other_s,
                            });
                        }
                    }
                    for &exit_idx in &plain_same_map_exits {
                        let exit = &target_map.exits[exit_idx];
                        if exit.target_spawn != slot {
                            continue;
                        }
                        let after_exit = exit.cost + d_to;
                        for other_s in 0..count {
                            let next = after_exit
                                + exit.reach.min_walk_distance(spawn_points[base + other_s])
                                    * inv_speed;
                            if next < pre_spawn_dist[other_s] {
                                pre_spawn_dist[other_s] = next;
                                pre_heap.push(SpawnQueueEntry {
                                    cost: next,
                                    slot: other_s,
                                });
                            }
                        }
                    }
                }

                for &exit_idx in &plain_same_map_exits {
                    let exit = &target_map.exits[exit_idx];
                    let rem = pre_spawn_dist[exit.target_spawn];
                    if rem.is_finite() {
                        pre_exit_exits.push(ActiveExit {
                            reach: exit.reach,
                            after_exit_cost: exit.cost + rem,
                        });
                    }
                }
            }

            pre_exit_exits.sort_unstable_by(|a, b| a.after_exit_cost.total_cmp(&b.after_exit_cost));
        }

        Self {
            target_map_id,
            target_point,
            target_radius: radius,
            inv_speed,
            maps,
            active_exits,
            pre_exit_exits,
        }
    }

    #[inline]
    fn is_map_reachable(&self, map_id: usize) -> bool {
        self.maps.get(map_id).is_some_and(|m| m.is_reachable)
    }

    #[inline]
    fn is_start_reachable(&self, endpoints: ResolvedEndpoints<'_>) -> bool {
        if endpoints.must_reenter_target_map {
            !self.pre_exit_exits.is_empty()
        } else {
            self.is_map_reachable(endpoints.start_map_id)
        }
    }

    #[inline]
    fn estimate(&self, map_id: usize, point: Point2<f32>, is_before_exit: bool) -> f32 {
        if is_before_exit {
            let mut best = f32::INFINITY;
            for exit in &self.pre_exit_exits {
                if exit.after_exit_cost >= best {
                    break;
                }
                let h = exit.reach.min_walk_distance(point) * self.inv_speed + exit.after_exit_cost;
                if h < best {
                    best = h;
                }
            }
            return if best.is_finite() { best } else { 0.0 };
        }

        let Some(map_h) = self.maps.get(map_id) else {
            return 0.0;
        };
        let mut best = map_h.town_bound;
        if map_id == self.target_map_id {
            let direct = (dist_points_f32(point, self.target_point) - self.target_radius).max(0.0)
                * self.inv_speed;
            if direct < best {
                best = direct;
            }
        }
        if best > map_h.min_exit_base {
            for exit in &self.active_exits[map_h.exits.clone()] {
                if exit.after_exit_cost >= best {
                    break;
                }
                let h = exit.reach.min_walk_distance(point) * self.inv_speed + exit.after_exit_cost;
                if h < best {
                    best = h;
                }
            }
        }
        if best.is_finite() { best } else { 0.0 }
    }
}

#[derive(Clone, Copy)]
struct SearchRules<'a> {
    target_map_id: usize,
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
struct TravelCostRules {
    base_speed: f32,
    is_bank_endpoint: bool,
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
        method: PathMethod::Move,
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
        rules: &SearchRules<'_>,
        heuristic: &QueryHeuristic,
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
        let state_bound = if rules.must_reenter_target_map {
            node_bound * 2
        } else {
            node_bound
        };
        let start_offset = if rules.must_reenter_target_map {
            node_bound
        } else {
            0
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
                    scratch.came_from_edge[slot] = NO_EDGE;
                    scratch.started_with_town[slot] = start.is_town_warp;
                    let is_before_exit = rules.must_reenter_target_map;
                    let start_node = &graph[start.node];
                    scratch.open.push(QueueState {
                        f_score: start.cost
                            + heuristic.estimate(
                                start_node.map_id,
                                start_node.point,
                                is_before_exit,
                            ),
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
                    let mut steps = Vec::new();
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
                        let edge_raw = scratch.came_from_edge[cur_slot];
                        let edge_idx =
                            (edge_raw != NO_EDGE).then(|| EdgeIndex::new(edge_raw as usize));
                        steps.push((NodeIndex::new(node_idx), edge_idx));
                        cur_raw = scratch.came_from[cur_slot];
                    }
                    let has_initial_town_warp = scratch.started_with_town[root_slot];
                    steps.reverse();
                    return Some(AstarResult {
                        steps,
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
                        && (!rules.can_use_town
                            || is_before_exit
                            || rules.no_town_map_id == Some(graph[u].map_id))
                    {
                        continue;
                    }
                    if let Edge::Enter(data) = edge.weight()
                        && !is_enter_key_allowed(data.1.as_deref(), rules.allowed_keys)
                    {
                        continue;
                    }
                    let v = edge.target();
                    let v_node = &graph[v];
                    let v_map_id = v_node.map_id;
                    if avoided_map_vec.get(v_map_id).copied().unwrap_or(false) {
                        continue;
                    }
                    if !heuristic.is_map_reachable(v_map_id) {
                        // Skip maps that have no valid route to the destination under active keys/avoidMaps
                        continue;
                    }

                    let edge_cost = get_edge_cost(
                        edge.weight(),
                        edge.source(),
                        edge.target(),
                        graph,
                        rules.base_speed,
                        rules.is_bank_endpoint,
                        &self.maps,
                    );
                    let next_g = g_score + edge_cost;
                    let next_before_exit = is_before_exit
                        && v_map_id == rules.target_map_id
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
                        scratch.came_from_edge[v_slot] = edge.id().index() as u32;
                        scratch.open.push(QueueState {
                            f_score: next_g
                                + heuristic.estimate(v_map_id, v_node.point, next_before_exit),
                            g_score: next_g,
                            node_raw: v_slot as u32,
                        });
                    }
                }
            }

            None
        })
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

        let is_bank_endpoint =
            self.map_is_bank(endpoints.start_map_id) || self.map_is_bank(endpoints.end_map_id);
        let avoided_map_vec = self.build_avoided_map_vec(opts.avoid_maps);
        let no_town_map_id = if endpoints.must_reenter_target_map {
            // Allow town warp inside the target instance after re-entering from another map
            None
        } else {
            Some(endpoints.start_map_id)
        };
        let search_rules = SearchRules {
            target_map_id: endpoints.end_map_id,
            base_speed: opts.base_speed,
            is_bank_endpoint,
            can_use_town: !opts.is_town_avoided,
            no_town_map_id,
            allowed_keys: opts.allowed_keys.as_ref(),
            must_reenter_target_map: endpoints.must_reenter_target_map,
        };
        let heuristic =
            QueryHeuristic::build(self, endpoints, radius, &search_rules, &avoided_map_vec);
        if !heuristic.is_start_reachable(endpoints) {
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

        let cost_rules = TravelCostRules {
            base_speed: opts.base_speed,
            is_bank_endpoint,
        };

        // Run one multi-source search covering walk anchors, initial town warp, and map leave
        if let Some(search) = self.astar_multi(
            &starts,
            &search_rules,
            &heuristic,
            &avoided_map_vec,
            terminal_goals,
        ) {
            let goal = MapPoint {
                map: endpoints.to.map,
                point: search.goal_point,
            };
            let built = build_path(self, &search.steps, goal, search.has_initial_town_warp);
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
    rules: TravelCostRules,
) -> f32 {
    let mut total = 0.0_f32;
    let mut cur_map = origin.map;
    let mut cur_point = origin.point;

    for node in path {
        let step_cost = match node.method {
            PathMethod::Move => {
                let step_dist = dist_points_f32(cur_point, Point2::new(node.x, node.y));
                step_dist / rules.base_speed
            }
            PathMethod::Town => TOWN_WARP_COST,
            PathMethod::Transport => TRANSPORT_COST,
            PathMethod::Door => {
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
            PathMethod::Enter => ENTER_COST,
            PathMethod::Leave => LEAVE_COST,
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
        && path[lead_moves].method == PathMethod::Move
        && path[lead_moves].map == origin.map
    {
        lead_moves += 1;
    }

    let start_index = if lead_moves == 0 {
        0
    } else if path
        .get(lead_moves)
        .is_some_and(|n| matches!(n.method, PathMethod::Town | PathMethod::Leave))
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
            && path[walk_end + 1].method == PathMethod::Move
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

        let next_node = path[furthest].clone();
        simplified.push(next_node);
        i = furthest;
    }

    simplified
}

fn build_path(
    state: &PathfinderState,
    steps: &[(NodeIndex, Option<EdgeIndex>)],
    destination: MapPoint<'_>,
    has_initial_town_warp: bool,
) -> Vec<PathNode> {
    let graph = &state.graph;
    let mut path_nodes: Vec<PathNode> = Vec::with_capacity(steps.len() + 1);
    for (i, &(idx, edge_idx)) in steps.iter().enumerate() {
        let node = &graph[idx];
        if node.is_hub {
            // Skip zero-cost exit hubs so the next transition step reads its edge directly from the hub
            continue;
        }

        // Read the exact edge recorded during A* rather than re-scanning parallel edges
        let edge = if i == 0 && has_initial_town_warp {
            Some(&Edge::Town)
        } else {
            edge_idx.and_then(|e| graph.edge_weight(e))
        };

        path_nodes.push(PathNode {
            map: state
                .map_by_id(node.map_id)
                .map(|m| m.name.clone())
                .unwrap_or_default(),
            x: node.point.x,
            y: node.point.y,
            method: match edge {
                Some(Edge::Town) => PathMethod::Town,
                Some(Edge::Door(_)) => PathMethod::Door,
                Some(Edge::Transport(_)) => PathMethod::Transport,
                Some(Edge::Enter(_)) => PathMethod::Enter,
                Some(Edge::Leave(_)) => PathMethod::Leave,
                _ => PathMethod::Move,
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
