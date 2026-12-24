use rustc_hash::FxHashSet;
use spade::Point2;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::pathfinding::TerminalGoal;
use crate::pathfinding::heuristic::{QueryHeuristic, SearchRules};
use crate::state::{
    BANK_PENALTY, DOOR_COST, ENTER_COST, LEAVE_COST, NodeId, PathfinderState, PortalKind,
    TOWN_WARP_COST, TRANSPORT_COST, WalkEdge,
};

const NO_PARENT: u32 = u32::MAX;
const VIRTUAL_GOAL: u32 = u32::MAX;
const INACTIVE_MAP: u32 = u32::MAX;

const EDGE_NONE: u32 = u32::MAX;
const EDGE_WALK: u32 = u32::MAX - 1;
const EDGE_HUB: u32 = u32::MAX - 2;
const EDGE_TOWN: u32 = u32::MAX - 3;

#[derive(Clone, Copy, Debug)]
pub(super) struct SearchStart {
    pub(super) node: NodeId,
    pub(super) cost: f32,
    pub(super) is_town_warp: bool,
}

#[derive(Clone, Copy, Debug)]
pub(super) enum StepEdge {
    Start,
    Walk,
    Hub,
    Town,
    Portal {
        from_map_id: usize,
        hub_idx: u32,
        portal_idx: u32,
    },
}

pub(super) struct AstarResult {
    pub(super) steps: Vec<(NodeId, StepEdge)>,
    pub(super) goal_point: Point2<f32>,
    pub(super) has_initial_town_warp: bool,
}

#[derive(Copy, Clone, Debug)]
struct QueueState {
    f_score: f32,
    g_score: f32,
    slot: u32,
    map_id: u32,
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
            .then_with(|| self.slot.cmp(&other.slot))
    }
}

impl PartialOrd for QueueState {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[derive(Default)]
pub(crate) struct AstarScratch {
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
    pub(crate) fn clear_and_shrink(&mut self) {
        self.generation = 0;
        self.seen_generation = Vec::new();
        self.g_scores = Vec::new();
        self.came_from = Vec::new();
        self.came_from_edge = Vec::new();
        self.started_with_town = Vec::new();
        self.goal_generation = Vec::new();
        self.goal_costs = Vec::new();
        self.goal_points = Vec::new();
        self.open = BinaryHeap::new();
    }

    fn begin_search(&mut self, state_bound: usize, node_bound: usize) -> u32 {
        // Reclaim oversized buffers after large maps are removed
        let state_shrink_limit = state_bound.max(4096) * 4;
        if self.seen_generation.capacity() > state_shrink_limit {
            let target = state_bound.max(1024);
            self.seen_generation.truncate(target);
            self.seen_generation.shrink_to(target);
            self.g_scores.truncate(target);
            self.g_scores.shrink_to(target);
            self.came_from.truncate(target);
            self.came_from.shrink_to(target);
            self.came_from_edge.truncate(target);
            self.came_from_edge.shrink_to(target);
            self.started_with_town.truncate(target);
            self.started_with_town.shrink_to(target);
        }
        let goal_shrink_limit = node_bound.max(4096) * 4;
        if self.goal_generation.capacity() > goal_shrink_limit {
            let target = node_bound.max(1024);
            self.goal_generation.truncate(target);
            self.goal_generation.shrink_to(target);
            self.goal_costs.truncate(target);
            self.goal_costs.shrink_to(target);
            self.goal_points.truncate(target);
            self.goal_points.shrink_to(target);
        }

        if self.seen_generation.len() < state_bound {
            self.seen_generation.resize(state_bound, 0);
            self.g_scores.resize(state_bound, 0.0);
            self.came_from.resize(state_bound, NO_PARENT);
            self.came_from_edge.resize(state_bound, EDGE_NONE);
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

    #[inline]
    #[allow(clippy::too_many_arguments)]
    fn relax(
        &mut self,
        generation: u32,
        v_slot: usize,
        v_map_id: usize,
        v_point: Point2<f32>,
        next_g: f32,
        next_before_exit: bool,
        u_slot: u32,
        edge_tag: u32,
        heuristic: &QueryHeuristic,
    ) {
        if self.seen_generation[v_slot] != generation || next_g < self.g_scores[v_slot] {
            self.seen_generation[v_slot] = generation;
            self.g_scores[v_slot] = next_g;
            self.came_from[v_slot] = u_slot;
            self.came_from_edge[v_slot] = edge_tag;
            self.open.push(QueueState {
                f_score: next_g + heuristic.estimate(v_map_id, v_point, next_before_exit),
                g_score: next_g,
                slot: v_slot as u32,
                map_id: v_map_id as u32,
            });
        }
    }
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
fn slot_to_node_id(active_maps: &[(usize, usize)], node_bound: usize, slot: usize) -> NodeId {
    let base_slot = if slot >= node_bound {
        slot - node_bound
    } else {
        slot
    };
    let idx = active_maps.partition_point(|&(off, _)| off <= base_slot) - 1;
    let (offset, map_id) = active_maps[idx];
    NodeId::new(map_id, (base_slot - offset) as u32)
}

pub(super) fn astar_multi(
    state: &PathfinderState,
    starts: &[SearchStart],
    rules: &SearchRules<'_>,
    heuristic: &QueryHeuristic,
    avoided_map_vec: &[bool],
    terminal_goals: &[TerminalGoal],
) -> Option<AstarResult> {
    if starts.is_empty() || terminal_goals.is_empty() {
        return None;
    }

    // Assign compact scratch ranges only for maps that can participate in this query
    let map_count = state.maps.len();
    let mut map_offsets = vec![INACTIVE_MAP; map_count];
    let mut active_maps: Vec<(usize, usize)> = Vec::with_capacity(map_count);
    let mut node_bound = 0usize;
    for (map_id, map_opt) in state.maps.iter().enumerate() {
        if avoided_map_vec.get(map_id).copied().unwrap_or(false) {
            continue;
        }
        let Some(map_data) = map_opt else {
            continue;
        };
        let is_active = heuristic.is_map_reachable(map_id)
            || (rules.must_reenter_target_map && map_id == rules.target_map_id);
        if !is_active || map_data.nodes.is_empty() {
            continue;
        }
        map_offsets[map_id] = node_bound as u32;
        active_maps.push((node_bound, map_id));
        node_bound += map_data.nodes.len();
    }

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

    // Reuse this Pathfinder's scratch buffers without blocking concurrent readers
    let mut locked = state.astar_scratch.try_lock().ok();
    let mut fallback = if locked.is_none() {
        Some(AstarScratch::default())
    } else {
        None
    };
    let scratch = match locked.as_deref_mut() {
        Some(s) => s,
        None => fallback.as_mut().unwrap(),
    };

    let generation = scratch.begin_search(state_bound, node_bound);

    let mut has_valid_goal = false;
    for goal in terminal_goals {
        let map_id = goal.node.map_id as usize;
        let offset = *map_offsets.get(map_id).unwrap_or(&INACTIVE_MAP);
        if offset == INACTIVE_MAP {
            continue;
        }
        let Some(map_data) = state.map_by_id(map_id) else {
            continue;
        };
        if (goal.node.local as usize) >= map_data.nodes.len() {
            continue;
        }
        let base_slot = offset as usize + goal.node.local as usize;
        has_valid_goal = true;
        if scratch.goal_generation[base_slot] != generation
            || goal.cost < scratch.goal_costs[base_slot]
        {
            scratch.goal_generation[base_slot] = generation;
            scratch.goal_costs[base_slot] = goal.cost;
            scratch.goal_points[base_slot] = goal.point;
        }
    }
    if !has_valid_goal {
        return None;
    }

    for start in starts {
        let map_id = start.node.map_id as usize;
        let offset = *map_offsets.get(map_id).unwrap_or(&INACTIVE_MAP);
        if offset == INACTIVE_MAP {
            continue;
        }
        let Some(map_data) = state.map_by_id(map_id) else {
            continue;
        };
        let Some(start_node) = map_data.nodes.get(start.node.local as usize) else {
            continue;
        };
        let slot = start_offset + offset as usize + start.node.local as usize;
        if scratch.seen_generation[slot] != generation || start.cost < scratch.g_scores[slot] {
            scratch.seen_generation[slot] = generation;
            scratch.g_scores[slot] = start.cost;
            scratch.came_from[slot] = NO_PARENT;
            scratch.came_from_edge[slot] = EDGE_NONE;
            scratch.started_with_town[slot] = start.is_town_warp;
            let is_before_exit = rules.must_reenter_target_map;
            scratch.open.push(QueueState {
                f_score: start.cost + heuristic.estimate(map_id, start_node.point, is_before_exit),
                g_score: start.cost,
                slot: slot as u32,
                map_id: map_id as u32,
            });
        }
    }

    let mut best_goal_g = f32::INFINITY;
    let mut best_goal_slot: Option<usize> = None;

    while let Some(QueueState {
        g_score,
        slot,
        map_id: map_id_u32,
        ..
    }) = scratch.open.pop()
    {
        if slot == VIRTUAL_GOAL {
            if g_score > best_goal_g {
                continue;
            }
            let goal_slot = best_goal_slot?;
            let goal_point = scratch.goal_points[goal_slot];
            let mut steps = Vec::new();
            let mut cur_raw = goal_slot as u32;
            let mut root_slot = goal_slot;

            while cur_raw != NO_PARENT {
                let cur_slot = cur_raw as usize;
                root_slot = cur_slot;
                let node_id = slot_to_node_id(&active_maps, node_bound, cur_slot);
                let prev_raw = scratch.came_from[cur_slot];
                let edge_tag = scratch.came_from_edge[cur_slot];
                let step_edge = match edge_tag {
                    EDGE_NONE => StepEdge::Start,
                    EDGE_WALK => StepEdge::Walk,
                    EDGE_HUB => StepEdge::Hub,
                    EDGE_TOWN => StepEdge::Town,
                    portal_idx => {
                        let prev_id = slot_to_node_id(&active_maps, node_bound, prev_raw as usize);
                        let from_map_id = prev_id.map_id as usize;
                        let hub_idx = state.maps[from_map_id].as_ref().unwrap().nodes
                            [prev_id.local as usize]
                            .hub_idx;
                        StepEdge::Portal {
                            from_map_id,
                            hub_idx,
                            portal_idx,
                        }
                    }
                };
                steps.push((node_id, step_edge));
                cur_raw = prev_raw;
            }

            let has_initial_town_warp = scratch.started_with_town[root_slot];
            steps.reverse();
            return Some(AstarResult {
                steps,
                goal_point,
                has_initial_town_warp,
            });
        }

        let u_slot = slot as usize;
        if scratch.seen_generation[u_slot] == generation && g_score > scratch.g_scores[u_slot] {
            continue;
        }
        let is_before_exit = u_slot >= node_bound;
        let u_base_slot = if is_before_exit {
            u_slot - node_bound
        } else {
            u_slot
        };

        if !is_before_exit && scratch.goal_generation[u_base_slot] == generation {
            let total_cost = g_score + scratch.goal_costs[u_base_slot];
            if total_cost < best_goal_g {
                best_goal_g = total_cost;
                best_goal_slot = Some(u_base_slot);
                scratch.open.push(QueueState {
                    f_score: total_cost,
                    g_score: total_cost,
                    slot: VIRTUAL_GOAL,
                    map_id: 0,
                });
            }
        }

        let u_map_id = map_id_u32 as usize;
        let u_map_offset = map_offsets[u_map_id] as usize;
        let u_local = (u_base_slot - u_map_offset) as u32;
        let u_map = state.maps[u_map_id].as_ref().unwrap();
        let u_node = u_map.nodes[u_local as usize];

        if u_node.is_hub() {
            let hub = &u_map.hubs[u_node.hub_idx as usize];
            for (portal_idx, portal) in hub.portals.iter().enumerate() {
                if let PortalKind::Enter { key, .. } = &portal.kind
                    && !is_enter_key_allowed(key.as_deref(), rules.allowed_keys)
                {
                    continue;
                }
                let v_map_id = portal.target_map_id;
                let v_offset = *map_offsets.get(v_map_id).unwrap_or(&INACTIVE_MAP);
                if v_offset == INACTIVE_MAP || !heuristic.is_map_reachable(v_map_id) {
                    // Skip maps that are avoided or cannot reach the destination under active keys
                    continue;
                }

                let edge_cost = match &portal.kind {
                    PortalKind::Door(_) => {
                        if !rules.is_bank_endpoint && portal.has_bank_penalty {
                            DOOR_COST + BANK_PENALTY
                        } else {
                            DOOR_COST
                        }
                    }
                    PortalKind::Transport(_) => TRANSPORT_COST,
                    PortalKind::Enter { .. } => ENTER_COST,
                    PortalKind::Leave(_) => LEAVE_COST,
                };
                let next_g = g_score + edge_cost;
                let next_before_exit = is_before_exit
                    && v_map_id == rules.target_map_id
                    && !matches!(portal.kind, PortalKind::Enter { .. });
                let v_base_slot = v_offset as usize + portal.target_node as usize;
                let v_slot = if next_before_exit {
                    node_bound + v_base_slot
                } else {
                    v_base_slot
                };
                let v_point =
                    state.maps[v_map_id].as_ref().unwrap().nodes[portal.target_node as usize].point;
                scratch.relax(
                    generation,
                    v_slot,
                    v_map_id,
                    v_point,
                    next_g,
                    next_before_exit,
                    slot,
                    portal_idx as u32,
                    heuristic,
                );
            }
            continue;
        }

        let layer_offset = if is_before_exit {
            node_bound + u_map_offset
        } else {
            u_map_offset
        };

        // Expand contiguous static mesh walk edges on the same map
        for &WalkEdge { target, dist } in u_map.walk_edges_of(u_local) {
            let next_g = g_score + dist / rules.base_speed;
            let v_slot = layer_offset + target as usize;
            let v_point = u_map.nodes[target as usize].point;
            scratch.relax(
                generation,
                v_slot,
                u_map_id,
                v_point,
                next_g,
                is_before_exit,
                slot,
                EDGE_WALK,
                heuristic,
            );
        }

        // Expand cheat-path walk edges only if this map has any
        for &WalkEdge { target, dist } in u_map.cheat_edges_of(u_local) {
            let next_g = g_score + dist / rules.base_speed;
            let v_slot = layer_offset + target as usize;
            let v_point = u_map.nodes[target as usize].point;
            scratch.relax(
                generation,
                v_slot,
                u_map_id,
                v_point,
                next_g,
                is_before_exit,
                slot,
                EDGE_WALK,
                heuristic,
            );
        }

        // Expand zero-cost edges into nearby door/transporter/leave hubs
        for &hub_local in u_map.hub_targets_of(u_local) {
            let v_slot = layer_offset + hub_local as usize;
            let v_point = u_map.nodes[hub_local as usize].point;
            scratch.relax(
                generation,
                v_slot,
                u_map_id,
                v_point,
                g_score,
                is_before_exit,
                slot,
                EDGE_HUB,
                heuristic,
            );
        }

        // Expand town warp from secondary spawns (such as door arrival spawns) back to spawn 0
        if u_node.is_town_source
            && rules.can_use_town
            && !is_before_exit
            && rules.no_town_map_id != Some(u_map_id)
            && let Some(town_local) = u_map.town_spawn
        {
            let next_g = g_score + TOWN_WARP_COST;
            let v_slot = u_map_offset + town_local as usize;
            let v_point = u_map.nodes[town_local as usize].point;
            scratch.relax(
                generation, v_slot, u_map_id, v_point, next_g, false, slot, EDGE_TOWN, heuristic,
            );
        }
    }

    None
}
