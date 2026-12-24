use petgraph::stable_graph::{EdgeIndex, NodeIndex, StableGraph};
use petgraph::visit::{EdgeRef, NodeIndexable};
use rustc_hash::FxHashSet;
use spade::Point2;
use std::cell::RefCell;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::pathfinding::TerminalGoal;
use crate::pathfinding::heuristic::{QueryHeuristic, SearchRules};
use crate::state::{
    BANK_PENALTY, DOOR_COST, ENTER_COST, Edge, LEAVE_COST, MapData, Node, PathfinderState,
    TOWN_WARP_COST, TRANSPORT_COST,
};

const NO_PARENT: u32 = u32::MAX;
const NO_EDGE: u32 = u32::MAX;
const VIRTUAL_GOAL: u32 = u32::MAX;

#[derive(Clone, Copy, Debug)]
pub(super) struct SearchStart {
    pub(super) node: NodeIndex,
    pub(super) cost: f32,
    pub(super) is_town_warp: bool,
}

pub(super) struct AstarResult {
    pub(super) steps: Vec<(NodeIndex, Option<EdgeIndex>)>,
    pub(super) goal_point: Point2<f32>,
    pub(super) has_initial_town_warp: bool,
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
fn get_edge_cost(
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

    let graph = &state.graph;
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
            if scratch.goal_generation[idx] != generation || goal.cost < scratch.goal_costs[idx] {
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
            if scratch.seen_generation[slot] != generation || start.cost < scratch.g_scores[slot] {
                scratch.seen_generation[slot] = generation;
                scratch.g_scores[slot] = start.cost;
                scratch.came_from[slot] = NO_PARENT;
                scratch.came_from_edge[slot] = NO_EDGE;
                scratch.started_with_town[slot] = start.is_town_warp;
                let is_before_exit = rules.must_reenter_target_map;
                let start_node = &graph[start.node];
                scratch.open.push(QueueState {
                    f_score: start.cost
                        + heuristic.estimate(start_node.map_id, start_node.point, is_before_exit),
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
                    let edge_idx = (edge_raw != NO_EDGE).then(|| EdgeIndex::new(edge_raw as usize));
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
            if scratch.seen_generation[u_slot] == generation && g_score > scratch.g_scores[u_slot] {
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
                    &state.maps,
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
