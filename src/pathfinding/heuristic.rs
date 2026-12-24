use rustc_hash::FxHashSet;
use spade::Point2;
use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::ops::Range;

use crate::geometry::dist_points_f32;
use crate::pathfinding::ResolvedEndpoints;
use crate::state::{BANK_PENALTY, ExitReach, KeyGate, PathfinderState, TOWN_WARP_COST};

#[derive(Clone, Copy)]
pub(super) struct SearchRules<'a> {
    pub(super) target_map_id: usize,
    pub(super) base_speed: f32,
    pub(super) is_bank_endpoint: bool,
    pub(super) can_use_town: bool,
    pub(super) no_town_map_id: Option<usize>,
    pub(super) allowed_keys: Option<&'a FxHashSet<&'a str>>,
    pub(super) must_reenter_target_map: bool,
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

pub(super) struct QueryHeuristic {
    target_map_id: usize,
    target_point: Point2<f32>,
    target_radius: f32,
    inv_speed: f32,
    start_town_bound: f32,
    maps: Vec<MapHeuristic>,
    active_exits: Vec<ActiveExit>,
    pre_exit_exits: Vec<ActiveExit>,
}

impl QueryHeuristic {
    pub(super) fn build(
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
            for &local in &map_data.spawn_nodes {
                spawn_points.push(map_data.nodes[local as usize].point);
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

        let start_town_bound = if can_use_town
            && !endpoints.must_reenter_target_map
            && endpoints.start_map_id < map_count
            && spawn_counts[endpoints.start_map_id] > 0
            && state
                .map_by_id(endpoints.start_map_id)
                .is_some_and(|m| m.town_spawn.is_some())
        {
            let d0 = spawn_dist[spawn_offsets[endpoints.start_map_id]];
            if d0.is_finite() {
                TOWN_WARP_COST + d0
            } else {
                f32::INFINITY
            }
        } else {
            f32::INFINITY
        };

        Self {
            target_map_id,
            target_point,
            target_radius: radius,
            inv_speed,
            start_town_bound,
            maps,
            active_exits,
            pre_exit_exits,
        }
    }

    #[inline]
    pub(super) fn is_map_reachable(&self, map_id: usize) -> bool {
        self.maps.get(map_id).is_some_and(|m| m.is_reachable)
    }

    #[inline]
    pub(super) fn is_start_reachable(&self, endpoints: ResolvedEndpoints<'_>) -> bool {
        if endpoints.must_reenter_target_map {
            !self.pre_exit_exits.is_empty()
        } else {
            self.is_map_reachable(endpoints.start_map_id)
        }
    }

    #[inline]
    pub(super) fn estimate_non_direct(&self, map_id: usize, point: Point2<f32>) -> f32 {
        let Some(map_h) = self.maps.get(map_id) else {
            return self.start_town_bound;
        };
        let mut best = map_h.town_bound.min(self.start_town_bound);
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
        best
    }

    #[inline]
    pub(super) fn estimate(&self, map_id: usize, point: Point2<f32>, is_before_exit: bool) -> f32 {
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
