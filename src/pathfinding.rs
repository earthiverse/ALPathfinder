mod funnel;
mod heuristic;
mod search;
mod simplify;

use rustc_hash::FxHashSet;
use spade::{FloatTriangulation, Point2, Triangulation};

use crate::geometry::dist_points_f32;
use crate::state::{DEFAULT_SPEED, MapPoint, NodeId, PathfinderState, PortalKind, TOWN_WARP_COST};
use crate::walkability::{can_walk_on_map, walkable_vertices_at_point};
use crate::{PathMethod, PathNode, PathOptions};

use self::funnel::find_corridor_path;
pub(crate) use self::funnel::{NavmeshScratch, find_corridor_within_path, polyline_length};
use self::heuristic::{QueryHeuristic, SearchRules};
pub(crate) use self::search::AstarScratch;
use self::search::{SearchStart, astar_multi};
pub(crate) use self::simplify::waypoints_to_move_nodes;
use self::simplify::{TravelCostRules, build_path, path_travel_cost, simplify_path};

#[derive(Clone, Copy, Debug)]
pub(crate) struct TerminalGoal {
    pub(crate) node: NodeId,
    pub(crate) cost: f32,
    pub(crate) point: Point2<f32>,
}

pub(crate) struct DirectCandidate {
    pub(crate) cost: f32,
    pub(crate) path: Vec<PathNode>,
    pub(crate) is_corridor_optimum: bool,
}

#[derive(Clone, Copy)]
pub(crate) struct ResolvedEndpoints<'a> {
    pub(crate) from: MapPoint<'a>,
    pub(crate) to: MapPoint<'a>,
    pub(crate) start_map_id: usize,
    pub(crate) end_map_id: usize,
    pub(crate) must_reenter_target_map: bool,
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

impl PathfinderState {
    pub(crate) fn find_closest_node(&self, query: MapPoint<'_>) -> Option<NodeId> {
        if !query.is_finite() {
            return None;
        }

        let target_map_id = *self.map_indices.get(query.map)?;
        let map_data = self.map_by_id(target_map_id)?;
        if map_data.nodes.is_empty() {
            return None;
        }
        let grid = &map_data.grid;
        let query_point = query.point;

        let local_vertices = walkable_vertices_at_point(grid, query_point)?;

        let try_candidate = |best: &mut Option<(u32, f32)>, local: u32, pos: Point2<f32>| {
            let dx = pos.x - query_point.x;
            let dy = pos.y - query_point.y;
            let dist_sq = dx * dx + dy * dy;
            if best.is_some_and(|(_, best_d2)| dist_sq >= best_d2) {
                return;
            }
            if can_walk_on_map(map_data, pos, query_point) {
                *best = Some((local, dist_sq));
            }
        };

        let mut best: Option<(u32, f32)> = None;
        for v_handle in local_vertices.into_iter().flatten() {
            let v = grid.vertex(v_handle);
            try_candidate(&mut best, v.data().local_node, v.position());
        }

        if let Some((best_local, best_d2)) = best {
            if best_d2 == 0.0 {
                return Some(NodeId::new(target_map_id, best_local));
            }

            for v in grid.get_vertices_in_circle(query_point, best_d2) {
                try_candidate(&mut best, v.data().local_node, v.position());
            }

            // Cheat-path endpoints live in cheat_nodes rather than the CDT
            for &local in &map_data.cheat_nodes {
                try_candidate(&mut best, local, map_data.nodes[local as usize].point);
            }

            return best.map(|(local, _)| NodeId::new(target_map_id, local));
        }

        // Fallback if none of the local vertices are directly walkable
        for (local, node) in map_data.nodes.iter().enumerate() {
            if node.is_hub() {
                continue;
            }
            try_candidate(&mut best, local as u32, node.point);
        }

        best.map(|(local, _)| NodeId::new(target_map_id, local))
    }

    pub(crate) fn find_walkable_anchors(&self, query: MapPoint<'_>) -> Vec<(NodeId, f32)> {
        if !query.is_finite() {
            return Vec::new();
        }

        let Some(&target_map_id) = self.map_indices.get(query.map) else {
            return Vec::new();
        };
        let Some(map_data) = self.map_by_id(target_map_id) else {
            return Vec::new();
        };
        if map_data.nodes.is_empty() {
            return Vec::new();
        }
        let grid = &map_data.grid;
        let query_point = query.point;

        let Some(local_vertices) = walkable_vertices_at_point(grid, query_point) else {
            return Vec::new();
        };

        let mut anchors: Vec<(NodeId, f32)> = Vec::with_capacity(4);
        let mut min_d2 = f32::INFINITY;

        let try_push =
            |anchors: &mut Vec<(NodeId, f32)>, min_d2: &mut f32, local: u32, pos: Point2<f32>| {
                let node_id = NodeId::new(target_map_id, local);
                if anchors.iter().any(|&(id, _)| id == node_id) {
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
                anchors.push((node_id, dist));
            };

        for v_handle in local_vertices.into_iter().flatten() {
            let v = grid.vertex(v_handle);
            let pos = v.position();
            let local = v.data().local_node;
            if pos == query_point && can_walk_on_map(map_data, pos, query_point) {
                return vec![(NodeId::new(target_map_id, local), 0.0)];
            }
            try_push(&mut anchors, &mut min_d2, local, pos);
        }

        if min_d2.is_finite() && min_d2 > 0.0 {
            for v in grid.get_vertices_in_circle(query_point, min_d2) {
                try_push(&mut anchors, &mut min_d2, v.data().local_node, v.position());
            }
        }

        // Include walkable cheat-path endpoints on this map since they are not stored in the CDT
        for &local in &map_data.cheat_nodes {
            try_push(
                &mut anchors,
                &mut min_d2,
                local,
                map_data.nodes[local as usize].point,
            );
        }

        if anchors.is_empty()
            && let Some(node_id) = self.find_closest_node(query)
        {
            let pos = map_data.nodes[node_id.local as usize].point;
            let dist = dist_points_f32(pos, query_point);
            anchors.push((node_id, dist));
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
                    node: NodeId::new(start_map_id, town_spawn),
                    cost: TOWN_WARP_COST,
                    is_town_warp: true,
                });
            }

            let leave_hub = map_data
                .outgoing_links
                .iter()
                .find_map(|link| matches!(link.kind, PortalKind::Leave(_)).then_some(link.hub_idx));
            if let Some(hub_idx) = leave_hub {
                // Seed leave directly from the start map so leaving never pays a walk to spawn 0
                let hub_node = map_data.hubs[hub_idx as usize].node;
                starts.push(SearchStart {
                    node: NodeId::new(start_map_id, hub_node),
                    cost: 0.0,
                    is_town_warp: false,
                });
            }
        }

        starts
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
        direct_candidate: Option<DirectCandidate>,
        refine: F,
    ) -> Option<Vec<PathNode>>
    where
        F: FnOnce(Vec<PathNode>) -> Vec<PathNode>,
    {
        let is_corridor_optimum = direct_candidate
            .as_ref()
            .is_some_and(|c| c.is_corridor_optimum);
        let mut best_candidate: Option<(f32, Vec<PathNode>)> =
            direct_candidate.map(|c| (c.cost, c.path));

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

        if is_corridor_optimum
            && !endpoints.must_reenter_target_map
            && endpoints.start_map_id == endpoints.end_map_id
            && self
                .map_by_id(endpoints.start_map_id)
                .is_some_and(|m| m.cheat_segments.is_empty())
            && let Some((best_cost, _)) = best_candidate.as_ref()
            && *best_cost
                <= heuristic.estimate_non_direct(endpoints.start_map_id, endpoints.from.point)
        {
            // No town warp, portal, or cheat path can beat the navmesh corridor walk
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
        if let Some(search) = astar_multi(
            self,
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
            let simplified = simplify_path(self, &built, endpoints.from, is_corridor_optimum);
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

        let mut direct_candidate: Option<DirectCandidate> = None;
        if !must_reenter_target_map && start_map_id == end_map_id {
            if self.can_walk_path(from.map, from.point.x, from.point.y, to.point.x, to.point.y) {
                let direct_cost = dist_points_f32(from.point, to.point) / resolved.base_speed;
                if resolved.is_town_avoided || direct_cost < TOWN_WARP_COST {
                    // Direct walk is unobstructed and faster than any town warp
                    return Some(vec![move_node(to)]);
                }
                direct_candidate = Some(DirectCandidate {
                    cost: direct_cost,
                    path: vec![move_node(to)],
                    is_corridor_optimum: true,
                });
            } else if let Some(map_data) = self.map_by_id(start_map_id)
                && let Some(waypoints) = find_corridor_path(self, map_data, from.point, to.point)
            {
                let corridor_cost = polyline_length(from.point, &waypoints) / resolved.base_speed;
                let nodes = waypoints_to_move_nodes(to.map, from.point, &waypoints);
                if map_data.cheat_segments.is_empty()
                    && map_data.exits.is_empty()
                    && (resolved.is_town_avoided
                        || map_data.town_spawn.is_none()
                        || corridor_cost <= TOWN_WARP_COST)
                {
                    return Some(nodes);
                }
                direct_candidate = Some(DirectCandidate {
                    cost: corridor_cost,
                    path: nodes,
                    is_corridor_optimum: true,
                });
            }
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
            direct_candidate,
            std::convert::identity,
        )
    }
}
