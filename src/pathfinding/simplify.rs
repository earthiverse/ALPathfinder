use spade::Point2;

use crate::geometry::dist_points_f32;
use crate::pathfinding::funnel::{find_corridor_path, polyline_length};
use crate::pathfinding::move_node;
use crate::pathfinding::search::StepEdge;
use crate::state::{
    BANK_PENALTY, DOOR_COST, ENTER_COST, LEAVE_COST, MapPoint, NodeId, PathfinderState, PortalKind,
    TOWN_WARP_COST, TRANSPORT_COST,
};
use crate::walkability::{can_walk_on_map, is_cheat_segment_on_map};
use crate::{PathMethod, PathNode};

pub(crate) fn waypoints_to_move_nodes(
    map_name: &str,
    origin: Point2<f32>,
    waypoints: &[Point2<f32>],
) -> Vec<PathNode> {
    let slice = if waypoints.len() > 1 && waypoints[0] == origin {
        &waypoints[1..]
    } else {
        waypoints
    };
    slice
        .iter()
        .map(|&pt| {
            move_node(MapPoint {
                map: map_name,
                point: pt,
            })
        })
        .collect()
}

#[derive(Clone, Copy)]
pub(super) struct TravelCostRules {
    pub(super) base_speed: f32,
    pub(super) is_bank_endpoint: bool,
}

pub(super) fn path_travel_cost(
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

pub(super) fn simplify_path(
    state: &PathfinderState,
    path: &[PathNode],
    origin: MapPoint<'_>,
    has_same_map_corridor: bool,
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

    if has_same_map_corridor
        && simplified
            .iter()
            .all(|n| n.method == PathMethod::Move && n.map == origin.map)
    {
        // Caller already evaluated the full same-map navmesh corridor for this endpoint pair
        return simplified;
    }

    funnel_smooth_moves(state, simplified, origin)
}

fn funnel_smooth_moves(
    state: &PathfinderState,
    path: Vec<PathNode>,
    origin: MapPoint<'_>,
) -> Vec<PathNode> {
    if path.len() < 2 {
        return path;
    }

    let mut result: Vec<PathNode> = Vec::with_capacity(path.len());
    let mut cur_map = origin.map.to_string();
    let mut cur_point = origin.point;
    let mut i = 0usize;

    while i < path.len() {
        if path[i].method != PathMethod::Move || path[i].map != cur_map {
            let node = path[i].clone();
            cur_map = node.map.clone();
            cur_point = Point2::new(node.x, node.y);
            result.push(node);
            i += 1;
            continue;
        }

        // Collect a contiguous same-map walking stretch, stopping before any cheat segment
        let map_data = state.map_by_name(&cur_map);
        let stretch_start_idx = i;
        let mut stretch_end_idx = i;
        let mut prev_pt = cur_point;
        let mut has_cheat_edge = false;

        while stretch_end_idx < path.len()
            && path[stretch_end_idx].method == PathMethod::Move
            && path[stretch_end_idx].map == cur_map
        {
            let next_pt = Point2::new(path[stretch_end_idx].x, path[stretch_end_idx].y);
            if map_data.is_some_and(|m| is_cheat_segment_on_map(m, prev_pt, next_pt)) {
                has_cheat_edge = true;
                break;
            }
            prev_pt = next_pt;
            stretch_end_idx += 1;
        }

        let move_count = stretch_end_idx - stretch_start_idx;
        if move_count >= 2
            && let Some(map_data) = map_data
        {
            let target_pt = Point2::new(path[stretch_end_idx - 1].x, path[stretch_end_idx - 1].y);
            let mut old_len = 0.0_f32;
            let mut p = cur_point;
            for node in &path[stretch_start_idx..stretch_end_idx] {
                let q = Point2::new(node.x, node.y);
                old_len += dist_points_f32(p, q);
                p = q;
            }

            if let Some(waypoints) = find_corridor_path(state, map_data, cur_point, target_pt) {
                let new_len = polyline_length(cur_point, &waypoints);
                let new_nodes = waypoints_to_move_nodes(&cur_map, cur_point, &waypoints);
                if new_len + 1e-4 < old_len
                    || (new_len <= old_len + 1e-4 && new_nodes.len() < move_count)
                {
                    result.extend(new_nodes);
                    cur_point = target_pt;
                    i = stretch_end_idx;
                    if has_cheat_edge {
                        let cheat_node = path[i].clone();
                        cur_point = Point2::new(cheat_node.x, cheat_node.y);
                        result.push(cheat_node);
                        i += 1;
                    }
                    continue;
                }
            }
        }

        for node in &path[stretch_start_idx..stretch_end_idx] {
            cur_point = Point2::new(node.x, node.y);
            result.push(node.clone());
        }
        i = stretch_end_idx;

        if has_cheat_edge && i < path.len() {
            let cheat_node = path[i].clone();
            cur_point = Point2::new(cheat_node.x, cheat_node.y);
            result.push(cheat_node);
            i += 1;
        }
    }

    result
}

pub(super) fn build_path(
    state: &PathfinderState,
    steps: &[(NodeId, StepEdge)],
    destination: MapPoint<'_>,
    has_initial_town_warp: bool,
) -> Vec<PathNode> {
    let mut path_nodes: Vec<PathNode> = Vec::with_capacity(steps.len() + 1);
    for (i, &(node_id, step_edge)) in steps.iter().enumerate() {
        let Some(map_data) = state.map_by_id(node_id.map_id as usize) else {
            continue;
        };
        let node = map_data.nodes[node_id.local as usize];
        if node.is_hub() {
            // Skip zero-cost exit hubs so the next transition step reads its edge directly from the hub
            continue;
        }

        let (method, spawn, key) = if i == 0 && has_initial_town_warp {
            (PathMethod::Town, None, None)
        } else {
            match step_edge {
                StepEdge::Town => (PathMethod::Town, None, None),
                StepEdge::Portal {
                    from_map_id,
                    hub_idx,
                    portal_idx,
                } => {
                    let portal = &state.maps[from_map_id].as_ref().unwrap().hubs[hub_idx as usize]
                        .portals[portal_idx as usize];
                    match &portal.kind {
                        PortalKind::Door(s) => (PathMethod::Door, Some(*s), None),
                        PortalKind::Transport(s) => (PathMethod::Transport, Some(*s), None),
                        PortalKind::Enter { spawn: s, key } => {
                            (PathMethod::Enter, Some(*s), key.clone())
                        }
                        PortalKind::Leave(s) => (PathMethod::Leave, Some(*s), None),
                    }
                }
                StepEdge::Start | StepEdge::Walk | StepEdge::Hub => (PathMethod::Move, None, None),
            }
        };

        path_nodes.push(PathNode {
            map: map_data.name.clone(),
            x: node.point.x,
            y: node.point.y,
            method,
            spawn,
            key,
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
