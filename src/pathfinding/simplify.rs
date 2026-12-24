use petgraph::stable_graph::{EdgeIndex, NodeIndex};
use spade::Point2;

use crate::geometry::dist_points_f32;
use crate::pathfinding::move_node;
use crate::state::{
    BANK_PENALTY, DOOR_COST, ENTER_COST, Edge, LEAVE_COST, MapPoint, PathfinderState,
    TOWN_WARP_COST, TRANSPORT_COST,
};
use crate::walkability::can_walk_on_map;
use crate::{PathMethod, PathNode};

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

pub(super) fn build_path(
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
