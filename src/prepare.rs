use clipper2_rust::{ClipType, Clipper64, FillRule, PathType, Paths64, Point};
use petgraph::graph::NodeIndex;
use spade::handles::{FixedDirectedEdgeHandle, FixedVertexHandle};
use spade::{ConstrainedDelaunayTriangulation, FloatTriangulation, Point2, Triangulation};
use std::collections::VecDeque;
use std::mem;

use crate::g::GData;
use crate::state::{BANK_PENALTY, CDT, CdtVertex, Edge, MapExit, Node, PathfinderState};
use crate::walkability::is_walkable_grid;

const BASE_H: i32 = 8;
const BASE_V: i32 = 7;
const BASE_VN: i32 = 2;

const DOOR_RADIUS: f32 = 40.0;
const TRANSPORT_RADIUS_SQUARED: f32 = 22500.0; // 150^2

fn flood_fill_holes(triangulation: &mut CDT, spawn_points: Vec<FixedVertexHandle>) {
    let mut queue: VecDeque<FixedDirectedEdgeHandle> = VecDeque::new();

    for vertex in spawn_points {
        for edge in triangulation.vertex(vertex).out_edges() {
            queue.push_back(edge.fix());
        }
    }

    while let Some(edge) = queue.pop_front() {
        let edge = triangulation.directed_edge(edge);
        if !edge.is_outer_edge() {
            for edge in [edge.next().fix(), edge.prev().fix()] {
                let data = &mut triangulation.undirected_edge_data_mut(edge.as_undirected());
                if mem::replace(&mut data.data_mut().reachable, true) || data.is_constraint_edge() {
                    continue;
                }

                queue.push_back(edge.rev());
            }
        }
    }
}

impl PathfinderState {
    pub(crate) fn prepare_map(&mut self, g: &GData, map_name: &String) -> Option<()> {
        // Get the data
        let map = g.maps.get(map_name)?;
        let geometry = g.geometry.get(map_name)?;

        let map_id = self.get_or_create_map_id(map_name);

        let mut clip = Clipper64::new();

        if let Some(v) = &geometry.y_lines {
            for &[y, x0, x1] in v {
                let y_from = (y - BASE_VN - 1) as i64;
                let y_to = (y + BASE_V + 1) as i64;
                let x_from = (x0 - BASE_H - 1) as i64;
                let x_to = (x1 + BASE_H + 1) as i64;
                clip.base.add_path(
                    &vec![
                        Point::new(x_from, y_from),
                        Point::new(x_to, y_from),
                        Point::new(x_to, y_to),
                        Point::new(x_from, y_to),
                    ],
                    PathType::Subject,
                    false,
                );
            }
        }

        if let Some(v) = &geometry.x_lines {
            for &[x, y0, y1] in v {
                let x_from = (x - BASE_H - 1) as i64;
                let x_to = (x + BASE_H + 1) as i64;
                let y_from = (y0 - BASE_VN - 1) as i64;
                let y_to = (y1 + BASE_V + 1) as i64;
                clip.base.add_path(
                    &vec![
                        Point::new(x_from, y_from),
                        Point::new(x_to, y_from),
                        Point::new(x_to, y_to),
                        Point::new(x_from, y_to),
                    ],
                    PathType::Subject,
                    false,
                );
            }
        }

        let mut sol = Paths64::new();

        clip.execute(ClipType::Union, FillRule::NonZero, &mut sol, None);

        let mut triangulation: CDT = ConstrainedDelaunayTriangulation::new();

        for path in sol.into_iter() {
            let _ = triangulation.add_constraint_edges(
                path.into_iter().map(|point| {
                    let point = Point2::new(point.x as f32, point.y as f32);
                    let node_index = self.get_or_add_node(Node { map_id, point });
                    CdtVertex { point, node_index }
                }),
                true,
            );
        }

        // Add nodes at spawn points
        let spawns: Vec<FixedVertexHandle> = map
            .spawns
            .iter()
            .map(|&[x, y]| {
                let point = Point2 { x, y };
                let node_index = self.get_or_add_node(Node { map_id, point });
                triangulation
                    .insert(CdtVertex { point, node_index })
                    .ok()
                    .unwrap()
            })
            .collect();

        for door in map.doors.iter() {
            let &[spawn_x, spawn_y] = map.spawns.get(door.spawn_from as usize)?;
            let half_w = door.width * 0.5;
            let half_h = door.height * 0.5;

            let points = [
                // Bottom middle
                Point2::new(spawn_x, spawn_y),
                // Corners
                Point2::new(spawn_x - half_w, spawn_y),
                Point2::new(spawn_x + half_w, spawn_y),
                Point2::new(spawn_x + half_w, spawn_y - door.height),
                Point2::new(spawn_x - half_w, spawn_y - door.height),
                // Mid points
                Point2::new(spawn_x - half_w, spawn_y - half_h),
                Point2::new(spawn_x + half_w, spawn_y - half_h),
                Point2::new(spawn_x, spawn_y - door.height),
            ];

            let destination_map_id = self.get_or_create_map_id(&door.map_to);
            let &[dsx, dsy] = g
                .maps
                .get(&door.map_to)?
                .spawns
                .get(door.spawn_to as usize)?;

            let destination_node_index = self.get_or_add_node(Node {
                map_id: destination_map_id,
                point: Point2::new(dsx, dsy),
            });

            let mut exit_cost = 0.812;
            if !self.map_is_bank[map_id] && self.map_is_bank[destination_map_id] {
                exit_cost += BANK_PENALTY;
            }
            self.add_map_exit(
                map_id,
                MapExit {
                    point: Point2::new(spawn_x, spawn_y),
                    target_map_id: destination_map_id,
                    cost: exit_cost,
                },
            );

            // Add nodes and edges for doors
            let nearby = triangulation.get_vertices_in_rectangle(
                Point2::new(
                    spawn_x - half_w - DOOR_RADIUS,
                    door.y - door.height - DOOR_RADIUS,
                ),
                Point2::new(spawn_x + half_w + DOOR_RADIUS, door.y + DOOR_RADIUS),
            );
            let edge = if door.requires_key {
                Edge::ENTER(Box::new((door.spawn_to, door.key.clone())))
            } else {
                Edge::DOOR(door.spawn_to)
            };
            for n in nearby {
                self.graph
                    .add_edge(n.data().node_index, destination_node_index, edge.clone());
            }

            for point in points {
                let node_index = self.get_or_add_node(Node { map_id, point });
                let _ = triangulation.insert(CdtVertex { point, node_index });
                self.graph
                    .add_edge(node_index, destination_node_index, edge.clone());
            }
        }

        // Add nodes for transporters
        if let Some(npcs) = &map.npcs {
            for npc in npcs.iter() {
                if npc.id != "transporter" {
                    continue;
                }

                // Make list of transporter destination nodes
                let mut destination_nodes: Vec<(usize, NodeIndex, u8)> = Vec::new();
                for (destination_map_name, destination_spawn_index) in
                    g.npcs.get("transporter")?.places.as_ref().unwrap()
                {
                    let destination_map_id = self.get_or_create_map_id(destination_map_name);
                    if destination_map_id == map_id {
                        continue; // Can't transport to same map
                    }
                    let &[dsx, dsy] = g
                        .maps
                        .get(destination_map_name)?
                        .spawns
                        .get(*destination_spawn_index as usize)?;

                    let dest_node = self.get_or_add_node(Node {
                        map_id: destination_map_id,
                        point: Point2::new(dsx, dsy),
                    });
                    destination_nodes.push((
                        destination_map_id,
                        dest_node,
                        *destination_spawn_index,
                    ));
                }

                // Add transporter links to other maps
                for &[x, y] in npc
                    .position
                    .iter()
                    .chain(npc.positions.iter().flat_map(|ps| ps.iter()))
                {
                    let point = Point2 { x, y };
                    let node_index = self.get_or_add_node(Node { map_id, point });
                    let _ = triangulation.insert(CdtVertex { point, node_index });

                    for &(dest_id, _, _) in &destination_nodes {
                        self.add_map_exit(
                            map_id,
                            MapExit {
                                point,
                                target_map_id: dest_id,
                                cost: 3.2,
                            },
                        );
                    }

                    for n in triangulation.get_vertices_in_circle(point, TRANSPORT_RADIUS_SQUARED) {
                        let n_index = n.data().node_index;
                        for &(_, destination_node, spawn) in &destination_nodes {
                            self.graph.add_edge(
                                n_index,
                                destination_node,
                                Edge::TRANSPORT(spawn),
                            );
                        }
                    }
                }
            }
        }

        // Add leave logic (leaving sends you to spawn 0 on main)
        if (map_name == "jail" || map_name == "cyberland" || map_name.starts_with("zone_"))
            && let Some(main_map) = g.maps.get("main")
            && let Some(&[dsx, dsy]) = main_map.spawns.first()
        {
            let destination_map_id = self.get_or_create_map_id("main");
            let destination_node_index = self.get_or_add_node(Node {
                map_id: destination_map_id,
                point: Point2::new(dsx, dsy),
            });
            self.add_map_exit(
                map_id,
                MapExit {
                    point: Point2::new(0.0, 0.0),
                    target_map_id: destination_map_id,
                    cost: 0.812,
                },
            );
            for vertex in triangulation.vertices() {
                self.graph.add_edge(
                    vertex.data().node_index,
                    destination_node_index,
                    Edge::LEAVE(0),
                );
            }
        }

        // Record town spawn unless this is a zone_* map (which disallows town warps)
        let is_zone = map_name.starts_with("zone_");
        let town_spawn_index = if !is_zone {
            let idx = triangulation.vertex(*spawns.first()?).data().node_index;
            self.map_town_spawns[map_id] = Some(idx);
            Some(idx)
        } else {
            self.map_town_spawns[map_id] = None;
            None
        };
        let secondary_spawn_indices: Vec<NodeIndex> = spawns
            .iter()
            .skip(1)
            .map(|&s| triangulation.vertex(s).data().node_index)
            .collect();

        flood_fill_holes(&mut triangulation, spawns);

        // Pre-calculate cheat path nodes for walkable endpoints
        let cheat_points: Vec<(f32, f32, f32, f32)> = self
            .cheat_paths
            .iter()
            .filter(|cp| {
                cp.map == *map_name
                    && is_walkable_grid(&triangulation, cp.x1.trunc(), cp.y1.trunc())
                    && is_walkable_grid(&triangulation, cp.x2.trunc(), cp.y2.trunc())
            })
            .map(|cp| (cp.x1, cp.y1, cp.x2, cp.y2))
            .collect();

        let cheat_edges: Vec<(NodeIndex, NodeIndex)> = cheat_points
            .into_iter()
            .map(|(x1, y1, x2, y2)| {
                let node_a = self.get_or_add_node(Node {
                    map_id,
                    point: Point2::new(x1, y1),
                });
                let node_b = self.get_or_add_node(Node {
                    map_id,
                    point: Point2::new(x2, y2),
                });
                (node_a, node_b)
            })
            .collect();

        if let Some(town_spawn_index) = town_spawn_index {
            // Only connect secondary spawns (e.g. door arrival spawns) to town spawn, avoiding 20k+ redundant edges
            for spawn_node_index in secondary_spawn_indices {
                if spawn_node_index != town_spawn_index {
                    self.graph
                        .add_edge(spawn_node_index, town_spawn_index, Edge::TOWN);
                }
            }
        }

        // Add all nodes to graph
        for edge in triangulation.undirected_edges() {
            if !edge.data().data().reachable {
                continue;
            }

            let [p1, p2] = edge.vertices();

            let p1_index = p1.data().node_index;
            let p2_index = p2.data().node_index;

            let pos1 = p1.position();
            let pos2 = p2.position();
            let dx = pos2.x - pos1.x;
            let dy = pos2.y - pos1.y;
            let dist = (dx * dx + dy * dy).sqrt();

            self.graph.add_edge(p1_index, p2_index, Edge::WALK(dist));
            self.graph.add_edge(p2_index, p1_index, Edge::WALK(dist));
        }

        // Add cheat path edges directly to graph
        for (node_a, node_b) in cheat_edges {
            let pos_a = self.graph[node_a].point;
            let pos_b = self.graph[node_b].point;
            let dx = pos_b.x - pos_a.x;
            let dy = pos_b.y - pos_a.y;
            let dist = (dx * dx + dy * dy).sqrt();

            self.graph.add_edge(node_a, node_b, Edge::WALK(dist));
            self.graph.add_edge(node_b, node_a, Edge::WALK(dist));
        }

        self.grids[map_id] = Some(triangulation);
        Some(())
    }
}
