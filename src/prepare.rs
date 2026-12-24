use clipper2_rust::{ClipType, Clipper64, FillRule, PathType, Paths64, Point};
use petgraph::stable_graph::{NodeIndex, StableGraph};
use petgraph::visit::EdgeRef;
use rustc_hash::{FxBuildHasher, FxHashMap, FxHashSet};
use spade::handles::{FixedDirectedEdgeHandle, FixedVertexHandle};
use spade::{
    ConstrainedDelaunayTriangulation, FloatTriangulation, Point2, PositionInTriangulation,
    Triangulation,
};
use std::collections::{HashMap, VecDeque};
use std::mem;

use crate::g::{GData, GGeometry, GMap};
use crate::geometry::dist_points_f32;
use crate::state::{
    Cdt, CdtVertex, CheatPath, DOOR_COST, Edge, ExitReach, KeyGate, LEAVE_COST, MapData, MapExit,
    Node, OutgoingLink, PathfinderState, TRANSPORT_COST, point_key,
};
use crate::walkability::{is_walkable_grid, is_walkable_vertex_handle};

const BASE_H: i32 = 8;
const BASE_V: i32 = 7;
const BASE_VN: i32 = 2;

const DOOR_RADIUS: f32 = 40.0;
const TRANSPORT_RADIUS: f32 = 150.0;
const TRANSPORT_RADIUS_SQUARED: f32 = TRANSPORT_RADIUS * TRANSPORT_RADIUS;

pub(crate) fn has_transporter_npc(map: &GMap) -> bool {
    map.npcs
        .as_ref()
        .is_some_and(|npcs| npcs.iter().any(|npc| npc.id == "transporter"))
}

fn get_or_add_local_node(
    graph: &mut StableGraph<Node, Edge>,
    local_nodes: &mut FxHashMap<[u32; 2], NodeIndex>,
    map_nodes: &mut Vec<NodeIndex>,
    map_id: usize,
    point: Point2<f32>,
) -> NodeIndex {
    *local_nodes.entry(point_key(point)).or_insert_with(|| {
        let idx = graph.add_node(Node {
            map_id,
            point,
            is_hub: false,
        });
        map_nodes.push(idx);
        idx
    })
}

fn add_exit_hub(
    graph: &mut StableGraph<Node, Edge>,
    hub_nodes: &mut Vec<NodeIndex>,
    map_id: usize,
    point: Point2<f32>,
    mut source_nodes: Vec<NodeIndex>,
) -> NodeIndex {
    // Keep one-way exit hubs out of map_nodes so closest-node lookups never snap onto them
    let hub_node = graph.add_node(Node {
        map_id,
        point,
        is_hub: true,
    });
    hub_nodes.push(hub_node);
    source_nodes.sort_unstable();
    source_nodes.dedup();
    for src_node in source_nodes {
        graph.add_edge(src_node, hub_node, Edge::Hub);
    }
    hub_node
}

fn flood_fill_holes(triangulation: &mut Cdt, spawn_points: &[FixedVertexHandle]) {
    if triangulation.all_vertices_on_line() {
        // Collinear maps have no inner faces; walk connected edges from spawns so 1D routes stay walkable
        let mut visited: FxHashSet<FixedVertexHandle> = FxHashSet::default();
        let mut queue: VecDeque<FixedVertexHandle> = VecDeque::new();
        for &vertex in spawn_points {
            if visited.insert(vertex) {
                queue.push_back(vertex);
            }
        }
        while let Some(vertex) = queue.pop_front() {
            let neighbors: Vec<_> = triangulation
                .vertex(vertex)
                .out_edges()
                .map(|e| (e.as_undirected().fix(), e.to().fix()))
                .collect();
            for (undirected, next_vertex) in neighbors {
                let data = triangulation.undirected_edge_data_mut(undirected);
                if mem::replace(&mut data.data_mut().reachable, true) || data.is_constraint_edge() {
                    continue;
                }
                if visited.insert(next_vertex) {
                    queue.push_back(next_vertex);
                }
            }
        }
        return;
    }

    let mut queue: VecDeque<FixedDirectedEdgeHandle> = VecDeque::new();

    for &vertex in spawn_points {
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

fn reset_reachability(triangulation: &mut Cdt) {
    let edges: Vec<_> = triangulation.undirected_edges().map(|e| e.fix()).collect();
    for edge in edges {
        triangulation
            .undirected_edge_data_mut(edge)
            .data_mut()
            .reachable = false;
    }
}

struct PendingDoor {
    rect_min: Point2<f32>,
    rect_max: Point2<f32>,
    spawn_point: Point2<f32>,
    spawn_node: NodeIndex,
    target_map: String,
    target_spawn: usize,
    edge: Edge,
}

fn build_wall_polygons(geometry: &GGeometry) -> Paths64 {
    let mut clip = Clipper64::new();
    let mut rect_buf = vec![Point::new(0_i64, 0_i64); 4];
    let mut add_wall_rect = |x_from: i64, x_to: i64, y_from: i64, y_to: i64| {
        rect_buf[0] = Point::new(x_from, y_from);
        rect_buf[1] = Point::new(x_to, y_from);
        rect_buf[2] = Point::new(x_to, y_to);
        rect_buf[3] = Point::new(x_from, y_to);
        clip.base.add_path(&rect_buf, PathType::Subject, false);
    };

    if let Some(v) = &geometry.y_lines {
        for &[y, x0, x1] in v {
            let y = i64::from(y);
            let x_min = i64::from(x0.min(x1));
            let x_max = i64::from(x0.max(x1));
            add_wall_rect(
                x_min - i64::from(BASE_H) - 1,
                x_max + i64::from(BASE_H) + 1,
                y - i64::from(BASE_VN) - 1,
                y + i64::from(BASE_V) + 1,
            );
        }
    }

    if let Some(v) = &geometry.x_lines {
        for &[x, y0, y1] in v {
            let x = i64::from(x);
            let y_min = i64::from(y0.min(y1));
            let y_max = i64::from(y0.max(y1));
            add_wall_rect(
                x - i64::from(BASE_H) - 1,
                x + i64::from(BASE_H) + 1,
                y_min - i64::from(BASE_VN) - 1,
                y_max + i64::from(BASE_V) + 1,
            );
        }
    }

    let mut sol = Paths64::new();
    clip.execute(ClipType::Union, FillRule::NonZero, &mut sol, None);
    sol
}

struct MapMeshBuilder<'a> {
    graph: &'a mut StableGraph<Node, Edge>,
    map_id: usize,
    triangulation: Cdt,
    local_nodes: FxHashMap<[u32; 2], NodeIndex>,
    map_nodes: Vec<NodeIndex>,
}

impl<'a> MapMeshBuilder<'a> {
    fn new(graph: &'a mut StableGraph<Node, Edge>, map_id: usize) -> Self {
        Self {
            graph,
            map_id,
            triangulation: ConstrainedDelaunayTriangulation::new(),
            local_nodes: HashMap::with_hasher(FxBuildHasher),
            map_nodes: Vec::new(),
        }
    }

    fn populate_walls_and_spawns(
        &mut self,
        wall_paths: Paths64,
        spawns: &[[f32; 2]],
    ) -> Result<Vec<FixedVertexHandle>, ()> {
        for path in wall_paths.into_iter() {
            let add_result = self.triangulation.add_constraint_edges(
                path.into_iter().map(|point| {
                    let point = Point2::new(point.x as f32, point.y as f32);
                    let node_index = get_or_add_local_node(
                        self.graph,
                        &mut self.local_nodes,
                        &mut self.map_nodes,
                        self.map_id,
                        point,
                    );
                    CdtVertex { point, node_index }
                }),
                true,
            );
            if add_result.is_err() {
                return Err(());
            }
        }

        let mut spawn_handles: Vec<FixedVertexHandle> = Vec::with_capacity(spawns.len());
        for &[x, y] in spawns {
            let point = Point2 { x, y };
            let node_index = get_or_add_local_node(
                self.graph,
                &mut self.local_nodes,
                &mut self.map_nodes,
                self.map_id,
                point,
            );
            let handle = self
                .triangulation
                .insert(CdtVertex { point, node_index })
                .map_err(|_| ())?;
            spawn_handles.push(handle);
        }

        Ok(spawn_handles)
    }

    fn insert_walkable_vertex(&mut self, point: Point2<f32>) -> bool {
        if !is_walkable_grid(&self.triangulation, point.x, point.y) {
            return false;
        }
        if self.local_nodes.contains_key(&point_key(point)) {
            return false;
        }
        let node_index = get_or_add_local_node(
            self.graph,
            &mut self.local_nodes,
            &mut self.map_nodes,
            self.map_id,
            point,
        );
        self.triangulation
            .insert(CdtVertex { point, node_index })
            .is_ok()
    }

    fn collect_and_insert_doors(
        &mut self,
        map: &GMap,
        spawn_nodes: &[NodeIndex],
    ) -> (Vec<PendingDoor>, bool) {
        let mut pending_doors: Vec<PendingDoor> = Vec::with_capacity(map.doors.len());
        let mut has_inserted = false;

        for door in &map.doors {
            if !door.x.is_finite()
                || !door.y.is_finite()
                || !door.width.is_finite()
                || !door.height.is_finite()
            {
                continue;
            }
            let Some(&[spawn_x, spawn_y]) = map.spawns.get(door.spawn_from as usize) else {
                continue;
            };
            let Some(&spawn_node) = spawn_nodes.get(door.spawn_from as usize) else {
                continue;
            };
            let half_w = door.width * 0.5;
            let half_h = door.height * 0.5;

            let rect_min_x = (door.x - half_w).min(door.x + half_w) - DOOR_RADIUS;
            let rect_max_x = (door.x - half_w).max(door.x + half_w) + DOOR_RADIUS;
            let rect_min_y = (door.y - door.height).min(door.y) - DOOR_RADIUS;
            let rect_max_y = (door.y - door.height).max(door.y) + DOOR_RADIUS;
            if !rect_min_x.is_finite()
                || !rect_min_y.is_finite()
                || !rect_max_x.is_finite()
                || !rect_max_y.is_finite()
            {
                continue;
            }

            let door_points = [
                Point2::new(door.x, door.y),
                Point2::new(door.x - half_w, door.y),
                Point2::new(door.x + half_w, door.y),
                Point2::new(door.x + half_w, door.y - door.height),
                Point2::new(door.x - half_w, door.y - door.height),
                Point2::new(door.x - half_w, door.y - half_h),
                Point2::new(door.x + half_w, door.y - half_h),
                Point2::new(door.x, door.y - door.height),
            ];
            for point in door_points {
                if self.insert_walkable_vertex(point) {
                    has_inserted = true;
                }
            }

            let edge = if door.requires_key {
                Edge::Enter(Box::new((door.spawn_to, door.key.clone())))
            } else {
                Edge::Door(door.spawn_to)
            };

            pending_doors.push(PendingDoor {
                rect_min: Point2::new(rect_min_x, rect_min_y),
                rect_max: Point2::new(rect_max_x, rect_max_y),
                spawn_point: Point2::new(spawn_x, spawn_y),
                spawn_node,
                target_map: door.map_to.clone(),
                target_spawn: door.spawn_to as usize,
                edge,
            });
        }

        (pending_doors, has_inserted)
    }

    fn collect_and_insert_transporters(
        &mut self,
        map_name: &str,
        map: &GMap,
        places: Option<&HashMap<String, u8>>,
    ) -> (Vec<Point2<f32>>, bool) {
        let mut transporter_points: Vec<Point2<f32>> = Vec::new();
        let mut has_inserted = false;

        let Some(npcs) = &map.npcs else {
            return (transporter_points, false);
        };
        let Some(places) = places else {
            return (transporter_points, false);
        };
        if !places
            .keys()
            .any(|destination_map_name| destination_map_name != map_name)
        {
            return (transporter_points, false);
        }

        for npc in npcs.iter() {
            if npc.id != "transporter" {
                continue;
            }
            for &[x, y] in npc
                .position
                .iter()
                .chain(npc.positions.iter().flat_map(|ps| ps.iter()))
            {
                if !x.is_finite() || !y.is_finite() {
                    continue;
                }
                let point = Point2 { x, y };
                transporter_points.push(point);

                // Transporters on pedestals sit inside walls; only add mesh vertices on walkable floor
                if self.insert_walkable_vertex(point) {
                    has_inserted = true;
                }
            }
        }

        (transporter_points, has_inserted)
    }

    fn wire_door_hubs(
        &mut self,
        pending_doors: Vec<PendingDoor>,
        hub_nodes: &mut Vec<NodeIndex>,
        outgoing_links: &mut Vec<OutgoingLink>,
    ) {
        for door in pending_doors {
            let mut source_nodes: Vec<NodeIndex> = self
                .triangulation
                .get_vertices_in_rectangle(door.rect_min, door.rect_max)
                .filter(|v| is_walkable_vertex_handle(&self.triangulation, v.fix()))
                .map(|v| v.data().node_index)
                .collect();
            source_nodes.push(door.spawn_node);

            // Enclose both the door range box and spawn_from so heuristic walk estimates never overshoot
            let reach_min = Point2::new(
                door.rect_min.x.min(door.spawn_point.x),
                door.rect_min.y.min(door.spawn_point.y),
            );
            let reach_max = Point2::new(
                door.rect_max.x.max(door.spawn_point.x),
                door.rect_max.y.max(door.spawn_point.y),
            );

            let hub_node = add_exit_hub(
                self.graph,
                hub_nodes,
                self.map_id,
                door.spawn_point,
                source_nodes,
            );

            outgoing_links.push(OutgoingLink {
                hub_node,
                reach: ExitReach::Rect {
                    min: reach_min,
                    max: reach_max,
                },
                target_map: door.target_map,
                target_spawn: door.target_spawn,
                edge: door.edge,
                exit_cost: DOOR_COST,
            });
        }
    }

    fn wire_transporter_hubs(
        &mut self,
        map_name: &str,
        transporter_points: Vec<Point2<f32>>,
        places: Option<&HashMap<String, u8>>,
        hub_nodes: &mut Vec<NodeIndex>,
        outgoing_links: &mut Vec<OutgoingLink>,
    ) {
        let Some(places) = places else {
            return;
        };
        for point in transporter_points {
            let source_nodes: Vec<NodeIndex> = self
                .triangulation
                .get_vertices_in_circle(point, TRANSPORT_RADIUS_SQUARED)
                .filter(|v| is_walkable_vertex_handle(&self.triangulation, v.fix()))
                .map(|v| v.data().node_index)
                .collect();
            if source_nodes.is_empty() {
                continue;
            }
            let hub_node = add_exit_hub(self.graph, hub_nodes, self.map_id, point, source_nodes);

            for (destination_map_name, &destination_spawn_index) in places {
                if destination_map_name == map_name {
                    continue; // Can't transport to same map
                }
                outgoing_links.push(OutgoingLink {
                    hub_node,
                    reach: ExitReach::Circle {
                        center: point,
                        radius: TRANSPORT_RADIUS,
                    },
                    target_map: destination_map_name.clone(),
                    target_spawn: destination_spawn_index as usize,
                    edge: Edge::Transport(destination_spawn_index),
                    exit_cost: TRANSPORT_COST,
                });
            }
        }
    }

    fn add_walk_edges(&mut self) {
        for edge in self.triangulation.undirected_edges() {
            if !edge.data().data().reachable {
                continue;
            }

            let [p1, p2] = edge.vertices();
            let p1_index = p1.data().node_index;
            let p2_index = p2.data().node_index;
            let dist = dist_points_f32(p1.position(), p2.position());

            self.graph.add_edge(p1_index, p2_index, Edge::Walk(dist));
            self.graph.add_edge(p2_index, p1_index, Edge::Walk(dist));
        }
    }
}

impl PathfinderState {
    pub(crate) fn add_cheat_path(&mut self, map: &str, x1: f32, y1: f32, x2: f32, y2: f32) {
        let Some(cp) = CheatPath::normalized(map, x1, y1, x2, y2) else {
            return;
        };
        if self.cheat_paths.contains(&cp) {
            return;
        }
        self.cheat_paths.push(cp.clone());

        if let Some(&map_id) = self.map_indices.get(map) {
            self.wire_cheat_path_on_loaded_map(map_id, &cp);
        }
    }

    pub(crate) fn remove_cheat_path(
        &mut self,
        map: &str,
        x1: f32,
        y1: f32,
        x2: f32,
        y2: f32,
    ) -> bool {
        let Some(cp) = CheatPath::normalized(map, x1, y1, x2, y2) else {
            return false;
        };
        let Some(pos) = self.cheat_paths.iter().position(|existing| existing == &cp) else {
            return false;
        };
        self.cheat_paths.remove(pos);

        if let Some(&map_id) = self.map_indices.get(map) {
            self.unwire_cheat_path_on_loaded_map(map_id, &cp);
        }
        true
    }

    pub(crate) fn prepare_selected_maps<'a, I>(
        &mut self,
        maps: I,
        transporter_places: Option<HashMap<String, u8>>,
    ) where
        I: IntoIterator<Item = (&'a str, &'a GMap, &'a GGeometry)>,
    {
        self.reset_maps();
        self.transporter_places = transporter_places;

        for (map_name, map, geometry) in maps {
            let _ = self.build_single_map(map_name, map, geometry, None);
        }

        let loaded_ids: Vec<usize> = self.map_indices.values().copied().collect();
        for map_id in loaded_ids {
            self.connect_outgoing_from(map_id);
        }
    }

    pub(crate) fn prepare_data(&mut self, g: &GData, excluded_maps: &[String]) {
        let excluded: FxHashSet<&str> = excluded_maps.iter().map(String::as_str).collect();
        let transporter_places = g.npcs.get("transporter").and_then(|t| t.places.clone());
        let selected = g.maps.iter().filter_map(|(map_name, map)| {
            if map.ignore.unwrap_or(false) || excluded.contains(map_name.as_str()) {
                return None;
            }
            let geometry = g.geometry.get(map_name)?;
            Some((map_name.as_str(), map, geometry))
        });
        self.prepare_selected_maps(selected, transporter_places);
    }

    pub(crate) fn prepare_map(&mut self, g: &GData, map_name: &str) -> Option<()> {
        let (Some(map), Some(geometry)) = (g.maps.get(map_name), g.geometry.get(map_name)) else {
            if self.map_indices.contains_key(map_name) {
                self.remove_map(map_name);
            }
            return None;
        };
        let transporter_places = if has_transporter_npc(map) {
            g.npcs.get("transporter").and_then(|t| t.places.as_ref())
        } else {
            None
        };
        self.prepare_single_map(map_name, map, geometry, transporter_places)
    }

    pub(crate) fn prepare_single_map(
        &mut self,
        map_name: &str,
        map: &GMap,
        geometry: &GGeometry,
        transporter_places: Option<&HashMap<String, u8>>,
    ) -> Option<()> {
        if self.map_indices.contains_key(map_name) {
            self.remove_map(map_name);
        }
        if self.transporter_places.is_none()
            && let Some(places) = transporter_places
        {
            self.transporter_places = Some(places.clone());
        }
        let map_id = self.build_single_map(map_name, map, geometry, transporter_places)?;
        self.connect_outgoing_from(map_id);
        self.connect_incoming_to(map_id);
        Some(())
    }

    fn rollback_partial_map(&mut self, map_name: &str, map_id: usize, map_nodes: Vec<NodeIndex>) {
        for idx in map_nodes {
            self.graph.remove_node(idx);
        }
        self.map_indices.remove(map_name);
        self.free_map_ids.push(map_id);
    }

    pub(crate) fn build_single_map(
        &mut self,
        map_name: &str,
        map: &GMap,
        geometry: &GGeometry,
        transporter_places: Option<&HashMap<String, u8>>,
    ) -> Option<usize> {
        // Validate spawn preconditions before allocating a map slot or graph nodes
        let is_zone = map_name.starts_with("zone_");
        if !is_zone && map.spawns.is_empty() {
            return None;
        }
        if map
            .spawns
            .iter()
            .any(|&[x, y]| !x.is_finite() || !y.is_finite())
        {
            return None;
        }

        let map_id = self.allocate_map_id(map_name);
        let is_bank = map_name.starts_with("bank");
        let wall_paths = build_wall_polygons(geometry);
        let active_transporter_places = transporter_places.or(self.transporter_places.as_ref());

        let mut builder = MapMeshBuilder::new(&mut self.graph, map_id);
        let Ok(spawns) = builder.populate_walls_and_spawns(wall_paths, &map.spawns) else {
            let partial_nodes = builder.map_nodes;
            self.rollback_partial_map(map_name, map_id, partial_nodes);
            return None;
        };

        // Flood fill before inserting door/transporter points so wall interiors can be rejected
        flood_fill_holes(&mut builder.triangulation, &spawns);

        let spawn_nodes: Vec<NodeIndex> = spawns
            .iter()
            .map(|&s| builder.triangulation.vertex(s).data().node_index)
            .collect();

        let (pending_doors, inserted_door_vertices) =
            builder.collect_and_insert_doors(map, &spawn_nodes);
        let (transporter_points, inserted_transporter_vertices) =
            builder.collect_and_insert_transporters(map_name, map, active_transporter_places);

        if inserted_door_vertices || inserted_transporter_vertices {
            // Re-run flood fill because inserting vertices splits edges with default reachable = false
            reset_reachability(&mut builder.triangulation);
            flood_fill_holes(&mut builder.triangulation, &spawns);
        }

        let mut hub_nodes: Vec<NodeIndex> = Vec::new();
        let mut outgoing_links: Vec<OutgoingLink> = Vec::new();

        // Wire exit hubs after all mesh vertices and reachability flags are finalized
        builder.wire_door_hubs(pending_doors, &mut hub_nodes, &mut outgoing_links);
        builder.wire_transporter_hubs(
            map_name,
            transporter_points,
            active_transporter_places,
            &mut hub_nodes,
            &mut outgoing_links,
        );

        // Add leave logic (leaving sends you to spawn 0 on main)
        if map_name == "jail" || map_name == "cyberland" || is_zone {
            let hub_node = add_exit_hub(
                builder.graph,
                &mut hub_nodes,
                map_id,
                Point2::new(0.0, 0.0),
                spawn_nodes.clone(),
            );
            outgoing_links.push(OutgoingLink {
                hub_node,
                reach: ExitReach::Anywhere,
                target_map: "main".to_string(),
                target_spawn: 0,
                edge: Edge::Leave(0),
                exit_cost: LEAVE_COST,
            });
        }

        // Record town spawn unless this is a zone_* map (which disallows town warps)
        let town_spawn = if !is_zone {
            spawn_nodes.first().copied()
        } else {
            None
        };

        if let Some(town_spawn_index) = town_spawn {
            // Only connect secondary spawns (e.g. door arrival spawns) to town spawn, avoiding 20k+ redundant edges
            for &spawn_node_index in spawn_nodes.iter().skip(1) {
                if spawn_node_index != town_spawn_index {
                    builder
                        .graph
                        .add_edge(spawn_node_index, town_spawn_index, Edge::Town);
                }
            }
        }

        builder.add_walk_edges();
        let MapMeshBuilder {
            triangulation,
            map_nodes,
            ..
        } = builder;

        self.maps[map_id] = Some(MapData {
            name: map_name.to_string(),
            is_bank,
            grid: triangulation,
            nodes: map_nodes,
            hub_nodes,
            spawn_nodes,
            town_spawn,
            exits: Vec::new(),
            outgoing_links,
            cheat_segments: Vec::new(),
            cheat_nodes: Vec::new(),
        });

        let matching_cheats: Vec<CheatPath> = self
            .cheat_paths
            .iter()
            .filter(|cp| cp.map == map_name)
            .cloned()
            .collect();
        for cp in &matching_cheats {
            self.wire_cheat_path_on_loaded_map(map_id, cp);
        }

        Some(map_id)
    }

    fn wire_cheat_path_on_loaded_map(&mut self, map_id: usize, cp: &CheatPath) {
        {
            let Some(map_data) = self.map_by_id(map_id) else {
                return;
            };
            if !is_walkable_grid(&map_data.grid, cp.x1, cp.y1)
                || !is_walkable_grid(&map_data.grid, cp.x2, cp.y2)
            {
                return;
            }
        }

        let p1 = Point2::new(cp.x1, cp.y1);
        let p2 = Point2::new(cp.x2, cp.y2);
        let node_a = self.ensure_connected_point_on_map(map_id, p1);
        let node_b = self.ensure_connected_point_on_map(map_id, p2);

        if let Some(Some(map_data)) = self.maps.get_mut(map_id) {
            map_data.cheat_segments.push([p1, p2]);
            if !map_data.cheat_nodes.contains(&node_a) {
                map_data.cheat_nodes.push(node_a);
            }
            if !map_data.cheat_nodes.contains(&node_b) {
                map_data.cheat_nodes.push(node_b);
            }
        }

        let dist = dist_points_f32(p1, p2);

        self.graph.add_edge(node_a, node_b, Edge::Walk(dist));
        self.graph.add_edge(node_b, node_a, Edge::Walk(dist));
    }

    fn unwire_cheat_path_on_loaded_map(&mut self, map_id: usize, cp: &CheatPath) {
        let p1 = Point2::new(cp.x1, cp.y1);
        let p2 = Point2::new(cp.x2, cp.y2);
        let key1 = point_key(p1);
        let key2 = point_key(p2);

        let mut node_a = None;
        let mut node_b = None;
        let remaining_keys: FxHashSet<[u32; 2]> = {
            let Some(Some(map_data)) = self.maps.get_mut(map_id) else {
                return;
            };
            let prev_len = map_data.cheat_segments.len();
            map_data.cheat_segments.retain(|&[a, b]| {
                !((point_key(a) == key1 && point_key(b) == key2)
                    || (point_key(a) == key2 && point_key(b) == key1))
            });
            if map_data.cheat_segments.len() == prev_len {
                return; // Shortcut was never wired on this map (for example, an unwalkable endpoint)
            }

            let mut keys = FxHashSet::default();
            for &[a, b] in &map_data.cheat_segments {
                keys.insert(point_key(a));
                keys.insert(point_key(b));
            }
            for &idx in &map_data.nodes {
                let k = point_key(self.graph[idx].point);
                if k == key1 {
                    node_a = Some(idx);
                }
                if k == key2 {
                    node_b = Some(idx);
                }
            }
            keys
        };

        if let (Some(a), Some(b)) = (node_a, node_b) {
            // Remove only one walk edge per direction so any underlying mesh edge stays intact
            if let Some(edge_id) = self
                .graph
                .edges_connecting(a, b)
                .find(|e| matches!(e.weight(), Edge::Walk(_)))
                .map(|e| e.id())
            {
                self.graph.remove_edge(edge_id);
            }
            if let Some(edge_id) = self
                .graph
                .edges_connecting(b, a)
                .find(|e| matches!(e.weight(), Edge::Walk(_)))
                .map(|e| e.id())
            {
                self.graph.remove_edge(edge_id);
            }
        }

        if let Some(Some(map_data)) = self.maps.get_mut(map_id) {
            map_data
                .cheat_nodes
                .retain(|&idx| remaining_keys.contains(&point_key(self.graph[idx].point)));
        }
    }

    fn ensure_connected_point_on_map(&mut self, map_id: usize, point: Point2<f32>) -> NodeIndex {
        let key = point_key(point);
        let anchors: Vec<NodeIndex> = {
            let map_data = self.map_by_id(map_id).expect("map must be loaded");
            for &idx in &map_data.nodes {
                if point_key(self.graph[idx].point) == key {
                    return idx;
                }
            }

            // Connect to the containing CDT cell vertices so the new endpoint joins the local walkable component.
            match map_data.grid.locate(point) {
                PositionInTriangulation::OnVertex(v) => {
                    vec![map_data.grid.vertex(v).data().node_index]
                }
                PositionInTriangulation::OnEdge(e) => {
                    let edge = map_data.grid.directed_edge(e);
                    vec![edge.from().data().node_index, edge.to().data().node_index]
                }
                PositionInTriangulation::OnFace(f) => map_data
                    .grid
                    .face(f)
                    .vertices()
                    .into_iter()
                    .map(|v| v.data().node_index)
                    .collect(),
                PositionInTriangulation::OutsideOfConvexHull(_)
                | PositionInTriangulation::NoTriangulation => Vec::new(),
            }
        };

        let new_idx = self.graph.add_node(Node {
            map_id,
            point,
            is_hub: false,
        });
        if let Some(Some(map_data)) = self.maps.get_mut(map_id) {
            map_data.nodes.push(new_idx);
        }
        for anchor_idx in anchors {
            let anchor_pos = self.graph[anchor_idx].point;
            let dist = dist_points_f32(anchor_pos, point);
            self.graph.add_edge(new_idx, anchor_idx, Edge::Walk(dist));
            self.graph.add_edge(anchor_idx, new_idx, Edge::Walk(dist));
        }
        new_idx
    }

    fn connect_outgoing_from(&mut self, from_map_id: usize) {
        let Some(links) = self
            .map_by_id(from_map_id)
            .map(|m| m.outgoing_links.clone())
        else {
            return;
        };

        let source_is_bank = self.map_is_bank(from_map_id);
        let mut new_exits: Vec<MapExit> = Vec::new();
        for link in &links {
            let Some(&target_map_id) = self.map_indices.get(&link.target_map) else {
                continue;
            };
            let Some(&dest_node) = self
                .map_by_id(target_map_id)
                .and_then(|m| m.spawn_nodes.get(link.target_spawn))
            else {
                continue;
            };

            self.graph
                .add_edge(link.hub_node, dest_node, link.edge.clone());
            let has_bank_penalty = matches!(link.edge, Edge::Door(_))
                && !source_is_bank
                && self.map_is_bank(target_map_id);
            new_exits.push(MapExit {
                reach: link.reach,
                target_map_id,
                target_spawn: link.target_spawn,
                cost: link.exit_cost,
                has_bank_penalty,
                key_gate: KeyGate::from_edge(&link.edge),
            });
        }

        if let Some(Some(map_data)) = self.maps.get_mut(from_map_id) {
            map_data.exits = new_exits;
        }
    }

    fn connect_incoming_to(&mut self, target_map_id: usize) {
        let Some((target_name, target_spawns)) = self
            .map_by_id(target_map_id)
            .map(|m| (m.name.clone(), m.spawn_nodes.clone()))
        else {
            return;
        };

        let mut incoming: Vec<(usize, OutgoingLink)> = Vec::new();
        for (other_id, other_opt) in self.maps.iter().enumerate() {
            if other_id == target_map_id {
                continue;
            }
            let Some(other) = other_opt else {
                continue;
            };
            for link in &other.outgoing_links {
                if link.target_map == target_name {
                    incoming.push((other_id, link.clone()));
                }
            }
        }

        let target_is_bank = self.map_is_bank(target_map_id);
        for (from_map_id, link) in incoming {
            let Some(&dest_node) = target_spawns.get(link.target_spawn) else {
                continue;
            };
            self.graph
                .add_edge(link.hub_node, dest_node, link.edge.clone());
            let source_is_bank = self.map_is_bank(from_map_id);
            let has_bank_penalty =
                matches!(link.edge, Edge::Door(_)) && !source_is_bank && target_is_bank;
            if let Some(Some(from_map)) = self.maps.get_mut(from_map_id) {
                from_map.exits.push(MapExit {
                    reach: link.reach,
                    target_map_id,
                    target_spawn: link.target_spawn,
                    cost: link.exit_cost,
                    has_bank_penalty,
                    key_gate: KeyGate::from_edge(&link.edge),
                });
            }
        }
    }
}
