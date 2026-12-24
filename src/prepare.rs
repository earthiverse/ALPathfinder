use clipper2_rust::{ClipType, Clipper64, FillRule, PathType, Paths64, Point};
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
    Cdt, CdtVertex, CheatPath, DOOR_COST, ExitHub, ExitReach, KeyGate, LEAVE_COST, MapData,
    MapExit, MapNode, NO_HUB, OutgoingLink, PathfinderState, PortalEdge, PortalKind,
    TRANSPORT_COST, WalkEdge, point_key,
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
    spawn_node: u32,
    target_map: String,
    target_spawn: usize,
    kind: PortalKind,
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

struct MapMeshBuilder {
    triangulation: Cdt,
    local_nodes: FxHashMap<[u32; 2], u32>,
    nodes: Vec<MapNode>,
    hubs: Vec<ExitHub>,
    pending_hub_edges: Vec<(u32, u32)>,
}

impl MapMeshBuilder {
    fn new() -> Self {
        Self {
            triangulation: ConstrainedDelaunayTriangulation::new(),
            local_nodes: HashMap::with_hasher(FxBuildHasher),
            nodes: Vec::new(),
            hubs: Vec::new(),
            pending_hub_edges: Vec::new(),
        }
    }

    fn get_or_add_local_node(&mut self, point: Point2<f32>) -> u32 {
        *self.local_nodes.entry(point_key(point)).or_insert_with(|| {
            let idx = self.nodes.len() as u32;
            self.nodes.push(MapNode {
                point,
                hub_idx: NO_HUB,
                is_town_source: false,
            });
            idx
        })
    }

    fn add_exit_hub(&mut self, point: Point2<f32>, mut source_nodes: Vec<u32>) -> u32 {
        let hub_idx = self.hubs.len() as u32;
        let hub_node = self.nodes.len() as u32;
        self.nodes.push(MapNode {
            point,
            hub_idx,
            is_town_source: false,
        });
        self.hubs.push(ExitHub {
            node: hub_node,
            portals: Vec::new(),
        });
        source_nodes.sort_unstable();
        source_nodes.dedup();
        for src_node in source_nodes {
            self.pending_hub_edges.push((src_node, hub_node));
        }
        hub_idx
    }

    fn populate_walls_and_spawns(
        &mut self,
        wall_paths: Paths64,
        spawns: &[[f32; 2]],
    ) -> Result<Vec<FixedVertexHandle>, ()> {
        for path in wall_paths.into_iter() {
            let vertices: Vec<CdtVertex> = path
                .into_iter()
                .map(|point| {
                    let point = Point2::new(point.x as f32, point.y as f32);
                    let local_node = self.get_or_add_local_node(point);
                    CdtVertex { point, local_node }
                })
                .collect();
            if self
                .triangulation
                .add_constraint_edges(vertices, true)
                .is_err()
            {
                return Err(());
            }
        }

        let mut spawn_handles: Vec<FixedVertexHandle> = Vec::with_capacity(spawns.len());
        for &[x, y] in spawns {
            let point = Point2 { x, y };
            let local_node = self.get_or_add_local_node(point);
            let handle = self
                .triangulation
                .insert(CdtVertex { point, local_node })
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
        let local_node = self.get_or_add_local_node(point);
        self.triangulation
            .insert(CdtVertex { point, local_node })
            .is_ok()
    }

    fn collect_and_insert_doors(
        &mut self,
        map: &GMap,
        spawn_nodes: &[u32],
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

            let kind = if door.requires_key {
                PortalKind::Enter {
                    spawn: door.spawn_to,
                    key: door.key.clone(),
                }
            } else {
                PortalKind::Door(door.spawn_to)
            };

            pending_doors.push(PendingDoor {
                rect_min: Point2::new(rect_min_x, rect_min_y),
                rect_max: Point2::new(rect_max_x, rect_max_y),
                spawn_point: Point2::new(spawn_x, spawn_y),
                spawn_node,
                target_map: door.map_to.clone(),
                target_spawn: door.spawn_to as usize,
                kind,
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
        outgoing_links: &mut Vec<OutgoingLink>,
    ) {
        for door in pending_doors {
            let mut source_nodes: Vec<u32> = self
                .triangulation
                .get_vertices_in_rectangle(door.rect_min, door.rect_max)
                .filter(|v| is_walkable_vertex_handle(&self.triangulation, v.fix()))
                .map(|v| v.data().local_node)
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

            let hub_idx = self.add_exit_hub(door.spawn_point, source_nodes);
            outgoing_links.push(OutgoingLink {
                hub_idx,
                reach: ExitReach::Rect {
                    min: reach_min,
                    max: reach_max,
                },
                target_map: door.target_map,
                target_spawn: door.target_spawn,
                kind: door.kind,
                exit_cost: DOOR_COST,
            });
        }
    }

    fn wire_transporter_hubs(
        &mut self,
        map_name: &str,
        transporter_points: Vec<Point2<f32>>,
        places: Option<&HashMap<String, u8>>,
        outgoing_links: &mut Vec<OutgoingLink>,
    ) {
        let Some(places) = places else {
            return;
        };
        for point in transporter_points {
            let source_nodes: Vec<u32> = self
                .triangulation
                .get_vertices_in_circle(point, TRANSPORT_RADIUS_SQUARED)
                .filter(|v| is_walkable_vertex_handle(&self.triangulation, v.fix()))
                .map(|v| v.data().local_node)
                .collect();
            if source_nodes.is_empty() {
                continue;
            }
            let hub_idx = self.add_exit_hub(point, source_nodes);

            for (destination_map_name, &destination_spawn_index) in places {
                if destination_map_name == map_name {
                    continue; // Can't transport to same map
                }
                outgoing_links.push(OutgoingLink {
                    hub_idx,
                    reach: ExitReach::Circle {
                        center: point,
                        radius: TRANSPORT_RADIUS,
                    },
                    target_map: destination_map_name.clone(),
                    target_spawn: destination_spawn_index as usize,
                    kind: PortalKind::Transport(destination_spawn_index),
                    exit_cost: TRANSPORT_COST,
                });
            }
        }
    }

    fn build_walk_csr(&self, mesh_node_count: usize) -> (Vec<u32>, Vec<WalkEdge>) {
        let mut degrees = vec![0u32; mesh_node_count];
        for edge in self.triangulation.undirected_edges() {
            if !edge.data().data().reachable {
                continue;
            }
            let [p1, p2] = edge.vertices();
            degrees[p1.data().local_node as usize] += 1;
            degrees[p2.data().local_node as usize] += 1;
        }

        let mut offsets = Vec::with_capacity(mesh_node_count + 1);
        let mut total = 0u32;
        offsets.push(0);
        for deg in degrees {
            total += deg;
            offsets.push(total);
        }

        let mut write_pos = offsets[..mesh_node_count].to_vec();
        let mut edges = vec![
            WalkEdge {
                target: 0,
                dist: 0.0
            };
            total as usize
        ];
        for edge in self.triangulation.undirected_edges() {
            if !edge.data().data().reachable {
                continue;
            }
            let [p1, p2] = edge.vertices();
            let u = p1.data().local_node;
            let v = p2.data().local_node;
            let dist = dist_points_f32(p1.position(), p2.position());

            let u_pos = write_pos[u as usize] as usize;
            edges[u_pos] = WalkEdge { target: v, dist };
            write_pos[u as usize] += 1;

            let v_pos = write_pos[v as usize] as usize;
            edges[v_pos] = WalkEdge { target: u, dist };
            write_pos[v as usize] += 1;
        }

        (offsets, edges)
    }

    fn build_hub_csr(&self, mesh_node_count: usize) -> (Vec<u32>, Vec<u32>) {
        if self.pending_hub_edges.is_empty() {
            return (Vec::new(), Vec::new());
        }

        let mut degrees = vec![0u32; mesh_node_count];
        for &(src, _) in &self.pending_hub_edges {
            degrees[src as usize] += 1;
        }

        let mut offsets = Vec::with_capacity(mesh_node_count + 1);
        let mut total = 0u32;
        offsets.push(0);
        for deg in degrees {
            total += deg;
            offsets.push(total);
        }

        let mut write_pos = offsets[..mesh_node_count].to_vec();
        let mut targets = vec![0u32; total as usize];
        for &(src, hub_node) in &self.pending_hub_edges {
            let pos = write_pos[src as usize] as usize;
            targets[pos] = hub_node;
            write_pos[src as usize] += 1;
        }

        (offsets, targets)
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

    pub(crate) fn build_single_map(
        &mut self,
        map_name: &str,
        map: &GMap,
        geometry: &GGeometry,
        transporter_places: Option<&HashMap<String, u8>>,
    ) -> Option<usize> {
        // Validate spawn preconditions before building the map mesh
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

        let is_bank = map_name.starts_with("bank");
        let wall_paths = build_wall_polygons(geometry);
        let active_transporter_places = transporter_places.or(self.transporter_places.as_ref());

        let mut builder = MapMeshBuilder::new();
        let spawns = builder
            .populate_walls_and_spawns(wall_paths, &map.spawns)
            .ok()?;

        // Flood fill before inserting door/transporter points so wall interiors can be rejected
        flood_fill_holes(&mut builder.triangulation, &spawns);

        let spawn_nodes: Vec<u32> = spawns
            .iter()
            .map(|&s| builder.triangulation.vertex(s).data().local_node)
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

        // Snapshot mesh node count before appending hub nodes so CSR arrays cover 0..mesh_node_count
        let mesh_node_count = builder.nodes.len();
        let mut outgoing_links: Vec<OutgoingLink> = Vec::new();

        // Wire exit hubs after all mesh vertices and reachability flags are finalized
        builder.wire_door_hubs(pending_doors, &mut outgoing_links);
        builder.wire_transporter_hubs(
            map_name,
            transporter_points,
            active_transporter_places,
            &mut outgoing_links,
        );

        // Add leave logic (leaving sends you to spawn 0 on main)
        if map_name == "jail" || map_name == "cyberland" || is_zone {
            let hub_idx = builder.add_exit_hub(Point2::new(0.0, 0.0), spawn_nodes.clone());
            outgoing_links.push(OutgoingLink {
                hub_idx,
                reach: ExitReach::Anywhere,
                target_map: "main".to_string(),
                target_spawn: 0,
                kind: PortalKind::Leave(0),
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
            // Only mark secondary spawns (e.g. door arrival spawns) as town sources, avoiding redundant edges
            for &spawn_node_index in spawn_nodes.iter().skip(1) {
                if spawn_node_index != town_spawn_index {
                    builder.nodes[spawn_node_index as usize].is_town_source = true;
                }
            }
        }

        let (walk_offsets, walk_edges) = builder.build_walk_csr(mesh_node_count);
        let (hub_offsets, hub_targets) = builder.build_hub_csr(mesh_node_count);
        let MapMeshBuilder {
            triangulation,
            nodes,
            hubs,
            ..
        } = builder;

        let map_id = self.allocate_map_id(map_name);
        self.maps[map_id] = Some(MapData {
            name: map_name.to_string(),
            is_bank,
            grid: triangulation,
            nodes,
            walk_offsets,
            walk_edges,
            hub_offsets,
            hub_targets,
            hubs,
            spawn_nodes,
            town_spawn,
            exits: Vec::new(),
            outgoing_links,
            cheat_edges: HashMap::with_hasher(FxBuildHasher),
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
        let Some(Some(map_data)) = self.maps.get_mut(map_id) else {
            return;
        };
        if !is_walkable_grid(&map_data.grid, cp.x1, cp.y1)
            || !is_walkable_grid(&map_data.grid, cp.x2, cp.y2)
        {
            return;
        }

        let p1 = Point2::new(cp.x1, cp.y1);
        let p2 = Point2::new(cp.x2, cp.y2);
        let node_a = ensure_connected_point_on_map(map_data, p1);
        let node_b = ensure_connected_point_on_map(map_data, p2);

        map_data.cheat_segments.push([p1, p2]);
        if !map_data.cheat_nodes.contains(&node_a) {
            map_data.cheat_nodes.push(node_a);
        }
        if !map_data.cheat_nodes.contains(&node_b) {
            map_data.cheat_nodes.push(node_b);
        }

        let dist = dist_points_f32(p1, p2);
        map_data
            .cheat_edges
            .entry(node_a)
            .or_default()
            .push(WalkEdge {
                target: node_b,
                dist,
            });
        map_data
            .cheat_edges
            .entry(node_b)
            .or_default()
            .push(WalkEdge {
                target: node_a,
                dist,
            });
    }

    fn unwire_cheat_path_on_loaded_map(&mut self, map_id: usize, cp: &CheatPath) {
        let Some(Some(map_data)) = self.maps.get_mut(map_id) else {
            return;
        };
        let p1 = Point2::new(cp.x1, cp.y1);
        let p2 = Point2::new(cp.x2, cp.y2);
        let key1 = point_key(p1);
        let key2 = point_key(p2);

        let prev_len = map_data.cheat_segments.len();
        map_data.cheat_segments.retain(|&[a, b]| {
            !((point_key(a) == key1 && point_key(b) == key2)
                || (point_key(a) == key2 && point_key(b) == key1))
        });
        if map_data.cheat_segments.len() == prev_len {
            return; // Shortcut was never wired on this map (for example, an unwalkable endpoint)
        }

        let mut remaining_keys = FxHashSet::default();
        for &[a, b] in &map_data.cheat_segments {
            remaining_keys.insert(point_key(a));
            remaining_keys.insert(point_key(b));
        }

        let mut node_a = None;
        let mut node_b = None;
        for (local, node) in map_data.nodes.iter().enumerate() {
            if node.is_hub() {
                continue;
            }
            let k = point_key(node.point);
            if k == key1 {
                node_a = Some(local as u32);
            }
            if k == key2 {
                node_b = Some(local as u32);
            }
        }

        if let (Some(a), Some(b)) = (node_a, node_b) {
            remove_one_cheat_edge(&mut map_data.cheat_edges, a, b);
            remove_one_cheat_edge(&mut map_data.cheat_edges, b, a);
        }

        let nodes = &map_data.nodes;
        map_data
            .cheat_nodes
            .retain(|&local| remaining_keys.contains(&point_key(nodes[local as usize].point)));
    }

    fn connect_outgoing_from(&mut self, from_map_id: usize) {
        let Some(links) = self
            .map_by_id(from_map_id)
            .map(|m| m.outgoing_links.clone())
        else {
            return;
        };

        let source_is_bank = self.map_is_bank(from_map_id);
        let mut new_portals: Vec<(u32, PortalEdge)> = Vec::new();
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

            let has_bank_penalty = matches!(link.kind, PortalKind::Door(_))
                && !source_is_bank
                && self.map_is_bank(target_map_id);
            new_portals.push((
                link.hub_idx,
                PortalEdge {
                    target_map_id,
                    target_node: dest_node,
                    kind: link.kind.clone(),
                    has_bank_penalty,
                },
            ));
            new_exits.push(MapExit {
                reach: link.reach,
                target_map_id,
                target_spawn: link.target_spawn,
                cost: link.exit_cost,
                has_bank_penalty,
                key_gate: KeyGate::from_portal(&link.kind),
            });
        }

        if let Some(Some(map_data)) = self.maps.get_mut(from_map_id) {
            for hub in &mut map_data.hubs {
                hub.portals.clear();
            }
            for (hub_idx, portal) in new_portals {
                map_data.hubs[hub_idx as usize].portals.push(portal);
            }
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
            let source_is_bank = self.map_is_bank(from_map_id);
            let has_bank_penalty =
                matches!(link.kind, PortalKind::Door(_)) && !source_is_bank && target_is_bank;
            if let Some(Some(from_map)) = self.maps.get_mut(from_map_id) {
                from_map.hubs[link.hub_idx as usize]
                    .portals
                    .push(PortalEdge {
                        target_map_id,
                        target_node: dest_node,
                        kind: link.kind.clone(),
                        has_bank_penalty,
                    });
                from_map.exits.push(MapExit {
                    reach: link.reach,
                    target_map_id,
                    target_spawn: link.target_spawn,
                    cost: link.exit_cost,
                    has_bank_penalty,
                    key_gate: KeyGate::from_portal(&link.kind),
                });
            }
        }
    }
}

fn remove_one_cheat_edge(cheat_edges: &mut FxHashMap<u32, Vec<WalkEdge>>, from: u32, to: u32) {
    let Some(edges) = cheat_edges.get_mut(&from) else {
        return;
    };
    if let Some(pos) = edges.iter().position(|e| e.target == to) {
        edges.swap_remove(pos);
    }
    if edges.is_empty() {
        cheat_edges.remove(&from);
    }
}

fn ensure_connected_point_on_map(map_data: &mut MapData, point: Point2<f32>) -> u32 {
    let key = point_key(point);
    for (local, node) in map_data.nodes.iter().enumerate() {
        if !node.is_hub() && point_key(node.point) == key {
            return local as u32;
        }
    }

    // Connect to the containing CDT cell vertices so the new endpoint joins the local walkable component.
    let anchors: Vec<u32> = match map_data.grid.locate(point) {
        PositionInTriangulation::OnVertex(v) => {
            vec![map_data.grid.vertex(v).data().local_node]
        }
        PositionInTriangulation::OnEdge(e) => {
            let edge = map_data.grid.directed_edge(e);
            vec![edge.from().data().local_node, edge.to().data().local_node]
        }
        PositionInTriangulation::OnFace(f) => map_data
            .grid
            .face(f)
            .vertices()
            .into_iter()
            .map(|v| v.data().local_node)
            .collect(),
        PositionInTriangulation::OutsideOfConvexHull(_)
        | PositionInTriangulation::NoTriangulation => Vec::new(),
    };

    let new_local = map_data.nodes.len() as u32;
    map_data.nodes.push(MapNode {
        point,
        hub_idx: NO_HUB,
        is_town_source: false,
    });
    for anchor_local in anchors {
        let anchor_pos = map_data.nodes[anchor_local as usize].point;
        let dist = dist_points_f32(anchor_pos, point);
        map_data
            .cheat_edges
            .entry(new_local)
            .or_default()
            .push(WalkEdge {
                target: anchor_local,
                dist,
            });
        map_data
            .cheat_edges
            .entry(anchor_local)
            .or_default()
            .push(WalkEdge {
                target: new_local,
                dist,
            });
    }
    new_local
}
