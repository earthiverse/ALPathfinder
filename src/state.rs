use rustc_hash::{FxBuildHasher, FxHashMap, FxHashSet};
use spade::{ConstrainedDelaunayTriangulation, HasPosition, HierarchyHintGenerator, Point2};
use std::collections::HashMap;
use std::sync::{LazyLock, Mutex, RwLock, RwLockReadGuard, RwLockWriteGuard};

use crate::geometry::dist_points_f32;
use crate::pathfinding::{AstarScratch, NavmeshScratch};

pub(crate) const DEFAULT_SPEED: f32 = 50.0;
pub(crate) const DOOR_COST: f32 = 0.812;
pub(crate) const ENTER_COST: f32 = 0.812;
pub(crate) const LEAVE_COST: f32 = 0.812;
pub(crate) const TRANSPORT_COST: f32 = 3.2;
pub(crate) const TOWN_WARP_COST: f32 = 3.812;
pub(crate) const BANK_PENALTY: f32 = 120.0; // Discourage routing through bank maps unless start or goal is a bank

pub(crate) const NO_HUB: u32 = u32::MAX;

/// Opaque handle identifying a graph node on a prepared map.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct NodeId {
    pub(crate) map_id: u32,
    pub(crate) local: u32,
}

impl NodeId {
    #[inline]
    pub(crate) const fn new(map_id: usize, local: u32) -> Self {
        Self {
            map_id: map_id as u32,
            local,
        }
    }
}

#[inline]
pub(crate) fn point_key(point: Point2<f32>) -> [u32; 2] {
    // Normalize -0.0 to +0.0 so equal coordinates hash identically.
    [(point.x + 0.0).to_bits(), (point.y + 0.0).to_bits()]
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct MapPoint<'a> {
    pub(crate) map: &'a str,
    pub(crate) point: Point2<f32>,
}

impl<'a> MapPoint<'a> {
    #[inline]
    pub(crate) fn new(map: &'a str, x: f32, y: f32) -> Self {
        Self {
            map,
            point: Point2::new(x, y),
        }
    }

    #[inline]
    pub(crate) fn is_finite(self) -> bool {
        self.point.x.is_finite() && self.point.y.is_finite()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct CdtVertex {
    pub(crate) point: Point2<f32>,
    pub(crate) local_node: u32,
}

impl HasPosition for CdtVertex {
    type Scalar = f32;

    #[inline]
    fn position(&self) -> Point2<f32> {
        self.point
    }
}

pub(crate) type Cdt =
    ConstrainedDelaunayTriangulation<CdtVertex, (), EdgeData, (), HierarchyHintGenerator<f32>>;

#[derive(Debug, Clone, Default)]
pub(crate) struct EdgeData {
    pub(crate) reachable: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct MapNode {
    pub(crate) point: Point2<f32>,
    pub(crate) hub_idx: u32,
    pub(crate) is_town_source: bool,
}

impl MapNode {
    #[inline]
    pub(crate) const fn is_hub(self) -> bool {
        self.hub_idx != NO_HUB
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct WalkEdge {
    pub(crate) target: u32,
    pub(crate) dist: f32,
}

#[derive(Clone, Debug)]
pub(crate) enum PortalKind {
    Door(u8),
    Transport(u8),
    Enter { spawn: u8, key: Option<String> },
    Leave(u8),
}

#[derive(Clone, Debug)]
pub(crate) struct PortalEdge {
    pub(crate) target_map_id: usize,
    pub(crate) target_node: u32,
    pub(crate) kind: PortalKind,
    pub(crate) has_bank_penalty: bool,
}

#[derive(Clone, Debug)]
pub(crate) struct ExitHub {
    pub(crate) node: u32,
    pub(crate) portals: Vec<PortalEdge>,
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct CheatPath {
    pub(crate) map: String,
    pub(crate) x1: f32,
    pub(crate) y1: f32,
    pub(crate) x2: f32,
    pub(crate) y2: f32,
}

impl CheatPath {
    pub(crate) fn normalized(map: &str, x1: f32, y1: f32, x2: f32, y2: f32) -> Option<Self> {
        if !x1.is_finite() || !y1.is_finite() || !x2.is_finite() || !y2.is_finite() {
            return None;
        }
        let p1 = Point2::new(x1 + 0.0, y1 + 0.0);
        let p2 = Point2::new(x2 + 0.0, y2 + 0.0);
        // Canonicalize endpoint order so reversed arguments match the same two-way shortcut
        let (a, b) = if p1
            .x
            .total_cmp(&p2.x)
            .then_with(|| p1.y.total_cmp(&p2.y))
            .is_le()
        {
            (p1, p2)
        } else {
            (p2, p1)
        };
        Some(Self {
            map: map.to_string(),
            x1: a.x,
            y1: a.y,
            x2: b.x,
            y2: b.y,
        })
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) enum ExitReach {
    Anywhere,
    Circle { center: Point2<f32>, radius: f32 },
    Rect { min: Point2<f32>, max: Point2<f32> },
}

impl ExitReach {
    #[inline]
    pub(crate) fn min_walk_distance(&self, point: Point2<f32>) -> f32 {
        match *self {
            Self::Anywhere => 0.0,
            Self::Circle { center, radius } => (dist_points_f32(point, center) - radius).max(0.0),
            Self::Rect { min, max } => {
                let clamped = Point2::new(point.x.clamp(min.x, max.x), point.y.clamp(min.y, max.y));
                dist_points_f32(point, clamped)
            }
        }
    }
}

#[derive(Clone, Debug)]
pub(crate) enum KeyGate {
    Unlocked,
    Required(Option<String>),
}

impl KeyGate {
    pub(crate) fn from_portal(kind: &PortalKind) -> Self {
        match kind {
            PortalKind::Enter { key, .. } => Self::Required(key.clone()),
            _ => Self::Unlocked,
        }
    }

    #[inline]
    pub(crate) fn is_allowed(&self, allowed_keys: Option<&FxHashSet<&str>>) -> bool {
        match (self, allowed_keys) {
            (Self::Unlocked, _) | (Self::Required(_), None) => true,
            (Self::Required(Some(key)), Some(keys)) => keys.contains(key.as_str()),
            (Self::Required(None), Some(_)) => false,
        }
    }
}

#[derive(Clone, Debug)]
pub(crate) struct MapExit {
    pub(crate) reach: ExitReach,
    pub(crate) target_map_id: usize,
    pub(crate) target_spawn: usize,
    pub(crate) cost: f32,
    pub(crate) has_bank_penalty: bool,
    pub(crate) key_gate: KeyGate,
}

#[derive(Clone, Debug)]
pub(crate) struct OutgoingLink {
    pub(crate) hub_idx: u32,
    pub(crate) reach: ExitReach,
    pub(crate) target_map: String,
    pub(crate) target_spawn: usize,
    pub(crate) kind: PortalKind,
    pub(crate) exit_cost: f32,
}

pub(crate) struct MapData {
    pub(crate) name: String,
    pub(crate) is_bank: bool,
    pub(crate) grid: Cdt,
    pub(crate) nodes: Vec<MapNode>,
    pub(crate) walk_offsets: Vec<u32>,
    pub(crate) walk_edges: Vec<WalkEdge>,
    pub(crate) hub_offsets: Vec<u32>,
    pub(crate) hub_targets: Vec<u32>,
    pub(crate) hubs: Vec<ExitHub>,
    pub(crate) spawn_nodes: Vec<u32>,
    pub(crate) town_spawn: Option<u32>,
    pub(crate) exits: Vec<MapExit>,
    pub(crate) outgoing_links: Vec<OutgoingLink>,
    pub(crate) cheat_edges: FxHashMap<u32, Vec<WalkEdge>>,
    pub(crate) cheat_segments: Vec<[Point2<f32>; 2]>,
    pub(crate) cheat_nodes: Vec<u32>,
}

impl MapData {
    #[inline]
    pub(crate) fn walk_edges_of(&self, local: u32) -> &[WalkEdge] {
        let idx = local as usize;
        if idx + 1 >= self.walk_offsets.len() {
            return &[];
        }
        let start = self.walk_offsets[idx] as usize;
        let end = self.walk_offsets[idx + 1] as usize;
        &self.walk_edges[start..end]
    }

    #[inline]
    pub(crate) fn hub_targets_of(&self, local: u32) -> &[u32] {
        let idx = local as usize;
        if idx + 1 >= self.hub_offsets.len() {
            return &[];
        }
        let start = self.hub_offsets[idx] as usize;
        let end = self.hub_offsets[idx + 1] as usize;
        &self.hub_targets[start..end]
    }

    #[inline]
    pub(crate) fn cheat_edges_of(&self, local: u32) -> &[WalkEdge] {
        if self.cheat_edges.is_empty() {
            return &[];
        }
        self.cheat_edges.get(&local).map_or(&[], Vec::as_slice)
    }
}

pub(crate) struct PathfinderState {
    pub(crate) maps: Vec<Option<MapData>>,
    pub(crate) map_indices: FxHashMap<String, usize>,
    pub(crate) free_map_ids: Vec<usize>,
    pub(crate) cheat_paths: Vec<CheatPath>,
    pub(crate) transporter_places: Option<HashMap<String, u8>>,
    pub(crate) astar_scratch: Mutex<AstarScratch>,
    pub(crate) navmesh_scratch: Mutex<NavmeshScratch>,
}

impl PathfinderState {
    pub(crate) fn new() -> Self {
        Self {
            maps: Vec::new(),
            map_indices: HashMap::with_hasher(FxBuildHasher),
            free_map_ids: Vec::new(),
            cheat_paths: Vec::new(),
            transporter_places: None,
            astar_scratch: Mutex::new(AstarScratch::default()),
            navmesh_scratch: Mutex::new(NavmeshScratch::default()),
        }
    }

    pub(crate) fn clear(&mut self) {
        self.reset_maps();
        self.cheat_paths.clear();
    }

    pub(crate) fn reset_maps(&mut self) {
        self.maps.clear();
        self.map_indices.clear();
        self.free_map_ids.clear();
        self.transporter_places = None;
        if let Ok(scratch) = self.astar_scratch.get_mut() {
            scratch.clear_and_shrink();
        }
        if let Ok(scratch) = self.navmesh_scratch.get_mut() {
            scratch.clear_and_shrink();
        }
    }

    pub(crate) fn map_by_id(&self, map_id: usize) -> Option<&MapData> {
        self.maps.get(map_id).and_then(Option::as_ref)
    }

    pub(crate) fn map_by_name(&self, map_name: &str) -> Option<&MapData> {
        let &map_id = self.map_indices.get(map_name)?;
        self.map_by_id(map_id)
    }

    pub(crate) fn map_is_bank(&self, map_id: usize) -> bool {
        self.map_by_id(map_id).is_some_and(|m| m.is_bank)
    }

    pub(crate) fn grid_by_id(&self, map_id: usize) -> Option<&Cdt> {
        self.map_by_id(map_id).map(|m| &m.grid)
    }

    pub(crate) fn grid_by_name(&self, map_name: &str) -> Option<&Cdt> {
        self.map_by_name(map_name).map(|m| &m.grid)
    }

    pub(crate) fn allocate_map_id(&mut self, map_name: &str) -> usize {
        let id = if let Some(reused_id) = self.free_map_ids.pop() {
            reused_id
        } else {
            let next_id = self.maps.len();
            self.maps.push(None);
            next_id
        };
        self.map_indices.insert(map_name.to_string(), id);
        id
    }

    pub(crate) fn remove_map(&mut self, map_name: &str) {
        let Some(map_id) = self.map_indices.remove(map_name) else {
            return;
        };

        // Dropping MapData frees the map's nodes, edges, hubs, and triangulation directly
        if let Some(slot) = self.maps.get_mut(map_id) {
            *slot = None;
        }
        self.free_map_ids.push(map_id);

        for map_data in self.maps.iter_mut().flatten() {
            map_data.exits.retain(|exit| exit.target_map_id != map_id);
            for hub in &mut map_data.hubs {
                hub.portals.retain(|portal| portal.target_map_id != map_id);
            }
        }
    }
}

pub(crate) static DEFAULT_PATHFINDER: LazyLock<RwLock<crate::Pathfinder>> =
    LazyLock::new(|| RwLock::new(crate::Pathfinder::new()));

pub(crate) fn read_default_pathfinder() -> RwLockReadGuard<'static, crate::Pathfinder> {
    DEFAULT_PATHFINDER.read().unwrap_or_else(|e| e.into_inner())
}

pub(crate) fn write_default_pathfinder() -> RwLockWriteGuard<'static, crate::Pathfinder> {
    DEFAULT_PATHFINDER
        .write()
        .unwrap_or_else(|e| e.into_inner())
}
