use petgraph::stable_graph::{NodeIndex, StableGraph};
use rustc_hash::{FxBuildHasher, FxHashMap, FxHashSet};
use spade::{ConstrainedDelaunayTriangulation, HasPosition, HierarchyHintGenerator, Point2};
use std::collections::HashMap;
use std::sync::{LazyLock, RwLock, RwLockReadGuard, RwLockWriteGuard};

pub(crate) const BANK_PENALTY: f32 = 120.0; // Deincentivize moving through bank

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
    pub(crate) node_index: NodeIndex,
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

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Node {
    pub(crate) map_id: usize,
    pub(crate) point: Point2<f32>,
    pub(crate) is_hub: bool,
}

impl Eq for Node {}

impl std::hash::Hash for Node {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        self.map_id.hash(state);
        point_key(self.point).hash(state);
        self.is_hub.hash(state);
    }
}

#[derive(Clone, Debug)]
pub(crate) enum Edge {
    Walk(f32),
    Hub,
    Town,
    Door(u8),
    Transport(u8),
    Enter(Box<(u8, Option<String>)>),
    Leave(u8),
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct CheatPath {
    pub(crate) map: String,
    pub(crate) x1: f32,
    pub(crate) y1: f32,
    pub(crate) x2: f32,
    pub(crate) y2: f32,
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
            Self::Circle { center, radius } => {
                let dx = point.x - center.x;
                let dy = point.y - center.y;
                ((dx * dx + dy * dy).sqrt() - radius).max(0.0)
            }
            Self::Rect { min, max } => {
                let dx = (min.x - point.x).max(point.x - max.x).max(0.0);
                let dy = (min.y - point.y).max(point.y - max.y).max(0.0);
                (dx * dx + dy * dy).sqrt()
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
    pub(crate) fn from_edge(edge: &Edge) -> Self {
        match edge {
            Edge::Enter(data) => Self::Required(data.1.clone()),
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
    pub(crate) cost: f32,
    pub(crate) has_bank_penalty: bool,
    pub(crate) key_gate: KeyGate,
}

#[derive(Clone, Debug)]
pub(crate) struct OutgoingLink {
    pub(crate) hub_node: NodeIndex,
    pub(crate) reach: ExitReach,
    pub(crate) target_map: String,
    pub(crate) target_spawn: usize,
    pub(crate) edge: Edge,
    pub(crate) exit_cost: f32,
}

pub(crate) struct MapData {
    pub(crate) name: String,
    pub(crate) is_bank: bool,
    pub(crate) grid: Cdt,
    pub(crate) nodes: Vec<NodeIndex>,
    pub(crate) hub_nodes: Vec<NodeIndex>,
    pub(crate) spawn_nodes: Vec<NodeIndex>,
    pub(crate) town_spawn: Option<NodeIndex>,
    pub(crate) exits: Vec<MapExit>,
    pub(crate) outgoing_links: Vec<OutgoingLink>,
    pub(crate) cheat_segments: Vec<[Point2<f32>; 2]>,
    pub(crate) cheat_nodes: Vec<NodeIndex>,
}

pub(crate) struct PathfinderState {
    pub(crate) graph: StableGraph<Node, Edge>,
    pub(crate) maps: Vec<Option<MapData>>,
    pub(crate) map_indices: FxHashMap<String, usize>,
    pub(crate) free_map_ids: Vec<usize>,
    pub(crate) map_distances: Vec<f32>,
    pub(crate) topology_dirty: bool,
    pub(crate) cheat_paths: Vec<CheatPath>,
    pub(crate) transporter_places: Option<HashMap<String, u8>>,
}

impl PathfinderState {
    pub(crate) fn new() -> Self {
        Self {
            graph: StableGraph::new(),
            maps: Vec::new(),
            map_indices: HashMap::with_hasher(FxBuildHasher),
            free_map_ids: Vec::new(),
            map_distances: Vec::new(),
            topology_dirty: true,
            cheat_paths: Vec::new(),
            transporter_places: None,
        }
    }

    pub(crate) fn clear(&mut self) {
        self.reset_maps();
        self.cheat_paths.clear();
    }

    pub(crate) fn reset_maps(&mut self) {
        self.graph = StableGraph::new();
        self.maps.clear();
        self.map_indices.clear();
        self.free_map_ids.clear();
        self.map_distances.clear();
        self.topology_dirty = true;
        self.transporter_places = None;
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
        self.remove_map_internal(map_name, true);
    }

    pub(crate) fn remove_map_internal(&mut self, map_name: &str, rebuild_topology: bool) {
        let Some(map_id) = self.map_indices.remove(map_name) else {
            return;
        };

        if let Some(removed) = self.maps.get_mut(map_id).and_then(Option::take) {
            for node_idx in removed.nodes {
                self.graph.remove_node(node_idx);
            }
            for hub_idx in removed.hub_nodes {
                self.graph.remove_node(hub_idx);
            }
        }
        self.free_map_ids.push(map_id);

        for map_data in self.maps.iter_mut().flatten() {
            map_data.exits.retain(|exit| exit.target_map_id != map_id);
        }

        self.topology_dirty = true;
        if rebuild_topology {
            self.ensure_map_topology();
        }
    }

    pub(crate) fn ensure_map_topology(&mut self) {
        if !self.topology_dirty {
            return;
        }

        let map_count = self.maps.len();
        if map_count == 0 {
            self.map_distances.clear();
            self.topology_dirty = false;
            return;
        }

        let mut dist = vec![f32::INFINITY; map_count * map_count];
        for i in 0..map_count {
            dist[i * map_count + i] = 0.0;
        }

        for (from_map, map_opt) in self.maps.iter().enumerate() {
            let Some(map_data) = map_opt else {
                continue;
            };
            for exit in &map_data.exits {
                if self
                    .maps
                    .get(exit.target_map_id)
                    .is_some_and(Option::is_some)
                {
                    let idx = from_map * map_count + exit.target_map_id;
                    if exit.cost < dist[idx] {
                        dist[idx] = exit.cost;
                    }
                }
            }
        }

        for k in 0..map_count {
            for i in 0..map_count {
                let ik = dist[i * map_count + k];
                if ik.is_infinite() {
                    continue;
                }
                for j in 0..map_count {
                    let kj = dist[k * map_count + j];
                    if kj.is_infinite() {
                        continue;
                    }
                    let alt = ik + kj;
                    let ij = &mut dist[i * map_count + j];
                    if alt < *ij {
                        *ij = alt;
                    }
                }
            }
        }

        self.map_distances = dist;
        self.topology_dirty = false;
    }
}

pub(crate) static STATE: LazyLock<RwLock<PathfinderState>> =
    LazyLock::new(|| RwLock::new(PathfinderState::new()));

pub(crate) fn read_state() -> RwLockReadGuard<'static, PathfinderState> {
    STATE.read().unwrap_or_else(|e| e.into_inner())
}

pub(crate) fn write_state() -> RwLockWriteGuard<'static, PathfinderState> {
    STATE.write().unwrap_or_else(|e| e.into_inner())
}

pub(crate) fn read_state_with_topology() -> RwLockReadGuard<'static, PathfinderState> {
    let read = read_state();
    if read.topology_dirty {
        drop(read);
        write_state().ensure_map_topology();
        read_state()
    } else {
        read
    }
}
