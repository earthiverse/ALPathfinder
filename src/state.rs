use petgraph::graph::{Graph, NodeIndex};
use rustc_hash::{FxBuildHasher, FxHashMap};
use spade::{ConstrainedDelaunayTriangulation, HasPosition, Point2};
use std::collections::HashMap;
use std::sync::{LazyLock, RwLock, RwLockReadGuard};

pub(crate) const BANK_PENALTY: f32 = 120.0; // Deincentivize moving through bank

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

pub(crate) type CDT = ConstrainedDelaunayTriangulation<CdtVertex, (), EdgeData>;

#[derive(Debug, Clone, Default)]
pub(crate) struct EdgeData {
    pub(crate) reachable: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Node {
    pub(crate) map_id: usize,
    pub(crate) point: Point2<f32>,
}

impl Eq for Node {}

impl std::hash::Hash for Node {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        self.map_id.hash(state);
        self.point.x.to_bits().hash(state);
        self.point.y.to_bits().hash(state);
    }
}

#[derive(Clone)]
pub(crate) enum Edge {
    WALK(f32),
    TOWN,
    DOOR(u8),
    TRANSPORT(u8),
    ENTER(Box<(u8, Option<String>)>),
    LEAVE(u8),
}

#[derive(Debug, Clone)]
pub(crate) struct CheatPath {
    pub(crate) map: String,
    pub(crate) x1: f32,
    pub(crate) y1: f32,
    pub(crate) x2: f32,
    pub(crate) y2: f32,
}

#[derive(Clone, Debug)]
pub(crate) struct MapExit {
    pub(crate) point: Point2<f32>,
    pub(crate) target_map_id: usize,
    pub(crate) cost: f32,
}

pub(crate) struct PathfinderState {
    pub(crate) graph: Graph<Node, Edge>,
    pub(crate) map_names: Vec<String>,
    pub(crate) map_is_bank: Vec<bool>,
    pub(crate) map_indices: FxHashMap<String, usize>,
    pub(crate) node_map: FxHashMap<Node, NodeIndex>,
    pub(crate) map_nodes: Vec<Vec<NodeIndex>>,
    pub(crate) map_exits: Vec<Vec<MapExit>>,
    pub(crate) map_distances: Vec<f32>,
    pub(crate) map_town_spawns: Vec<Option<NodeIndex>>,
    pub(crate) topology_dirty: bool,
    pub(crate) grids: Vec<Option<CDT>>,
    pub(crate) cheat_paths: Vec<CheatPath>,
}

impl PathfinderState {
    pub(crate) fn new() -> Self {
        Self {
            graph: Graph::new(),
            map_names: Vec::new(),
            map_is_bank: Vec::new(),
            map_indices: HashMap::with_hasher(FxBuildHasher),
            node_map: HashMap::with_hasher(FxBuildHasher),
            map_nodes: Vec::new(),
            map_exits: Vec::new(),
            map_distances: Vec::new(),
            map_town_spawns: Vec::new(),
            topology_dirty: true,
            grids: Vec::new(),
            cheat_paths: Vec::new(),
        }
    }

    pub(crate) fn grid_by_id(&self, map_id: usize) -> Option<&CDT> {
        self.grids.get(map_id).and_then(|g| g.as_ref())
    }

    pub(crate) fn grid_by_name(&self, map_name: &str) -> Option<&CDT> {
        let &map_id = self.map_indices.get(map_name)?;
        self.grid_by_id(map_id)
    }

    pub(crate) fn get_or_create_map_id(&mut self, map_name: &str) -> usize {
        if let Some(&id) = self.map_indices.get(map_name) {
            return id;
        }
        let id = self.map_names.len();
        let as_string = map_name.to_string();
        self.map_names.push(as_string.clone());
        self.map_is_bank.push(map_name.starts_with("bank"));
        self.map_indices.insert(as_string, id);
        self.map_nodes.push(Vec::new());
        self.map_exits.push(Vec::new());
        self.map_town_spawns.push(None);
        self.grids.push(None);
        id
    }

    pub(crate) fn get_or_add_node(&mut self, node: Node) -> NodeIndex {
        *self.node_map.entry(node.clone()).or_insert_with(|| {
            let map_id = node.map_id;
            let node_index = self.graph.add_node(node);
            self.map_nodes[map_id].push(node_index);
            node_index
        })
    }

    pub(crate) fn add_map_exit(&mut self, from_map_id: usize, exit: MapExit) {
        self.map_exits[from_map_id].push(exit);
        self.topology_dirty = true;
    }

    pub(crate) fn ensure_map_topology(&mut self) {
        if !self.topology_dirty {
            return;
        }

        let map_count = self.map_names.len();
        if map_count == 0 {
            self.topology_dirty = false;
            return;
        }

        let mut dist = vec![f32::INFINITY; map_count * map_count];
        for i in 0..map_count {
            dist[i * map_count + i] = 0.0;
        }

        for (from_map, map_exit_list) in self.map_exits.iter().enumerate() {
            if from_map >= map_count {
                continue;
            }
            for exit in map_exit_list {
                if exit.target_map_id < map_count {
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

pub(crate) fn read_state_with_topology() -> RwLockReadGuard<'static, PathfinderState> {
    let read = STATE.read().unwrap();
    if read.topology_dirty {
        drop(read);
        STATE.write().unwrap().ensure_map_topology();
        STATE.read().unwrap()
    } else {
        read
    }
}
