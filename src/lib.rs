use petgraph::graph::NodeIndex;
use serde::{Deserialize, Serialize};
use serde_wasm_bindgen::from_value;
use wasm_bindgen::JsValue;
use wasm_bindgen::prelude::wasm_bindgen;

pub mod g;
pub use crate::g::*;

mod geometry;
mod pathfinding;
mod prepare;
mod state;
mod walkability;
mod wasm;
mod within;

use crate::state::{MapPoint, PathfinderState, read_default_pathfinder, write_default_pathfinder};
use crate::wasm::{PreparedWorldInputs, SingleMapInputs};

#[wasm_bindgen(typescript_custom_section)]
const TS_APPEND_CONTENT: &'static str = r#"
import type { GData, ItemKey, MapKey } from "typed-adventureland";

export interface PathNode {
  map: MapKey;
  x: number;
  y: number;
  method: "move" | "town" | "door" | "transport" | "enter" | "leave";
  spawn?: number;
  key?: ItemKey;
}

export interface SafeWalkPoint {
  map: MapKey;
  x: number;
  y: number;
}

export function addCheatPath(
  map: MapKey,
  x_from: number,
  y_from: number,
  x_to: number,
  y_to: number,
): void;

export function removeCheatPath(
  map: MapKey,
  x_from: number,
  y_from: number,
  x_to: number,
  y_to: number,
): boolean;

export function canWalkPath(
  map: MapKey,
  x_from: number,
  y_from: number,
  x_to: number,
  y_to: number,
): boolean;

export function clear(): void;

export function findClosestWalkable(
  map: MapKey,
  x: number,
  y: number,
  maxDistance?: number,
): SafeWalkPoint | null;

export interface PathOptions {
  /** How fast your character can walk. */
  speed?: number;
  /** Maps that this path may not enter, pass through, or end on. */
  avoidMaps?: MapKey[];
  /** Whether to avoid using town warps. Defaults to false. */
  avoidTown?: boolean;
  /** Stop once within this distance of the target (even if the exact destination is unwalkable). */
  getWithin?: number;
  /** Item keys available to unlock key-gated doors. Omit to allow all key doors. */
  keys?: ItemKey[];
  /** Active instance ID at the starting position (such as `character.in`). */
  fromInstance?: string;
  /** Target instance ID at the destination when routing to a specific dungeon room. */
  toInstance?: string;
}

export function getPath(
  map_from: MapKey,
  x_from: number,
  y_from: number,
  map_to: MapKey,
  x_to: number,
  y_to: number,
  options?: PathOptions,
): PathNode[] | null;

export function getSafeWalkTo(
  map: MapKey,
  x_from: number,
  y_from: number,
  x_to: number,
  y_to: number,
): SafeWalkPoint | null;

export function isWalkable(map: MapKey, x: number, y: number): boolean;

export function prepare(g: GData, exclude_maps?: MapKey[]): void;

export function prepareMap(g: GData, map: MapKey): boolean;

export function removeMap(map: MapKey): void;

export class Pathfinder {
  constructor();
  free(): void;
  addCheatPath(
    map: MapKey,
    x_from: number,
    y_from: number,
    x_to: number,
    y_to: number,
  ): void;
  removeCheatPath(
    map: MapKey,
    x_from: number,
    y_from: number,
    x_to: number,
    y_to: number,
  ): boolean;
  canWalkPath(
    map: MapKey,
    x_from: number,
    y_from: number,
    x_to: number,
    y_to: number,
  ): boolean;
  clear(): void;
  findClosestWalkable(
    map: MapKey,
    x: number,
    y: number,
    maxDistance?: number,
  ): SafeWalkPoint | null;
  getPath(
    map_from: MapKey,
    x_from: number,
    y_from: number,
    map_to: MapKey,
    x_to: number,
    y_to: number,
    options?: PathOptions,
  ): PathNode[] | null;
  getSafeWalkTo(
    map: MapKey,
    x_from: number,
    y_from: number,
    x_to: number,
    y_to: number,
  ): SafeWalkPoint | null;
  isWalkable(map: MapKey, x: number, y: number): boolean;
  prepare(g: GData, exclude_maps?: MapKey[]): void;
  prepareMap(g: GData, map: MapKey): boolean;
  removeMap(map: MapKey): void;
}"#;

#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct PathOptions {
    #[serde(default)]
    pub speed: Option<f32>,
    #[serde(default, rename = "avoidMaps")]
    pub avoid_maps: Option<Vec<String>>,
    #[serde(default, rename = "avoidTown")]
    pub avoid_town: Option<bool>,
    #[serde(default, rename = "getWithin")]
    pub get_within: Option<f32>,
    #[serde(default)]
    pub keys: Option<Vec<String>>,
    #[serde(default, rename = "fromInstance")]
    pub from_instance: Option<String>,
    #[serde(default, rename = "toInstance")]
    pub to_instance: Option<String>,
}

#[derive(Serialize, Deserialize, Clone, Debug, PartialEq)]
pub struct SafeWalkPoint {
    pub map: String,
    pub x: f32,
    pub y: f32,
}

#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum PathMethod {
    Move,
    Town,
    Door,
    Transport,
    Enter,
    Leave,
}

#[derive(Serialize, Clone, Debug, PartialEq)]
pub struct PathNode {
    pub map: String,
    pub x: f32,
    pub y: f32,
    pub method: PathMethod,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub spawn: Option<u8>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub key: Option<String>,
}

fn parse_excluded_maps(exclude_maps: Option<JsValue>) -> Result<Vec<String>, JsValue> {
    match exclude_maps {
        Some(v) if !v.is_null() && !v.is_undefined() => from_value(v).map_err(JsValue::from),
        _ => Ok(Vec::new()),
    }
}

fn parse_js_path_options(options: Option<JsValue>) -> Result<Option<PathOptions>, JsValue> {
    match options {
        Some(v) if !v.is_null() && !v.is_undefined() => {
            if let Some(s) = v.as_f64() {
                Ok(Some(PathOptions {
                    speed: Some(s as f32),
                    ..Default::default()
                }))
            } else {
                let parsed: PathOptions = from_value(v).map_err(JsValue::from)?;
                Ok(Some(parsed))
            }
        }
        _ => Ok(None),
    }
}

fn to_nullable_js_value<T: Serialize>(value: Option<T>) -> Result<JsValue, JsValue> {
    match value {
        Some(v) => serde_wasm_bindgen::to_value(&v).map_err(JsValue::from),
        None => Ok(JsValue::NULL),
    }
}

#[wasm_bindgen(skip_typescript)]
pub struct Pathfinder(PathfinderState);

impl Default for Pathfinder {
    fn default() -> Self {
        Self::new()
    }
}

#[wasm_bindgen]
impl Pathfinder {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        Self(PathfinderState::new())
    }

    pub fn clear(&mut self) {
        self.0.clear();
    }

    #[wasm_bindgen(js_name = addCheatPath)]
    pub fn add_cheat_path(&mut self, map: &str, x1: f32, y1: f32, x2: f32, y2: f32) {
        self.0.add_cheat_path(map, x1, y1, x2, y2);
    }

    #[wasm_bindgen(js_name = removeCheatPath)]
    pub fn remove_cheat_path(&mut self, map: &str, x1: f32, y1: f32, x2: f32, y2: f32) -> bool {
        self.0.remove_cheat_path(map, x1, y1, x2, y2)
    }

    #[wasm_bindgen(js_name = prepare)]
    pub fn prepare_js(
        &mut self,
        g_js: JsValue,
        exclude_maps: Option<JsValue>,
    ) -> Result<(), JsValue> {
        let excluded_maps = parse_excluded_maps(exclude_maps)?;
        let world = crate::wasm::extract_prepared_world(&g_js, &excluded_maps)?;
        self.apply_prepared_world(world);
        Ok(())
    }

    #[wasm_bindgen(js_name = prepareMap)]
    pub fn prepare_map_js(&mut self, g_js: JsValue, map_name: &str) -> Result<bool, JsValue> {
        let inputs = crate::wasm::extract_single_map(&g_js, map_name)?;
        Ok(self.apply_single_map(map_name, inputs))
    }

    #[wasm_bindgen(js_name = removeMap)]
    pub fn remove_map(&mut self, map_name: &str) {
        self.0.remove_map(map_name);
    }

    #[allow(clippy::too_many_arguments)]
    #[wasm_bindgen(js_name = getPath)]
    pub fn get_path_js(
        &self,
        map_from_name: &str,
        x_from: f32,
        y_from: f32,
        map_to_name: &str,
        x_to: f32,
        y_to: f32,
        options: Option<JsValue>,
    ) -> Result<JsValue, JsValue> {
        let options = parse_js_path_options(options)?;
        let path = self.get_path_nodes(
            map_from_name,
            x_from,
            y_from,
            map_to_name,
            x_to,
            y_to,
            options.as_ref(),
        );
        to_nullable_js_value(path)
    }

    #[wasm_bindgen(js_name = findClosestWalkable)]
    pub fn find_closest_walkable_js(
        &self,
        map_name: &str,
        x: f32,
        y: f32,
        max_distance: Option<f32>,
    ) -> Result<JsValue, JsValue> {
        to_nullable_js_value(self.find_closest_walkable(map_name, x, y, max_distance))
    }

    #[wasm_bindgen(js_name = isWalkable)]
    pub fn is_walkable(&self, map_name: &str, x: f32, y: f32) -> bool {
        self.0.is_walkable(map_name, x, y)
    }

    #[wasm_bindgen(js_name = canWalkPath)]
    pub fn can_walk_path(&self, map_name: &str, x1: f32, y1: f32, x2: f32, y2: f32) -> bool {
        self.0.can_walk_path(map_name, x1, y1, x2, y2)
    }

    #[wasm_bindgen(js_name = getSafeWalkTo)]
    pub fn get_safe_walk_to_js(
        &self,
        map_name: &str,
        x_from: f32,
        y_from: f32,
        x_to: f32,
        y_to: f32,
    ) -> Result<JsValue, JsValue> {
        to_nullable_js_value(self.get_safe_walk_node(map_name, x_from, y_from, x_to, y_to))
    }
}

impl Pathfinder {
    fn apply_prepared_world(&mut self, world: PreparedWorldInputs) {
        let selected = world
            .maps
            .iter()
            .map(|(name, map, geometry)| (name.as_str(), map, geometry));
        self.0
            .prepare_selected_maps(selected, world.transporter_places);
    }

    fn apply_single_map(&mut self, map_name: &str, inputs: Option<SingleMapInputs>) -> bool {
        let Some(inputs) = inputs else {
            if self.0.map_indices.contains_key(map_name) {
                self.0.remove_map(map_name);
            }
            return false;
        };
        self.0
            .prepare_single_map(
                map_name,
                &inputs.map,
                &inputs.geometry,
                inputs.transporter_places.as_ref(),
            )
            .is_some()
    }

    pub fn prepare_data(&mut self, g: &GData, excluded_maps: &[String]) {
        self.0.prepare_data(g, excluded_maps);
    }

    pub fn prepare_map(&mut self, g: &GData, map_name: &str) -> Option<()> {
        self.0.prepare_map(g, map_name)
    }

    pub fn get_closest_node(&self, map_name: &str, x: f32, y: f32) -> Option<NodeIndex> {
        self.0.find_closest_node(MapPoint::new(map_name, x, y))
    }

    #[allow(clippy::too_many_arguments)]
    pub fn get_path_nodes(
        &self,
        map_from_name: &str,
        x_from: f32,
        y_from: f32,
        map_to_name: &str,
        x_to: f32,
        y_to: f32,
        options: Option<&PathOptions>,
    ) -> Option<Vec<PathNode>> {
        self.0.get_path_nodes(
            MapPoint::new(map_from_name, x_from, y_from),
            MapPoint::new(map_to_name, x_to, y_to),
            options,
        )
    }

    pub fn find_closest_walkable(
        &self,
        map_name: &str,
        x: f32,
        y: f32,
        max_distance: Option<f32>,
    ) -> Option<SafeWalkPoint> {
        self.0.find_closest_walkable(map_name, x, y, max_distance)
    }

    pub fn get_safe_walk_node(
        &self,
        map_name: &str,
        x_from: f32,
        y_from: f32,
        x_to: f32,
        y_to: f32,
    ) -> Option<SafeWalkPoint> {
        self.0
            .get_safe_walk_node(map_name, x_from, y_from, x_to, y_to)
    }
}

#[wasm_bindgen(js_name = addCheatPath, skip_typescript)]
pub fn add_cheat_path(map: &str, x1: f32, y1: f32, x2: f32, y2: f32) {
    write_default_pathfinder().add_cheat_path(map, x1, y1, x2, y2);
}

#[wasm_bindgen(js_name = removeCheatPath, skip_typescript)]
pub fn remove_cheat_path(map: &str, x1: f32, y1: f32, x2: f32, y2: f32) -> bool {
    write_default_pathfinder().remove_cheat_path(map, x1, y1, x2, y2)
}

#[wasm_bindgen(skip_typescript)]
pub fn clear() {
    write_default_pathfinder().clear();
}

pub fn get_closest_node(map_name: &str, x: f32, y: f32) -> Option<NodeIndex> {
    read_default_pathfinder().get_closest_node(map_name, x, y)
}

pub fn prepare_map(g: &GData, map_name: &str) -> Option<()> {
    write_default_pathfinder().prepare_map(g, map_name)
}

#[wasm_bindgen(js_name = prepareMap, skip_typescript)]
pub fn prepare_map_wasm(g_js: JsValue, map_name: &str) -> Result<bool, JsValue> {
    // Parse JS inputs before acquiring the write lock so JS getters cannot re-enter under lock
    let inputs = crate::wasm::extract_single_map(&g_js, map_name)?;
    Ok(write_default_pathfinder().apply_single_map(map_name, inputs))
}

#[wasm_bindgen(js_name = removeMap, skip_typescript)]
pub fn remove_map(map_name: &str) {
    write_default_pathfinder().remove_map(map_name);
}

#[wasm_bindgen(skip_typescript)]
pub fn prepare(g_js: JsValue, exclude_maps: Option<JsValue>) -> Result<(), JsValue> {
    let excluded_maps = parse_excluded_maps(exclude_maps)?;
    let world = crate::wasm::extract_prepared_world(&g_js, &excluded_maps)?;
    write_default_pathfinder().apply_prepared_world(world);
    Ok(())
}

pub fn get_path_nodes(
    map_from_name: &str,
    x_from: f32,
    y_from: f32,
    map_to_name: &str,
    x_to: f32,
    y_to: f32,
    options: Option<&PathOptions>,
) -> Option<Vec<PathNode>> {
    read_default_pathfinder().get_path_nodes(
        map_from_name,
        x_from,
        y_from,
        map_to_name,
        x_to,
        y_to,
        options,
    )
}

#[wasm_bindgen(js_name = getPath, skip_typescript)]
pub fn get_path(
    map_from_name: &str,
    x_from: f32,
    y_from: f32,
    map_to_name: &str,
    x_to: f32,
    y_to: f32,
    options: Option<JsValue>,
) -> Result<JsValue, JsValue> {
    let options = parse_js_path_options(options)?;
    let path = get_path_nodes(
        map_from_name,
        x_from,
        y_from,
        map_to_name,
        x_to,
        y_to,
        options.as_ref(),
    );
    to_nullable_js_value(path)
}

pub fn find_closest_walkable(
    map_name: &str,
    x: f32,
    y: f32,
    max_distance: Option<f32>,
) -> Option<SafeWalkPoint> {
    read_default_pathfinder().find_closest_walkable(map_name, x, y, max_distance)
}

#[wasm_bindgen(js_name = findClosestWalkable, skip_typescript)]
pub fn find_closest_walkable_wasm(
    map_name: &str,
    x: f32,
    y: f32,
    max_distance: Option<f32>,
) -> Result<JsValue, JsValue> {
    to_nullable_js_value(find_closest_walkable(map_name, x, y, max_distance))
}

#[wasm_bindgen(js_name = isWalkable, skip_typescript)]
pub fn is_walkable(map_name: &str, x: f32, y: f32) -> bool {
    read_default_pathfinder().is_walkable(map_name, x, y)
}

#[wasm_bindgen(js_name = canWalkPath, skip_typescript)]
pub fn can_walk_path(map_name: &str, x1: f32, y1: f32, x2: f32, y2: f32) -> bool {
    read_default_pathfinder().can_walk_path(map_name, x1, y1, x2, y2)
}

pub fn get_safe_walk_node(
    map_name: &str,
    x_from: f32,
    y_from: f32,
    x_to: f32,
    y_to: f32,
) -> Option<SafeWalkPoint> {
    read_default_pathfinder().get_safe_walk_node(map_name, x_from, y_from, x_to, y_to)
}

#[wasm_bindgen(js_name = getSafeWalkTo, skip_typescript)]
pub fn get_safe_walk_to(
    map_name: &str,
    x_from: f32,
    y_from: f32,
    x_to: f32,
    y_to: f32,
) -> Result<JsValue, JsValue> {
    to_nullable_js_value(get_safe_walk_node(map_name, x_from, y_from, x_to, y_to))
}
