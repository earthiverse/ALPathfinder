use std::collections::HashMap;

use rustc_hash::FxHashSet;
use serde_wasm_bindgen::from_value;
use wasm_bindgen::prelude::wasm_bindgen;
use wasm_bindgen::{JsError, JsValue};

use crate::g::{GGeometry, GMap};
use crate::prepare::has_transporter_npc;

#[wasm_bindgen]
extern "C" {
    #[wasm_bindgen(js_namespace = Reflect, js_name = get, catch)]
    fn js_reflect_get(target: &JsValue, key: &str) -> Result<JsValue, JsValue>;

    #[wasm_bindgen(js_namespace = Object, js_name = hasOwn)]
    fn js_object_has_own(target: &JsValue, key: &str) -> bool;

    #[wasm_bindgen(js_namespace = Object, js_name = keys, catch)]
    fn js_object_keys(target: &JsValue) -> Result<JsValue, JsValue>;

    #[wasm_bindgen(js_namespace = Array, js_name = isArray)]
    fn js_is_array(value: &JsValue) -> bool;
}

#[wasm_bindgen(inline_js = r#"
function packLineArray(lines, label, out, offset) {
  for (let i = 0; i < lines.length; i++) {
    const line = lines[i];
    if (!Array.isArray(line) || line.length !== 3) {
      throw new TypeError(`Expected ${label} entry to be a 3-element array`);
    }
    const a = line[0];
    const b = line[1];
    const c = line[2];
    if (!Number.isInteger(a) || !Number.isInteger(b) || !Number.isInteger(c)) {
      throw new TypeError(`Expected ${label} coordinates to be integers`);
    }
    if (
      a < -2147483648 || a > 2147483647 ||
      b < -2147483648 || b > 2147483647 ||
      c < -2147483648 || c > 2147483647
    ) {
      throw new RangeError(`${label} coordinate out of 32-bit integer range`);
    }
    out[offset++] = a;
    out[offset++] = b;
    out[offset++] = c;
  }
  return offset;
}

export function packGeometryLines(geom) {
  if (geom === null || typeof geom !== "object" || Array.isArray(geom)) {
    throw new TypeError("Expected geometry to be an object");
  }
  const xLines = Object.hasOwn(geom, "x_lines") ? geom.x_lines : undefined;
  const yLines = Object.hasOwn(geom, "y_lines") ? geom.y_lines : undefined;
  if (xLines !== undefined && xLines !== null && !Array.isArray(xLines)) {
    throw new TypeError("Expected geometry.x_lines to be an array");
  }
  if (yLines !== undefined && yLines !== null && !Array.isArray(yLines)) {
    throw new TypeError("Expected geometry.y_lines to be an array");
  }
  const xLen = xLines ? xLines.length : 0;
  const yLen = yLines ? yLines.length : 0;
  const out = new Int32Array(2 + (xLen + yLen) * 3);
  out[0] = xLen;
  out[1] = yLen;
  let offset = 2;
  if (xLines) {
    offset = packLineArray(xLines, "geometry.x_lines", out, offset);
  }
  if (yLines) {
    packLineArray(yLines, "geometry.y_lines", out, offset);
  }
  return out;
}

export function pickMapFields(map) {
  if (map === null || typeof map !== "object" || Array.isArray(map)) {
    throw new TypeError("Expected map to be an object");
  }
  const out = {};
  if (Object.hasOwn(map, "name") && map.name !== undefined && map.name !== null) {
    out.name = map.name;
  }
  if (Object.hasOwn(map, "ignore") && map.ignore !== undefined && map.ignore !== null) {
    out.ignore = map.ignore;
  }
  if (Object.hasOwn(map, "spawns") && map.spawns !== undefined && map.spawns !== null) {
    out.spawns = map.spawns;
  }
  if (Object.hasOwn(map, "doors") && map.doors !== undefined && map.doors !== null) {
    out.doors = map.doors;
  }
  if (Object.hasOwn(map, "npcs") && map.npcs !== undefined && map.npcs !== null) {
    if (!Array.isArray(map.npcs)) {
      throw new TypeError("Expected map.npcs to be an array");
    }
    const transporters = [];
    for (let i = 0; i < map.npcs.length; i++) {
      const npc = map.npcs[i];
      if (npc !== null && typeof npc === "object" && npc.id === "transporter") {
        const slim = { id: "transporter" };
        if (npc.position !== undefined && npc.position !== null) {
          slim.position = npc.position;
        }
        if (npc.positions !== undefined && npc.positions !== null) {
          slim.positions = npc.positions;
        }
        transporters.push(slim);
      }
    }
    if (transporters.length > 0) {
      out.npcs = transporters;
    }
  }
  return out;
}
"#)]
extern "C" {
    #[wasm_bindgen(js_name = packGeometryLines, catch)]
    fn js_pack_geometry_lines(geom: &JsValue) -> Result<Vec<i32>, JsValue>;

    #[wasm_bindgen(js_name = pickMapFields, catch)]
    fn js_pick_map_fields(map: &JsValue) -> Result<JsValue, JsValue>;
}

pub(crate) struct SingleMapInputs {
    pub(crate) map: GMap,
    pub(crate) geometry: GGeometry,
    pub(crate) transporter_places: Option<HashMap<String, u8>>,
}

pub(crate) struct PreparedWorldInputs {
    pub(crate) maps: Vec<(String, GMap, GGeometry)>,
    pub(crate) transporter_places: Option<HashMap<String, u8>>,
}

struct GContainers {
    maps_js: JsValue,
    geometry_js: JsValue,
    npcs_js: JsValue,
}

fn extract_g_containers(g_js: &JsValue) -> Result<GContainers, JsValue> {
    ensure_plain_object(g_js, "G")?;

    let maps_js = js_reflect_get(g_js, "maps")?;
    ensure_plain_object(&maps_js, "G.maps")?;

    let geometry_js = js_reflect_get(g_js, "geometry")?;
    ensure_plain_object(&geometry_js, "G.geometry")?;

    let npcs_js = js_reflect_get(g_js, "npcs")?;
    if !npcs_js.is_undefined() && !npcs_js.is_null() {
        ensure_plain_object(&npcs_js, "G.npcs")?;
    }

    Ok(GContainers {
        maps_js,
        geometry_js,
        npcs_js,
    })
}

pub(crate) fn ensure_plain_object(value: &JsValue, label: &str) -> Result<(), JsValue> {
    if value.is_null() || !value.is_object() || js_is_array(value) {
        return Err(JsValue::from(JsError::new(&format!(
            "Expected {label} to be an object"
        ))));
    }
    Ok(())
}

pub(crate) fn get_own_property(target: &JsValue, key: &str) -> Result<Option<JsValue>, JsValue> {
    // Guard with Object.hasOwn so inherited Object.prototype keys like "toString" return None
    if !js_object_has_own(target, key) {
        return Ok(None);
    }
    let value = js_reflect_get(target, key)?;
    if value.is_undefined() || value.is_null() {
        return Ok(None);
    }
    Ok(Some(value))
}

fn decode_packed_geometry(packed: &[i32]) -> Result<GGeometry, JsValue> {
    if packed.len() < 2 {
        return Err(JsValue::from(JsError::new(
            "Invalid packed geometry buffer",
        )));
    }
    let x_len = usize::try_from(packed[0])
        .map_err(|_| JsValue::from(JsError::new("Invalid x_lines count")))?;
    let y_len = usize::try_from(packed[1])
        .map_err(|_| JsValue::from(JsError::new("Invalid y_lines count")))?;
    let expected_len = x_len
        .checked_add(y_len)
        .and_then(|n| n.checked_mul(3))
        .and_then(|n| n.checked_add(2))
        .ok_or_else(|| JsValue::from(JsError::new("Packed geometry size overflow")))?;
    if packed.len() != expected_len {
        return Err(JsValue::from(JsError::new(
            "Packed geometry length mismatch",
        )));
    }

    let x_end = 2 + x_len * 3;
    let x_lines = (x_len > 0).then(|| packed[2..x_end].as_chunks::<3>().0.to_vec());
    let y_lines = (y_len > 0).then(|| packed[x_end..].as_chunks::<3>().0.to_vec());

    Ok(GGeometry {
        x_lines,
        y_lines,
        ..Default::default()
    })
}

fn extract_map_and_geometry(
    map_js: &JsValue,
    geom_js: &JsValue,
) -> Result<(GMap, GGeometry), JsValue> {
    let slim_map_js = js_pick_map_fields(map_js)?;
    let map: GMap = from_value(slim_map_js).map_err(JsValue::from)?;

    // Pack wall lines into a single Int32Array in JS to avoid per-line Serde boundary crossings
    let packed_geom = js_pack_geometry_lines(geom_js)?;
    let geometry = decode_packed_geometry(&packed_geom)?;

    Ok((map, geometry))
}

pub(crate) fn extract_transporter_places(
    npcs_js: &JsValue,
) -> Result<Option<HashMap<String, u8>>, JsValue> {
    if npcs_js.is_undefined() || npcs_js.is_null() {
        return Ok(None);
    }
    let Some(transporter_js) = get_own_property(npcs_js, "transporter")? else {
        return Ok(None);
    };
    ensure_plain_object(&transporter_js, "G.npcs.transporter")?;
    let Some(places_js) = get_own_property(&transporter_js, "places")? else {
        return Ok(None);
    };
    let places: HashMap<String, u8> = from_value(places_js).map_err(JsValue::from)?;
    Ok(Some(places))
}

pub(crate) fn extract_single_map(
    g_js: &JsValue,
    map_name: &str,
) -> Result<Option<SingleMapInputs>, JsValue> {
    let containers = extract_g_containers(g_js)?;

    let Some(map_js) = get_own_property(&containers.maps_js, map_name)? else {
        return Ok(None);
    };
    let Some(map_geom_js) = get_own_property(&containers.geometry_js, map_name)? else {
        return Ok(None);
    };

    let (map, geometry) = extract_map_and_geometry(&map_js, &map_geom_js)?;

    let transporter_places = if has_transporter_npc(&map) {
        extract_transporter_places(&containers.npcs_js)?
    } else {
        None
    };

    Ok(Some(SingleMapInputs {
        map,
        geometry,
        transporter_places,
    }))
}

pub(crate) fn extract_prepared_world(
    g_js: &JsValue,
    excluded_maps: &[String],
) -> Result<PreparedWorldInputs, JsValue> {
    let containers = extract_g_containers(g_js)?;
    let transporter_places = extract_transporter_places(&containers.npcs_js)?;

    let excluded: FxHashSet<&str> = excluded_maps.iter().map(String::as_str).collect();
    let keys_js = js_object_keys(&containers.maps_js)?;
    let map_names: Vec<String> = from_value(keys_js).map_err(JsValue::from)?;

    let mut maps = Vec::with_capacity(map_names.len());
    for map_name in map_names {
        // Skip excluded maps before reading G.maps[map_name] or G.geometry[map_name]
        if excluded.contains(map_name.as_str()) {
            continue;
        }

        let Some(map_js) = get_own_property(&containers.maps_js, &map_name)? else {
            continue;
        };
        ensure_plain_object(&map_js, &format!("G.maps.{map_name}"))?;

        // Check ignore flag before touching doors, spawns, or G.geometry[map_name]
        if let Some(ignore_js) = get_own_property(&map_js, "ignore")? {
            let is_ignored: bool = from_value(ignore_js).map_err(JsValue::from)?;
            if is_ignored {
                continue;
            }
        }

        let Some(geom_js) = get_own_property(&containers.geometry_js, &map_name)? else {
            continue;
        };

        let (map, geometry) = extract_map_and_geometry(&map_js, &geom_js)?;
        maps.push((map_name, map, geometry));
    }

    Ok(PreparedWorldInputs {
        maps,
        transporter_places,
    })
}
