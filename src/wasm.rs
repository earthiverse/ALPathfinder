use std::collections::HashMap;

use rustc_hash::FxHashSet;
use serde_wasm_bindgen::from_value;
use wasm_bindgen::prelude::wasm_bindgen;
use wasm_bindgen::{JsError, JsValue};

use crate::g::{GGeometry, GMap, GNpc};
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

pub(crate) fn extract_transporter_places(
    npcs_js: &JsValue,
) -> Result<Option<HashMap<String, u8>>, JsValue> {
    if npcs_js.is_undefined() || npcs_js.is_null() {
        return Ok(None);
    }
    let Some(transporter_js) = get_own_property(npcs_js, "transporter")? else {
        return Ok(None);
    };
    let npc: GNpc = from_value(transporter_js).map_err(JsValue::from)?;
    Ok(npc.places)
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

    let map: GMap = from_value(map_js).map_err(JsValue::from)?;
    let geometry: GGeometry = from_value(map_geom_js).map_err(JsValue::from)?;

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

        let map: GMap = from_value(map_js).map_err(JsValue::from)?;
        let geometry: GGeometry = from_value(geom_js).map_err(JsValue::from)?;
        maps.push((map_name, map, geometry));
    }

    Ok(PreparedWorldInputs {
        maps,
        transporter_places,
    })
}
