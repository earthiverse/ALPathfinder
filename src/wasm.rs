use std::collections::HashMap;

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

    #[wasm_bindgen(js_namespace = Array, js_name = isArray)]
    fn js_is_array(value: &JsValue) -> bool;
}

pub(crate) struct SingleMapInputs {
    pub(crate) map: GMap,
    pub(crate) geometry: GGeometry,
    pub(crate) transporter_places: Option<HashMap<String, u8>>,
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
    ensure_plain_object(g_js, "G")?;

    let maps_js = js_reflect_get(g_js, "maps")?;
    ensure_plain_object(&maps_js, "G.maps")?;

    let geometry_js = js_reflect_get(g_js, "geometry")?;
    ensure_plain_object(&geometry_js, "G.geometry")?;

    let npcs_js = js_reflect_get(g_js, "npcs")?;
    if !npcs_js.is_undefined() && !npcs_js.is_null() {
        ensure_plain_object(&npcs_js, "G.npcs")?;
    }

    let Some(map_js) = get_own_property(&maps_js, map_name)? else {
        return Ok(None);
    };
    let Some(map_geom_js) = get_own_property(&geometry_js, map_name)? else {
        return Ok(None);
    };

    let map: GMap = from_value(map_js).map_err(JsValue::from)?;
    let geometry: GGeometry = from_value(map_geom_js).map_err(JsValue::from)?;

    let transporter_places = if has_transporter_npc(&map) {
        extract_transporter_places(&npcs_js)?
    } else {
        None
    };

    Ok(Some(SingleMapInputs {
        map,
        geometry,
        transporter_places,
    }))
}
