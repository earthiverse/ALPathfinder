#![allow(dead_code)]

use alpathfinder::Pathfinder;
use alpathfinder::g::{GData, GDoor, GGeometry, GMap, GMapNpc, GNpc};
use std::collections::HashMap;

pub struct WorldBuilder {
    g: GData,
}

impl Default for WorldBuilder {
    fn default() -> Self {
        Self::new()
    }
}

impl WorldBuilder {
    pub fn new() -> Self {
        Self {
            g: GData::default(),
        }
    }

    pub fn open_map(self, name: &str, spawns: &[[f32; 2]]) -> Self {
        self.wall_map(name, spawns, &[], &[])
    }

    pub fn wall_map(
        mut self,
        name: &str,
        spawns: &[[f32; 2]],
        x_lines: &[[i32; 3]],
        y_lines: &[[i32; 3]],
    ) -> Self {
        self.g.maps.insert(
            name.to_string(),
            GMap {
                spawns: spawns.to_vec().into_boxed_slice(),
                ..Default::default()
            },
        );
        self.g
            .geometry
            .insert(name.to_string(), geometry_from_lines(x_lines, y_lines));
        self
    }

    pub fn map_with_doors(
        mut self,
        name: &str,
        spawns: &[[f32; 2]],
        x_lines: &[[i32; 3]],
        y_lines: &[[i32; 3]],
        doors: Vec<GDoor>,
    ) -> Self {
        self.g.maps.insert(
            name.to_string(),
            GMap {
                spawns: spawns.to_vec().into_boxed_slice(),
                doors,
                ..Default::default()
            },
        );
        self.g
            .geometry
            .insert(name.to_string(), geometry_from_lines(x_lines, y_lines));
        self
    }

    pub fn map_with_npcs(
        mut self,
        name: &str,
        spawns: &[[f32; 2]],
        x_lines: &[[i32; 3]],
        y_lines: &[[i32; 3]],
        npcs: Vec<GMapNpc>,
    ) -> Self {
        self.g.maps.insert(
            name.to_string(),
            GMap {
                spawns: spawns.to_vec().into_boxed_slice(),
                npcs: Some(npcs.into_boxed_slice()),
                ..Default::default()
            },
        );
        self.g
            .geometry
            .insert(name.to_string(), geometry_from_lines(x_lines, y_lines));
        self
    }

    pub fn transporter_places(mut self, places: &[(&str, u8)]) -> Self {
        let mut map = HashMap::new();
        for &(name, spawn) in places {
            map.insert(name.to_string(), spawn);
        }
        self.g
            .npcs
            .insert("transporter".to_string(), GNpc { places: Some(map) });
        self
    }

    pub fn build(self) -> GData {
        self.g
    }

    pub fn prepare(self) -> Pathfinder {
        let mut pf = Pathfinder::new();
        pf.prepare_data(&self.g, &[]);
        pf
    }
}

pub fn geometry_from_lines(x_lines: &[[i32; 3]], y_lines: &[[i32; 3]]) -> GGeometry {
    GGeometry {
        x_lines: (!x_lines.is_empty()).then(|| x_lines.to_vec()),
        y_lines: (!y_lines.is_empty()).then(|| y_lines.to_vec()),
        ..Default::default()
    }
}

pub fn door(pos: [f32; 2], size: [f32; 2], map_to: &str, spawn_to: u8, spawn_from: u8) -> GDoor {
    GDoor {
        x: pos[0],
        y: pos[1],
        width: size[0],
        height: size[1],
        map_to: map_to.to_string(),
        spawn_to,
        spawn_from,
        requires_key: false,
        key: None,
    }
}

pub fn key_door(
    pos: [f32; 2],
    size: [f32; 2],
    map_to: &str,
    spawn_to: u8,
    spawn_from: u8,
    key: &str,
) -> GDoor {
    GDoor {
        x: pos[0],
        y: pos[1],
        width: size[0],
        height: size[1],
        map_to: map_to.to_string(),
        spawn_to,
        spawn_from,
        requires_key: true,
        key: Some(key.to_string()),
    }
}

pub fn single_map_pathfinder(
    name: &str,
    spawns: &[[f32; 2]],
    x_lines: &[[i32; 3]],
    y_lines: &[[i32; 3]],
) -> Pathfinder {
    let g = WorldBuilder::new()
        .wall_map(name, spawns, x_lines, y_lines)
        .build();
    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, name)
        .unwrap_or_else(|| panic!("prepare {name}"));
    pf
}
