use alpathfinder::g::{GData, GDoor, GGeometry, GMap};
use alpathfinder::{PathMethod, PathNode, PathOptions, Pathfinder};

#[test]
fn test_door_deserialization() {
    let json = r#"{
        "name": "test_map",
        "spawns": [[0.0, 0.0]],
        "doors": [
            [100.0, 200.0, 40.0, 50.0, "winterland", 0, 1],
            [300.0, 400.0, 30.0, 30.0, "bank", 2, 3, "key", "bank_key"],
            [500.0, 600.0, 20.0, 20.0, "cave", 1, 0, "closed", "extra_arg"],
            [],
            [10.0, 20.0],
            null
        ]
    }"#;

    let map: GMap = serde_json::from_str(json).expect("Should deserialize map with doors");
    assert_eq!(
        map.doors.len(),
        3,
        "Should have parsed 3 valid doors, skipping invalid/empty ones"
    );

    // Door 1: Standard 7 elements
    let d1 = &map.doors[0];
    assert_eq!(d1.x, 100.0);
    assert_eq!(d1.y, 200.0);
    assert_eq!(d1.width, 40.0);
    assert_eq!(d1.height, 50.0);
    assert_eq!(d1.map_to, "winterland");
    assert_eq!(d1.spawn_to, 0);
    assert_eq!(d1.spawn_from, 1);
    assert!(!d1.requires_key);
    assert_eq!(d1.key, None);

    // Door 2: Key door
    let d2 = &map.doors[1];
    assert_eq!(d2.x, 300.0);
    assert_eq!(d2.y, 400.0);
    assert_eq!(d2.map_to, "bank");
    assert_eq!(d2.spawn_to, 2);
    assert_eq!(d2.spawn_from, 3);
    assert!(d2.requires_key);
    assert_eq!(d2.key.as_deref(), Some("bank_key"));

    // Door 3: Non-key flag and extra args
    let d3 = &map.doors[2];
    assert_eq!(d3.x, 500.0);
    assert_eq!(d3.y, 600.0);
    assert_eq!(d3.map_to, "cave");
    assert_eq!(d3.spawn_to, 1);
    assert_eq!(d3.spawn_from, 0);
    assert!(!d3.requires_key);
    assert_eq!(d3.key, None);
}

#[test]
fn test_single_door_deserialize() {
    let json = r#"[10.0, 20.0, 30.0, 40.0, "tunnel", 5, 6]"#;
    let door: GDoor = serde_json::from_str(json).expect("Direct GDoor deserialize");
    assert_eq!(door.map_to, "tunnel");
    assert_eq!(door.spawn_to, 5);
    assert_eq!(door.spawn_from, 6);

    let invalid_json = r#"[10.0, 20.0]"#;
    let err = serde_json::from_str::<GDoor>(invalid_json);
    assert!(err.is_err());
}

#[test]
fn test_gdata_deserializes_live_coordinate_tuples_and_minimal_fields() {
    let json = r#"{
        "maps": {
            "main": {
                "spawns": [[0, 0, 0, 100], [-85.5, -389.25, 3]],
                "npcs": [
                    { "id": "fisherman", "position": [-1572, 552, 1] },
                    { "id": "pvp", "positions": [[325, 499, 1], [10, 20]] }
                ]
            }
        },
        "geometry": {
            "main": {
                "x_lines": [[100, -50, 50]]
            }
        }
    }"#;

    let g: GData = serde_json::from_str(json).expect("Should deserialize live-shaped GData");
    let main = &g.maps["main"];
    assert_eq!(main.name, "");
    assert!(main.doors.is_empty());
    assert_eq!(main.spawns.as_ref(), &[[0.0, 0.0], [-85.5, -389.25]]);

    let npcs = main.npcs.as_ref().expect("Expected npcs");
    assert_eq!(npcs[0].position, Some([-1572.0, 552.0]));
    assert_eq!(
        npcs[1].positions.as_deref(),
        Some(&[[325.0, 499.0], [10.0, 20.0]][..])
    );

    // Reject coordinate arrays shorter than 2 elements
    let short_spawn = r#"{ "spawns": [[10.0]] }"#;
    assert!(serde_json::from_str::<GMap>(short_spawn).is_err());
}

fn build_key_door_world() -> GData {
    let mut g = GData::default();

    let cave = GMap {
        spawns: vec![[0.0, 0.0], [40.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 40.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "crypt".to_string(),
            spawn_to: 0,
            spawn_from: 1,
            requires_key: true,
            key: Some("cryptkey".to_string()),
        }],
        ..Default::default()
    };
    g.maps.insert("cave".to_string(), cave);
    g.geometry.insert(
        "cave".to_string(),
        GGeometry {
            x_lines: Some(vec![[100, -50, 50]]),
            ..Default::default()
        },
    );

    let crypt = GMap {
        spawns: vec![[0.0, 0.0], [30.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("crypt".to_string(), crypt);
    g.geometry.insert(
        "crypt".to_string(),
        GGeometry {
            x_lines: Some(vec![[100, -50, 50]]),
            ..Default::default()
        },
    );

    g
}

#[test]
fn test_omitted_keys_allows_locked_door() {
    let g = build_key_door_world();
    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    let default_path = pf
        .get_path_nodes("cave", 0.0, 0.0, "crypt", 30.0, 0.0, None)
        .expect("Omitted options should allow locked doors");
    let enter_step = default_path
        .iter()
        .find(|n| n.method == PathMethod::Enter)
        .expect("Expected enter step into crypt");
    assert_eq!(
        enter_step,
        &PathNode {
            map: "crypt".to_string(),
            x: 0.0,
            y: 0.0,
            method: PathMethod::Enter,
            spawn: Some(0),
            key: Some("cryptkey".to_string()),
        }
    );

    let none_keys_opts = PathOptions {
        speed: Some(60.0),
        ..Default::default()
    };
    let none_keys_path =
        pf.get_path_nodes("cave", 0.0, 0.0, "crypt", 30.0, 0.0, Some(&none_keys_opts));
    assert!(none_keys_path.is_some());
}

#[test]
fn test_missing_key_blocks_locked_door() {
    let mut g = build_key_door_world();
    // Add a second locked door with no key name to verify unnamed key gates are also blocked
    g.maps.get_mut("cave").unwrap().doors.push(GDoor {
        x: 40.0,
        y: 0.0,
        width: 10.0,
        height: 10.0,
        map_to: "unnamed_vault".to_string(),
        spawn_to: 0,
        spawn_from: 1,
        requires_key: true,
        key: None,
    });
    g.maps.insert(
        "unnamed_vault".to_string(),
        GMap {
            spawns: vec![[0.0, 0.0]].into_boxed_slice(),
            ..Default::default()
        },
    );
    g.geometry
        .insert("unnamed_vault".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    let empty_keys = PathOptions {
        keys: Some(vec![]),
        ..Default::default()
    };
    assert_eq!(
        pf.get_path_nodes("cave", 0.0, 0.0, "crypt", 30.0, 0.0, Some(&empty_keys)),
        None
    );
    assert_eq!(
        pf.get_path_nodes(
            "cave",
            0.0,
            0.0,
            "unnamed_vault",
            0.0,
            0.0,
            Some(&empty_keys)
        ),
        None
    );

    let wrong_key = PathOptions {
        keys: Some(vec!["tombkey".to_string()]),
        ..Default::default()
    };
    assert_eq!(
        pf.get_path_nodes("cave", 0.0, 0.0, "crypt", 30.0, 0.0, Some(&wrong_key)),
        None
    );
}

#[test]
fn test_matching_key_unlocks_locked_door() {
    let g = build_key_door_world();
    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    let opts = PathOptions {
        keys: Some(vec!["tombkey".to_string(), "cryptkey".to_string()]),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("cave", 0.0, 0.0, "crypt", 30.0, 0.0, Some(&opts))
        .expect("Matching key should unlock crypt door");

    assert_eq!(path.last().unwrap().map, "crypt");
    assert_eq!(path.last().unwrap().x, 30.0);
    assert!(
        path.iter()
            .any(|n| n.method == PathMethod::Enter && n.key.as_deref() == Some("cryptkey"))
    );
}

#[test]
fn test_missing_key_reroutes_through_unlocked_detour() {
    let mut g = GData::default();

    // Start map offers a 20px key-locked shortcut to finish_map and a 1000px unlocked detour
    let start_map = GMap {
        spawns: vec![[0.0, 0.0], [20.0, 0.0]].into_boxed_slice(),
        doors: vec![
            GDoor {
                x: 20.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "finish_map".to_string(),
                spawn_to: 0,
                spawn_from: 1,
                requires_key: true,
                key: Some("shortcut_key".to_string()),
            },
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "detour_map".to_string(),
                spawn_to: 0,
                spawn_from: 0,
                requires_key: false,
                key: None,
            },
        ],
        ..Default::default()
    };
    g.maps.insert("start_map".to_string(), start_map);
    g.geometry
        .insert("start_map".to_string(), GGeometry::default());

    let detour_map = GMap {
        spawns: vec![[0.0, 0.0], [1000.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 1000.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "finish_map".to_string(),
            spawn_to: 0,
            spawn_from: 1,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("detour_map".to_string(), detour_map);
    g.geometry
        .insert("detour_map".to_string(), GGeometry::default());

    let finish_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("finish_map".to_string(), finish_map);
    g.geometry
        .insert("finish_map".to_string(), GGeometry::default());

    // Load finish_map last via prepare_map to exercise incoming exit key_gate wiring as well
    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "start_map").unwrap();
    pf.prepare_map(&g, "detour_map").unwrap();
    pf.prepare_map(&g, "finish_map").unwrap();

    let with_key = PathOptions {
        speed: Some(80.0),
        keys: Some(vec!["shortcut_key".to_string()]),
        ..Default::default()
    };
    let shortcut_path = pf
        .get_path_nodes(
            "start_map",
            0.0,
            0.0,
            "finish_map",
            0.0,
            0.0,
            Some(&with_key),
        )
        .expect("Expected direct shortcut when holding shortcut_key");
    assert!(!shortcut_path.iter().any(|n| n.map == "detour_map"));
    assert!(shortcut_path.iter().any(|n| n.method == PathMethod::Enter));

    let no_keys = PathOptions {
        speed: Some(80.0),
        keys: Some(vec![]),
        ..Default::default()
    };
    let detour_path = pf
        .get_path_nodes(
            "start_map",
            0.0,
            0.0,
            "finish_map",
            0.0,
            0.0,
            Some(&no_keys),
        )
        .expect("Expected unlocked detour when missing shortcut_key");
    assert!(detour_path.iter().any(|n| n.map == "detour_map"));
    assert!(detour_path.iter().all(|n| n.method != PathMethod::Enter));
}

#[test]
fn test_nested_locked_doors_require_every_key() {
    let mut g = GData::default();

    g.maps.insert(
        "cave".to_string(),
        GMap {
            spawns: vec![[0.0, 0.0]].into_boxed_slice(),
            doors: vec![GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "outer_crypt".to_string(),
                spawn_to: 0,
                spawn_from: 0,
                requires_key: true,
                key: Some("outer_key".to_string()),
            }],
            ..Default::default()
        },
    );
    g.geometry.insert("cave".to_string(), GGeometry::default());

    g.maps.insert(
        "outer_crypt".to_string(),
        GMap {
            spawns: vec![[0.0, 0.0], [50.0, 0.0]].into_boxed_slice(),
            doors: vec![GDoor {
                x: 50.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "inner_crypt".to_string(),
                spawn_to: 0,
                spawn_from: 1,
                requires_key: true,
                key: Some("inner_key".to_string()),
            }],
            ..Default::default()
        },
    );
    g.geometry
        .insert("outer_crypt".to_string(), GGeometry::default());

    g.maps.insert(
        "inner_crypt".to_string(),
        GMap {
            spawns: vec![[0.0, 0.0]].into_boxed_slice(),
            ..Default::default()
        },
    );
    g.geometry
        .insert("inner_crypt".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    let outer_only = PathOptions {
        keys: Some(vec!["outer_key".to_string()]),
        ..Default::default()
    };
    assert!(
        pf.get_path_nodes(
            "cave",
            0.0,
            0.0,
            "outer_crypt",
            50.0,
            0.0,
            Some(&outer_only)
        )
        .is_some()
    );
    assert_eq!(
        pf.get_path_nodes("cave", 0.0, 0.0, "inner_crypt", 0.0, 0.0, Some(&outer_only)),
        None
    );

    let both_keys = PathOptions {
        keys: Some(vec!["outer_key".to_string(), "inner_key".to_string()]),
        ..Default::default()
    };
    let full_path = pf
        .get_path_nodes("cave", 0.0, 0.0, "inner_crypt", 0.0, 0.0, Some(&both_keys))
        .expect("Holding both keys should reach inner_crypt");
    let used_keys: Vec<&str> = full_path.iter().filter_map(|n| n.key.as_deref()).collect();
    assert_eq!(used_keys, vec!["outer_key", "inner_key"]);
}

#[test]
fn test_missing_key_blocks_get_within_across_locked_door() {
    let g = build_key_door_world();
    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    let blocked_opts = PathOptions {
        get_within: Some(15.0),
        keys: Some(vec![]),
        ..Default::default()
    };
    assert_eq!(
        pf.get_path_nodes("cave", 0.0, 0.0, "crypt", 30.0, 0.0, Some(&blocked_opts)),
        None
    );

    let allowed_opts = PathOptions {
        get_within: Some(15.0),
        keys: Some(vec!["cryptkey".to_string()]),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("cave", 0.0, 0.0, "crypt", 30.0, 0.0, Some(&allowed_opts))
        .expect("Expected getWithin path into crypt when holding cryptkey");
    let last = path.last().unwrap();
    assert_eq!(last.map, "crypt");
    assert!((last.x - 15.0).abs() < 1e-3);
}

#[test]
fn test_door_uses_door_x_and_skips_bad_spawn_from() {
    let mut g = GData::default();

    // Door sits at x = 100 while spawn_from sits at x = 0; bad door with spawn_from = 99 should be skipped
    let main_map = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0], [0.0, 100.0], [100.0, 100.0]].into_boxed_slice(),
        doors: vec![
            GDoor {
                x: 100.0,
                y: 0.0,
                width: 20.0,
                height: 20.0,
                map_to: "cave".to_string(),
                spawn_to: 0,
                spawn_from: 0,
                requires_key: false,
                key: None,
            },
            GDoor {
                x: 50.0,
                y: 50.0,
                width: 10.0,
                height: 10.0,
                map_to: "cave".to_string(),
                spawn_to: 0,
                spawn_from: 99,
                requires_key: false,
                key: None,
            },
        ],
        ..Default::default()
    };
    g.maps.insert("main".to_string(), main_map);
    g.geometry.insert("main".to_string(), GGeometry::default());

    g.maps.insert(
        "cave".to_string(),
        GMap {
            spawns: vec![[0.0, 0.0]].into_boxed_slice(),
            ..Default::default()
        },
    );
    g.geometry.insert("cave".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    // Map still loaded despite one malformed door
    assert!(pf.is_walkable("main", 50.0, 50.0));

    // Starting at (100, 0) right at door.x steps directly through the door without walking back to spawn 0
    let from_door = pf
        .get_path_nodes("main", 100.0, 0.0, "cave", 0.0, 0.0, None)
        .expect("Expected direct door transition at door.x");
    assert_eq!(from_door.len(), 1);
    assert_eq!(from_door[0].method, PathMethod::Door);
    assert_eq!(from_door[0].map, "cave");
}

#[test]
fn test_transporter_inside_wall_still_wires_floor_nodes() {
    use alpathfinder::g::{GMapNpc, GNpc};
    use std::collections::HashMap;

    let mut g = GData::default();
    // Transporter sits inside the horizontal wall at y = 0 (unwalkable), while spawn at (0, 50) is within 150px
    g.maps.insert(
        "hub".to_string(),
        GMap {
            spawns: vec![[0.0, 50.0], [200.0, 50.0], [100.0, 200.0]].into_boxed_slice(),
            npcs: Some(
                vec![GMapNpc {
                    id: "transporter".to_string(),
                    position: Some([0.0, 0.0]),
                    positions: None,
                }]
                .into_boxed_slice(),
            ),
            ..Default::default()
        },
    );
    g.geometry.insert(
        "hub".to_string(),
        GGeometry {
            y_lines: Some(vec![[0, -100, 100]]),
            ..Default::default()
        },
    );
    g.maps.insert(
        "dest".to_string(),
        GMap {
            spawns: vec![[10.0, 20.0]].into_boxed_slice(),
            ..Default::default()
        },
    );
    g.geometry.insert("dest".to_string(), GGeometry::default());
    g.npcs.insert(
        "transporter".to_string(),
        GNpc {
            places: Some(HashMap::from([("dest".to_string(), 0)])),
        },
    );

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    assert!(!pf.is_walkable("hub", 0.0, 0.0));
    let path = pf
        .get_path_nodes("hub", 0.0, 50.0, "dest", 10.0, 20.0, None)
        .expect("Expected transport from walkable floor within 150px of wall-mounted transporter");
    assert_eq!(path.len(), 1);
    assert_eq!(path[0].method, PathMethod::Transport);
    assert_eq!(path[0].map, "dest");
}
