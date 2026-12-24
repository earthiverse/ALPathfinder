use alpathfinder::g::{GData, GDoor, GGeometry, GMap, GMapNpc, GNpc};
use alpathfinder::{
    PathMethod, Pathfinder, add_cheat_path, can_walk_path, clear, get_closest_node, get_path_nodes,
    get_safe_walk_node, is_walkable, prepare_map, remove_map,
};
use std::collections::HashMap;

#[test]
fn test_zone_map_leave_transition() {
    let mut g = GData::default();

    let main_map = GMap {
        spawns: vec![[10.0, 20.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), main_map);
    let main_geom = GGeometry {
        x_lines: Some(vec![[100, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), main_geom);

    let cave_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("zone_cave_1".to_string(), cave_map);
    let cave_geom = GGeometry {
        x_lines: Some(vec![[100, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("zone_cave_1".to_string(), cave_geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");
    pf.prepare_map(&g, "zone_cave_1")
        .expect("prepare zone_cave_1");

    assert!(pf.is_walkable("zone_cave_1", 0.0, 0.0));

    let path = pf
        .get_path_nodes("zone_cave_1", 0.0, 0.0, "main", 10.0, 20.0, None)
        .expect("Should find path out of zone_cave_1");

    assert!(
        path.iter()
            .any(|node| node.method == PathMethod::Leave && node.spawn == Some(0)),
        "Expected path from zone_ to main to use leave to spawn 0"
    );
    let last = path.last().unwrap();
    assert_eq!((last.map.as_str(), last.x, last.y), ("main", 10.0, 20.0));
}

#[test]
fn test_remove_map_cleans_up_reloads_and_out_of_order_loads() {
    let mut g = GData::default();

    let map_a = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 0.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "map_b".to_string(),
            spawn_to: 0,
            spawn_from: 0,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("map_a".to_string(), map_a);
    let geom_a = GGeometry {
        x_lines: Some(vec![[100, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("map_a".to_string(), geom_a);

    let map_b = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("map_b".to_string(), map_b);
    let geom_b = GGeometry {
        x_lines: Some(vec![[100, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("map_b".to_string(), geom_b);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "map_a").expect("prepare map_a");
    pf.prepare_map(&g, "map_b").expect("prepare map_b");

    assert!(pf.is_walkable("map_b", 0.0, 0.0));
    assert!(
        pf.get_path_nodes("map_a", 0.0, 0.0, "map_b", 0.0, 0.0, None)
            .is_some()
    );

    pf.remove_map("nonexistent");
    pf.remove_map("map_b");

    assert!(!pf.is_walkable("map_b", 0.0, 0.0));
    assert!(
        pf.get_path_nodes("map_a", 0.0, 0.0, "map_b", 0.0, 0.0, None)
            .is_none()
    );
    assert!(
        pf.get_path_nodes("map_b", 0.0, 0.0, "map_a", 0.0, 0.0, None)
            .is_none()
    );

    // Re-preparing map_b restores incoming doors from already-loaded map_a
    pf.prepare_map(&g, "map_b").expect("re-prepare map_b");
    assert!(pf.is_walkable("map_b", 0.0, 0.0));
    assert!(
        pf.get_path_nodes("map_a", 0.0, 0.0, "map_b", 0.0, 0.0, None)
            .is_some(),
        "Re-preparing map_b should restore incoming doors from map_a"
    );

    // Out-of-order loading: load map_a alone first, then map_b later
    pf.clear();
    pf.prepare_map(&g, "map_a").expect("prepare map_a alone");
    assert!(
        pf.get_path_nodes("map_a", 0.0, 0.0, "map_b", 0.0, 0.0, None)
            .is_none()
    );
    pf.prepare_map(&g, "map_b")
        .expect("prepare map_b afterwards");
    assert!(
        pf.get_path_nodes("map_a", 0.0, 0.0, "map_b", 0.0, 0.0, None)
            .is_some(),
        "Preparing map_b after map_a should wire map_a's pending door into map_b"
    );
}

#[test]
fn test_dynamic_cheat_path_reload_and_zone_churn() {
    let mut g = GData::default();

    let main_map = GMap {
        spawns: vec![[0.0, 0.0], [200.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), main_map);
    let main_geom = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), main_geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");
    assert!(
        pf.get_path_nodes("main", 5.0, 0.0, "main", 195.0, 0.0, None)
            .is_none()
    );

    // Add cheat path AFTER prepare_map using non-spawn coordinates
    pf.add_cheat_path("main", 40.0, 0.0, 60.0, 0.0);
    let dynamic_route = pf
        .get_path_nodes("main", 5.0, 0.0, "main", 195.0, 0.0, None)
        .expect("Should route across wall via dynamically wired cheat path");
    assert_eq!(dynamic_route.last().unwrap().x, 195.0);

    // Reloading main via prepare_map must preserve and re-wire the cheat path
    pf.prepare_map(&g, "main").expect("reload main");
    let reloaded_route = pf
        .get_path_nodes("main", 5.0, 0.0, "main", 195.0, 0.0, None)
        .expect("Should route across wall via cheat path preserved across reload");
    assert_eq!(reloaded_route.last().unwrap().x, 195.0);

    // Churn 30 temporary zone maps to verify slot reuse and clean removal
    for i in 0..30 {
        let zone_name = format!("zone_temp_{i}");
        let zmap = GMap {
            spawns: vec![[0.0, 0.0]].into_boxed_slice(),
            ..Default::default()
        };
        let zgeom = GGeometry {
            x_lines: Some(vec![[100, -100, 100]]),
            ..Default::default()
        };
        g.maps.insert(zone_name.clone(), zmap);
        g.geometry.insert(zone_name.clone(), zgeom);

        pf.prepare_map(&g, &zone_name).expect("prepare zone");
        assert!(
            pf.get_path_nodes(&zone_name, 0.0, 0.0, "main", 0.0, 0.0, None)
                .is_some()
        );
        pf.remove_map(&zone_name);
        assert!(
            pf.get_path_nodes(&zone_name, 0.0, 0.0, "main", 0.0, 0.0, None)
                .is_none()
        );
    }
}

#[test]
fn test_isolated_pathfinder_instances() {
    let mut g_a = GData::default();
    let main_a = GMap {
        spawns: vec![[0.0, 0.0], [200.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g_a.maps.insert("main".to_string(), main_a);
    let main_geom_a = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g_a.geometry.insert("main".to_string(), main_geom_a);

    let zone_a = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g_a.maps.insert("zone_a".to_string(), zone_a);
    let zone_geom_a = GGeometry {
        x_lines: Some(vec![[100, -100, 100]]),
        ..Default::default()
    };
    g_a.geometry.insert("zone_a".to_string(), zone_geom_a);

    let mut g_b = GData::default();
    let main_b = GMap {
        spawns: vec![[0.0, 0.0], [200.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g_b.maps.insert("main".to_string(), main_b);
    let main_geom_b = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g_b.geometry.insert("main".to_string(), main_geom_b);

    let mut pf_a = Pathfinder::new();
    let mut pf_b = Pathfinder::new();

    pf_a.prepare_data(&g_a, &[]);
    pf_a.add_cheat_path("main", 40.0, 0.0, 60.0, 0.0);
    pf_b.prepare_map(&g_b, "main").expect("prepare pf_b main");

    assert!(pf_a.is_walkable("zone_a", 0.0, 0.0));
    assert!(!pf_b.is_walkable("zone_a", 0.0, 0.0));

    assert!(
        pf_a.get_path_nodes("main", 5.0, 0.0, "main", 195.0, 0.0, None)
            .is_some()
    );
    assert!(
        pf_b.get_path_nodes("main", 5.0, 0.0, "main", 195.0, 0.0, None)
            .is_none()
    );

    assert!(pf_a.get_closest_node("main", 5.0, 0.0).is_some());
    assert!(pf_a.can_walk_path("main", 40.0, 0.0, 60.0, 0.0));
    assert!(!pf_b.can_walk_path("main", 40.0, 0.0, 60.0, 0.0));

    let safe = pf_b
        .get_safe_walk_node("main", 0.0, 0.0, 100.0, 0.0)
        .expect("safe walk point on pf_b");
    assert!(safe.x <= 41.0 + 1e-3);

    pf_a.remove_map("zone_a");
    assert!(!pf_a.is_walkable("zone_a", 0.0, 0.0));

    pf_a.clear();
    assert!(!pf_a.is_walkable("main", 0.0, 0.0));
    assert!(pf_b.is_walkable("main", 0.0, 0.0));
}

#[test]
fn test_global_wrappers_lifecycle() {
    clear();

    let mut g = GData::default();
    let main_map = GMap {
        spawns: vec![[0.0, 0.0], [200.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), main_map);
    let main_geom = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), main_geom);

    assert_eq!(prepare_map(&g, "main"), Some(()));
    assert!(is_walkable("main", 0.0, 0.0));
    assert!(can_walk_path("main", 0.0, 0.0, 20.0, 0.0));
    assert!(get_closest_node("main", 5.0, 0.0).is_some());
    assert!(get_safe_walk_node("main", 0.0, 0.0, 20.0, 0.0).is_some());
    assert_eq!(
        get_path_nodes("main", 5.0, 0.0, "main", 195.0, 0.0, None),
        None
    );

    add_cheat_path("main", 40.0, 0.0, 60.0, 0.0);
    assert!(get_path_nodes("main", 5.0, 0.0, "main", 195.0, 0.0, None).is_some());

    remove_map("main");
    assert!(!is_walkable("main", 0.0, 0.0));

    clear();
}

fn build_main_with_transporter() -> GData {
    let mut g = GData::default();

    let main_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        npcs: Some(
            vec![GMapNpc {
                id: "transporter".to_string(),
                position: Some([0.0, 0.0]),
                positions: None,
            }]
            .into_boxed_slice(),
        ),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), main_map);
    g.geometry.insert(
        "main".to_string(),
        GGeometry {
            x_lines: Some(vec![[100, -100, 100]]),
            ..Default::default()
        },
    );

    g
}

fn build_transporter_world(include_places: bool) -> GData {
    let mut g = build_main_with_transporter();

    let winterland_map = GMap {
        spawns: vec![[10.0, 20.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("winterland".to_string(), winterland_map);
    g.geometry.insert(
        "winterland".to_string(),
        GGeometry {
            x_lines: Some(vec![[100, -100, 100]]),
            ..Default::default()
        },
    );

    if include_places {
        let places = HashMap::from([("winterland".to_string(), 0), ("main".to_string(), 0)]);
        g.npcs.insert(
            "transporter".to_string(),
            GNpc {
                places: Some(places),
            },
        );
    }

    g
}

#[test]
fn test_reload_keeps_cached_transporter_places() {
    let world_g = build_transporter_world(true);

    let mut pf = Pathfinder::new();
    pf.prepare_data(&world_g, &[]);

    let initial_path = pf
        .get_path_nodes("main", 0.0, 0.0, "winterland", 10.0, 20.0, None)
        .expect("Expected transporter route after prepare_data");
    assert!(
        initial_path
            .iter()
            .any(|node| node.method == PathMethod::Transport)
    );

    // Reload main alone without NPC definitions to verify cached transporter destinations persist.
    let main_only_g = build_main_with_transporter();

    assert_eq!(pf.prepare_map(&main_only_g, "main"), Some(()));

    let reloaded_path = pf
        .get_path_nodes("main", 0.0, 0.0, "winterland", 10.0, 20.0, None)
        .expect("Expected transporter route after reloading main without npcs");
    assert!(
        reloaded_path
            .iter()
            .any(|node| node.method == PathMethod::Transport)
    );
    let last = reloaded_path.last().unwrap();
    assert_eq!(
        (last.map.as_str(), last.x, last.y),
        ("winterland", 10.0, 20.0)
    );
}

#[test]
fn test_clear_resets_cached_transporter_places() {
    let world_g = build_transporter_world(true);

    let mut pf = Pathfinder::new();
    pf.prepare_data(&world_g, &[]);
    pf.clear();

    let no_places_g = build_transporter_world(false);
    assert_eq!(pf.prepare_map(&no_places_g, "main"), Some(()));
    assert_eq!(pf.prepare_map(&no_places_g, "winterland"), Some(()));

    assert_eq!(
        pf.get_path_nodes("main", 0.0, 0.0, "winterland", 10.0, 20.0, None),
        None
    );
}

#[test]
fn test_zone_leave_skips_walk_to_spawn() {
    let mut g = GData::default();

    let main_map = GMap {
        spawns: vec![[10.0, 20.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), main_map);
    g.geometry.insert(
        "main".to_string(),
        GGeometry {
            x_lines: Some(vec![[-500, -500, 500], [500, -500, 500]]),
            ..Default::default()
        },
    );

    let zone_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("zone_cave_1".to_string(), zone_map);
    g.geometry.insert(
        "zone_cave_1".to_string(),
        GGeometry {
            x_lines: Some(vec![[-500, -500, 500], [500, -500, 500]]),
            ..Default::default()
        },
    );

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    // Leaving zone_cave_1 from an off-vertex point must not walk to (0, 0) first
    let leave_path = pf
        .get_path_nodes("zone_cave_1", 200.0, 150.0, "main", 10.0, 20.0, None)
        .expect("Expected zone leave path");
    assert_eq!(leave_path.len(), 1);
    assert_eq!(leave_path[0].method, PathMethod::Leave);
    assert_eq!(leave_path[0].map, "main");
}

#[test]
fn test_door_start_omits_zero_length_move() {
    let mut g = GData::default();

    let main_map = GMap {
        spawns: vec![[10.0, 20.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 10.0,
            y: 20.0,
            width: 10.0,
            height: 10.0,
            map_to: "cave".to_string(),
            spawn_to: 0,
            spawn_from: 0,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("main".to_string(), main_map);
    g.geometry.insert(
        "main".to_string(),
        GGeometry {
            x_lines: Some(vec![[-500, -500, 500], [500, -500, 500]]),
            ..Default::default()
        },
    );

    let cave_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("cave".to_string(), cave_map);
    g.geometry.insert(
        "cave".to_string(),
        GGeometry {
            x_lines: Some(vec![[100, -100, 100]]),
            ..Default::default()
        },
    );

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    // Starting right on a door vertex skips the zero-distance move on main
    let on_door_path = pf
        .get_path_nodes("main", 10.0, 20.0, "cave", 0.0, 0.0, None)
        .expect("Expected direct door transition");
    assert_eq!(on_door_path.len(), 1);
    assert_eq!(on_door_path[0].method, PathMethod::Door);
    assert_eq!(on_door_path[0].map, "cave");

    // Starting away from the door still walks into door range before entering
    let walk_to_door_path = pf
        .get_path_nodes("main", 200.0, 20.0, "cave", 0.0, 0.0, None)
        .expect("Expected walk then door transition");
    assert_eq!(walk_to_door_path.len(), 2);
    assert_eq!(walk_to_door_path[0].map, "main");
    assert_eq!(walk_to_door_path[0].method, PathMethod::Move);
    assert_eq!(walk_to_door_path[1].map, "cave");
    assert_eq!(walk_to_door_path[1].method, PathMethod::Door);
}

#[test]
fn test_transporter_hub_blocks_local_walk_shortcut() {
    let mut g = GData::default();

    // A wall at y = 0 splits (0, -80) from (0, 80), while both points sit inside the transporter's 150px radius
    let main_map = GMap {
        spawns: vec![[0.0, -80.0], [0.0, 80.0]].into_boxed_slice(),
        npcs: Some(
            vec![GMapNpc {
                id: "transporter".to_string(),
                position: Some([0.0, -20.0]),
                positions: None,
            }]
            .into_boxed_slice(),
        ),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), main_map);
    g.geometry.insert(
        "main".to_string(),
        GGeometry {
            y_lines: Some(vec![[0, -500, 500]]),
            x_lines: Some(vec![[-400, -400, 400], [400, -400, 400]]),
            ..Default::default()
        },
    );

    let winterland_map = GMap {
        spawns: vec![[10.0, 20.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("winterland".to_string(), winterland_map);
    g.geometry
        .insert("winterland".to_string(), GGeometry::default());

    g.npcs.insert(
        "transporter".to_string(),
        GNpc {
            places: Some(HashMap::from([("winterland".to_string(), 0)])),
        },
    );

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    // Check that the one-way transporter hub cannot bridge the two sealed rooms on main
    let avoid_town = alpathfinder::PathOptions {
        avoid_town: Some(true),
        ..Default::default()
    };
    assert_eq!(
        pf.get_path_nodes("main", 0.0, -80.0, "main", 0.0, 80.0, Some(&avoid_town)),
        None
    );

    // Check that cross-map transport from inside the 150px radius still routes through the hub
    let transport_path = pf
        .get_path_nodes(
            "main",
            0.0,
            -80.0,
            "winterland",
            10.0,
            20.0,
            Some(&avoid_town),
        )
        .expect("Expected cross-map path through transporter hub");
    assert_eq!(transport_path.len(), 1);
    assert_eq!(transport_path[0].map, "winterland");
    assert_eq!(transport_path[0].method, PathMethod::Transport);
}

#[test]
fn test_removed_map_slot_reuse_does_not_leak_portals() {
    let mut g = GData::default();

    g.maps.insert(
        "hub".to_string(),
        GMap {
            spawns: vec![[0.0, 0.0]].into_boxed_slice(),
            doors: vec![GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "old_dest".to_string(),
                spawn_to: 0,
                spawn_from: 0,
                requires_key: false,
                key: None,
            }],
            ..Default::default()
        },
    );
    g.geometry.insert("hub".to_string(), GGeometry::default());

    for name in ["old_dest", "new_dest"] {
        g.maps.insert(
            name.to_string(),
            GMap {
                spawns: vec![[0.0, 0.0]].into_boxed_slice(),
                ..Default::default()
            },
        );
        g.geometry.insert(name.to_string(), GGeometry::default());
    }

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "hub").expect("prepare hub");
    pf.prepare_map(&g, "old_dest").expect("prepare old_dest");
    assert!(
        pf.get_path_nodes("hub", 0.0, 0.0, "old_dest", 0.0, 0.0, None)
            .is_some()
    );

    // Removing old_dest frees its map slot; loading new_dest reuses that slot without inheriting old portals
    pf.remove_map("old_dest");
    pf.prepare_map(&g, "new_dest").expect("prepare new_dest");
    assert_eq!(
        pf.get_path_nodes("hub", 0.0, 0.0, "new_dest", 0.0, 0.0, None),
        None
    );
    assert_eq!(
        pf.get_path_nodes("hub", 0.0, 0.0, "old_dest", 0.0, 0.0, None),
        None
    );
}

#[test]
fn test_concurrent_path_queries_share_pathfinder_safely() {
    let mut g = GData::default();
    g.maps.insert(
        "main".to_string(),
        GMap {
            spawns: vec![
                [-200.0, -200.0],
                [200.0, -200.0],
                [200.0, 200.0],
                [-200.0, 200.0],
            ]
            .into_boxed_slice(),
            ..Default::default()
        },
    );
    g.geometry.insert(
        "main".to_string(),
        GGeometry {
            x_lines: Some(vec![[0, -100, 100]]),
            ..Default::default()
        },
    );

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    std::thread::scope(|scope| {
        for _ in 0..4 {
            scope.spawn(|| {
                for _ in 0..25 {
                    let path = pf
                        .get_path_nodes("main", -100.0, 0.0, "main", 100.0, 0.0, None)
                        .expect("Expected path around center wall");
                    let last = path.last().unwrap();
                    assert_eq!((last.x, last.y), (100.0, 0.0));
                }
            });
        }
    });
}
