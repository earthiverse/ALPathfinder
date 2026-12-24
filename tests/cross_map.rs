use alpathfinder::g::{GData, GDoor, GGeometry, GMap, GMapNpc, GNpc};
use alpathfinder::{PathMethod, PathOptions, Pathfinder};
use std::collections::HashMap;

#[test]
fn test_cross_map_navigation_and_early_exit() {
    let mut g = GData::default();

    // Map A
    let map_a = GMap {
        spawns: vec![[0.0, 0.0], [50.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 50.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "map_b".to_string(),
            spawn_to: 0,
            spawn_from: 1,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("map_a".to_string(), map_a);
    let geom_a = GGeometry {
        x_lines: Some(vec![[100, -50, 50]]),
        ..Default::default()
    };
    g.geometry.insert("map_a".to_string(), geom_a);

    // Map B
    let map_b = GMap {
        spawns: vec![[0.0, 0.0], [50.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 50.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "map_c".to_string(),
            spawn_to: 0,
            spawn_from: 1,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("map_b".to_string(), map_b);
    let geom_b = GGeometry {
        x_lines: Some(vec![[100, -50, 50]]),
        ..Default::default()
    };
    g.geometry.insert("map_b".to_string(), geom_b);

    // Map C (Destination)
    let map_c = GMap {
        spawns: vec![[0.0, 0.0], [50.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("map_c".to_string(), map_c);
    let geom_c = GGeometry {
        x_lines: Some(vec![[100, -50, 50]]),
        ..Default::default()
    };
    g.geometry.insert("map_c".to_string(), geom_c);

    // Map D (Disconnected Island)
    let map_d = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("map_d".to_string(), map_d);
    let geom_d = GGeometry {
        x_lines: Some(vec![[100, -50, 50]]),
        ..Default::default()
    };
    g.geometry.insert("map_d".to_string(), geom_d);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "map_a").expect("prepare map_a");
    pf.prepare_map(&g, "map_b").expect("prepare map_b");
    pf.prepare_map(&g, "map_c").expect("prepare map_c");
    pf.prepare_map(&g, "map_d").expect("prepare map_d");

    // 1. Path from Map A to Map C successfully navigates through doors
    let path = pf.get_path_nodes("map_a", 0.0, 0.0, "map_c", 50.0, 0.0, None);
    assert!(
        path.is_some(),
        "Expected cross-map path from map_a to map_c"
    );
    let nodes = path.unwrap();
    assert!(!nodes.is_empty());
    assert_eq!(nodes.last().unwrap().map, "map_c");
    assert_eq!(nodes.last().unwrap().x, 50.0);

    // Verify door transitions are present in the path
    let door_nodes: Vec<_> = nodes
        .iter()
        .filter(|n| n.method == PathMethod::Door)
        .collect();
    assert!(
        door_nodes.len() >= 2,
        "Expected at least 2 door transitions (A->B, B->C)"
    );

    // 2. Disconnected map (map_a -> map_d) immediately returns None
    let unreachable = pf.get_path_nodes("map_a", 0.0, 0.0, "map_d", 0.0, 0.0, None);
    assert_eq!(
        unreachable, None,
        "Disconnected map should return None via early exit"
    );
}

#[test]
fn test_bank_penalty_routing() {
    let mut g = GData::default();

    // Map A connects to both "bank" and "map_b"
    let map_a = GMap {
        spawns: vec![[0.0, 0.0], [50.0, 0.0], [-50.0, 0.0]].into_boxed_slice(),
        doors: vec![
            GDoor {
                x: 50.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "bank".to_string(),
                spawn_to: 0,
                spawn_from: 1,
                requires_key: false,
                key: None,
            },
            GDoor {
                x: -50.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "map_b".to_string(),
                spawn_to: 0,
                spawn_from: 2,
                requires_key: false,
                key: None,
            },
        ],
        ..Default::default()
    };
    g.maps.insert("map_a".to_string(), map_a);
    let geom_a = GGeometry {
        x_lines: Some(vec![[100, -50, 50]]),
        ..Default::default()
    };
    g.geometry.insert("map_a".to_string(), geom_a);

    // Bank connects to map_c
    let bank = GMap {
        spawns: vec![[0.0, 0.0], [50.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 50.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "map_c".to_string(),
            spawn_to: 0,
            spawn_from: 1,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("bank".to_string(), bank);
    let geom_bank = GGeometry {
        x_lines: Some(vec![[100, -50, 50]]),
        ..Default::default()
    };
    g.geometry.insert("bank".to_string(), geom_bank);

    // Map B connects to map_c
    let map_b = GMap {
        spawns: vec![[0.0, 0.0], [50.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 50.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "map_c".to_string(),
            spawn_to: 0,
            spawn_from: 1,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("map_b".to_string(), map_b);
    let geom_b = GGeometry {
        x_lines: Some(vec![[100, -50, 50]]),
        ..Default::default()
    };
    g.geometry.insert("map_b".to_string(), geom_b);

    // Map C
    let map_c = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("map_c".to_string(), map_c);
    let geom_c = GGeometry {
        x_lines: Some(vec![[100, -50, 50]]),
        ..Default::default()
    };
    g.geometry.insert("map_c".to_string(), geom_c);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "map_a").expect("prepare map_a");
    pf.prepare_map(&g, "bank").expect("prepare bank");
    pf.prepare_map(&g, "map_b").expect("prepare map_b");
    pf.prepare_map(&g, "map_c").expect("prepare map_c");

    // Journey from map_a to map_c should route via map_b, avoiding the 120s bank penalty!
    let path = pf.get_path_nodes("map_a", 0.0, 0.0, "map_c", 0.0, 0.0, None);
    assert!(path.is_some());
    let nodes = path.unwrap();
    let maps_visited: Vec<&str> = nodes.iter().map(|n| n.map.as_str()).collect();
    assert!(
        !maps_visited.contains(&"bank"),
        "Path should not go through bank!"
    );
    assert!(
        maps_visited.contains(&"map_b"),
        "Path should route through map_b!"
    );
}

#[test]
fn test_bank_target_uses_faster_indirect_door() {
    let mut g = GData::default();

    // Direct door to bank lands 5000px from goal; indirect route via annex lands right at goal
    let main_map = GMap {
        spawns: vec![[0.0, 0.0], [10.0, 0.0], [-100.0, 0.0]].into_boxed_slice(),
        doors: vec![
            GDoor {
                x: 10.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "bank".to_string(),
                spawn_to: 0,
                spawn_from: 1,
                requires_key: false,
                key: None,
            },
            GDoor {
                x: -100.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "annex".to_string(),
                spawn_to: 0,
                spawn_from: 2,
                requires_key: false,
                key: None,
            },
        ],
        ..Default::default()
    };
    g.maps.insert("main".to_string(), main_map);
    g.geometry.insert("main".to_string(), GGeometry::default());

    let annex_map = GMap {
        spawns: vec![[0.0, 0.0], [50.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 50.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "bank".to_string(),
            spawn_to: 1,
            spawn_from: 1,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("annex".to_string(), annex_map);
    g.geometry.insert("annex".to_string(), GGeometry::default());

    let bank_map = GMap {
        spawns: vec![[0.0, 0.0], [5000.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("bank".to_string(), bank_map);
    g.geometry.insert("bank".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    let opts = PathOptions {
        speed: Some(50.0),
        avoid_town: Some(true),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("main", 0.0, 0.0, "bank", 5000.0, 0.0, Some(&opts))
        .expect("Expected path to bank");
    let maps_visited: Vec<&str> = path.iter().map(|n| n.map.as_str()).collect();
    assert!(maps_visited.contains(&"annex"));

    let within_opts = PathOptions {
        speed: Some(50.0),
        avoid_town: Some(true),
        get_within: Some(20.0),
        ..Default::default()
    };
    let within_path = pf
        .get_path_nodes("main", 0.0, 0.0, "bank", 5000.0, 0.0, Some(&within_opts))
        .expect("Expected within path to bank");
    let within_maps: Vec<&str> = within_path.iter().map(|n| n.map.as_str()).collect();
    assert!(within_maps.contains(&"annex"));
}

#[test]
fn test_zone_leave_ignores_origin_distance() {
    let mut g = GData::default();

    // Entering zone_dungeon at x = 2500 can immediately leave to main without walking to (0, 0)
    let entry_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        doors: vec![
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "slow_map".to_string(),
                spawn_to: 0,
                spawn_from: 0,
                requires_key: false,
                key: None,
            },
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "zone_dungeon".to_string(),
                spawn_to: 1,
                spawn_from: 0,
                requires_key: false,
                key: None,
            },
        ],
        ..Default::default()
    };
    g.maps.insert("entry".to_string(), entry_map);
    g.geometry.insert("entry".to_string(), GGeometry::default());

    let slow_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 0.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "goal".to_string(),
            spawn_to: 0,
            spawn_from: 0,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("slow_map".to_string(), slow_map);
    g.geometry
        .insert("slow_map".to_string(), GGeometry::default());

    let zone_map = GMap {
        spawns: vec![[0.0, 0.0], [2500.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("zone_dungeon".to_string(), zone_map);
    g.geometry
        .insert("zone_dungeon".to_string(), GGeometry::default());

    let main_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 0.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "goal".to_string(),
            spawn_to: 1,
            spawn_from: 0,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("main".to_string(), main_map);
    g.geometry.insert("main".to_string(), GGeometry::default());

    let goal_map = GMap {
        spawns: vec![[0.0, 0.0], [1500.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("goal".to_string(), goal_map);
    g.geometry.insert("goal".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    let opts = PathOptions {
        speed: Some(50.0),
        avoid_town: Some(true),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("entry", 0.0, 0.0, "goal", 1500.0, 0.0, Some(&opts))
        .expect("Expected path to goal");
    assert!(path.iter().any(|n| n.method == PathMethod::Leave));
}

#[test]
fn test_transporter_reach_subtracts_interaction_radius() {
    let mut g = GData::default();

    // Arrival on hub at x = 140 sits inside the transporter's 150px reach without walking to (0, 0)
    let entry_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        doors: vec![
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "slow_map".to_string(),
                spawn_to: 0,
                spawn_from: 0,
                requires_key: false,
                key: None,
            },
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "hub".to_string(),
                spawn_to: 1,
                spawn_from: 0,
                requires_key: false,
                key: None,
            },
        ],
        ..Default::default()
    };
    g.maps.insert("entry".to_string(), entry_map);
    g.geometry.insert("entry".to_string(), GGeometry::default());

    let slow_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 0.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "goal".to_string(),
            spawn_to: 0,
            spawn_from: 0,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("slow_map".to_string(), slow_map);
    g.geometry
        .insert("slow_map".to_string(), GGeometry::default());

    let hub_map = GMap {
        spawns: vec![[0.0, 0.0], [140.0, 0.0]].into_boxed_slice(),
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
    g.maps.insert("hub".to_string(), hub_map);
    g.geometry.insert("hub".to_string(), GGeometry::default());

    let goal_map = GMap {
        spawns: vec![[0.0, 0.0], [140.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("goal".to_string(), goal_map);
    g.geometry.insert("goal".to_string(), GGeometry::default());

    g.npcs.insert(
        "transporter".to_string(),
        GNpc {
            places: Some(HashMap::from([("goal".to_string(), 1)])),
        },
    );

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    let opts = PathOptions {
        speed: Some(50.0),
        avoid_town: Some(true),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("entry", 0.0, 0.0, "goal", 140.0, 0.0, Some(&opts))
        .expect("Expected path via transporter");
    assert!(path.iter().any(|n| n.method == PathMethod::Transport));
}

#[test]
fn test_intermediate_map_uses_town_warp_shortcut() {
    let mut g = GData::default();

    // Arriving at huge_mid spawn 1 (x = 3000) can town-warp to spawn 0 (x = 0) right at the exit door
    let entry_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        doors: vec![
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "slow_mid".to_string(),
                spawn_to: 0,
                spawn_from: 0,
                requires_key: false,
                key: None,
            },
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "huge_mid".to_string(),
                spawn_to: 1,
                spawn_from: 0,
                requires_key: false,
                key: None,
            },
        ],
        ..Default::default()
    };
    g.maps.insert("entry".to_string(), entry_map);
    g.geometry.insert("entry".to_string(), GGeometry::default());

    let slow_mid = GMap {
        spawns: vec![[0.0, 0.0], [750.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 750.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "goal".to_string(),
            spawn_to: 0,
            spawn_from: 1,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("slow_mid".to_string(), slow_mid);
    g.geometry
        .insert("slow_mid".to_string(), GGeometry::default());

    let huge_mid = GMap {
        spawns: vec![[0.0, 0.0], [3000.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 0.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "goal".to_string(),
            spawn_to: 0,
            spawn_from: 0,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("huge_mid".to_string(), huge_mid);
    g.geometry
        .insert("huge_mid".to_string(), GGeometry::default());

    let goal_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("goal".to_string(), goal_map);
    g.geometry.insert("goal".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    // Check that town warp on huge_mid beats walking 750px across slow_mid
    let allow_town_opts = PathOptions {
        speed: Some(50.0),
        avoid_town: Some(false),
        ..Default::default()
    };
    let town_path = pf
        .get_path_nodes("entry", 0.0, 0.0, "goal", 0.0, 0.0, Some(&allow_town_opts))
        .expect("Expected path using intermediate town warp");
    assert!(
        town_path
            .iter()
            .any(|n| n.map == "huge_mid" && n.method == PathMethod::Town)
    );

    // Check that disabling town warps switches back to slow_mid instead of walking 3000px on huge_mid
    let avoid_town_opts = PathOptions {
        speed: Some(50.0),
        avoid_town: Some(true),
        ..Default::default()
    };
    let walk_path = pf
        .get_path_nodes("entry", 0.0, 0.0, "goal", 0.0, 0.0, Some(&avoid_town_opts))
        .expect("Expected path via slow_mid when town warp is disabled");
    assert!(walk_path.iter().any(|n| n.map == "slow_mid"));
    assert!(walk_path.iter().all(|n| n.method != PathMethod::Town));
}

#[test]
fn test_destination_map_uses_arrival_town_warp() {
    let mut g = GData::default();

    // Door directly into goal lands at x = 3000, where town warp jumps to (0, 0) near target (5, 0)
    let entry_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        doors: vec![
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "detour".to_string(),
                spawn_to: 0,
                spawn_from: 0,
                requires_key: false,
                key: None,
            },
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "goal".to_string(),
                spawn_to: 1,
                spawn_from: 0,
                requires_key: false,
                key: None,
            },
        ],
        ..Default::default()
    };
    g.maps.insert("entry".to_string(), entry_map);
    g.geometry.insert("entry".to_string(), GGeometry::default());

    let detour_map = GMap {
        spawns: vec![[0.0, 0.0], [600.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 600.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "goal".to_string(),
            spawn_to: 0,
            spawn_from: 1,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("detour".to_string(), detour_map);
    g.geometry
        .insert("detour".to_string(), GGeometry::default());

    let goal_map = GMap {
        spawns: vec![[0.0, 0.0], [3000.0, 0.0], [0.0, 100.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("goal".to_string(), goal_map);
    g.geometry.insert("goal".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    let opts = PathOptions {
        speed: Some(50.0),
        avoid_town: Some(false),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("entry", 0.0, 0.0, "goal", 5.0, 0.0, Some(&opts))
        .expect("Expected path using arrival town warp on goal");
    assert!(
        path.iter()
            .any(|n| n.map == "goal" && n.method == PathMethod::Town)
    );
    assert!(path.iter().all(|n| n.map != "detour"));

    let within_opts = PathOptions {
        speed: Some(50.0),
        avoid_town: Some(false),
        get_within: Some(15.0),
        ..Default::default()
    };
    let within_path = pf
        .get_path_nodes("entry", 0.0, 0.0, "goal", 5.0, 0.0, Some(&within_opts))
        .expect("Expected within path using arrival town warp on goal");
    assert!(
        within_path
            .iter()
            .any(|n| n.map == "goal" && n.method == PathMethod::Town)
    );
    assert!(within_path.iter().all(|n| n.map != "detour"));
}

#[test]
fn test_destination_map_uses_same_map_portal() {
    let mut g = GData::default();

    // Arriving at goal spawn 0 can step into a same-map portal door to spawn 1 at x = 3000
    let entry_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        doors: vec![
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "detour".to_string(),
                spawn_to: 0,
                spawn_from: 0,
                requires_key: false,
                key: None,
            },
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "goal".to_string(),
                spawn_to: 0,
                spawn_from: 0,
                requires_key: false,
                key: None,
            },
        ],
        ..Default::default()
    };
    g.maps.insert("entry".to_string(), entry_map);
    g.geometry.insert("entry".to_string(), GGeometry::default());

    let detour_map = GMap {
        spawns: vec![[0.0, 0.0], [800.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 800.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "goal".to_string(),
            spawn_to: 1,
            spawn_from: 1,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("detour".to_string(), detour_map);
    g.geometry
        .insert("detour".to_string(), GGeometry::default());

    let goal_map = GMap {
        spawns: vec![[0.0, 0.0], [3000.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 0.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "goal".to_string(),
            spawn_to: 1,
            spawn_from: 0,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("goal".to_string(), goal_map);
    g.geometry.insert("goal".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    let opts = PathOptions {
        speed: Some(50.0),
        avoid_town: Some(true),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("entry", 0.0, 0.0, "goal", 3000.0, 0.0, Some(&opts))
        .expect("Expected path using same-map portal on goal");
    assert!(path.iter().all(|n| n.map != "detour"));
}

fn build_instanced_crypt_world() -> GData {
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
        spawns: vec![[0.0, 0.0], [60.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 0.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "cave".to_string(),
            spawn_to: 1,
            spawn_from: 0,
            requires_key: false,
            key: None,
        }],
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
fn test_matching_instances_stay_on_same_map() {
    let g = build_instanced_crypt_world();
    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    // Matching explicit room IDs walk directly inside the room
    let same_room = PathOptions {
        from_instance: Some("inst_a".to_string()),
        to_instance: Some("inst_a".to_string()),
        ..Default::default()
    };
    let same_path = pf
        .get_path_nodes("crypt", 10.0, 0.0, "crypt", 50.0, 0.0, Some(&same_room))
        .expect("Expected direct walk inside matching crypt instance");
    assert_eq!(same_path.len(), 1);
    assert_eq!(same_path[0].map, "crypt");
    assert_eq!(same_path[0].method, PathMethod::Move);

    // Omitting toInstance stays inside the caller's current room
    let omitted_target = PathOptions {
        from_instance: Some("inst_a".to_string()),
        to_instance: None,
        ..Default::default()
    };
    let current_room_path = pf
        .get_path_nodes(
            "crypt",
            10.0,
            0.0,
            "crypt",
            50.0,
            0.0,
            Some(&omitted_target),
        )
        .expect("Expected direct walk when target instance is omitted");
    assert_eq!(current_room_path.len(), 1);
    assert_eq!(current_room_path[0].method, PathMethod::Move);

    // Open-world character.in matching the map name normalizes to the default map space
    let default_space = PathOptions {
        from_instance: None,
        to_instance: Some("cave".to_string()),
        ..Default::default()
    };
    let cave_path = pf
        .get_path_nodes("cave", 0.0, 0.0, "cave", 30.0, 0.0, Some(&default_space))
        .expect("Expected direct walk when toInstance equals map name");
    assert_eq!(cave_path.len(), 1);
    assert_eq!(cave_path[0].method, PathMethod::Move);
}

#[test]
fn test_distinct_instances_exit_and_reenter_map() {
    let mut g = build_instanced_crypt_world();
    // Add a one-way zone map that can leave to main without any entrance back in
    g.maps.insert(
        "main".to_string(),
        GMap {
            spawns: vec![[0.0, 0.0]].into_boxed_slice(),
            ..Default::default()
        },
    );
    g.geometry.insert(
        "main".to_string(),
        GGeometry {
            x_lines: Some(vec![[100, -50, 50]]),
            ..Default::default()
        },
    );
    g.maps.insert(
        "zone_one_way".to_string(),
        GMap {
            spawns: vec![[0.0, 0.0], [30.0, 0.0]].into_boxed_slice(),
            ..Default::default()
        },
    );
    g.geometry.insert(
        "zone_one_way".to_string(),
        GGeometry {
            x_lines: Some(vec![[100, -50, 50]]),
            ..Default::default()
        },
    );

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    let switch_room = PathOptions {
        from_instance: Some("inst_a".to_string()),
        to_instance: Some("inst_b".to_string()),
        keys: Some(vec!["cryptkey".to_string()]),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("crypt", 25.0, 0.0, "crypt", 50.0, 0.0, Some(&switch_room))
        .expect("Expected exit-and-reentry path across crypt instances");

    let door_pos = path
        .iter()
        .position(|n| n.map == "cave" && n.method == PathMethod::Door)
        .expect("Expected door exit out to cave");
    let enter_pos = path
        .iter()
        .position(|n| {
            n.map == "crypt"
                && n.method == PathMethod::Enter
                && n.key.as_deref() == Some("cryptkey")
        })
        .expect("Expected key entry back into crypt");
    assert!(door_pos < enter_pos);
    assert_eq!(path.last().unwrap().map, "crypt");
    assert_eq!(path.last().unwrap().x, 50.0);

    // Explicit target instance without a matching starting instance also routes through the entrance
    let unconfirmed_start = PathOptions {
        from_instance: None,
        to_instance: Some("inst_b".to_string()),
        ..Default::default()
    };
    let reentered = pf
        .get_path_nodes(
            "crypt",
            0.0,
            0.0,
            "crypt",
            0.0,
            0.0,
            Some(&unconfirmed_start),
        )
        .expect("Expected exit and re-entry even when start and goal share coordinates");
    assert!(
        reentered
            .iter()
            .any(|n| n.map == "cave" && n.method == PathMethod::Door)
    );
    assert!(
        reentered
            .iter()
            .any(|n| n.map == "crypt" && n.method == PathMethod::Enter)
    );

    // Missing the entrance key prevents re-entering the target instance
    let missing_key = PathOptions {
        from_instance: Some("inst_a".to_string()),
        to_instance: Some("inst_b".to_string()),
        keys: Some(vec![]),
        ..Default::default()
    };
    assert_eq!(
        pf.get_path_nodes("crypt", 25.0, 0.0, "crypt", 50.0, 0.0, Some(&missing_key)),
        None
    );

    // Maps without an incoming entrance cannot switch to a different instance
    let zone_switch = PathOptions {
        from_instance: Some("zone_a".to_string()),
        to_instance: Some("zone_b".to_string()),
        ..Default::default()
    };
    assert_eq!(
        pf.get_path_nodes(
            "zone_one_way",
            0.0,
            0.0,
            "zone_one_way",
            20.0,
            0.0,
            Some(&zone_switch),
        ),
        None
    );
}

#[test]
fn test_distinct_instances_pick_fastest_door_pair() {
    let mut g = GData::default();

    // Twin dungeon has two wings separated by a wall at x = 100 (north wing x < 91, south wing x > 109)
    let overworld = GMap {
        spawns: vec![[0.0, 0.0], [2000.0, 0.0]].into_boxed_slice(),
        doors: vec![
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "twin_crypt".to_string(),
                spawn_to: 0,
                spawn_from: 0,
                requires_key: true,
                key: Some("cryptkey".to_string()),
            },
            GDoor {
                x: 2000.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "twin_crypt".to_string(),
                spawn_to: 1,
                spawn_from: 1,
                requires_key: true,
                key: Some("cryptkey".to_string()),
            },
        ],
        ..Default::default()
    };
    g.maps.insert("overworld".to_string(), overworld);
    g.geometry.insert(
        "overworld".to_string(),
        GGeometry {
            x_lines: Some(vec![[-50, -50, 50], [2050, -50, 50]]),
            ..Default::default()
        },
    );

    let twin_crypt = GMap {
        spawns: vec![[0.0, 0.0], [200.0, 0.0]].into_boxed_slice(),
        doors: vec![
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "overworld".to_string(),
                spawn_to: 0,
                spawn_from: 0,
                requires_key: false,
                key: None,
            },
            GDoor {
                x: 200.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "overworld".to_string(),
                spawn_to: 1,
                spawn_from: 1,
                requires_key: false,
                key: None,
            },
        ],
        ..Default::default()
    };
    g.maps.insert("twin_crypt".to_string(), twin_crypt);
    g.geometry.insert(
        "twin_crypt".to_string(),
        GGeometry {
            x_lines: Some(vec![[-50, -50, 50], [100, -50, 50], [250, -50, 50]]),
            ..Default::default()
        },
    );

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    // South-wing to south-wing across instances steps out and right back through spawn 1
    let south_opts = PathOptions {
        avoid_town: Some(true),
        from_instance: Some("inst_a".to_string()),
        to_instance: Some("inst_b".to_string()),
        keys: Some(vec!["cryptkey".to_string()]),
        ..Default::default()
    };
    let south_path = pf
        .get_path_nodes(
            "twin_crypt",
            190.0,
            0.0,
            "twin_crypt",
            180.0,
            0.0,
            Some(&south_opts),
        )
        .expect("Expected south-wing exit and re-entry");
    let overworld_door = south_path
        .iter()
        .find(|n| n.map == "overworld" && n.method == PathMethod::Door)
        .expect("Expected exit to overworld spawn 1");
    assert_eq!(overworld_door.spawn, Some(1));
    let crypt_enter = south_path
        .iter()
        .find(|n| n.map == "twin_crypt" && n.method == PathMethod::Enter)
        .expect("Expected re-entry into twin_crypt spawn 1");
    assert_eq!(crypt_enter.spawn, Some(1));

    // North-wing to south-wing across instances exits spawn 0, crosses overworld, and enters spawn 1
    let cross_wing_path = pf
        .get_path_nodes(
            "twin_crypt",
            10.0,
            0.0,
            "twin_crypt",
            180.0,
            0.0,
            Some(&south_opts),
        )
        .expect("Expected cross-wing route via overworld");
    let north_exit = cross_wing_path
        .iter()
        .find(|n| n.map == "overworld" && n.method == PathMethod::Door)
        .unwrap();
    let south_enter = cross_wing_path
        .iter()
        .find(|n| n.map == "twin_crypt" && n.method == PathMethod::Enter)
        .unwrap();
    assert_eq!(north_exit.spawn, Some(0));
    assert_eq!(south_enter.spawn, Some(1));
}

#[test]
fn test_distinct_instances_respect_get_within() {
    let g = build_instanced_crypt_world();
    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    // Start (10, 0) is already within 30px of (20, 0) geometrically, yet sits in a different room
    let opts = PathOptions {
        get_within: Some(30.0),
        from_instance: Some("inst_a".to_string()),
        to_instance: Some("inst_b".to_string()),
        keys: Some(vec!["cryptkey".to_string()]),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("crypt", 10.0, 0.0, "crypt", 20.0, 0.0, Some(&opts))
        .expect("Expected getWithin path to exit inst_a and enter inst_b");

    assert!(
        path.iter()
            .any(|n| n.map == "cave" && n.method == PathMethod::Door)
    );
    assert!(
        path.iter()
            .any(|n| n.map == "crypt" && n.method == PathMethod::Enter)
    );
    let last = path.last().unwrap();
    assert_eq!(last.map, "crypt");
    assert!((last.x - 20.0).abs() <= 30.0 + 1e-4);
}

#[test]
fn test_distinct_instances_use_same_map_portal_before_exit() {
    let mut g = GData::default();

    // Wing A at x = 0 has a plain same-map portal to Wing B at x = 2000 (separated by a wall),
    // and Wing B has the only exit door back to cave so instance switching must take the portal first
    g.maps.insert(
        "cave".to_string(),
        GMap {
            spawns: vec![[0.0, 0.0]].into_boxed_slice(),
            doors: vec![GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "dungeon".to_string(),
                spawn_to: 0,
                spawn_from: 0,
                requires_key: true,
                key: Some("cryptkey".to_string()),
            }],
            ..Default::default()
        },
    );
    g.geometry.insert("cave".to_string(), GGeometry::default());

    g.maps.insert(
        "dungeon".to_string(),
        GMap {
            spawns: vec![[0.0, 0.0], [2000.0, 0.0]].into_boxed_slice(),
            doors: vec![
                GDoor {
                    x: 0.0,
                    y: 0.0,
                    width: 10.0,
                    height: 10.0,
                    map_to: "dungeon".to_string(),
                    spawn_to: 1,
                    spawn_from: 0,
                    requires_key: false,
                    key: None,
                },
                GDoor {
                    x: 2000.0,
                    y: 0.0,
                    width: 10.0,
                    height: 10.0,
                    map_to: "cave".to_string(),
                    spawn_to: 0,
                    spawn_from: 1,
                    requires_key: false,
                    key: None,
                },
            ],
            ..Default::default()
        },
    );
    g.geometry.insert(
        "dungeon".to_string(),
        GGeometry {
            x_lines: Some(vec![[1000, -200, 200]]),
            ..Default::default()
        },
    );

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    let opts = PathOptions {
        avoid_town: Some(true),
        from_instance: Some("inst_a".to_string()),
        to_instance: Some("inst_b".to_string()),
        keys: Some(vec!["cryptkey".to_string()]),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("dungeon", 0.0, 0.0, "dungeon", 0.0, 0.0, Some(&opts))
        .expect("Expected route using same-map portal to reach dungeon exit");
    let portal_pos = path
        .iter()
        .position(|n| n.map == "dungeon" && n.method == PathMethod::Door && n.spawn == Some(1))
        .expect("Expected same-map portal to spawn 1");
    let exit_pos = path
        .iter()
        .position(|n| n.map == "cave" && n.method == PathMethod::Door)
        .expect("Expected exit door to cave");
    let enter_pos = path
        .iter()
        .position(|n| n.map == "dungeon" && n.method == PathMethod::Enter)
        .expect("Expected key entry into inst_b");
    assert!(portal_pos < exit_pos && exit_pos < enter_pos);
}
