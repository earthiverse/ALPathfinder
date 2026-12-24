use alpathfinder::g::{GData, GDoor, GGeometry, GMap};
use alpathfinder::{PathMethod, PathNode, PathOptions, Pathfinder};

#[test]
fn test_town_warp_vs_walking() {
    let mut g = GData::default();

    // Spawn 0 is town spawn at (0, 0), Spawn 1 is far away at (1000, 1000)
    let map = GMap {
        spawns: vec![[0.0, 0.0], [1000.0, 1000.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("town_map".to_string(), map);

    let geom = GGeometry {
        x_lines: Some(vec![[2000, -2000, 2000]]),
        ..Default::default()
    };
    g.geometry.insert("town_map".to_string(), geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "town_map")
        .expect("Failed to prepare town_map");

    // Case 1: Start far away at (1000, 1000), target near town spawn (5.0, 0.0).
    // Walking distance is > 1400 units (>17s at speed 80).
    // Town warp takes 3.812s + short walk (0.06s), so town warp should be chosen!
    let path = pf
        .get_path_nodes(
            "town_map",
            1000.0,
            1000.0,
            "town_map",
            5.0,
            0.0,
            Some(&PathOptions {
                speed: Some(80.0),
                ..Default::default()
            }),
        )
        .expect("Path should be found");

    assert!(path.len() >= 2, "Path must contain at least 2 nodes");
    let has_town_step = path.iter().any(|node| node.method == PathMethod::Town);
    assert!(
        has_town_step,
        "Path should utilize town warp when walking takes significantly longer than 3.812s"
    );

    // Case 2: Start near town spawn (0.0, 0.0), target (20.0, 0.0).
    // Walking distance is 20 units (0.25s at speed 80).
    // Walking directly is much faster than town warp (3.812s).
    let short_path = pf
        .get_path_nodes(
            "town_map",
            0.0,
            0.0,
            "town_map",
            20.0,
            0.0,
            Some(&PathOptions {
                speed: Some(80.0),
                ..Default::default()
            }),
        )
        .expect("Short path should be found");

    assert!(
        short_path
            .iter()
            .all(|node| node.method == PathMethod::Move),
        "Short walk should not use town warp"
    );
}

#[test]
fn test_invalid_speed_falls_back_to_default() {
    let mut g = GData::default();
    let map = GMap {
        spawns: vec![[0.0, 0.0], [1000.0, 1000.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("town_map".to_string(), map);

    let geom = GGeometry {
        x_lines: Some(vec![[2000, -2000, 2000]]),
        ..Default::default()
    };
    g.geometry.insert("town_map".to_string(), geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "town_map").expect("prepare town_map");

    let expected = pf
        .get_path_nodes("town_map", 1000.0, 1000.0, "town_map", 5.0, 0.0, None)
        .expect("default speed path");

    for bad_speed in [0.0, -25.0, f32::NAN, f32::INFINITY] {
        let opts = PathOptions {
            speed: Some(bad_speed),
            ..Default::default()
        };
        let path = pf.get_path_nodes(
            "town_map",
            1000.0,
            1000.0,
            "town_map",
            5.0,
            0.0,
            Some(&opts),
        );
        assert_eq!(path.as_ref(), Some(&expected));

        let within_opts = PathOptions {
            speed: Some(bad_speed),
            get_within: Some(20.0),
            ..Default::default()
        };
        let within_path = pf
            .get_path_nodes(
                "town_map",
                1000.0,
                1000.0,
                "town_map",
                5.0,
                0.0,
                Some(&within_opts),
            )
            .expect("get_within path with invalid speed fallback");
        assert!(
            within_path
                .iter()
                .all(|node| node.x.is_finite() && node.y.is_finite())
        );
    }
}

#[test]
fn test_town_warp_skips_nearest_vertex_walk() {
    let mut g = GData::default();
    let map = GMap {
        spawns: vec![[0.0, 0.0], [1000.0, 1000.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("town_map".to_string(), map);
    g.geometry.insert(
        "town_map".to_string(),
        GGeometry {
            x_lines: Some(vec![[2000, -2000, 2000]]),
            ..Default::default()
        },
    );

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "town_map").expect("prepare town_map");

    // Starting off-vertex at (850, 850) must warp immediately instead of walking to (1000, 1000) first
    let opts = PathOptions {
        speed: Some(80.0),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("town_map", 850.0, 850.0, "town_map", 5.0, 0.0, Some(&opts))
        .expect("Expected town warp path");
    assert_eq!(
        path,
        vec![
            PathNode {
                map: "town_map".to_string(),
                x: 0.0,
                y: 0.0,
                method: PathMethod::Town,
                spawn: None,
                key: None,
            },
            PathNode {
                map: "town_map".to_string(),
                x: 5.0,
                y: 0.0,
                method: PathMethod::Move,
                spawn: None,
                key: None,
            },
        ]
    );

    let within_opts = PathOptions {
        speed: Some(80.0),
        get_within: Some(20.0),
        ..Default::default()
    };
    let within_path = pf
        .get_path_nodes(
            "town_map",
            850.0,
            850.0,
            "town_map",
            5.0,
            0.0,
            Some(&within_opts),
        )
        .expect("Expected town warp within path");
    assert_eq!(within_path.len(), 1);
    assert_eq!(within_path[0].method, PathMethod::Town);
    assert_eq!((within_path[0].x, within_path[0].y), (0.0, 0.0));
}

#[test]
fn test_single_spawn_map_warps_from_offset() {
    let mut g = GData::default();
    // Only one spawn exists at (0, 0), so (600, 600) resolves start_node to town_spawn itself
    let map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("town_map".to_string(), map);
    g.geometry.insert(
        "town_map".to_string(),
        GGeometry {
            x_lines: Some(vec![[-2000, -2000, 2000], [2000, -2000, 2000]]),
            ..Default::default()
        },
    );

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "town_map").expect("prepare town_map");

    let opts = PathOptions {
        speed: Some(50.0),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("town_map", 600.0, 600.0, "town_map", 5.0, 0.0, Some(&opts))
        .expect("Expected town warp path on single-spawn map");
    assert_eq!(path[0].method, PathMethod::Town);

    let within_opts = PathOptions {
        speed: Some(50.0),
        get_within: Some(20.0),
        ..Default::default()
    };
    let within_path = pf
        .get_path_nodes(
            "town_map",
            600.0,
            600.0,
            "town_map",
            5.0,
            0.0,
            Some(&within_opts),
        )
        .expect("Expected town warp within path on single-spawn map");
    assert_eq!(within_path[0].method, PathMethod::Town);
}

#[test]
fn test_off_vertex_walk_beats_town_warp() {
    let mut g = GData::default();
    // Spawn 0 (town) is at the goal (100, -20); spawn 1 sits 35px behind the player at (-35, 0)
    let map = GMap {
        spawns: vec![[100.0, -20.0], [-35.0, 0.0], [-35.0, -120.0], [120.0, 60.0]]
            .into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map);
    g.geometry.insert(
        "main".to_string(),
        GGeometry {
            x_lines: Some(vec![[50, -100, 0]]),
            ..Default::default()
        },
    );

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    // Direct walk around the wall top (~109.4px = 3.53s at speed 31) beats town warp (3.812s),
    // whereas backtracking through (-35, 0) would take >4.6s and wrongly trigger town warp
    let opts = PathOptions {
        speed: Some(31.0),
        avoid_town: Some(false),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("main", 0.0, 0.0, "main", 100.0, -20.0, Some(&opts))
        .expect("Expected direct corner walk without town warp");
    assert!(path.iter().all(|n| n.method == PathMethod::Move));
    assert!(path[0].x > 0.0);
    assert_eq!(
        (path.last().unwrap().x, path.last().unwrap().y),
        (100.0, -20.0)
    );
}

#[test]
fn test_cross_map_town_warp_beats_nearby_detour_door() {
    let mut g = GData::default();

    // Starting at x = 1000 sits next to a slow detour door, while town spawn at (0, 0) sits on a direct goal door
    let start_map = GMap {
        spawns: vec![[0.0, 0.0], [1000.0, 0.0]].into_boxed_slice(),
        doors: vec![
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
            GDoor {
                x: 1000.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "detour".to_string(),
                spawn_to: 0,
                spawn_from: 1,
                requires_key: false,
                key: None,
            },
        ],
        ..Default::default()
    };
    g.maps.insert("start_map".to_string(), start_map);
    g.geometry.insert(
        "start_map".to_string(),
        GGeometry {
            x_lines: Some(vec![[-200, -200, 200], [1200, -200, 200]]),
            ..Default::default()
        },
    );

    let detour_map = GMap {
        spawns: vec![[0.0, 0.0], [800.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 800.0,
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
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("goal".to_string(), goal_map);
    g.geometry.insert("goal".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    let opts = PathOptions {
        speed: Some(50.0),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("start_map", 990.0, 0.0, "goal", 0.0, 0.0, Some(&opts))
        .expect("Expected cross-map path via initial town warp");
    assert_eq!(path[0].map, "start_map");
    assert_eq!(path[0].method, PathMethod::Town);
    assert_eq!(path[1].map, "goal");
    assert_eq!(path[1].method, PathMethod::Door);
}
