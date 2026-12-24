use alpathfinder::g::{GData, GDoor, GGeometry, GMap};
use alpathfinder::{PathMethod, PathNode, PathOptions, Pathfinder};

fn dist(ax: f32, ay: f32, bx: f32, by: f32) -> f32 {
    let dx = bx - ax;
    let dy = by - ay;
    (dx * dx + dy * dy).sqrt()
}

fn path_walk_length(path: &[PathNode], start: (f32, f32)) -> f32 {
    let mut total = 0.0;
    let mut prev = start;
    for node in path {
        if node.method == PathMethod::Move {
            total += dist(prev.0, prev.1, node.x, node.y);
        }
        prev = (node.x, node.y);
    }
    total
}

fn within_opts(radius: f32) -> PathOptions {
    PathOptions {
        get_within: Some(radius),
        ..Default::default()
    }
}

#[test]
fn test_stops_early_on_open_path() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[-50.0, -50.0], [150.0, -50.0], [150.0, 50.0], [-50.0, 50.0]]
            .into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    let path = pf
        .get_path_nodes(
            "main",
            0.0,
            0.0,
            "main",
            100.0,
            0.0,
            Some(&within_opts(40.0)),
        )
        .expect("Expected path on open map");
    assert_eq!(path.len(), 1);
    assert_eq!(path[0].map, "main");
    assert_eq!(path[0].method, PathMethod::Move);
    assert!((path[0].x - 60.0).abs() < 1e-3);
    assert!((path[0].y - 0.0).abs() < 1e-3);
    assert!(pf.is_walkable("main", path[0].x, path[0].y));
}

#[test]
fn test_returns_start_when_already_within() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    let path = pf
        .get_path_nodes(
            "main",
            10.0,
            10.0,
            "main",
            25.0,
            10.0,
            Some(&within_opts(40.0)),
        )
        .expect("Expected single-node path at start");
    assert_eq!(path.len(), 1);
    assert_eq!(path[0].map, "main");
    assert_eq!((path[0].x, path[0].y), (10.0, 10.0));
    assert_eq!(path[0].method, PathMethod::Move);
}

#[test]
fn test_rejects_unwalkable_start_within_radius() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    let geom = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    let path = pf.get_path_nodes(
        "main",
        50.0,
        0.0,
        "main",
        55.0,
        0.0,
        Some(&within_opts(40.0)),
    );
    assert_eq!(path, None);
}

#[test]
fn test_reaches_long_wall_without_nearby_vertices() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    let geom = GGeometry {
        x_lines: Some(vec![[50, -1000, 1000]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    for radius in [15.0, 10.0] {
        let path = pf
            .get_path_nodes(
                "main",
                0.0,
                0.0,
                "main",
                50.0,
                0.0,
                Some(&within_opts(radius)),
            )
            .expect("Expected path up to wall edge");
        let last = path.last().unwrap();
        assert!(last.x <= 41.0);
        assert!(dist(last.x, last.y, 50.0, 0.0) <= radius + 1e-4);
        assert!(pf.is_walkable("main", last.x, last.y));
    }

    assert_eq!(
        pf.get_path_nodes("main", 0.0, 0.0, "main", 50.0, 0.0, Some(&within_opts(5.0))),
        None
    );
}

#[test]
fn test_routes_around_baffle_wall() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[-100.0, 0.0], [150.0, 0.0], [0.0, 200.0], [0.0, -200.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    let geom = GGeometry {
        x_lines: Some(vec![[0, -30, 30], [100, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    let path = pf
        .get_path_nodes(
            "main",
            -100.0,
            0.0,
            "main",
            100.0,
            0.0,
            Some(&within_opts(15.0)),
        )
        .expect("Expected path routing around baffle wall");
    assert!(path.len() >= 2);

    let mut prev = (-100.0, 0.0);
    for node in &path {
        assert!(pf.can_walk_path("main", prev.0, prev.1, node.x, node.y));
        prev = (node.x, node.y);
    }

    let last = path.last().unwrap();
    assert!(last.x <= 91.0);
    assert!(dist(last.x, last.y, 100.0, 0.0) <= 15.0 + 1e-4);
    assert!(pf.is_walkable("main", last.x, last.y));
}

#[test]
fn test_prefers_faster_route_around_pillar() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [150.0, 0.0], [75.0, 100.0], [75.0, -100.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    // Pillar at x = 20, y = -8..8 (unwalkable [11, 29] x [-11, 16]); corner detour beats sideline ray
    let geom = GGeometry {
        x_lines: Some(vec![[20, -8, 8]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    let path = pf
        .get_path_nodes(
            "main",
            0.0,
            0.0,
            "main",
            100.0,
            0.0,
            Some(&within_opts(75.0)),
        )
        .expect("Expected path around pillar");
    let last = path.last().unwrap();

    assert!(path_walk_length(&path, (0.0, 0.0)) < 40.0);
    assert!(dist(last.x, last.y, 100.0, 0.0) <= 75.0 + 1e-4);
    assert!(pf.is_walkable("main", last.x, last.y));
}

#[test]
fn test_reaches_near_side_of_disconnected_room() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [200.0, 0.0], [100.0, 100.0], [100.0, -100.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    // Sealed box around (100, 0) with left outer edge at x = 71
    let geom = GGeometry {
        x_lines: Some(vec![[80, -20, 20], [120, -20, 20]]),
        y_lines: Some(vec![[-20, 80, 120], [20, 80, 120]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    let path = pf
        .get_path_nodes(
            "main",
            0.0,
            0.0,
            "main",
            100.0,
            0.0,
            Some(&within_opts(35.0)),
        )
        .expect("Expected path to near side of sealed room");
    let last = path.last().unwrap();
    assert!(last.x <= 71.0);
    assert!(dist(last.x, last.y, 100.0, 0.0) <= 35.0 + 1e-4);
    assert!(pf.is_walkable("main", last.x, last.y));

    assert_eq!(
        pf.get_path_nodes(
            "main",
            0.0,
            0.0,
            "main",
            100.0,
            0.0,
            Some(&within_opts(5.0))
        ),
        None
    );
}

#[test]
fn test_prefers_near_side_over_wall_detour() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [200.0, 0.0], [100.0, 200.0], [100.0, -200.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    let geom = GGeometry {
        x_lines: Some(vec![[100, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    let path = pf
        .get_path_nodes(
            "main",
            0.0,
            0.0,
            "main",
            100.0,
            0.0,
            Some(&within_opts(40.0)),
        )
        .expect("Expected path to near side of wall");
    let last = path.last().unwrap();
    assert!(last.x <= 91.0);
    assert!(dist(last.x, last.y, 100.0, 0.0) <= 40.0 + 1e-4);
    assert!(path_walk_length(&path, (0.0, 0.0)) < 70.0);
}

#[test]
fn test_reaches_wall_boundary_from_grazing_start() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, -100.0], [100.0, -100.0], [0.0, 100.0], [100.0, 100.0]]
            .into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    let geom = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    let path = pf
        .get_path_nodes(
            "main",
            40.0,
            -50.0,
            "main",
            50.0,
            0.0,
            Some(&within_opts(15.0)),
        )
        .expect("Expected path onto wall boundary within disk");
    let last = path.last().unwrap();
    assert!(last.x <= 41.0);
    assert!(dist(last.x, last.y, 50.0, 0.0) <= 15.0 + 1e-4);
    assert!(pf.is_walkable("main", last.x, last.y));
    assert!(path_walk_length(&path, (40.0, -50.0)) < 45.0);
}

#[test]
fn test_reaches_cross_map_wall_target() {
    let mut g = GData::default();

    let start_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 0.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "end_map".to_string(),
            spawn_to: 0,
            spawn_from: 0,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("start_map".to_string(), start_map);
    g.geometry
        .insert("start_map".to_string(), GGeometry::default());

    let end_map = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("end_map".to_string(), end_map);

    let end_geom = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("end_map".to_string(), end_geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "start_map").expect("prepare start_map");
    pf.prepare_map(&g, "end_map").expect("prepare end_map");

    let path = pf
        .get_path_nodes(
            "start_map",
            0.0,
            0.0,
            "end_map",
            50.0,
            0.0,
            Some(&within_opts(15.0)),
        )
        .expect("Expected cross-map path within radius");
    assert!(path.iter().any(|n| n.method == PathMethod::Door));
    let last = path.last().unwrap();
    assert_eq!(last.map, "end_map");
    assert!(last.x <= 41.0);
    assert!(dist(last.x, last.y, 50.0, 0.0) <= 15.0 + 1e-4);
    assert!(pf.is_walkable("end_map", last.x, last.y));
}

#[test]
fn test_stops_at_door_arrival_within_radius() {
    let mut g = GData::default();

    let start_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 0.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "end_map".to_string(),
            spawn_to: 0,
            spawn_from: 0,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("start_map".to_string(), start_map);
    g.geometry
        .insert("start_map".to_string(), GGeometry::default());

    let end_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("end_map".to_string(), end_map);
    g.geometry
        .insert("end_map".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "start_map").expect("prepare start_map");
    pf.prepare_map(&g, "end_map").expect("prepare end_map");

    let path = pf
        .get_path_nodes(
            "start_map",
            0.0,
            0.0,
            "end_map",
            10.0,
            0.0,
            Some(&within_opts(20.0)),
        )
        .expect("Expected path ending on door arrival");
    let last = path.last().unwrap();
    assert_eq!(last.map, "end_map");
    assert_eq!(last.method, PathMethod::Door);
    assert_eq!((last.x, last.y), (0.0, 0.0));
}

#[test]
fn test_uses_town_warp_within_radius() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [1000.0, 1000.0], [0.0, 1000.0], [1000.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("town_map".to_string(), map_data);

    let geom = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("town_map".to_string(), geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "town_map").expect("prepare town_map");

    let short_radius_path = pf
        .get_path_nodes(
            "town_map",
            1000.0,
            1000.0,
            "town_map",
            50.0,
            0.0,
            Some(&PathOptions {
                speed: Some(80.0),
                get_within: Some(15.0),
                ..Default::default()
            }),
        )
        .expect("Expected town warp path for small radius");
    assert!(
        short_radius_path
            .iter()
            .any(|n| n.method == PathMethod::Town)
    );
    let last = short_radius_path.last().unwrap();
    assert!(dist(last.x, last.y, 50.0, 0.0) <= 15.0 + 1e-4);
    assert!(pf.is_walkable("town_map", last.x, last.y));

    let wide_radius_path = pf
        .get_path_nodes(
            "town_map",
            1000.0,
            1000.0,
            "town_map",
            50.0,
            0.0,
            Some(&PathOptions {
                speed: Some(80.0),
                get_within: Some(60.0),
                ..Default::default()
            }),
        )
        .expect("Expected town warp landing directly within radius");
    assert!(
        wide_radius_path
            .iter()
            .any(|n| n.method == PathMethod::Town)
    );
    let last_wide = wide_radius_path.last().unwrap();
    assert_eq!((last_wide.x, last_wide.y), (0.0, 0.0));
}

#[test]
fn test_respects_avoid_maps_with_get_within() {
    let mut g = GData::default();

    let start_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        doors: vec![
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "long_map".to_string(),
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
                map_to: "short_map".to_string(),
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

    let long_map = GMap {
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
    g.maps.insert("long_map".to_string(), long_map);
    g.geometry
        .insert("long_map".to_string(), GGeometry::default());

    let short_map = GMap {
        spawns: vec![[0.0, 0.0], [20.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 20.0,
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
    g.maps.insert("short_map".to_string(), short_map);
    g.geometry
        .insert("short_map".to_string(), GGeometry::default());

    let finish_map = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("finish_map".to_string(), finish_map);
    let finish_geom = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("finish_map".to_string(), finish_geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "start_map").expect("prepare start_map");
    pf.prepare_map(&g, "long_map").expect("prepare long_map");
    pf.prepare_map(&g, "short_map").expect("prepare short_map");
    pf.prepare_map(&g, "finish_map")
        .expect("prepare finish_map");

    let rerouted = pf
        .get_path_nodes(
            "start_map",
            0.0,
            0.0,
            "finish_map",
            50.0,
            0.0,
            Some(&PathOptions {
                speed: Some(80.0),
                avoid_maps: Some(vec!["short_map".to_string()]),
                get_within: Some(15.0),
                ..Default::default()
            }),
        )
        .expect("Expected path through long_map");
    assert!(rerouted.iter().any(|n| n.map == "long_map"));
    assert!(!rerouted.iter().any(|n| n.map == "short_map"));
    let last = rerouted.last().unwrap();
    assert_eq!(last.map, "finish_map");
    assert!(dist(last.x, last.y, 50.0, 0.0) <= 15.0 + 1e-4);
    assert!(pf.is_walkable("finish_map", last.x, last.y));

    let blocked = pf.get_path_nodes(
        "start_map",
        0.0,
        0.0,
        "finish_map",
        50.0,
        0.0,
        Some(&PathOptions {
            avoid_maps: Some(vec!["finish_map".to_string()]),
            get_within: Some(15.0),
            ..Default::default()
        }),
    );
    assert_eq!(blocked, None);
}

#[test]
fn test_reaches_target_outside_convex_hull() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    let path = pf
        .get_path_nodes(
            "main",
            0.0,
            0.0,
            "main",
            120.0,
            0.0,
            Some(&within_opts(30.0)),
        )
        .expect("Expected path reaching inside convex hull within radius");
    let last = path.last().unwrap();
    assert!((last.x - 90.0).abs() < 1e-3);
    assert!((last.y - 0.0).abs() < 1e-3);
    assert!(dist(last.x, last.y, 120.0, 0.0) <= 30.0 + 1e-4);
    assert!(pf.is_walkable("main", last.x, last.y));

    assert_eq!(
        pf.get_path_nodes(
            "main",
            0.0,
            0.0,
            "main",
            120.0,
            0.0,
            Some(&within_opts(10.0))
        ),
        None
    );
}

#[test]
fn test_falls_back_for_invalid_radius() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    let geom = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    for invalid_radius in [0.0, -10.0, f32::NAN, f32::INFINITY] {
        let opts = within_opts(invalid_radius);
        assert_eq!(
            pf.get_path_nodes("main", 0.0, 0.0, "main", 50.0, 0.0, Some(&opts)),
            None
        );

        let exact = pf
            .get_path_nodes("main", 0.0, 0.0, "main", 30.0, 0.0, Some(&opts))
            .expect("Expected normal exact path fallback");
        let last = exact.last().unwrap();
        assert_eq!((last.x, last.y), (30.0, 0.0));
    }
}

#[test]
fn test_excludes_wall_interior_within_endpoint() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    // Wall unwalkable interior x in (41, 59): disk of radius 8 around (50, 0) only touches wall interior
    let geom = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    assert_eq!(
        pf.get_path_nodes("main", 0.0, 0.0, "main", 50.0, 0.0, Some(&within_opts(8.0))),
        None
    );
}

#[test]
fn test_avoid_town_with_get_within() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [1000.0, 1000.0], [0.0, 1000.0], [1000.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("town_map".to_string(), map_data);

    let geom = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("town_map".to_string(), geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "town_map").expect("prepare town_map");

    let path = pf
        .get_path_nodes(
            "town_map",
            1000.0,
            1000.0,
            "town_map",
            50.0,
            0.0,
            Some(&PathOptions {
                speed: Some(80.0),
                get_within: Some(15.0),
                avoid_town: Some(true),
                ..Default::default()
            }),
        )
        .expect("Expected walkable path within radius when avoidTown is true");

    assert!(
        path.iter().all(|n| n.method != PathMethod::Town),
        "Path must not use town warp when avoidTown is true"
    );
    let last = path.last().unwrap();
    assert!(dist(last.x, last.y, 50.0, 0.0) <= 15.0 + 1e-4);
    assert!(pf.is_walkable("town_map", last.x, last.y));
}

#[test]
fn test_off_vertex_start_picks_shorter_within_detour() {
    let mut g = GData::default();
    // Spawn (-5, 28) is closest to (0, 0), while the shorter detour around x = 50 goes below y = -23
    let map_data = GMap {
        spawns: vec![
            [110.0, 15.0],
            [-5.0, 28.0],
            [-100.0, -100.0],
            [200.0, -100.0],
            [200.0, 200.0],
            [-100.0, 200.0],
        ]
        .into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert(
        "main".to_string(),
        GGeometry {
            x_lines: Some(vec![[50, -20, 50]]),
            ..Default::default()
        },
    );

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    let opts = PathOptions {
        get_within: Some(10.0),
        avoid_town: Some(true),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("main", 0.0, 0.0, "main", 110.0, 15.0, Some(&opts))
        .expect("Expected within path around wall");
    assert!(path[0].y < 0.0);
    assert!(path_walk_length(&path, (0.0, 0.0)) < 130.0);
}

#[test]
fn test_leave_start_beats_local_door_detour_within() {
    let mut g = GData::default();

    // Starting at x = 2000 on cyberland is far from spawn 0 and right next to a slow detour door,
    // while leaving immediately reaches main spawn 0 in 0.812s
    let cyber_map = GMap {
        spawns: vec![[-2000.0, 0.0], [2000.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 2000.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "detour".to_string(),
            spawn_to: 0,
            spawn_from: 1,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("cyberland".to_string(), cyber_map);
    g.geometry.insert(
        "cyberland".to_string(),
        GGeometry {
            x_lines: Some(vec![[-2200, -200, 200], [2200, -200, 200]]),
            ..Default::default()
        },
    );

    let detour_map = GMap {
        spawns: vec![[0.0, 0.0], [1000.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 1000.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "main".to_string(),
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

    let main_map = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), main_map);
    g.geometry.insert(
        "main".to_string(),
        GGeometry {
            x_lines: Some(vec![[50, -100, 100]]),
            ..Default::default()
        },
    );

    let mut pf = Pathfinder::new();
    pf.prepare_data(&g, &[]);

    let opts = PathOptions {
        speed: Some(50.0),
        avoid_town: Some(true),
        get_within: Some(15.0),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("cyberland", 1995.0, 0.0, "main", 50.0, 0.0, Some(&opts))
        .expect("Expected immediate leave path within wall radius on main");
    assert_eq!(path[0].map, "main");
    assert_eq!(path[0].method, PathMethod::Leave);
    assert!(path.iter().all(|n| n.map != "detour"));
    let last = path.last().unwrap();
    assert!(dist(last.x, last.y, 50.0, 0.0) <= 15.0 + 1e-4);
}
