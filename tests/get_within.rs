use alpathfinder::g::{GData, GDoor, GGeometry, GMap};
use alpathfinder::{
    PathNode, PathOptions, can_walk_path, clear, get_path_nodes, is_walkable, prepare_map,
};
use std::sync::Mutex;

static TEST_MUTEX: Mutex<()> = Mutex::new(());

fn dist(ax: f32, ay: f32, bx: f32, by: f32) -> f32 {
    let dx = bx - ax;
    let dy = by - ay;
    (dx * dx + dy * dy).sqrt()
}

fn path_walk_length(path: &[PathNode], start: (f32, f32)) -> f32 {
    let mut total = 0.0;
    let mut prev = start;
    for node in path {
        if node.method == "move" {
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
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns =
        vec![[-50.0, -50.0], [150.0, -50.0], [150.0, 50.0], [-50.0, 50.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    prepare_map(&g, &"main".to_string());

    let path = get_path_nodes("main", 0.0, 0.0, "main", 100.0, 0.0, Some(&within_opts(40.0)))
        .expect("Expected path on open map");
    assert_eq!(path.len(), 1);
    assert_eq!(path[0].map, "main");
    assert_eq!(path[0].method, "move");
    assert!((path[0].x - 60.0).abs() < 1e-3);
    assert!((path[0].y - 0.0).abs() < 1e-3);
    assert!(is_walkable("main", path[0].x, path[0].y));

    clear();
}

#[test]
fn test_returns_start_when_already_within() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns = vec![[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    prepare_map(&g, &"main".to_string());

    let path = get_path_nodes(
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
    assert_eq!(path[0].method, "move");

    clear();
}

#[test]
fn test_rejects_unwalkable_start_within_radius() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns = vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom = GGeometry::default();
    geom.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("main".to_string(), geom);

    prepare_map(&g, &"main".to_string());

    let path = get_path_nodes(
        "main",
        50.0,
        0.0,
        "main",
        55.0,
        0.0,
        Some(&within_opts(40.0)),
    );
    assert_eq!(path, None);

    clear();
}

#[test]
fn test_reaches_long_wall_without_nearby_vertices() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns = vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom = GGeometry::default();
    geom.x_lines = Some(vec![[50, -1000, 1000]]);
    g.geometry.insert("main".to_string(), geom);

    prepare_map(&g, &"main".to_string());

    for radius in [15.0, 10.0] {
        let path = get_path_nodes(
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
        assert!(is_walkable("main", last.x, last.y));
    }

    assert_eq!(
        get_path_nodes("main", 0.0, 0.0, "main", 50.0, 0.0, Some(&within_opts(5.0))),
        None
    );

    clear();
}

#[test]
fn test_routes_around_baffle_wall() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns =
        vec![[-100.0, 0.0], [150.0, 0.0], [0.0, 200.0], [0.0, -200.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom = GGeometry::default();
    geom.x_lines = Some(vec![[0, -30, 30], [100, -100, 100]]);
    g.geometry.insert("main".to_string(), geom);

    prepare_map(&g, &"main".to_string());

    let path = get_path_nodes(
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
        assert!(can_walk_path(
            "main",
            prev.0 as i32,
            prev.1 as i32,
            node.x as i32,
            node.y as i32
        ));
        prev = (node.x, node.y);
    }

    let last = path.last().unwrap();
    assert!(last.x <= 91.0);
    assert!(dist(last.x, last.y, 100.0, 0.0) <= 15.0 + 1e-4);
    assert!(is_walkable("main", last.x, last.y));

    clear();
}

#[test]
fn test_prefers_faster_route_around_pillar() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns =
        vec![[0.0, 0.0], [150.0, 0.0], [75.0, 100.0], [75.0, -100.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom = GGeometry::default();
    // Pillar at x = 20, y = -8..8 (unwalkable [11, 29] x [-11, 16]); corner detour beats sideline ray
    geom.x_lines = Some(vec![[20, -8, 8]]);
    g.geometry.insert("main".to_string(), geom);

    prepare_map(&g, &"main".to_string());

    let path = get_path_nodes("main", 0.0, 0.0, "main", 100.0, 0.0, Some(&within_opts(75.0)))
        .expect("Expected path around pillar");
    let last = path.last().unwrap();

    assert!(path_walk_length(&path, (0.0, 0.0)) < 40.0);
    assert!(dist(last.x, last.y, 100.0, 0.0) <= 75.0 + 1e-4);
    assert!(is_walkable("main", last.x, last.y));

    clear();
}

#[test]
fn test_reaches_near_side_of_disconnected_room() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns =
        vec![[0.0, 0.0], [200.0, 0.0], [100.0, 100.0], [100.0, -100.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom = GGeometry::default();
    // Sealed box around (100, 0) with left outer edge at x = 71
    geom.x_lines = Some(vec![[80, -20, 20], [120, -20, 20]]);
    geom.y_lines = Some(vec![[-20, 80, 120], [20, 80, 120]]);
    g.geometry.insert("main".to_string(), geom);

    prepare_map(&g, &"main".to_string());

    let path = get_path_nodes("main", 0.0, 0.0, "main", 100.0, 0.0, Some(&within_opts(35.0)))
        .expect("Expected path to near side of sealed room");
    let last = path.last().unwrap();
    assert!(last.x <= 71.0);
    assert!(dist(last.x, last.y, 100.0, 0.0) <= 35.0 + 1e-4);
    assert!(is_walkable("main", last.x, last.y));

    assert_eq!(
        get_path_nodes("main", 0.0, 0.0, "main", 100.0, 0.0, Some(&within_opts(5.0))),
        None
    );

    clear();
}

#[test]
fn test_prefers_near_side_over_wall_detour() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns =
        vec![[0.0, 0.0], [200.0, 0.0], [100.0, 200.0], [100.0, -200.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom = GGeometry::default();
    geom.x_lines = Some(vec![[100, -100, 100]]);
    g.geometry.insert("main".to_string(), geom);

    prepare_map(&g, &"main".to_string());

    let path = get_path_nodes("main", 0.0, 0.0, "main", 100.0, 0.0, Some(&within_opts(40.0)))
        .expect("Expected path to near side of wall");
    let last = path.last().unwrap();
    assert!(last.x <= 91.0);
    assert!(dist(last.x, last.y, 100.0, 0.0) <= 40.0 + 1e-4);
    assert!(path_walk_length(&path, (0.0, 0.0)) < 70.0);

    clear();
}

#[test]
fn test_reaches_wall_boundary_from_grazing_start() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns =
        vec![[0.0, -100.0], [100.0, -100.0], [0.0, 100.0], [100.0, 100.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom = GGeometry::default();
    geom.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("main".to_string(), geom);

    prepare_map(&g, &"main".to_string());

    let path = get_path_nodes(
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
    assert!(is_walkable("main", last.x, last.y));
    assert!(path_walk_length(&path, (40.0, -50.0)) < 45.0);

    clear();
}

#[test]
fn test_reaches_cross_map_wall_target() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();

    let mut start_map = GMap::default();
    start_map.spawns = vec![[0.0, 0.0]].into_boxed_slice();
    start_map.doors = vec![GDoor {
        x: 0.0,
        y: 0.0,
        width: 10.0,
        height: 10.0,
        map_to: "end_map".to_string(),
        spawn_to: 0,
        spawn_from: 0,
        requires_key: false,
        key: None,
    }];
    g.maps.insert("start_map".to_string(), start_map);
    g.geometry
        .insert("start_map".to_string(), GGeometry::default());

    let mut end_map = GMap::default();
    end_map.spawns = vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice();
    g.maps.insert("end_map".to_string(), end_map);

    let mut end_geom = GGeometry::default();
    end_geom.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("end_map".to_string(), end_geom);

    prepare_map(&g, &"start_map".to_string());
    prepare_map(&g, &"end_map".to_string());

    let path = get_path_nodes(
        "start_map",
        0.0,
        0.0,
        "end_map",
        50.0,
        0.0,
        Some(&within_opts(15.0)),
    )
    .expect("Expected cross-map path within radius");
    assert!(path.iter().any(|n| n.method == "door"));
    let last = path.last().unwrap();
    assert_eq!(last.map, "end_map");
    assert!(last.x <= 41.0);
    assert!(dist(last.x, last.y, 50.0, 0.0) <= 15.0 + 1e-4);
    assert!(is_walkable("end_map", last.x, last.y));

    clear();
}

#[test]
fn test_stops_at_door_arrival_within_radius() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();

    let mut start_map = GMap::default();
    start_map.spawns = vec![[0.0, 0.0]].into_boxed_slice();
    start_map.doors = vec![GDoor {
        x: 0.0,
        y: 0.0,
        width: 10.0,
        height: 10.0,
        map_to: "end_map".to_string(),
        spawn_to: 0,
        spawn_from: 0,
        requires_key: false,
        key: None,
    }];
    g.maps.insert("start_map".to_string(), start_map);
    g.geometry
        .insert("start_map".to_string(), GGeometry::default());

    let mut end_map = GMap::default();
    end_map.spawns = vec![[0.0, 0.0]].into_boxed_slice();
    g.maps.insert("end_map".to_string(), end_map);
    g.geometry
        .insert("end_map".to_string(), GGeometry::default());

    prepare_map(&g, &"start_map".to_string());
    prepare_map(&g, &"end_map".to_string());

    let path = get_path_nodes(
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
    assert_eq!(last.method, "door");
    assert_eq!((last.x, last.y), (0.0, 0.0));

    clear();
}

#[test]
fn test_uses_town_warp_within_radius() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns =
        vec![[0.0, 0.0], [1000.0, 1000.0], [0.0, 1000.0], [1000.0, 0.0]].into_boxed_slice();
    g.maps.insert("town_map".to_string(), map_data);

    let mut geom = GGeometry::default();
    geom.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("town_map".to_string(), geom);

    prepare_map(&g, &"town_map".to_string());

    let short_radius_path = get_path_nodes(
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
    assert!(short_radius_path.iter().any(|n| n.method == "town"));
    let last = short_radius_path.last().unwrap();
    assert!(dist(last.x, last.y, 50.0, 0.0) <= 15.0 + 1e-4);
    assert!(is_walkable("town_map", last.x, last.y));

    let wide_radius_path = get_path_nodes(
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
    assert!(wide_radius_path.iter().any(|n| n.method == "town"));
    let last_wide = wide_radius_path.last().unwrap();
    assert_eq!((last_wide.x, last_wide.y), (0.0, 0.0));

    clear();
}

#[test]
fn test_respects_avoid_maps_with_get_within() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();

    let mut start_map = GMap::default();
    start_map.spawns = vec![[0.0, 0.0]].into_boxed_slice();
    start_map.doors = vec![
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
    ];
    g.maps.insert("start_map".to_string(), start_map);
    g.geometry
        .insert("start_map".to_string(), GGeometry::default());

    let mut long_map = GMap::default();
    long_map.spawns = vec![[0.0, 0.0], [1000.0, 0.0]].into_boxed_slice();
    long_map.doors = vec![GDoor {
        x: 1000.0,
        y: 0.0,
        width: 10.0,
        height: 10.0,
        map_to: "finish_map".to_string(),
        spawn_to: 0,
        spawn_from: 1,
        requires_key: false,
        key: None,
    }];
    g.maps.insert("long_map".to_string(), long_map);
    g.geometry
        .insert("long_map".to_string(), GGeometry::default());

    let mut short_map = GMap::default();
    short_map.spawns = vec![[0.0, 0.0], [20.0, 0.0]].into_boxed_slice();
    short_map.doors = vec![GDoor {
        x: 20.0,
        y: 0.0,
        width: 10.0,
        height: 10.0,
        map_to: "finish_map".to_string(),
        spawn_to: 0,
        spawn_from: 1,
        requires_key: false,
        key: None,
    }];
    g.maps.insert("short_map".to_string(), short_map);
    g.geometry
        .insert("short_map".to_string(), GGeometry::default());

    let mut finish_map = GMap::default();
    finish_map.spawns = vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice();
    g.maps.insert("finish_map".to_string(), finish_map);
    let mut finish_geom = GGeometry::default();
    finish_geom.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("finish_map".to_string(), finish_geom);

    prepare_map(&g, &"start_map".to_string());
    prepare_map(&g, &"long_map".to_string());
    prepare_map(&g, &"short_map".to_string());
    prepare_map(&g, &"finish_map".to_string());

    let rerouted = get_path_nodes(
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
    assert!(is_walkable("finish_map", last.x, last.y));

    let blocked = get_path_nodes(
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

    clear();
}

#[test]
fn test_reaches_target_outside_convex_hull() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns = vec![[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    prepare_map(&g, &"main".to_string());

    let path = get_path_nodes("main", 0.0, 0.0, "main", 120.0, 0.0, Some(&within_opts(30.0)))
        .expect("Expected path reaching inside convex hull within radius");
    let last = path.last().unwrap();
    assert!((last.x - 90.0).abs() < 1e-3);
    assert!((last.y - 0.0).abs() < 1e-3);
    assert!(dist(last.x, last.y, 120.0, 0.0) <= 30.0 + 1e-4);
    assert!(is_walkable("main", last.x, last.y));

    assert_eq!(
        get_path_nodes("main", 0.0, 0.0, "main", 120.0, 0.0, Some(&within_opts(10.0))),
        None
    );

    clear();
}

#[test]
fn test_falls_back_for_invalid_radius() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns = vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom = GGeometry::default();
    geom.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("main".to_string(), geom);

    prepare_map(&g, &"main".to_string());

    for invalid_radius in [0.0, -10.0, f32::NAN, f32::INFINITY] {
        let opts = within_opts(invalid_radius);
        assert_eq!(
            get_path_nodes("main", 0.0, 0.0, "main", 50.0, 0.0, Some(&opts)),
            None
        );

        let exact = get_path_nodes("main", 0.0, 0.0, "main", 30.0, 0.0, Some(&opts))
            .expect("Expected normal exact path fallback");
        let last = exact.last().unwrap();
        assert_eq!((last.x, last.y), (30.0, 0.0));
    }

    clear();
}

#[test]
fn test_excludes_wall_interior_within_endpoint() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns = vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom = GGeometry::default();
    // Wall unwalkable interior x in (41, 59): disk of radius 8 around (50, 0) only touches wall interior
    geom.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("main".to_string(), geom);

    prepare_map(&g, &"main".to_string());

    assert_eq!(
        get_path_nodes("main", 0.0, 0.0, "main", 50.0, 0.0, Some(&within_opts(8.0))),
        None
    );

    clear();
}

#[test]
fn test_avoid_town_with_get_within() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns =
        vec![[0.0, 0.0], [1000.0, 1000.0], [0.0, 1000.0], [1000.0, 0.0]].into_boxed_slice();
    g.maps.insert("town_map".to_string(), map_data);

    let mut geom = GGeometry::default();
    geom.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("town_map".to_string(), geom);

    prepare_map(&g, &"town_map".to_string());

    let path = get_path_nodes(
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
        path.iter().all(|n| n.method != "town"),
        "Path must not use town warp when avoidTown is true"
    );
    let last = path.last().unwrap();
    assert!(dist(last.x, last.y, 50.0, 0.0) <= 15.0 + 1e-4);
    assert!(is_walkable("town_map", last.x, last.y));

    clear();
}
