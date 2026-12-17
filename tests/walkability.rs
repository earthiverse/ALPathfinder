use alpathfinder::g::{GData, GGeometry, GMap};
use alpathfinder::{
    PathOptions, Pathfinder, can_walk_path, clear, get_closest_node, get_path_nodes,
    get_safe_walk_node, is_walkable, prepare_map,
};
use std::sync::Mutex;

static TEST_MUTEX: Mutex<()> = Mutex::new(());

#[test]
fn test_rejects_wall_interior_points() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns = vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom_data = GGeometry::default();
    // Wall at x = 50, from y = -100 to 100 (unwalkable interior x in (41, 59), y in (-103, 108))
    geom_data.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("main".to_string(), geom_data);

    prepare_map(&g, &"main".to_string());

    assert!(!is_walkable("main", 45.0, 0.0));
    assert!(!is_walkable("main", 50.0, 0.0));
    assert!(!is_walkable("main", 55.0, 0.0));

    assert!(is_walkable("main", 40.0, 0.0));
    assert!(is_walkable("main", 60.0, 0.0));
    assert!(is_walkable("main", 41.0, 0.0));
    assert!(is_walkable("main", 59.0, 0.0));

    clear();
}

#[test]
fn test_blocks_path_into_wall_interior() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns = vec![[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom_data = GGeometry::default();
    // Wall at x = 50, from y = -100 to -40 (bottom-left corner at (41, -32))
    geom_data.x_lines = Some(vec![[50, -100, -40]]);
    g.geometry.insert("main".to_string(), geom_data);

    prepare_map(&g, &"main".to_string());

    assert!(is_walkable("main", 40.0, -70.0));
    assert!(get_path_nodes("main", 0.0, 0.0, "main", 40.0, -70.0, None).is_some());

    assert!(!is_walkable("main", 50.0, -70.0));
    assert!(!can_walk_path("main", 41, -32, 50, -70));
    assert_eq!(get_closest_node("main", 50.0, -70.0), None);
    assert_eq!(
        get_path_nodes("main", 0.0, 0.0, "main", 50.0, -70.0, None),
        None
    );

    clear();
}

#[test]
fn test_blocks_safe_walk_from_wall() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns = vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom_data = GGeometry::default();
    geom_data.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("main".to_string(), geom_data);

    prepare_map(&g, &"main".to_string());

    assert_eq!(get_safe_walk_node("main", 45.0, 0.0, 0.0, 0.0), None);
    assert_eq!(get_safe_walk_node("main", 55.0, 0.0, 100.0, 0.0), None);

    clear();
}

#[test]
fn test_allows_long_open_walk() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns =
        vec![[-1000.0, 0.0], [1000.0, 0.0], [0.0, 1000.0], [0.0, -1000.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    prepare_map(&g, &"main".to_string());

    assert!(can_walk_path("main", -900, 0, 900, 0));
    assert!(can_walk_path("main", -400, -400, 400, 400));

    clear();
}

#[test]
fn test_blocks_corner_to_corner_wall_cut() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns = vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom_data = GGeometry::default();
    geom_data.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("main".to_string(), geom_data);

    prepare_map(&g, &"main".to_string());

    assert!(!can_walk_path("main", 41, -103, 59, 108));
    assert!(!can_walk_path("main", 41, 108, 59, -103));
    assert!(!can_walk_path("main", 41, -103, 50, 108));
    assert!(!can_walk_path("main", 41, 0, 50, -103));

    clear();
}

#[test]
fn test_allows_walk_to_wall_boundary() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns = vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom_data = GGeometry::default();
    geom_data.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("main".to_string(), geom_data);

    prepare_map(&g, &"main".to_string());

    assert!(can_walk_path("main", 0, 0, 41, 0));
    assert!(can_walk_path("main", 41, 0, 0, 0));
    assert!(can_walk_path("main", 100, 0, 59, 0));
    assert!(can_walk_path("main", 41, -50, 41, 50));

    let path = get_path_nodes("main", 0.0, 0.0, "main", 41.0, 0.0, None)
        .expect("Expected direct path to walkable wall boundary");
    assert_eq!(path.len(), 1);
    assert_eq!((path[0].x, path[0].y), (41.0, 0.0));
    assert_eq!(path[0].method, "move");

    assert!(!can_walk_path("main", 0, 0, 42, 0));
    assert!(!can_walk_path("main", 41, 0, 59, 0));

    clear();
}

#[test]
fn test_allows_grazing_wall_corner() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns =
        vec![[0.0, 0.0], [100.0, 0.0], [0.0, -150.0], [100.0, -150.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom_data = GGeometry::default();
    // Wall at x = 50, from y = -100 to -40 (bottom-left corner at (41, -32))
    geom_data.x_lines = Some(vec![[50, -100, -40]]);
    g.geometry.insert("main".to_string(), geom_data);

    prepare_map(&g, &"main".to_string());

    assert!(can_walk_path("main", 0, -32, 100, -32));
    assert!(can_walk_path("main", 20, -53, 62, -11));
    assert!(!can_walk_path("main", 20, -55, 62, -13));

    clear();
}

#[test]
fn test_blocks_walk_outside_convex_hull() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns = vec![[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    prepare_map(&g, &"main".to_string());

    assert!(can_walk_path("main", 10, 10, 40, 40));
    assert!(!can_walk_path("main", 10, 10, 90, 90));
    assert!(!can_walk_path("main", -50, -50, 150, 150));

    clear();
}

#[test]
fn test_hollow_obstacle_inner_vertices_unwalkable() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    // Closed four-wall obstacle forms an unreachable inner cavity with corners at (113..135, -304..-299).
    let geom_data = GGeometry {
        x_lines: Some(vec![[104, -312, -296], [144, -312, -296]]),
        y_lines: Some(vec![[-312, 104, 144], [-296, 104, 144]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom_data);

    prepare_map(&g, "main");

    // Outer inflated boundary corners stay walkable.
    assert!(is_walkable("main", 95.0, -315.0));
    assert!(is_walkable("main", 153.0, -288.0));

    // Inner cavity vertices are unreachable from spawn and must not be walkable.
    assert!(!is_walkable("main", 113.0, -304.0));
    assert!(!is_walkable("main", 135.0, -299.0));

    clear();
}

#[test]
fn test_single_spawn_vertex_remains_walkable() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[10.0, 20.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    prepare_map(&g, "main");

    assert!(is_walkable("main", 10.0, 20.0));

    clear();
}

#[test]
fn test_non_finite_coordinates_are_rejected() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert!(!pf.is_walkable("main", bad, 0.0));
        assert!(!pf.is_walkable("main", 0.0, bad));

        let avoid_town_opts = PathOptions {
            avoid_town: Some(true),
            ..Default::default()
        };
        assert_eq!(
            pf.get_path_nodes("main", bad, 0.0, "main", 10.0, 0.0, Some(&avoid_town_opts)),
            None
        );
        assert_eq!(
            pf.get_path_nodes("main", 0.0, bad, "main", 10.0, 0.0, Some(&avoid_town_opts)),
            None
        );
        assert_eq!(
            pf.get_path_nodes("main", 0.0, 0.0, "main", bad, 0.0, Some(&avoid_town_opts)),
            None
        );
        assert_eq!(
            pf.get_path_nodes("main", 0.0, 0.0, "main", 10.0, bad, Some(&avoid_town_opts)),
            None
        );
    }
}

#[test]
fn test_invalid_spawn_coordinates_skip_map() {
    let mut pf = Pathfinder::new();

    for (name, bad_spawn) in [
        ("bad_nan", [f32::NAN, 0.0]),
        ("bad_inf", [f32::INFINITY, 0.0]),
        ("bad_subnormal", [f32::from_bits(1), 0.0]),
    ] {
        let mut g = GData::default();
        let bad_map = GMap {
            spawns: vec![[0.0, 0.0], bad_spawn].into_boxed_slice(),
            ..Default::default()
        };
        g.maps.insert(name.to_string(), bad_map);
        g.geometry.insert(name.to_string(), GGeometry::default());

        assert_eq!(pf.prepare_map(&g, name), None);
        assert!(!pf.is_walkable(name, 0.0, 0.0));
    }

    // Preparing a valid map after a failed map still succeeds cleanly.
    let mut valid_g = GData::default();
    let valid_map = GMap {
        spawns: vec![[0.0, 0.0], [50.0, 0.0], [0.0, 50.0]].into_boxed_slice(),
        ..Default::default()
    };
    valid_g.maps.insert("main".to_string(), valid_map);
    valid_g.geometry.insert("main".to_string(), GGeometry::default());

    assert_eq!(pf.prepare_map(&valid_g, "main"), Some(()));
    assert!(pf.is_walkable("main", 10.0, 10.0));
}
