use alpathfinder::g::{GData, GGeometry, GMap};
use alpathfinder::{add_cheat_path, clear, get_closest_node, prepare_map};
use std::sync::Mutex;

static TEST_MUTEX: Mutex<()> = Mutex::new(());

#[test]
fn test_find_closest_node_partitioning_and_walls() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();

    let mut main_map = GMap::default();
    main_map.spawns = vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), main_map);

    let mut hw_map = GMap::default();
    hw_map.spawns = vec![[500.0, 500.0]].into_boxed_slice();
    g.maps.insert("halloween".to_string(), hw_map);

    let mut geom = GGeometry::default();
    // Wall at x = 50, separating (0, 0) from (100, 0)
    geom.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("main".to_string(), geom);

    let mut hw_geom = GGeometry::default();
    hw_geom.x_lines = Some(vec![[600, 400, 600]]);
    g.geometry.insert("halloween".to_string(), hw_geom);

    prepare_map(&g, &"main".to_string());
    prepare_map(&g, &"halloween".to_string());

    // Querying "halloween" finds a reachable node on "halloween"
    let hw_node = get_closest_node("halloween", 500.0, 500.0);
    assert!(hw_node.is_some());

    // At (10.0, 0.0), node at (0.0, 0.0) is reachable and closest
    let main_node = get_closest_node("main", 10.0, 0.0);
    assert!(main_node.is_some());

    // Unknown map returns None
    assert_eq!(get_closest_node("nonexistent", 0.0, 0.0), None);

    clear();
}

#[test]
fn test_finds_closer_vertex_outside_triangle() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut main_map = GMap::default();
    main_map.spawns =
        vec![[0.0, 0.0], [100.0, 0.0], [50.0, 200.0], [50.0, -40.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), main_map);
    g.geometry.insert("main".to_string(), GGeometry::default());

    prepare_map(&g, &"main".to_string());

    let closer = get_closest_node("main", 50.0, -40.0);
    let corner = get_closest_node("main", 0.0, 0.0);
    let found = get_closest_node("main", 50.0, 1.0);

    assert!(closer.is_some());
    assert_eq!(found, closer);
    assert_ne!(found, corner);

    clear();
}

#[test]
fn test_ignores_closer_node_behind_wall() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut main_map = GMap::default();
    main_map.spawns = vec![[0.0, 0.0], [65.0, 0.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), main_map);

    let mut geom = GGeometry::default();
    geom.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("main".to_string(), geom);

    prepare_map(&g, &"main".to_string());

    let left_spawn = get_closest_node("main", 0.0, 0.0);
    let right_spawn = get_closest_node("main", 65.0, 0.0);
    let found = get_closest_node("main", 35.0, 0.0);

    assert!(left_spawn.is_some());
    assert_eq!(found, left_spawn);
    assert_ne!(found, right_spawn);

    clear();
}

#[test]
fn test_finds_closer_cheat_path_node() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut main_map = GMap::default();
    main_map.spawns =
        vec![[0.0, 0.0], [200.0, 0.0], [0.0, 200.0], [200.0, 200.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), main_map);

    let mut geom = GGeometry::default();
    geom.x_lines = Some(vec![[100, -50, 250]]);
    g.geometry.insert("main".to_string(), geom);

    add_cheat_path("main", 50.0, 100.0, 150.0, 100.0);
    prepare_map(&g, &"main".to_string());

    let cheat_node = get_closest_node("main", 50.0, 100.0);
    let corner_node = get_closest_node("main", 0.0, 0.0);
    let found = get_closest_node("main", 52.0, 100.0);

    assert!(cheat_node.is_some());
    assert_eq!(found, cheat_node);
    assert_ne!(found, corner_node);

    clear();
}

#[test]
fn test_returns_none_for_unwalkable_point() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut main_map = GMap::default();
    main_map.spawns = vec![[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), main_map);

    let mut geom = GGeometry::default();
    geom.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("main".to_string(), geom);

    prepare_map(&g, &"main".to_string());

    assert_eq!(get_closest_node("main", 50.0, 0.0), None);
    assert_eq!(get_closest_node("main", -500.0, -500.0), None);
    assert_eq!(get_closest_node("main", f32::NAN, 0.0), None);

    clear();
}

#[test]
fn test_hollow_obstacle_vertex_returns_none() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let main_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), main_map);

    // Closed four-wall obstacle forms an unreachable inner cavity with corners at (113..135, -304..-299).
    let geom = GGeometry {
        x_lines: Some(vec![[104, -312, -296], [144, -312, -296]]),
        y_lines: Some(vec![[-312, 104, 144], [-296, 104, 144]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom);

    prepare_map(&g, "main");

    assert!(get_closest_node("main", 95.0, -315.0).is_some());
    assert_eq!(get_closest_node("main", 113.0, -304.0), None);

    clear();
}
