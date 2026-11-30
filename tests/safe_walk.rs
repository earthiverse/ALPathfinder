use alpathfinder::g::{GData, GGeometry, GMap};
use alpathfinder::{
    add_cheat_path, clear, get_safe_walk_node, is_walkable, prepare_map, SafeWalkPoint,
};
use std::sync::Mutex;

static TEST_MUTEX: Mutex<()> = Mutex::new(());

#[test]
fn test_safe_walk_suite() {
    let _lock = TEST_MUTEX.lock().unwrap();

    // 1. Map with a wall at x = 50
    clear();
    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns = vec![[0.0, 0.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom_data = GGeometry::default();
    // Wall at x = 50, from y = -100 to 100 (unwalkable x: [41, 59], y: [-103, 108])
    geom_data.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("main".to_string(), geom_data);

    prepare_map(&g, &"main".to_string());

    assert!(is_walkable("main", 0.0, 0.0));
    assert!(is_walkable("main", 30.0, 0.0));
    assert!(!is_walkable("main", 50.0, 0.0));

    // A. Unobstructed walk to a point before the wall
    let result_unobstructed = get_safe_walk_node("main", 0.0, 0.0, 30.0, 0.0);
    assert_eq!(
        result_unobstructed,
        Some(SafeWalkPoint {
            map: "main".to_string(),
            x: 30.0,
            y: 0.0,
        })
    );

    // B. Walk towards destination beyond the wall at (100, 0)
    // Should stop right in front of the wall boundary (x <= 41.0)
    let result_blocked = get_safe_walk_node("main", 0.0, 0.0, 100.0, 0.0);
    assert!(result_blocked.is_some());
    let pt = result_blocked.unwrap();
    assert_eq!(pt.map, "main");
    assert_eq!(pt.y, 0.0);
    assert!(pt.x <= 41.0);
    assert!(pt.x > 38.0);
    assert!(is_walkable("main", pt.x, pt.y));

    // C. Starting inside an unwalkable wall returns None
    let result_inside = get_safe_walk_node("main", 50.0, 0.0, 100.0, 0.0);
    assert_eq!(result_inside, None);

    // D. Same start and destination point returns the start point
    let result_same = get_safe_walk_node("main", 10.0, 0.0, 10.0, 0.0);
    assert_eq!(
        result_same,
        Some(SafeWalkPoint {
            map: "main".to_string(),
            x: 10.0,
            y: 0.0,
        })
    );

    // 2. With cheat path across the wall
    clear();
    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns = vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom_data = GGeometry::default();
    geom_data.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("main".to_string(), geom_data);

    add_cheat_path("main", 0.0, 0.0, 100.0, 0.0);
    prepare_map(&g, &"main".to_string());

    let result_cheat = get_safe_walk_node("main", 0.0, 0.0, 100.0, 0.0);
    assert_eq!(
        result_cheat,
        Some(SafeWalkPoint {
            map: "main".to_string(),
            x: 100.0,
            y: 0.0,
        })
    );

    clear();
}

#[test]
fn test_stops_at_convex_hull_boundary() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns = vec![[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    prepare_map(&g, &"main".to_string());

    let horizontal = get_safe_walk_node("main", 10.0, 10.0, 200.0, 10.0).unwrap();
    assert!((horizontal.x - 90.0).abs() < 1e-3);
    assert!((horizontal.y - 10.0).abs() < 1e-3);
    assert!(is_walkable("main", horizontal.x, horizontal.y));

    let diagonal = get_safe_walk_node("main", 10.0, 10.0, 200.0, 200.0).unwrap();
    assert!((diagonal.x - 50.0).abs() < 1e-3);
    assert!((diagonal.y - 50.0).abs() < 1e-3);
    assert!(is_walkable("main", diagonal.x, diagonal.y));

    clear();
}

#[test]
fn test_stops_at_diagonal_wall_hit() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns =
        vec![[0.0, -100.0], [100.0, -100.0], [0.0, 100.0], [100.0, 100.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom_data = GGeometry::default();
    geom_data.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("main".to_string(), geom_data);

    prepare_map(&g, &"main".to_string());

    let left_hit = get_safe_walk_node("main", 3.7, -11.3, 97.3, 61.9).unwrap();
    let expected_left_y = -11.3 + ((41.0 - 3.7) / (97.3 - 3.7)) * (61.9 + 11.3);
    assert!(left_hit.x <= 41.0 && left_hit.x > 40.99);
    assert!((left_hit.y - expected_left_y).abs() < 1e-2);
    assert!(is_walkable("main", left_hit.x, left_hit.y));

    let right_hit = get_safe_walk_node("main", 97.3, 61.9, 3.7, -11.3).unwrap();
    let expected_right_y = 61.9 + ((59.0 - 97.3) / (3.7 - 97.3)) * (-11.3 - 61.9);
    assert!(right_hit.x >= 59.0 && right_hit.x < 59.01);
    assert!((right_hit.y - expected_right_y).abs() < 1e-2);
    assert!(is_walkable("main", right_hit.x, right_hit.y));

    clear();
}

#[test]
fn test_stops_at_wall_corner_entry() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();
    let mut map_data = GMap::default();
    map_data.spawns =
        vec![[0.0, 50.0], [100.0, 50.0], [0.0, -150.0], [100.0, -150.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), map_data);

    let mut geom_data = GGeometry::default();
    // Wall at x = 50, from y = -100 to -40 (bottom-left corner at (41, -32))
    geom_data.x_lines = Some(vec![[50, -100, -40]]);
    g.geometry.insert("main".to_string(), geom_data);

    prepare_map(&g, &"main".to_string());

    assert_eq!(
        get_safe_walk_node("main", 1.0, 8.0, 82.0, -73.0),
        Some(SafeWalkPoint {
            map: "main".to_string(),
            x: 41.0,
            y: -32.0,
        })
    );
    assert_eq!(
        get_safe_walk_node("main", 41.0, -32.0, 50.0, -70.0),
        Some(SafeWalkPoint {
            map: "main".to_string(),
            x: 41.0,
            y: -32.0,
        })
    );
    assert_eq!(
        get_safe_walk_node("main", 41.0, -70.0, 50.0, -70.0),
        Some(SafeWalkPoint {
            map: "main".to_string(),
            x: 41.0,
            y: -70.0,
        })
    );

    clear();
}

#[test]
fn test_grazes_wall_edge_without_stopping() {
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

    assert_eq!(
        get_safe_walk_node("main", 0.0, -32.0, 100.0, -32.0),
        Some(SafeWalkPoint {
            map: "main".to_string(),
            x: 100.0,
            y: -32.0,
        })
    );
    assert_eq!(
        get_safe_walk_node("main", 20.0, -53.0, 62.0, -11.0),
        Some(SafeWalkPoint {
            map: "main".to_string(),
            x: 62.0,
            y: -11.0,
        })
    );

    let clipped = get_safe_walk_node("main", 20.0, -55.0, 62.0, -13.0).unwrap();
    assert!(clipped.x <= 41.0 && clipped.x > 40.99);
    assert!((clipped.y - (-34.0)).abs() < 1e-2);
    assert!(is_walkable("main", clipped.x, clipped.y));

    clear();
}
