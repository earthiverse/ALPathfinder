use alpathfinder::g::{GData, GGeometry, GMap};
use alpathfinder::{
    can_walk_path, clear, get_closest_node, get_path_nodes, get_safe_walk_node, is_walkable,
    prepare_map,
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
