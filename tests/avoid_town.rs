use alpathfinder::g::{GData, GGeometry, GMap};
use alpathfinder::{PathOptions, can_walk_path, clear, get_path_nodes, prepare_map};
use std::sync::Mutex;

static TEST_MUTEX: Mutex<()> = Mutex::new(());

#[test]
fn test_avoid_town_option() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();

    let mut map = GMap::default();
    // Spawn 0 is town spawn at (0, 0), Spawn 1 is far away at (1000, 1000)
    map.spawns = vec![[0.0, 0.0], [1000.0, 1000.0]].into_boxed_slice();
    g.maps.insert("town_map".to_string(), map);

    let mut geom = GGeometry::default();
    geom.x_lines = Some(vec![[2000, -2000, 2000]]);
    g.geometry.insert("town_map".to_string(), geom);

    prepare_map(&g, &"town_map".to_string()).expect("Failed to prepare town_map");

    // Case 1: Without avoidTown (default false), town warp should be chosen
    let path_with_town = get_path_nodes(
        "town_map",
        1000.0,
        1000.0,
        "town_map",
        5.0,
        0.0,
        Some(&PathOptions {
            speed: Some(80.0),
            avoid_town: Some(false),
            ..Default::default()
        }),
    )
    .expect("Path should be found");

    assert!(
        path_with_town.iter().any(|node| node.method == "town"),
        "Path should utilize town warp when avoidTown is false"
    );

    // Case 2: With avoidTown = true, town warp must NOT be used
    let path_avoid_town = get_path_nodes(
        "town_map",
        1000.0,
        1000.0,
        "town_map",
        5.0,
        0.0,
        Some(&PathOptions {
            speed: Some(80.0),
            avoid_town: Some(true),
            ..Default::default()
        }),
    )
    .expect("Path should be found with avoidTown");

    assert!(
        path_avoid_town.iter().all(|node| node.method != "town"),
        "Path must not use town warp when avoidTown is true"
    );

    clear();
}

#[test]
fn test_avoid_town_blocks_graph_town_edges() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();

    let mut map = GMap::default();
    map.spawns =
        vec![[0.0, 0.0], [1000.0, 1000.0], [1000.0, -500.0], [0.0, -500.0]].into_boxed_slice();
    g.maps.insert("avoid_wall_map".to_string(), map);

    let mut geom = GGeometry::default();
    // Blocks the straight line from (1000, 1000) to (5, 0), forcing graph search around y < -3
    geom.x_lines = Some(vec![[500, 0, 1100]]);
    g.geometry.insert("avoid_wall_map".to_string(), geom);

    prepare_map(&g, &"avoid_wall_map".to_string()).expect("Failed to prepare avoid_wall_map");

    assert!(
        !can_walk_path("avoid_wall_map", 1000, 1000, 5, 0),
        "Direct path should be blocked by wall"
    );

    let path_with_town = get_path_nodes(
        "avoid_wall_map",
        1000.0,
        1000.0,
        "avoid_wall_map",
        5.0,
        0.0,
        Some(&PathOptions {
            speed: Some(80.0),
            avoid_town: Some(false),
            ..Default::default()
        }),
    )
    .expect("Path with town warp should be found");

    assert!(
        path_with_town.iter().any(|node| node.method == "town"),
        "Path should utilize town warp when avoidTown is false"
    );

    let path_avoid_town = get_path_nodes(
        "avoid_wall_map",
        1000.0,
        1000.0,
        "avoid_wall_map",
        5.0,
        0.0,
        Some(&PathOptions {
            speed: Some(80.0),
            avoid_town: Some(true),
            ..Default::default()
        }),
    )
    .expect("Path routing around wall should be found when avoidTown is true");

    assert!(
        path_avoid_town.iter().all(|node| node.method != "town"),
        "Graph path must not use town warp when avoidTown is true"
    );
    assert_eq!(path_avoid_town.last().unwrap().x, 5.0);
    assert_eq!(path_avoid_town.last().unwrap().y, 0.0);

    clear();
}

#[test]
fn test_zone_maps_disallow_town_warp() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();

    let mut map = GMap::default();
    map.spawns = vec![[0.0, 0.0], [1000.0, 1000.0]].into_boxed_slice();
    g.maps.insert("zone_cave".to_string(), map);

    let mut geom = GGeometry::default();
    geom.x_lines = Some(vec![[2000, -2000, 2000]]);
    g.geometry.insert("zone_cave".to_string(), geom);

    prepare_map(&g, &"zone_cave".to_string()).expect("Failed to prepare zone_cave");

    // Even without avoidTown, maps starting with "zone_" never allow town warp
    let path = get_path_nodes(
        "zone_cave",
        1000.0,
        1000.0,
        "zone_cave",
        5.0,
        0.0,
        Some(&PathOptions {
            speed: Some(80.0),
            ..Default::default()
        }),
    )
    .expect("Path in zone_cave should be found");

    assert!(
        path.iter().all(|node| node.method != "town"),
        "zone_ maps should never utilize town warp"
    );

    let within_path = get_path_nodes(
        "zone_cave",
        1000.0,
        1000.0,
        "zone_cave",
        5.0,
        0.0,
        Some(&PathOptions {
            speed: Some(80.0),
            get_within: Some(15.0),
            ..Default::default()
        }),
    )
    .expect("getWithin path in zone_cave should be found");

    assert!(
        within_path.iter().all(|node| node.method != "town"),
        "zone_ maps should never utilize town warp with getWithin"
    );

    clear();
}
