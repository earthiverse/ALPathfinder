use alpathfinder::g::{GData, GGeometry, GMap};
use alpathfinder::{PathMethod, PathOptions, Pathfinder};

#[test]
fn test_avoid_town_option() {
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

    // Case 1: Without avoidTown (default false), town warp should be chosen
    let path_with_town = pf
        .get_path_nodes(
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
        path_with_town
            .iter()
            .any(|node| node.method == PathMethod::Town),
        "Path should utilize town warp when avoidTown is false"
    );

    // Case 2: With avoidTown = true, town warp must NOT be used
    let path_avoid_town = pf
        .get_path_nodes(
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
        path_avoid_town
            .iter()
            .all(|node| node.method != PathMethod::Town),
        "Path must not use town warp when avoidTown is true"
    );
}

#[test]
fn test_avoid_town_blocks_graph_town_edges() {
    let mut g = GData::default();

    let map = GMap {
        spawns: vec![
            [0.0, 0.0],
            [1000.0, 1000.0],
            [1000.0, -500.0],
            [0.0, -500.0],
        ]
        .into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("avoid_wall_map".to_string(), map);

    // Blocks the straight line from (1000, 1000) to (5, 0), forcing graph search around y < -3
    let geom = GGeometry {
        x_lines: Some(vec![[500, 0, 1100]]),
        ..Default::default()
    };
    g.geometry.insert("avoid_wall_map".to_string(), geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "avoid_wall_map")
        .expect("Failed to prepare avoid_wall_map");

    assert!(
        !pf.can_walk_path("avoid_wall_map", 1000.0, 1000.0, 5.0, 0.0),
        "Direct path should be blocked by wall"
    );

    let path_with_town = pf
        .get_path_nodes(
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
        path_with_town
            .iter()
            .any(|node| node.method == PathMethod::Town),
        "Path should utilize town warp when avoidTown is false"
    );

    let path_avoid_town = pf
        .get_path_nodes(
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
        path_avoid_town
            .iter()
            .all(|node| node.method != PathMethod::Town),
        "Graph path must not use town warp when avoidTown is true"
    );
    assert_eq!(path_avoid_town.last().unwrap().x, 5.0);
    assert_eq!(path_avoid_town.last().unwrap().y, 0.0);
}

#[test]
fn test_zone_maps_disallow_town_warp() {
    let mut g = GData::default();

    let map = GMap {
        spawns: vec![[0.0, 0.0], [1000.0, 1000.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("zone_cave".to_string(), map);

    let geom = GGeometry {
        x_lines: Some(vec![[2000, -2000, 2000]]),
        ..Default::default()
    };
    g.geometry.insert("zone_cave".to_string(), geom);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "zone_cave")
        .expect("Failed to prepare zone_cave");

    // Even without avoidTown, maps starting with "zone_" never allow town warp
    let path = pf
        .get_path_nodes(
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
        path.iter().all(|node| node.method != PathMethod::Town),
        "zone_ maps should never utilize town warp"
    );

    let within_path = pf
        .get_path_nodes(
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
        within_path
            .iter()
            .all(|node| node.method != PathMethod::Town),
        "zone_ maps should never utilize town warp with getWithin"
    );
}
