use alpathfinder::g::{GData, GGeometry, GMap};
use alpathfinder::{PathMethod, PathOptions, Pathfinder};

#[test]
fn test_rejects_wall_interior_points() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    // Wall at x = 50, from y = -100 to 100 (unwalkable interior x in (41, 59), y in (-103, 108))
    let geom_data = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom_data);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    assert!(!pf.is_walkable("main", 41.5, 0.0));
    assert!(!pf.is_walkable("main", 45.0, 0.0));
    assert!(!pf.is_walkable("main", 50.0, 0.0));
    assert!(!pf.is_walkable("main", 55.0, 0.0));
    assert!(!pf.is_walkable("main", 58.5, 0.0));

    assert!(pf.is_walkable("main", 40.0, 0.0));
    assert!(pf.is_walkable("main", 40.5, 0.0));
    assert!(pf.is_walkable("main", 60.0, 0.0));
    assert!(pf.is_walkable("main", 59.5, 0.0));
    assert!(pf.is_walkable("main", 41.0, 0.0));
    assert!(pf.is_walkable("main", 59.0, 0.0));
}

#[test]
fn test_blocks_path_into_wall_interior() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    // Wall at x = 50, from y = -100 to -40 (bottom-left corner at (41, -32))
    let geom_data = GGeometry {
        x_lines: Some(vec![[50, -100, -40]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom_data);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    assert!(pf.is_walkable("main", 40.0, -70.0));
    assert!(
        pf.get_path_nodes("main", 0.0, 0.0, "main", 40.0, -70.0, None)
            .is_some()
    );

    assert!(!pf.is_walkable("main", 50.0, -70.0));
    assert!(!pf.can_walk_path("main", 41.0, -32.0, 50.0, -70.0));
    assert_eq!(pf.get_closest_node("main", 50.0, -70.0), None);
    assert_eq!(
        pf.get_path_nodes("main", 0.0, 0.0, "main", 50.0, -70.0, None),
        None
    );
}

#[test]
fn test_blocks_safe_walk_from_wall() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    let geom_data = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom_data);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    assert_eq!(pf.get_safe_walk_node("main", 45.0, 0.0, 0.0, 0.0), None);
    assert_eq!(pf.get_safe_walk_node("main", 55.0, 0.0, 100.0, 0.0), None);
}

#[test]
fn test_allows_long_open_walk() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[-1000.0, 0.0], [1000.0, 0.0], [0.0, 1000.0], [0.0, -1000.0]]
            .into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    assert!(pf.can_walk_path("main", -900.0, 0.0, 900.0, 0.0));
    assert!(pf.can_walk_path("main", -400.0, -400.0, 400.0, 400.0));
}

#[test]
fn test_blocks_corner_to_corner_wall_cut() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    let geom_data = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom_data);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    assert!(!pf.can_walk_path("main", 41.0, -103.0, 59.0, 108.0));
    assert!(!pf.can_walk_path("main", 41.0, 108.0, 59.0, -103.0));
    assert!(!pf.can_walk_path("main", 41.0, -103.0, 50.0, 108.0));
    assert!(!pf.can_walk_path("main", 41.0, 0.0, 50.0, -103.0));
}

#[test]
fn test_allows_walk_to_wall_boundary() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    let geom_data = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom_data);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    assert!(pf.can_walk_path("main", 0.0, 0.0, 41.0, 0.0));
    assert!(pf.can_walk_path("main", 41.0, 0.0, 0.0, 0.0));
    assert!(pf.can_walk_path("main", 100.0, 0.0, 59.0, 0.0));
    assert!(pf.can_walk_path("main", 41.0, -50.0, 41.0, 50.0));

    let path = pf
        .get_path_nodes("main", 0.0, 0.0, "main", 41.0, 0.0, None)
        .expect("Expected direct path to walkable wall boundary");
    assert_eq!(path.len(), 1);
    assert_eq!((path[0].x, path[0].y), (41.0, 0.0));
    assert_eq!(path[0].method, PathMethod::Move);

    assert!(!pf.can_walk_path("main", 0.0, 0.0, 42.0, 0.0));
    assert!(!pf.can_walk_path("main", 41.0, 0.0, 59.0, 0.0));
}

#[test]
fn test_allows_grazing_wall_corner() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0], [0.0, -150.0], [100.0, -150.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    // Wall at x = 50, from y = -100 to -40 (bottom-left corner at (41, -32))
    let geom_data = GGeometry {
        x_lines: Some(vec![[50, -100, -40]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom_data);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    assert!(pf.can_walk_path("main", 0.0, -32.0, 100.0, -32.0));
    assert!(pf.can_walk_path("main", 20.0, -53.0, 62.0, -11.0));
    // Half-pixel shift clips the wall at (41, -32.5) instead of truncating to the corner
    assert!(!pf.can_walk_path("main", 20.0, -53.5, 62.0, -11.5));
    assert!(!pf.can_walk_path("main", 20.0, -55.0, 62.0, -13.0));
}

#[test]
fn test_blocks_walk_outside_convex_hull() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    assert!(pf.can_walk_path("main", 10.0, 10.0, 40.0, 40.0));
    assert!(!pf.can_walk_path("main", 10.0, 10.0, 90.0, 90.0));
    assert!(!pf.can_walk_path("main", -50.0, -50.0, 150.0, 150.0));
}

#[test]
fn test_hollow_obstacle_inner_vertices_unwalkable() {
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

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    // Outer inflated boundary corners stay walkable.
    assert!(pf.is_walkable("main", 95.0, -315.0));
    assert!(pf.is_walkable("main", 153.0, -288.0));

    // Inner cavity vertices are unreachable from spawn and must not be walkable.
    assert!(!pf.is_walkable("main", 113.0, -304.0));
    assert!(!pf.is_walkable("main", 135.0, -299.0));
}

#[test]
fn test_single_spawn_vertex_remains_walkable() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[10.0, 20.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    assert!(pf.is_walkable("main", 10.0, 20.0));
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
        assert!(!pf.can_walk_path("main", bad, 0.0, 10.0, 0.0));
        assert!(!pf.can_walk_path("main", 0.0, bad, 10.0, 0.0));
        assert!(!pf.can_walk_path("main", 0.0, 0.0, bad, 0.0));
        assert!(!pf.can_walk_path("main", 0.0, 0.0, 10.0, bad));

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
    valid_g
        .geometry
        .insert("main".to_string(), GGeometry::default());

    assert_eq!(pf.prepare_map(&valid_g, "main"), Some(()));
    assert!(pf.is_walkable("main", 10.0, 10.0));
}

fn build_asymmetric_wall_world() -> Pathfinder {
    let mut g = GData::default();
    // Spawn (-5, 28) is the single closest vertex to (0, 0), pulling single-node A* over the top
    // of the wall (y = 58) even though going under the bottom (y = -23) is 27px shorter from (0, 0)
    let map_data = GMap {
        spawns: vec![
            [100.0, 15.0],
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
    pf
}

#[test]
fn test_off_vertex_start_picks_shorter_wall_side() {
    let pf = build_asymmetric_wall_world();
    let opts = PathOptions {
        avoid_town: Some(true),
        ..Default::default()
    };

    let path = pf
        .get_path_nodes("main", 0.0, 0.0, "main", 100.0, 15.0, Some(&opts))
        .expect("Expected path around wall");
    assert!(path[0].y < 0.0);
}

#[test]
fn test_off_vertex_target_picks_shorter_wall_side() {
    let pf = build_asymmetric_wall_world();
    let opts = PathOptions {
        avoid_town: Some(true),
        ..Default::default()
    };

    let path = pf
        .get_path_nodes("main", 100.0, 15.0, "main", 0.0, 0.0, Some(&opts))
        .expect("Expected reverse path around wall");
    assert!(path[0].y < 0.0);
}

#[test]
fn test_reversed_wall_lines_still_block() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);
    // Provide wall endpoints in descending order (max before min)
    g.geometry.insert(
        "main".to_string(),
        GGeometry {
            x_lines: Some(vec![[50, 100, -100]]),
            y_lines: Some(vec![[50, 100, -100]]),
            ..Default::default()
        },
    );

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    assert!(!pf.is_walkable("main", 50.0, 0.0));
    assert!(!pf.is_walkable("main", 0.0, 50.0));
    assert!(!pf.can_walk_path("main", 0.0, 0.0, 100.0, 0.0));
    assert!(!pf.can_walk_path("main", 0.0, 0.0, 0.0, 100.0));
}
