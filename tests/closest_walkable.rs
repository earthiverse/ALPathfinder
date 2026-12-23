use alpathfinder::g::{GData, GGeometry, GMap};
use alpathfinder::{
    PathOptions, Pathfinder, SafeWalkPoint, clear, find_closest_walkable, prepare_map,
};
use std::sync::Mutex;

static TEST_MUTEX: Mutex<()> = Mutex::new(());

fn build_wall_map() -> GData {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    // Wall at x = 50 inflates to unwalkable interior x in (41, 59), y in (-103, 108).
    let geom_data = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom_data);
    g
}

#[test]
fn test_walkable_point_returns_unchanged() {
    let g = build_wall_map();
    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    let point = pf.find_closest_walkable("main", 10.25, 20.75, None);
    assert_eq!(
        point,
        Some(SafeWalkPoint {
            map: "main".to_string(),
            x: 10.25,
            y: 20.75,
        })
    );

    // Zero max distance still accepts a point that is already walkable.
    let zero_bound = pf.find_closest_walkable("main", 10.25, 20.75, Some(0.0));
    assert_eq!(zero_bound, point);
}

#[test]
fn test_fractional_wall_strip_projects_outside() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [-400.0, 0.0], [-200.0, -300.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("halloween".to_string(), map_data);

    // Bottom wall at y = -184 inflates to y = -176; (-200, -176.5) sits 0.5px inside the wall.
    let geom_data = GGeometry {
        y_lines: Some(vec![[-184, -280, -152]]),
        ..Default::default()
    };
    g.geometry.insert("halloween".to_string(), geom_data);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "halloween").expect("prepare halloween");

    assert!(!pf.is_walkable("halloween", -200.0, -176.5));
    assert_eq!(
        pf.get_safe_walk_node("halloween", -200.0, -176.5, -200.0, -150.0),
        None
    );
    assert_eq!(
        pf.get_path_nodes("halloween", -200.0, -176.5, "halloween", 0.0, 0.0, None),
        None
    );

    let recovered = pf
        .find_closest_walkable("halloween", -200.0, -176.5, Some(2.0))
        .expect("expected closest walkable point on wall edge");
    assert_eq!(
        recovered,
        SafeWalkPoint {
            map: "halloween".to_string(),
            x: -200.0,
            y: -176.0,
        }
    );

    // Recovered point must work across walkability, safe-walk, and pathfinding.
    assert!(pf.is_walkable("halloween", recovered.x, recovered.y));
    let safe_step = pf
        .get_safe_walk_node("halloween", recovered.x, recovered.y, -200.0, -150.0)
        .expect("expected safe walk from recovered point");
    assert_eq!((safe_step.x, safe_step.y), (-200.0, -150.0));
    assert!(
        pf.get_path_nodes(
            "halloween",
            recovered.x,
            recovered.y,
            "halloween",
            0.0,
            0.0,
            None
        )
        .is_some()
    );
}

#[test]
fn test_wall_interior_projects_to_nearest_side() {
    let g = build_wall_map();
    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    // Left half of wall interior projects to x = 41.
    assert_eq!(
        pf.find_closest_walkable("main", 44.0, 0.0, None),
        Some(SafeWalkPoint {
            map: "main".to_string(),
            x: 41.0,
            y: 0.0,
        })
    );

    // Right half of wall interior projects to x = 59.
    assert_eq!(
        pf.find_closest_walkable("main", 56.0, 0.0, None),
        Some(SafeWalkPoint {
            map: "main".to_string(),
            x: 59.0,
            y: 0.0,
        })
    );
}

#[test]
fn test_hollow_obstacle_skips_inner_cavity() {
    let mut g = GData::default();
    // Surround the hollow obstacle with spawns so walkable faces border all four outer sides.
    let map_data = GMap {
        spawns: vec![[0.0, 0.0], [200.0, -300.0], [120.0, -350.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    // Closed four-wall obstacle has outer boundary x in [95, 153], y in [-315, -288]
    // and an unreachable inner cavity with corners at (113..135, -304..-299).
    let geom_data = GGeometry {
        x_lines: Some(vec![[104, -312, -296], [144, -312, -296]]),
        y_lines: Some(vec![[-312, 104, 144], [-296, 104, 144]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom_data);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    // Query at an unreachable inner cavity vertex must recover to the outer boundary (y = -315 or -288).
    let recovered = pf
        .find_closest_walkable("main", 113.0, -304.0, None)
        .expect("expected outer boundary point");
    assert_eq!(
        recovered,
        SafeWalkPoint {
            map: "main".to_string(),
            x: 113.0,
            y: -315.0,
        }
    );

    let opts = PathOptions {
        avoid_town: Some(true),
        ..Default::default()
    };
    assert!(
        pf.get_path_nodes(
            "main",
            recovered.x,
            recovered.y,
            "main",
            0.0,
            0.0,
            Some(&opts)
        )
        .is_some()
    );
}

#[test]
fn test_outside_convex_hull_projects_to_boundary() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[100.0, 0.0], [100.0, 100.0], [0.0, 100.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    // Point outside the hypotenuse x + y = 100 projects onto a fully walkable boundary point.
    let outside = pf
        .find_closest_walkable("main", 40.0, 40.0, None)
        .expect("expected projection onto hull");
    assert_eq!(
        outside,
        SafeWalkPoint {
            map: "main".to_string(),
            x: 50.0,
            y: 50.0,
        }
    );

    // Point inside the diagonal hull stays unchanged without integer truncation rejecting (50, 49).
    assert!(pf.is_walkable("main", 50.6, 49.6));
    let diag_inside = pf
        .find_closest_walkable("main", 50.6, 49.6, Some(2.0))
        .expect("expected walkable point inside diagonal edge");
    assert_eq!(
        diag_inside,
        SafeWalkPoint {
            map: "main".to_string(),
            x: 50.6,
            y: 49.6,
        }
    );
    let safe = pf
        .get_safe_walk_node("main", diag_inside.x, diag_inside.y, 75.0, 75.0)
        .expect("expected safe walk from point near diagonal edge");
    assert_eq!((safe.x, safe.y), (75.0, 75.0));
    assert!(
        pf.get_path_nodes("main", 50.6, 49.6, "main", 75.0, 75.0, None)
            .is_some()
    );
}

#[test]
fn test_max_distance_boundary() {
    let g = build_wall_map();
    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    // (45, 0) is exactly 4 px from the nearest walkable edge at x = 41.
    assert_eq!(pf.find_closest_walkable("main", 45.0, 0.0, Some(3.9)), None);
    assert_eq!(
        pf.find_closest_walkable("main", 45.0, 0.0, Some(4.0)),
        Some(SafeWalkPoint {
            map: "main".to_string(),
            x: 41.0,
            y: 0.0,
        })
    );
    assert_eq!(
        pf.find_closest_walkable("main", 45.0, 0.0, None),
        Some(SafeWalkPoint {
            map: "main".to_string(),
            x: 41.0,
            y: 0.0,
        })
    );
}

#[test]
fn test_single_spawn_map_projects_to_spawn() {
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[10.0, 20.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);
    g.geometry.insert("main".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    assert_eq!(
        pf.find_closest_walkable("main", 15.0, 20.0, Some(4.0)),
        None
    );
    assert_eq!(
        pf.find_closest_walkable("main", 15.0, 20.0, Some(5.0)),
        Some(SafeWalkPoint {
            map: "main".to_string(),
            x: 10.0,
            y: 20.0,
        })
    );
}

#[test]
fn test_invalid_inputs_return_none() {
    let g = build_wall_map();
    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    assert_eq!(pf.find_closest_walkable("unknown", 0.0, 0.0, None), None);
    assert_eq!(pf.find_closest_walkable("main", f32::NAN, 0.0, None), None);
    assert_eq!(
        pf.find_closest_walkable("main", f32::INFINITY, 0.0, None),
        None
    );
    assert_eq!(
        pf.find_closest_walkable("main", 45.0, 0.0, Some(-1.0)),
        None
    );
    assert_eq!(
        pf.find_closest_walkable("main", 45.0, 0.0, Some(f32::NAN)),
        None
    );
    assert_eq!(pf.find_closest_walkable("main", 45.0, 0.0, Some(0.0)), None);
}

#[test]
fn test_global_function_finds_walkable_point() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let g = build_wall_map();
    prepare_map(&g, "main").expect("prepare main");

    assert_eq!(
        find_closest_walkable("main", 45.0, 0.0, Some(5.0)),
        Some(SafeWalkPoint {
            map: "main".to_string(),
            x: 41.0,
            y: 0.0,
        })
    );

    clear();
}
