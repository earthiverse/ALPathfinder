mod common;

use alpathfinder::Pathfinder;
use common::{WorldBuilder, single_map_pathfinder};

#[test]
fn test_find_closest_node_partitioning_and_walls() {
    let pf = WorldBuilder::new()
        .wall_map("main", &[[0.0, 0.0], [100.0, 0.0]], &[[50, -100, 100]], &[])
        .wall_map("halloween", &[[500.0, 500.0]], &[[600, 400, 600]], &[])
        .prepare();

    // Querying "halloween" finds a reachable node on "halloween"
    let hw_node = pf.get_closest_node("halloween", 500.0, 500.0);
    assert!(hw_node.is_some());

    // At (10.0, 0.0), node at (0.0, 0.0) is reachable and closest
    let main_node = pf.get_closest_node("main", 10.0, 0.0);
    assert!(main_node.is_some());

    // Unknown map returns None
    assert_eq!(pf.get_closest_node("nonexistent", 0.0, 0.0), None);
}

#[test]
fn test_finds_closer_vertex_outside_triangle() {
    let pf = single_map_pathfinder(
        "main",
        &[[0.0, 0.0], [100.0, 0.0], [50.0, 200.0], [50.0, -40.0]],
        &[],
        &[],
    );

    let closer = pf.get_closest_node("main", 50.0, -40.0);
    let corner = pf.get_closest_node("main", 0.0, 0.0);
    let found = pf.get_closest_node("main", 50.0, 1.0);

    assert!(closer.is_some());
    assert_eq!(found, closer);
    assert_ne!(found, corner);
}

#[test]
fn test_ignores_closer_node_behind_wall() {
    let pf = single_map_pathfinder("main", &[[0.0, 0.0], [65.0, 0.0]], &[[50, -100, 100]], &[]);

    let left_spawn = pf.get_closest_node("main", 0.0, 0.0);
    let right_spawn = pf.get_closest_node("main", 65.0, 0.0);
    let found = pf.get_closest_node("main", 35.0, 0.0);

    assert!(left_spawn.is_some());
    assert_eq!(found, left_spawn);
    assert_ne!(found, right_spawn);
}

#[test]
fn test_finds_closer_cheat_path_node() {
    let g = WorldBuilder::new()
        .wall_map(
            "main",
            &[[0.0, 0.0], [200.0, 0.0], [0.0, 200.0], [200.0, 200.0]],
            &[[100, -50, 250]],
            &[],
        )
        .build();
    let mut pf = Pathfinder::new();
    pf.add_cheat_path("main", 50.0, 100.0, 150.0, 100.0);
    pf.prepare_map(&g, "main").expect("prepare main");

    let cheat_node = pf.get_closest_node("main", 50.0, 100.0);
    let corner_node = pf.get_closest_node("main", 0.0, 0.0);
    let found = pf.get_closest_node("main", 52.0, 100.0);

    assert!(cheat_node.is_some());
    assert_eq!(found, cheat_node);
    assert_ne!(found, corner_node);
}

#[test]
fn test_returns_none_for_unwalkable_point() {
    let pf = single_map_pathfinder(
        "main",
        &[[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]],
        &[[50, -100, 100]],
        &[],
    );

    assert_eq!(pf.get_closest_node("main", 50.0, 0.0), None);
    assert_eq!(pf.get_closest_node("main", -500.0, -500.0), None);
    assert_eq!(pf.get_closest_node("main", f32::NAN, 0.0), None);
}

#[test]
fn test_hollow_obstacle_vertex_returns_none() {
    // Closed four-wall obstacle forms an unreachable inner cavity with corners at (113..135, -304..-299).
    let pf = single_map_pathfinder(
        "main",
        &[[0.0, 0.0]],
        &[[104, -312, -296], [144, -312, -296]],
        &[[-312, 104, 144], [-296, 104, 144]],
    );

    assert!(pf.get_closest_node("main", 95.0, -315.0).is_some());
    assert_eq!(pf.get_closest_node("main", 113.0, -304.0), None);
}
