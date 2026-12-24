mod common;

use alpathfinder::Pathfinder;
use common::{WorldBuilder, single_map_pathfinder};

#[test]
fn test_add_cheat_path() {
    // Without cheat path (wall at x = 50, y = -100..100)
    let pf = single_map_pathfinder("main", &[[0.0, 0.0]], &[[50, -100, 100]], &[]);
    assert!(!pf.can_walk_path("main", 0.0, 0.0, 100.0, 0.0));
    assert!(!pf.is_walkable("main", 50.0, 0.0));

    // With cheat path across the wall
    let g = WorldBuilder::new()
        .wall_map("main", &[[0.0, 0.0], [100.0, 0.0]], &[[50, -100, 100]], &[])
        .build();
    let mut pf = Pathfinder::new();
    pf.add_cheat_path("main", 0.0, 0.0, 100.0, 0.0);
    pf.prepare_map(&g, "main").expect("prepare main");

    assert!(pf.can_walk_path("main", 0.0, 0.0, 100.0, 0.0));
    // Off by 0.5 or 1 pixel is not matched to the exact cheat-path endpoints
    assert!(!pf.can_walk_path("main", 0.5, 0.0, 100.5, 0.0));
    assert!(!pf.can_walk_path("main", 0.0, 1.0, 100.0, 1.0));

    let path = pf.get_path_nodes("main", 0.0, 0.0, "main", 100.0, 0.0, None);
    assert!(path.is_some());
    let nodes = path.unwrap();
    assert!(!nodes.is_empty());
    assert_eq!(nodes.last().unwrap().x, 100.0);
    assert_eq!(nodes.last().unwrap().y, 0.0);

    // Cheat path to an unwalkable point inside a wall is rejected
    let g = WorldBuilder::new()
        .wall_map("main", &[[0.0, 0.0]], &[[50, -100, 100]], &[])
        .build();
    let mut pf = Pathfinder::new();
    pf.add_cheat_path("main", 0.0, 0.0, 50.0, 0.0);
    pf.prepare_map(&g, "main").expect("prepare main");

    assert!(!pf.can_walk_path("main", 0.0, 0.0, 50.0, 0.0));
}

#[test]
fn test_deduplicates_reversed_and_removes_cheat_path() {
    let g = WorldBuilder::new()
        .wall_map("main", &[[0.0, 0.0], [100.0, 0.0]], &[[50, -100, 100]], &[])
        .build();
    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");

    // Adding the same shortcut in reversed order should deduplicate into one entry
    pf.add_cheat_path("main", 0.0, 0.0, 100.0, 0.0);
    pf.add_cheat_path("main", 100.0, 0.0, 0.0, 0.0);
    assert!(pf.can_walk_path("main", 0.0, 0.0, 100.0, 0.0));
    assert!(
        pf.get_path_nodes("main", 0.0, 0.0, "main", 100.0, 0.0, None)
            .is_some()
    );

    // Removing via reversed coordinates removes the single deduplicated shortcut
    assert!(pf.remove_cheat_path("main", 100.0, 0.0, 0.0, 0.0));
    assert!(!pf.remove_cheat_path("main", 0.0, 0.0, 100.0, 0.0));
    assert!(!pf.can_walk_path("main", 0.0, 0.0, 100.0, 0.0));
    assert_eq!(
        pf.get_path_nodes("main", 0.0, 0.0, "main", 100.0, 0.0, None),
        None
    );

    // Reloading the map should not restore the removed shortcut
    pf.prepare_map(&g, "main").expect("reload main");
    assert!(!pf.can_walk_path("main", 0.0, 0.0, 100.0, 0.0));
}
