use alpathfinder::Pathfinder;
use alpathfinder::g::{GData, GGeometry, GMap};

#[test]
fn test_add_cheat_path() {
    // 1. Without cheat path
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    // Wall at x = 50, from y = -100 to 100
    let geom_data = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom_data);

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");
    assert!(!pf.can_walk_path("main", 0.0, 0.0, 100.0, 0.0));
    assert!(!pf.is_walkable("main", 50.0, 0.0));

    // 2. With cheat path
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

    // 3. Cheat path to an unwalkable point inside a wall is rejected
    let mut g = GData::default();
    let map_data = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("main".to_string(), map_data);

    let geom_data = GGeometry {
        x_lines: Some(vec![[50, -100, 100]]),
        ..Default::default()
    };
    g.geometry.insert("main".to_string(), geom_data);

    let mut pf = Pathfinder::new();
    // (50, 0) is inside the wall (unwalkable)
    pf.add_cheat_path("main", 0.0, 0.0, 50.0, 0.0);
    pf.prepare_map(&g, "main").expect("prepare main");

    assert!(!pf.can_walk_path("main", 0.0, 0.0, 50.0, 0.0));
}

#[test]
fn test_deduplicates_reversed_and_removes_cheat_path() {
    let mut g = GData::default();
    g.maps.insert(
        "main".to_string(),
        GMap {
            spawns: vec![[0.0, 0.0], [100.0, 0.0]].into_boxed_slice(),
            ..Default::default()
        },
    );
    g.geometry.insert(
        "main".to_string(),
        GGeometry {
            x_lines: Some(vec![[50, -100, 100]]),
            ..Default::default()
        },
    );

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
