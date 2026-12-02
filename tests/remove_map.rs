use alpathfinder::g::{GData, GDoor, GGeometry, GMap};
use alpathfinder::{
    Pathfinder, add_cheat_path, clear, get_path_nodes, is_walkable, prepare_map, remove_map,
};
use std::sync::Mutex;

static TEST_MUTEX: Mutex<()> = Mutex::new(());

#[test]
fn test_zone_map_leave_transition() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();

    let mut main_map = GMap::default();
    main_map.spawns = vec![[10.0, 20.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), main_map);
    let mut main_geom = GGeometry::default();
    main_geom.x_lines = Some(vec![[100, -100, 100]]);
    g.geometry.insert("main".to_string(), main_geom);

    let mut cave_map = GMap::default();
    cave_map.spawns = vec![[0.0, 0.0]].into_boxed_slice();
    g.maps.insert("zone_cave_1".to_string(), cave_map);
    let mut cave_geom = GGeometry::default();
    cave_geom.x_lines = Some(vec![[100, -100, 100]]);
    g.geometry.insert("zone_cave_1".to_string(), cave_geom);

    prepare_map(&g, &"main".to_string()).expect("prepare main");
    prepare_map(&g, &"zone_cave_1".to_string()).expect("prepare zone_cave_1");

    assert!(is_walkable("zone_cave_1", 0.0, 0.0));

    let path = get_path_nodes("zone_cave_1", 0.0, 0.0, "main", 10.0, 20.0, None)
        .expect("Should find path out of zone_cave_1");

    assert!(
        path.iter()
            .any(|node| node.method == "leave" && node.spawn == Some(0)),
        "Expected path from zone_ to main to use leave to spawn 0"
    );
    let last = path.last().unwrap();
    assert_eq!((last.map.as_str(), last.x, last.y), ("main", 10.0, 20.0));

    clear();
}

#[test]
fn test_remove_map_cleans_up_reloads_and_out_of_order_loads() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();

    let mut map_a = GMap::default();
    map_a.spawns = vec![[0.0, 0.0]].into_boxed_slice();
    map_a.doors = vec![GDoor {
        x: 0.0,
        y: 0.0,
        width: 10.0,
        height: 10.0,
        map_to: "map_b".to_string(),
        spawn_to: 0,
        spawn_from: 0,
        requires_key: false,
        key: None,
    }];
    g.maps.insert("map_a".to_string(), map_a);
    let mut geom_a = GGeometry::default();
    geom_a.x_lines = Some(vec![[100, -100, 100]]);
    g.geometry.insert("map_a".to_string(), geom_a);

    let mut map_b = GMap::default();
    map_b.spawns = vec![[0.0, 0.0]].into_boxed_slice();
    g.maps.insert("map_b".to_string(), map_b);
    let mut geom_b = GGeometry::default();
    geom_b.x_lines = Some(vec![[100, -100, 100]]);
    g.geometry.insert("map_b".to_string(), geom_b);

    prepare_map(&g, "map_a").expect("prepare map_a");
    prepare_map(&g, "map_b").expect("prepare map_b");

    assert!(is_walkable("map_b", 0.0, 0.0));
    assert!(get_path_nodes("map_a", 0.0, 0.0, "map_b", 0.0, 0.0, None).is_some());

    remove_map("nonexistent");
    remove_map("map_b");

    assert!(!is_walkable("map_b", 0.0, 0.0));
    assert!(get_path_nodes("map_a", 0.0, 0.0, "map_b", 0.0, 0.0, None).is_none());
    assert!(get_path_nodes("map_b", 0.0, 0.0, "map_a", 0.0, 0.0, None).is_none());

    // Re-preparing map_b restores incoming doors from already-loaded map_a
    prepare_map(&g, "map_b").expect("re-prepare map_b");
    assert!(is_walkable("map_b", 0.0, 0.0));
    assert!(
        get_path_nodes("map_a", 0.0, 0.0, "map_b", 0.0, 0.0, None).is_some(),
        "Re-preparing map_b should restore incoming doors from map_a"
    );

    // Out-of-order loading: load map_a alone first, then map_b later
    clear();
    prepare_map(&g, "map_a").expect("prepare map_a alone");
    assert!(get_path_nodes("map_a", 0.0, 0.0, "map_b", 0.0, 0.0, None).is_none());
    prepare_map(&g, "map_b").expect("prepare map_b afterwards");
    assert!(
        get_path_nodes("map_a", 0.0, 0.0, "map_b", 0.0, 0.0, None).is_some(),
        "Preparing map_b after map_a should wire map_a's pending door into map_b"
    );

    clear();
}

#[test]
fn test_dynamic_cheat_path_reload_and_zone_churn() {
    let _lock = TEST_MUTEX.lock().unwrap();
    clear();

    let mut g = GData::default();

    let mut main_map = GMap::default();
    main_map.spawns = vec![[0.0, 0.0], [200.0, 0.0]].into_boxed_slice();
    g.maps.insert("main".to_string(), main_map);
    let mut main_geom = GGeometry::default();
    main_geom.x_lines = Some(vec![[50, -100, 100]]);
    g.geometry.insert("main".to_string(), main_geom);

    prepare_map(&g, "main").expect("prepare main");
    assert!(get_path_nodes("main", 5.0, 0.0, "main", 195.0, 0.0, None).is_none());

    // Add cheat path AFTER prepare_map using non-spawn coordinates
    add_cheat_path("main", 40.0, 0.0, 60.0, 0.0);
    let dynamic_route = get_path_nodes("main", 5.0, 0.0, "main", 195.0, 0.0, None)
        .expect("Should route across wall via dynamically wired cheat path");
    assert_eq!(dynamic_route.last().unwrap().x, 195.0);

    // Reloading main via prepare_map must preserve and re-wire the cheat path
    prepare_map(&g, "main").expect("reload main");
    let reloaded_route = get_path_nodes("main", 5.0, 0.0, "main", 195.0, 0.0, None)
        .expect("Should route across wall via cheat path preserved across reload");
    assert_eq!(reloaded_route.last().unwrap().x, 195.0);

    // Churn 30 temporary zone maps to verify slot reuse and clean removal
    for i in 0..30 {
        let zone_name = format!("zone_temp_{i}");
        let mut zmap = GMap::default();
        zmap.spawns = vec![[0.0, 0.0]].into_boxed_slice();
        let mut zgeom = GGeometry::default();
        zgeom.x_lines = Some(vec![[100, -100, 100]]);
        g.maps.insert(zone_name.clone(), zmap);
        g.geometry.insert(zone_name.clone(), zgeom);

        prepare_map(&g, &zone_name).expect("prepare zone");
        assert!(get_path_nodes(&zone_name, 0.0, 0.0, "main", 0.0, 0.0, None).is_some());
        remove_map(&zone_name);
        assert!(get_path_nodes(&zone_name, 0.0, 0.0, "main", 0.0, 0.0, None).is_none());
    }

    clear();
}

#[test]
fn test_isolated_pathfinder_instances() {
    let mut g_a = GData::default();
    let mut main_a = GMap::default();
    main_a.spawns = vec![[0.0, 0.0], [200.0, 0.0]].into_boxed_slice();
    g_a.maps.insert("main".to_string(), main_a);
    let mut main_geom_a = GGeometry::default();
    main_geom_a.x_lines = Some(vec![[50, -100, 100]]);
    g_a.geometry.insert("main".to_string(), main_geom_a);

    let mut zone_a = GMap::default();
    zone_a.spawns = vec![[0.0, 0.0]].into_boxed_slice();
    g_a.maps.insert("zone_a".to_string(), zone_a);
    let mut zone_geom_a = GGeometry::default();
    zone_geom_a.x_lines = Some(vec![[100, -100, 100]]);
    g_a.geometry.insert("zone_a".to_string(), zone_geom_a);

    let mut g_b = GData::default();
    let mut main_b = GMap::default();
    main_b.spawns = vec![[0.0, 0.0], [200.0, 0.0]].into_boxed_slice();
    g_b.maps.insert("main".to_string(), main_b);
    let mut main_geom_b = GGeometry::default();
    main_geom_b.x_lines = Some(vec![[50, -100, 100]]);
    g_b.geometry.insert("main".to_string(), main_geom_b);

    let mut pf_a = Pathfinder::new();
    let mut pf_b = Pathfinder::new();

    pf_a.prepare_data(&g_a, &[]);
    pf_a.add_cheat_path("main", 40.0, 0.0, 60.0, 0.0);
    pf_b.prepare_map(&g_b, "main").expect("prepare pf_b main");

    assert!(pf_a.is_walkable("zone_a", 0.0, 0.0));
    assert!(!pf_b.is_walkable("zone_a", 0.0, 0.0));

    assert!(
        pf_a.get_path_nodes("main", 5.0, 0.0, "main", 195.0, 0.0, None)
            .is_some()
    );
    assert!(
        pf_b.get_path_nodes("main", 5.0, 0.0, "main", 195.0, 0.0, None)
            .is_none()
    );

    assert!(pf_a.get_closest_node("main", 5.0, 0.0).is_some());
    assert!(pf_a.can_walk_path("main", 40, 0, 60, 0));
    assert!(!pf_b.can_walk_path("main", 40, 0, 60, 0));

    let safe = pf_b
        .get_safe_walk_node("main", 0.0, 0.0, 100.0, 0.0)
        .expect("safe walk point on pf_b");
    assert!(safe.x <= 41.0 + 1e-3);

    pf_a.remove_map("zone_a");
    assert!(!pf_a.is_walkable("zone_a", 0.0, 0.0));

    pf_a.clear();
    assert!(!pf_a.is_walkable("main", 0.0, 0.0));
    assert!(pf_b.is_walkable("main", 0.0, 0.0));
}
