use alpathfinder::g::{GData, GGeometry, GMap};
use alpathfinder::{clear, get_path_nodes, is_walkable, prepare_map};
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
