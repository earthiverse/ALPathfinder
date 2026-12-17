use alpathfinder::g::{GData, GDoor, GGeometry, GMap};
use alpathfinder::{PathOptions, Pathfinder};

#[test]
fn test_exclude_maps_reroutes_around_shorter_path() {
    let mut g = GData::default();

    let start_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        doors: vec![
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "long_map".to_string(),
                spawn_to: 0,
                spawn_from: 0,
                requires_key: false,
                key: None,
            },
            GDoor {
                x: 0.0,
                y: 0.0,
                width: 10.0,
                height: 10.0,
                map_to: "short_map".to_string(),
                spawn_to: 0,
                spawn_from: 0,
                requires_key: false,
                key: None,
            },
        ],
        ..Default::default()
    };
    g.maps.insert("start_map".to_string(), start_map);
    g.geometry
        .insert("start_map".to_string(), GGeometry::default());

    // Long walk: 1000 units
    let long_map = GMap {
        spawns: vec![[0.0, 0.0], [1000.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 1000.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "finish_map".to_string(),
            spawn_to: 0,
            spawn_from: 1,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("long_map".to_string(), long_map);
    g.geometry
        .insert("long_map".to_string(), GGeometry::default());

    // Short walk: 20 units
    let short_map = GMap {
        spawns: vec![[0.0, 0.0], [20.0, 0.0]].into_boxed_slice(),
        doors: vec![GDoor {
            x: 20.0,
            y: 0.0,
            width: 10.0,
            height: 10.0,
            map_to: "finish_map".to_string(),
            spawn_to: 0,
            spawn_from: 1,
            requires_key: false,
            key: None,
        }],
        ..Default::default()
    };
    g.maps.insert("short_map".to_string(), short_map);
    g.geometry
        .insert("short_map".to_string(), GGeometry::default());

    let finish_map = GMap {
        spawns: vec![[0.0, 0.0]].into_boxed_slice(),
        ..Default::default()
    };
    g.maps.insert("finish_map".to_string(), finish_map);
    g.geometry
        .insert("finish_map".to_string(), GGeometry::default());

    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "start_map")
        .expect("Failed to prepare start_map");
    pf.prepare_map(&g, "long_map")
        .expect("Failed to prepare long_map");
    pf.prepare_map(&g, "short_map")
        .expect("Failed to prepare short_map");
    pf.prepare_map(&g, "finish_map")
        .expect("Failed to prepare finish_map");

    let unrestricted_path = pf
        .get_path_nodes(
            "start_map",
            0.0,
            0.0,
            "finish_map",
            0.0,
            0.0,
            Some(&PathOptions {
                speed: Some(80.0),
                ..Default::default()
            }),
        )
        .expect("Path should be found");

    let unrestricted_maps_visited: Vec<&str> =
        unrestricted_path.iter().map(|n| n.map.as_str()).collect();
    assert!(
        unrestricted_maps_visited.contains(&"short_map"),
        "Path should route through short_map when nothing is excluded"
    );
    assert!(
        !unrestricted_maps_visited.contains(&"long_map"),
        "Path should not route through long_map when short_map is available"
    );
    assert_eq!(unrestricted_path.last().unwrap().map, "finish_map");

    let restricted_path = pf
        .get_path_nodes(
            "start_map",
            0.0,
            0.0,
            "finish_map",
            0.0,
            0.0,
            Some(&PathOptions {
                speed: Some(80.0),
                avoid_maps: Some(vec!["short_map".to_string()]),
                ..Default::default()
            }),
        )
        .expect("Path should still be found when routing around short_map");

    let restricted_maps_visited: Vec<&str> =
        restricted_path.iter().map(|n| n.map.as_str()).collect();
    assert!(
        restricted_maps_visited.contains(&"long_map"),
        "Path should route through long_map when short_map is excluded"
    );
    assert!(
        !restricted_maps_visited.contains(&"short_map"),
        "Path should not route through excluded short_map"
    );
    assert_eq!(restricted_path.last().unwrap().map, "finish_map");
}

#[test]
fn test_path_options_json_deserialization() {
    let opt_empty: PathOptions = serde_json::from_str("{}").unwrap();
    assert_eq!(opt_empty.speed, None);
    assert_eq!(opt_empty.avoid_maps, None);
    assert_eq!(opt_empty.avoid_town, None);
    assert_eq!(opt_empty.get_within, None);

    let opt_speed: PathOptions = serde_json::from_str(r#"{"speed": 80.0}"#).unwrap();
    assert_eq!(opt_speed.speed, Some(80.0));
    assert_eq!(opt_speed.avoid_maps, None);
    assert_eq!(opt_speed.avoid_town, None);
    assert_eq!(opt_speed.get_within, None);

    let opt_avoid: PathOptions =
        serde_json::from_str(r#"{"speed": 75.0, "avoidMaps": ["test"], "avoidTown": true}"#)
            .unwrap();
    assert_eq!(opt_avoid.speed, Some(75.0));
    assert_eq!(opt_avoid.avoid_maps, Some(vec!["test".to_string()]));
    assert_eq!(opt_avoid.avoid_town, Some(true));
    assert_eq!(opt_avoid.get_within, None);

    let opt_within: PathOptions =
        serde_json::from_str(r#"{"speed": 75.0, "getWithin": 40.0}"#).unwrap();
    assert_eq!(opt_within.speed, Some(75.0));
    assert_eq!(opt_within.avoid_town, None);
    assert_eq!(opt_within.get_within, Some(40.0));

    // excludeMaps / exclude_maps / avoid_town / get_within should not be recognized
    let opt_exclude: PathOptions = serde_json::from_str(
        r#"{"speed": 60.0, "excludeMaps": ["bank_b"], "avoid_town": true, "get_within": 40.0}"#,
    )
    .unwrap();
    assert_eq!(opt_exclude.speed, Some(60.0));
    assert_eq!(opt_exclude.avoid_maps, None);
    assert_eq!(opt_exclude.avoid_town, None);
    assert_eq!(opt_exclude.get_within, None);
}
