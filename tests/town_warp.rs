use alpathfinder::g::{GData, GGeometry, GMap};
use alpathfinder::{PathOptions, Pathfinder};

#[test]
fn test_town_warp_vs_walking() {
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

    // Case 1: Start far away at (1000, 1000), target near town spawn (5.0, 0.0).
    // Walking distance is > 1400 units (>17s at speed 80).
    // Town warp takes 3.812s + short walk (0.06s), so town warp should be chosen!
    let path = pf
        .get_path_nodes(
            "town_map",
            1000.0,
            1000.0,
            "town_map",
            5.0,
            0.0,
            Some(&PathOptions {
                speed: Some(80.0),
                ..Default::default()
            }),
        )
        .expect("Path should be found");

    assert!(path.len() >= 2, "Path must contain at least 2 nodes");
    let has_town_step = path.iter().any(|node| node.method == "town");
    assert!(
        has_town_step,
        "Path should utilize town warp when walking takes significantly longer than 3.812s"
    );

    // Case 2: Start near town spawn (0.0, 0.0), target (20.0, 0.0).
    // Walking distance is 20 units (0.25s at speed 80).
    // Walking directly is much faster than town warp (3.812s).
    let short_path = pf
        .get_path_nodes(
            "town_map",
            0.0,
            0.0,
            "town_map",
            20.0,
            0.0,
            Some(&PathOptions {
                speed: Some(80.0),
                ..Default::default()
            }),
        )
        .expect("Short path should be found");

    assert!(
        short_path.iter().all(|node| node.method == "move"),
        "Short walk should not use town warp"
    );
}

#[test]
fn test_invalid_speed_falls_back_to_default() {
    let mut g = GData::default();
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
    pf.prepare_map(&g, "town_map").expect("prepare town_map");

    let expected = pf
        .get_path_nodes("town_map", 1000.0, 1000.0, "town_map", 5.0, 0.0, None)
        .expect("default speed path");

    for bad_speed in [0.0, -25.0, f32::NAN, f32::INFINITY] {
        let opts = PathOptions {
            speed: Some(bad_speed),
            ..Default::default()
        };
        let path = pf.get_path_nodes(
            "town_map",
            1000.0,
            1000.0,
            "town_map",
            5.0,
            0.0,
            Some(&opts),
        );
        assert_eq!(path.as_ref(), Some(&expected));

        let within_opts = PathOptions {
            speed: Some(bad_speed),
            get_within: Some(20.0),
            ..Default::default()
        };
        let within_path = pf
            .get_path_nodes(
                "town_map",
                1000.0,
                1000.0,
                "town_map",
                5.0,
                0.0,
                Some(&within_opts),
            )
            .expect("get_within path with invalid speed fallback");
        assert!(
            within_path
                .iter()
                .all(|node| node.x.is_finite() && node.y.is_finite())
        );
    }
}
