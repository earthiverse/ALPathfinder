mod common;

use alpathfinder::{PathMethod, PathNode, PathOptions, Pathfinder};
use common::{WorldBuilder, door, single_map_pathfinder};

fn assert_all_move_segments_walkable(pf: &Pathfinder, start: (&str, f32, f32), path: &[PathNode]) {
    let mut cur_map = start.0;
    let mut cur_x = start.1;
    let mut cur_y = start.2;

    for node in path {
        if node.method == PathMethod::Move {
            assert_eq!(node.map, cur_map, "Move step must stay on the same map");
            assert!(
                pf.can_walk_path(cur_map, cur_x, cur_y, node.x, node.y),
                "Expected walkable segment ({cur_x}, {cur_y}) -> ({}, {}) on {cur_map}",
                node.x,
                node.y
            );
        }
        cur_map = node.map.as_str();
        cur_x = node.x;
        cur_y = node.y;
    }
}

fn total_walk_length(start: (f32, f32), path: &[PathNode]) -> f32 {
    let mut total = 0.0_f32;
    let mut prev = start;
    for node in path {
        if node.method == PathMethod::Move {
            total += (node.x - prev.0).hypot(node.y - prev.1);
        }
        prev = (node.x, node.y);
    }
    total
}

#[test]
fn test_funnel_finds_tight_path_around_staggered_walls() {
    // Two staggered vertical walls force an S-bend corridor from (-150, 0) to (150, 0)
    // Wall 1: x = -50, y = -200..60  (bottom corner at (-41, 68) and (-59, 68))
    // Wall 2: x = 50,  y = -60..200  (top corner at (41, -63) and (59, -63))
    let pf = single_map_pathfinder(
        "main",
        &[
            [-200.0, -250.0],
            [200.0, -250.0],
            [200.0, 250.0],
            [-200.0, 250.0],
        ],
        &[[-50, -200, 60], [50, -60, 200]],
        &[],
    );

    let opts = PathOptions {
        avoid_town: Some(true),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("main", -150.0, 0.0, "main", 150.0, 0.0, Some(&opts))
        .expect("Expected path through staggered walls");

    assert_all_move_segments_walkable(&pf, ("main", -150.0, 0.0), &path);
    let last = path.last().unwrap();
    assert_eq!((last.x, last.y), (150.0, 0.0));

    // Exact tight path bends around (-59, 68) -> (-41, 68) -> (41, -63) -> (59, -63) -> (150, 0)
    let len = total_walk_length((-150.0, 0.0), &path);
    let expected_tight = (-59.0_f32 - -150.0).hypot(68.0)
        + 18.0
        + (41.0_f32 - -41.0).hypot(-63.0 - 68.0)
        + 18.0
        + (150.0_f32 - 59.0).hypot(63.0);
    assert!(
        len <= expected_tight + 1.0,
        "Expected tight funnel length <= {expected_tight:.2}, got {len:.2} ({path:?})"
    );
}

#[test]
fn test_funnel_picks_shorter_wide_side_over_longer_narrow_side() {
    // Wall centered at x = 0, y = -30..250 inside a huge arena:
    // Going above (y < -33) is much shorter than going below (y > 258) despite huge open triangles above.
    let pf = single_map_pathfinder(
        "main",
        &[
            [-1000.0, -1000.0],
            [1000.0, -1000.0],
            [1000.0, 1000.0],
            [-1000.0, 1000.0],
        ],
        &[[0, -30, 250]],
        &[],
    );

    let opts = PathOptions {
        avoid_town: Some(true),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("main", -100.0, 0.0, "main", 100.0, 0.0, Some(&opts))
        .expect("Expected path around wall");

    assert_all_move_segments_walkable(&pf, ("main", -100.0, 0.0), &path);
    assert!(
        path.iter().all(|n| n.y < 10.0),
        "Expected route to pass above the wall, got {path:?}"
    );
}

#[test]
fn test_funnel_get_within_rounds_obstacle_and_stops_on_radius() {
    let pf = single_map_pathfinder(
        "main",
        &[
            [-200.0, -200.0],
            [200.0, -200.0],
            [200.0, 200.0],
            [-200.0, 200.0],
        ],
        &[[0, -150, 40]],
        &[],
    );

    let opts = PathOptions {
        avoid_town: Some(true),
        get_within: Some(50.0),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("main", -100.0, -20.0, "main", 100.0, -20.0, Some(&opts))
        .expect("Expected getWithin path around wall");

    assert_all_move_segments_walkable(&pf, ("main", -100.0, -20.0), &path);
    let last = path.last().unwrap();
    let dist_to_target = (last.x - 100.0).hypot(last.y - -20.0);
    assert!(
        dist_to_target <= 50.0 + 1e-3,
        "Final point must be within radius 50, got {dist_to_target}"
    );
    assert!(pf.is_walkable("main", last.x, last.y));
}

#[test]
fn test_funnel_smooths_destination_map_stretch_after_door() {
    let pf = WorldBuilder::new()
        .map_with_doors(
            "hub",
            &[[0.0, 0.0]],
            &[],
            &[],
            vec![door([0.0, 0.0], [10.0, 10.0], "maze", 0, 0)],
        )
        .wall_map(
            "maze",
            &[
                [-150.0, 0.0],
                [-200.0, -250.0],
                [200.0, -250.0],
                [200.0, 250.0],
                [-200.0, 250.0],
            ],
            &[[-50, -200, 60], [50, -60, 200]],
            &[],
        )
        .prepare();

    let opts = PathOptions {
        avoid_town: Some(true),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("hub", 0.0, 0.0, "maze", 150.0, 0.0, Some(&opts))
        .expect("Expected cross-map path into maze");

    assert_eq!(path[0].method, PathMethod::Door);
    assert_eq!(path[0].map, "maze");
    assert_all_move_segments_walkable(&pf, ("hub", 0.0, 0.0), &path);
    let last = path.last().unwrap();
    assert_eq!((last.map.as_str(), last.x, last.y), ("maze", 150.0, 0.0));
}

#[test]
fn test_funnel_preserves_cheat_path_shortcut_across_wall() {
    let g = WorldBuilder::new()
        .wall_map(
            "main",
            &[
                [-200.0, -200.0],
                [200.0, -200.0],
                [200.0, 200.0],
                [-200.0, 200.0],
            ],
            &[[0, -150, 150]],
            &[],
        )
        .build();
    let mut pf = Pathfinder::new();
    pf.prepare_map(&g, "main").expect("prepare main");
    pf.add_cheat_path("main", -20.0, 0.0, 20.0, 0.0);

    let opts = PathOptions {
        avoid_town: Some(true),
        ..Default::default()
    };
    let path = pf
        .get_path_nodes("main", -100.0, 0.0, "main", 100.0, 0.0, Some(&opts))
        .expect("Expected path using cheat shortcut");

    // Going through the wall at y = 0 is ~200px; walking around y = +/-150 is >380px
    let len = total_walk_length((-100.0, 0.0), &path);
    assert!(
        len < 220.0,
        "Expected cheat shortcut length < 220px, got {len:.1}px ({path:?})"
    );
}
