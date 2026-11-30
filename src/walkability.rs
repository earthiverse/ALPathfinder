use spade::handles::{FixedFaceHandle, InnerTag};
use spade::{Intersection, LineIntersectionIterator, Point2, Triangulation};

use crate::SafeWalkPoint;
use crate::state::{CDT, PathfinderState};

#[inline]
pub(crate) fn is_walkable_face_handle(grid: &CDT, face: FixedFaceHandle<InnerTag>) -> bool {
    // Wall boundary edges are marked reachable during flood fill; require a non-constraint
    // reachable edge so triangles inside a wall polygon are not treated as walkable.
    grid.face(face).adjacent_edges().iter().any(|e| {
        let edge = grid.undirected_edge(e.fix().as_undirected());
        let data = edge.data();
        !data.is_constraint_edge() && data.data().reachable
    })
}

#[inline]
pub(crate) fn is_walkable_grid(grid: &CDT, x: f32, y: f32) -> bool {
    let point = Point2::new(x, y);

    match grid.locate(point) {
        spade::PositionInTriangulation::OnFace(face) => is_walkable_face_handle(grid, face),
        spade::PositionInTriangulation::OnEdge(edge) => {
            grid.undirected_edge(edge.as_undirected())
                .data()
                .data()
                .reachable
        }
        spade::PositionInTriangulation::OnVertex(_) => true,
        spade::PositionInTriangulation::OutsideOfConvexHull(_) => false,
        spade::PositionInTriangulation::NoTriangulation => false,
    }
}

pub(crate) fn can_walk_segment_on_grid(grid: &CDT, p1: Point2<f32>, p2: Point2<f32>) -> bool {
    if p1 == p2 {
        return is_walkable_grid(grid, p1.x, p1.y);
    }

    if !is_walkable_grid(grid, p1.x, p1.y) || !is_walkable_grid(grid, p2.x, p2.y) {
        return false;
    }

    for intersection in LineIntersectionIterator::new(grid, p1, p2) {
        match intersection {
            Intersection::EdgeOverlap(edge) => {
                if !edge.as_undirected().data().data().reachable {
                    return false;
                }
            }
            Intersection::EdgeIntersection(edge) => {
                let undirected = edge.as_undirected();
                let data = undirected.data();
                if !data.data().reachable {
                    return false;
                }

                if edge.side_query(p1).is_on_line() {
                    // Starting on a boundary edge: only the face entered toward p2 must be walkable.
                    if !edge
                        .face()
                        .as_inner()
                        .is_some_and(|f| is_walkable_face_handle(grid, f.fix()))
                    {
                        return false;
                    }
                } else if edge.side_query(p2).is_on_line() {
                    // Ending on a boundary edge: only the face traversed from p1 must be walkable.
                    if !edge
                        .rev()
                        .face()
                        .as_inner()
                        .is_some_and(|f| is_walkable_face_handle(grid, f.fix()))
                    {
                        return false;
                    }
                } else if data.is_constraint_edge() {
                    return false;
                }
            }
            Intersection::VertexIntersection(_) => {}
        }
    }

    true
}

impl PathfinderState {
    pub(crate) fn is_walkable(&self, map_name: &str, x: f32, y: f32) -> bool {
        let Some(grid) = self.grid_by_name(map_name) else {
            return false;
        };

        is_walkable_grid(grid, x.trunc(), y.trunc())
    }

    pub(crate) fn is_cheat_path_match(
        &self,
        grid: &CDT,
        map_name: &str,
        x1: i32,
        y1: i32,
        x2: i32,
        y2: i32,
    ) -> bool {
        for cp in &self.cheat_paths {
            if cp.map == map_name
                && is_walkable_grid(grid, cp.x1.trunc(), cp.y1.trunc())
                && is_walkable_grid(grid, cp.x2.trunc(), cp.y2.trunc())
            {
                let cx1 = cp.x1.trunc() as i32;
                let cy1 = cp.y1.trunc() as i32;
                let cx2 = cp.x2.trunc() as i32;
                let cy2 = cp.y2.trunc() as i32;

                if (x1 == cx1 && y1 == cy1 && x2 == cx2 && y2 == cy2)
                    || (x1 == cx2 && y1 == cy2 && x2 == cx1 && y2 == cy1)
                {
                    return true;
                }
            }
        }
        false
    }

    pub(crate) fn can_walk_path_on_grid(
        &self,
        grid: &CDT,
        map_name: &str,
        x1: i32,
        y1: i32,
        x2: i32,
        y2: i32,
    ) -> bool {
        if self.is_cheat_path_match(grid, map_name, x1, y1, x2, y2) {
            return true;
        }

        can_walk_segment_on_grid(
            grid,
            Point2::new(x1 as f32, y1 as f32),
            Point2::new(x2 as f32, y2 as f32),
        )
    }

    pub(crate) fn can_walk_path(
        &self,
        map_name: &str,
        x1: i32,
        y1: i32,
        x2: i32,
        y2: i32,
    ) -> bool {
        let Some(grid) = self.grid_by_name(map_name) else {
            return false;
        };

        self.can_walk_path_on_grid(grid, map_name, x1, y1, x2, y2)
    }

    pub(crate) fn get_safe_walk_node(
        &self,
        map_name: &str,
        x_from: f32,
        y_from: f32,
        x_to: f32,
        y_to: f32,
    ) -> Option<SafeWalkPoint> {
        let grid = self.grid_by_name(map_name)?;

        if !is_walkable_grid(grid, x_from.trunc(), y_from.trunc()) {
            // Starting position is not walkable
            return None;
        }

        if x_from == x_to && y_from == y_to {
            // Same position
            return Some(SafeWalkPoint {
                map: map_name.to_string(),
                x: x_to,
                y: y_to,
            });
        }

        // Check cheat paths, if it overlaps, consider it safe to walk (even though it's not)
        if self.is_cheat_path_match(
            grid,
            map_name,
            x_from.trunc() as i32,
            y_from.trunc() as i32,
            x_to.trunc() as i32,
            y_to.trunc() as i32,
        ) {
            return Some(SafeWalkPoint {
                map: map_name.to_string(),
                x: x_to,
                y: y_to,
            });
        }

        let p1 = Point2::new(x_from, y_from);
        let p2 = Point2::new(x_to, y_to);

        let dx = x_to - x_from;
        let dy = y_to - y_from;
        let dist = (dx * dx + dy * dy).sqrt();

        if dist <= f32::EPSILON {
            // Essentially the same position
            return Some(SafeWalkPoint {
                map: map_name.to_string(),
                x: x_from,
                y: y_from,
            });
        }

        let direct_blocked = grid.intersects_constraint(p1, p2);
        if !direct_blocked {
            // Double-check it's walkable
            let step_size = 2.0;
            let steps = (dist / step_size).ceil() as usize;
            let mut fully_walkable = true;
            for i in 1..=steps {
                let t = (i as f32) / (steps as f32);
                let x = x_from + t * dx;
                let y = y_from + t * dy;
                if !is_walkable_grid(grid, x, y) {
                    fully_walkable = false;
                    break;
                }
            }
            if fully_walkable {
                return Some(SafeWalkPoint {
                    map: map_name.to_string(),
                    x: x_to,
                    y: y_to,
                });
            }
        }

        let step_size = 2.0;
        let steps = (dist / step_size).ceil() as usize;

        let mut safe_ratio = 0.0;
        let mut last_safe_point = p1;
        let mut blocked_ratio = 1.0;

        for i in 1..=steps {
            let current_ratio = ((i as f32) * step_size / dist).min(1.0);
            let current_point =
                Point2::new(x_from + current_ratio * dx, y_from + current_ratio * dy);

            let blocked = grid.intersects_constraint(last_safe_point, current_point)
                || !is_walkable_grid(grid, current_point.x, current_point.y);

            if blocked {
                blocked_ratio = current_ratio;
                break;
            } else {
                safe_ratio = current_ratio;
                last_safe_point = current_point;
            }
        }

        for _ in 0..12 {
            let mid_ratio = (safe_ratio + blocked_ratio) * 0.5;
            let mid_point = Point2::new(x_from + mid_ratio * dx, y_from + mid_ratio * dy);

            if is_walkable_grid(grid, mid_point.x, mid_point.y)
                && !grid.intersects_constraint(last_safe_point, mid_point)
            {
                safe_ratio = mid_ratio;
                last_safe_point = mid_point;
            } else {
                blocked_ratio = mid_ratio;
            }
        }

        Some(SafeWalkPoint {
            map: map_name.to_string(),
            x: last_safe_point.x,
            y: last_safe_point.y,
        })
    }
}
