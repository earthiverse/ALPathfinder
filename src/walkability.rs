use rustc_hash::{FxBuildHasher, FxHashMap};
use spade::handles::{FixedDirectedEdgeHandle, FixedFaceHandle, FixedVertexHandle, InnerTag};
use spade::{
    Intersection, LineIntersectionIterator, Point2, PositionInTriangulation, Triangulation,
};
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use crate::SafeWalkPoint;
use crate::geometry::{
    closest_point_on_triangle_f64, dist_points_f32, dist_sq_f64, dist_sq_point_to_segment_f64,
    point_to_f64,
};
use crate::state::{Cdt, MapData, PathfinderState};

#[inline]
pub(crate) fn is_walkable_face_handle(grid: &Cdt, face: FixedFaceHandle<InnerTag>) -> bool {
    // Wall boundary edges are marked reachable during flood fill; require a non-constraint
    // reachable edge so triangles inside a wall polygon are not treated as walkable.
    grid.face(face).adjacent_edges().iter().any(|e| {
        let edge = grid.undirected_edge(e.fix().as_undirected());
        let data = edge.data();
        !data.is_constraint_edge() && data.data().reachable
    })
}

#[inline]
pub(crate) fn is_walkable_vertex_handle(grid: &Cdt, vertex: FixedVertexHandle) -> bool {
    // Maps with one spawn or collinear spawns have no inner triangles for flood fill.
    if grid.all_vertices_on_line() {
        return true;
    }

    grid.vertex(vertex)
        .out_edges()
        .any(|e| e.as_undirected().data().data().reachable)
}

pub(crate) fn walkable_vertices_at_point(
    grid: &Cdt,
    point: Point2<f32>,
) -> Option<[Option<FixedVertexHandle>; 3]> {
    match grid.locate(point) {
        PositionInTriangulation::OnVertex(v) => {
            if !is_walkable_vertex_handle(grid, v) {
                return None;
            }
            Some([Some(v), None, None])
        }
        PositionInTriangulation::OnEdge(edge) => {
            if !grid
                .undirected_edge(edge.as_undirected())
                .data()
                .data()
                .reachable
            {
                return None;
            }
            let e = grid.directed_edge(edge);
            Some([Some(e.from().fix()), Some(e.to().fix()), None])
        }
        PositionInTriangulation::OnFace(face) => {
            if !is_walkable_face_handle(grid, face) {
                return None;
            }
            let verts = grid.face(face).vertices();
            Some([
                Some(verts[0].fix()),
                Some(verts[1].fix()),
                Some(verts[2].fix()),
            ])
        }
        PositionInTriangulation::OutsideOfConvexHull(_)
        | PositionInTriangulation::NoTriangulation => None,
    }
}

pub(crate) fn for_each_seed_face_at_point(
    grid: &Cdt,
    point: Point2<f32>,
    max_dist_sq: f64,
    mut visit: impl FnMut(FixedFaceHandle<InnerTag>, f64),
) -> bool {
    let query = point_to_f64(point);
    match grid.locate(point) {
        PositionInTriangulation::OnFace(face) => {
            visit(face, 0.0);
        }
        PositionInTriangulation::OnEdge(edge) => {
            let e = grid.directed_edge(edge);
            if let Some(f) = e.face().as_inner() {
                visit(f.fix(), 0.0);
            }
            if let Some(f) = e.rev().face().as_inner() {
                visit(f.fix(), 0.0);
            }
        }
        PositionInTriangulation::OnVertex(vertex) => {
            for out in grid.vertex(vertex).out_edges() {
                if let Some(f) = out.face().as_inner() {
                    visit(f.fix(), 0.0);
                }
            }
        }
        PositionInTriangulation::OutsideOfConvexHull(_) => {
            for edge in grid.convex_hull() {
                let d2 = dist_sq_point_to_segment_f64(
                    query,
                    point_to_f64(edge.from().position()),
                    point_to_f64(edge.to().position()),
                );
                if d2 <= max_dist_sq
                    && let Some(inner_face) = edge
                        .face()
                        .as_inner()
                        .or_else(|| edge.rev().face().as_inner())
                {
                    visit(inner_face.fix(), d2);
                }
            }
        }
        PositionInTriangulation::NoTriangulation => return false,
    }
    true
}

#[inline]
pub(crate) fn is_walkable_grid(grid: &Cdt, x: f32, y: f32) -> bool {
    if !x.is_finite() || !y.is_finite() {
        return false;
    }
    let point = Point2::new(x, y);

    match grid.locate(point) {
        spade::PositionInTriangulation::OnFace(face) => is_walkable_face_handle(grid, face),
        spade::PositionInTriangulation::OnEdge(edge) => {
            grid.undirected_edge(edge.as_undirected())
                .data()
                .data()
                .reachable
        }
        spade::PositionInTriangulation::OnVertex(vertex) => is_walkable_vertex_handle(grid, vertex),
        spade::PositionInTriangulation::OutsideOfConvexHull(_) => false,
        spade::PositionInTriangulation::NoTriangulation => false,
    }
}

pub(crate) fn can_walk_segment_on_grid(grid: &Cdt, p1: Point2<f32>, p2: Point2<f32>) -> bool {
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

fn can_leave_vertex_toward(grid: &Cdt, vertex: FixedVertexHandle, target: Point2<f32>) -> bool {
    for out_edge in grid.vertex(vertex).out_edges() {
        let side = out_edge.side_query(target);
        if side.is_on_line() && !out_edge.project_point(target).is_before_edge() {
            return out_edge.as_undirected().data().data().reachable;
        }
        if side.is_on_left_side() && out_edge.ccw().side_query(target).is_on_right_side() {
            return out_edge
                .face()
                .as_inner()
                .is_some_and(|f| is_walkable_face_handle(grid, f.fix()));
        }
    }
    false
}

fn clamp_ray_to_blocking_edge(
    grid: &Cdt,
    p1: Point2<f32>,
    p2: Point2<f32>,
    edge_handle: FixedDirectedEdgeHandle,
) -> Point2<f32> {
    let edge = grid.directed_edge(edge_handle);
    let a = edge.from().position();
    let b = edge.to().position();

    let p1x = p1.x as f64;
    let p1y = p1.y as f64;
    let rdx = p2.x as f64 - p1x;
    let rdy = p2.y as f64 - p1y;
    let ax = a.x as f64;
    let ay = a.y as f64;
    let edx = b.x as f64 - ax;
    let edy = b.y as f64 - ay;

    let denom = rdx * edy - rdy * edx;
    if denom == 0.0 {
        return p1;
    }

    let t_hit = (((ax - p1x) * edy - (ay - p1y) * edx) / denom).clamp(0.0, 1.0);
    let hit = Point2::new((p1x + t_hit * rdx) as f32, (p1y + t_hit * rdy) as f32);

    if !edge.side_query(hit).is_on_left_side() && is_walkable_grid(grid, hit.x, hit.y) {
        return hit;
    }

    // Diagonal f64->f32 rounding can nudge the exact hit slightly across the blocking edge.
    let mut backoff = 1e-6_f64;
    while backoff < 1.0 {
        let t = (t_hit * (1.0 - backoff)).max(0.0);
        let candidate = Point2::new((p1x + t * rdx) as f32, (p1y + t * rdy) as f32);
        if !edge.side_query(candidate).is_on_left_side()
            && is_walkable_grid(grid, candidate.x, candidate.y)
        {
            return candidate;
        }
        backoff *= 2.0;
    }

    p1
}

fn raycast_safe_walk(grid: &Cdt, p1: Point2<f32>, p2: Point2<f32>) -> Point2<f32> {
    for intersection in LineIntersectionIterator::new(grid, p1, p2) {
        match intersection {
            Intersection::VertexIntersection(vertex) => {
                let pos = vertex.position();
                if pos == p2 {
                    return p2;
                }
                if !can_leave_vertex_toward(grid, vertex.fix(), p2) {
                    return pos;
                }
            }
            Intersection::EdgeOverlap(edge) => {
                if !edge.as_undirected().data().data().reachable {
                    return if edge.side_query(p1).is_on_line() {
                        p1
                    } else {
                        edge.from().position()
                    };
                }
            }
            Intersection::EdgeIntersection(edge) => {
                if edge.side_query(p1).is_on_line() {
                    if !edge
                        .face()
                        .as_inner()
                        .is_some_and(|f| is_walkable_face_handle(grid, f.fix()))
                    {
                        return p1;
                    }
                    continue;
                }

                let undirected = edge.as_undirected();
                let data = undirected.data();
                if edge.side_query(p2).is_on_line() && data.data().reachable {
                    return p2;
                }

                let can_cross = !data.is_constraint_edge()
                    && data.data().reachable
                    && edge
                        .face()
                        .as_inner()
                        .is_some_and(|f| is_walkable_face_handle(grid, f.fix()));
                if !can_cross {
                    return clamp_ray_to_blocking_edge(grid, p1, p2, edge.fix());
                }
            }
        }
    }

    if is_walkable_grid(grid, p2.x, p2.y) {
        p2
    } else {
        p1
    }
}

#[derive(Copy, Clone, Debug)]
struct FaceSearchEntry {
    entry_dist_sq: f64,
    face: FixedFaceHandle<InnerTag>,
}

impl PartialEq for FaceSearchEntry {
    fn eq(&self, other: &Self) -> bool {
        self.entry_dist_sq.to_bits() == other.entry_dist_sq.to_bits() && self.face == other.face
    }
}

impl Eq for FaceSearchEntry {}

impl Ord for FaceSearchEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        other.entry_dist_sq.total_cmp(&self.entry_dist_sq)
    }
}

impl PartialOrd for FaceSearchEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn ensure_walkable_in_face(
    grid: &Cdt,
    face: FixedFaceHandle<InnerTag>,
    query: (f64, f64),
    raw: (f64, f64),
) -> Option<(Point2<f32>, f64)> {
    let direct = Point2::new(raw.0 as f32, raw.1 as f32);
    if is_walkable_grid(grid, direct.x, direct.y) {
        let d2 = dist_sq_f64(query, point_to_f64(direct));
        return Some((direct, d2));
    }

    // Rounding f64 to f32 on a diagonal hull edge can step slightly outside the walkable face;
    // pull toward the face interior or fall back to its vertices.
    let mut best: Option<(Point2<f32>, f64)> = None;
    let mut consider = |candidate: Point2<f32>| {
        if !candidate.x.is_finite() || !candidate.y.is_finite() {
            return;
        }
        let d2 = dist_sq_f64(query, point_to_f64(candidate));
        if best.is_some_and(|(_, best_d2)| d2 >= best_d2) {
            return;
        }
        if is_walkable_grid(grid, candidate.x, candidate.y) {
            best = Some((candidate, d2));
        }
    };

    let center = point_to_f64(grid.face(face).center());
    let to_center_x = center.0 - raw.0;
    let to_center_y = center.1 - raw.1;
    let to_center_dist = (to_center_x * to_center_x + to_center_y * to_center_y).sqrt();

    if to_center_dist > 0.0 {
        let ux = to_center_x / to_center_dist;
        let uy = to_center_y / to_center_dist;
        for step_px in [1e-4_f64, 1e-2, 0.25, 0.5, 1.0, 1.5] {
            if step_px < to_center_dist {
                consider(Point2::new(
                    (raw.0 + step_px * ux) as f32,
                    (raw.1 + step_px * uy) as f32,
                ));
            }
        }
    }

    for fraction in [1e-5_f64, 1e-4, 1e-3, 1e-2, 0.1, 1.0] {
        consider(Point2::new(
            (raw.0 + fraction * to_center_x) as f32,
            (raw.1 + fraction * to_center_y) as f32,
        ));
    }

    for vertex_pos in grid.face(face).positions() {
        consider(vertex_pos);
    }

    best
}

fn push_face_candidate(
    heap: &mut BinaryHeap<FaceSearchEntry>,
    best_entry: &mut FxHashMap<FixedFaceHandle<InnerTag>, f64>,
    face_opt: Option<FixedFaceHandle<InnerTag>>,
    entry_dist_sq: f64,
    limit_dist_sq: f64,
) {
    if entry_dist_sq > limit_dist_sq {
        return;
    }
    let Some(face) = face_opt else {
        return;
    };
    if best_entry
        .get(&face)
        .is_some_and(|&prev| entry_dist_sq >= prev)
    {
        return;
    }
    best_entry.insert(face, entry_dist_sq);
    heap.push(FaceSearchEntry {
        entry_dist_sq,
        face,
    });
}

fn find_closest_walkable_on_grid(
    grid: &Cdt,
    x: f32,
    y: f32,
    max_distance: Option<f32>,
) -> Option<Point2<f32>> {
    if grid.num_vertices() == 0 {
        return None;
    }

    let max_dist_f64 = match max_distance {
        None => f64::INFINITY,
        Some(d) => {
            if d.is_nan() || d < 0.0 {
                return None;
            }
            d as f64
        }
    };
    let max_dist_sq = max_dist_f64 * max_dist_f64;

    if is_walkable_grid(grid, x, y) {
        return Some(Point2::new(x, y));
    }
    if max_dist_f64 == 0.0 {
        return None;
    }

    let query = (x as f64, y as f64);

    // Handle single-spawn or collinear maps that have no inner triangles.
    if grid.all_vertices_on_line() {
        let mut best: Option<(Point2<f32>, f64)> = None;
        for v in grid.vertices() {
            let pos = v.position();
            let d2 = dist_sq_f64(query, point_to_f64(pos));
            if d2 <= max_dist_sq
                && best.is_none_or(|(_, best_d2)| d2 < best_d2)
                && is_walkable_grid(grid, pos.x, pos.y)
            {
                best = Some((pos, d2));
            }
        }
        return best.map(|(pt, _)| pt);
    }

    // Seed best-first search from faces containing the query or facing it along the hull.
    let mut heap: BinaryHeap<FaceSearchEntry> = BinaryHeap::new();
    let mut best_entry: FxHashMap<FixedFaceHandle<InnerTag>, f64> =
        HashMap::with_hasher(FxBuildHasher);

    let has_triangulation =
        for_each_seed_face_at_point(grid, Point2::new(x, y), max_dist_sq, |face, d2| {
            push_face_candidate(&mut heap, &mut best_entry, Some(face), d2, max_dist_sq);
        });
    if !has_triangulation {
        return None;
    }

    // Expand outward in increasing lower-bound distance order until no closer face can exist.
    let mut best: Option<(Point2<f32>, f64)> = None;
    let mut best_dist_sq = max_dist_sq;

    while let Some(FaceSearchEntry {
        entry_dist_sq,
        face,
    }) = heap.pop()
    {
        if entry_dist_sq > best_dist_sq {
            break; // All remaining faces are strictly farther than the best walkable point found
        }
        if best_entry
            .get(&face)
            .is_some_and(|&recorded| entry_dist_sq > recorded)
        {
            continue;
        }

        if is_walkable_face_handle(grid, face) {
            let [p0, p1, p2] = grid.face(face).positions();
            let raw = closest_point_on_triangle_f64(
                query,
                point_to_f64(p0),
                point_to_f64(p1),
                point_to_f64(p2),
            );
            if let Some((pt, d2)) = ensure_walkable_in_face(grid, face, query, raw)
                && d2 <= best_dist_sq
                && best.is_none_or(|(_, prev_d2)| d2 < prev_d2)
            {
                best = Some((pt, d2));
                best_dist_sq = d2;
            }
        }

        for edge in grid.face(face).adjacent_edges() {
            let Some(neighbor) = edge.rev().face().as_inner().map(|f| f.fix()) else {
                continue;
            };
            let a = edge.from().position();
            let b = edge.to().position();
            let edge_d2 = dist_sq_point_to_segment_f64(query, point_to_f64(a), point_to_f64(b));
            let next_d2 = entry_dist_sq.max(edge_d2);
            push_face_candidate(
                &mut heap,
                &mut best_entry,
                Some(neighbor),
                next_d2,
                best_dist_sq,
            );
        }
    }

    best.map(|(pt, _)| pt)
}

pub(crate) fn is_cheat_segment_on_map(
    map_data: &MapData,
    p1: Point2<f32>,
    p2: Point2<f32>,
) -> bool {
    map_data
        .cheat_segments
        .iter()
        .any(|&[cp1, cp2]| (p1 == cp1 && p2 == cp2) || (p1 == cp2 && p2 == cp1))
}

pub(crate) fn can_walk_on_map(map_data: &MapData, p1: Point2<f32>, p2: Point2<f32>) -> bool {
    if !p1.x.is_finite() || !p1.y.is_finite() || !p2.x.is_finite() || !p2.y.is_finite() {
        return false;
    }
    if is_cheat_segment_on_map(map_data, p1, p2) {
        return true;
    }

    can_walk_segment_on_grid(&map_data.grid, p1, p2)
}

impl PathfinderState {
    pub(crate) fn is_walkable(&self, map_name: &str, x: f32, y: f32) -> bool {
        if !x.is_finite() || !y.is_finite() {
            return false;
        }
        let Some(grid) = self.grid_by_name(map_name) else {
            return false;
        };

        is_walkable_grid(grid, x, y)
    }

    pub(crate) fn find_closest_walkable(
        &self,
        map_name: &str,
        x: f32,
        y: f32,
        max_distance: Option<f32>,
    ) -> Option<SafeWalkPoint> {
        if !x.is_finite() || !y.is_finite() {
            return None;
        }

        let grid = self.grid_by_name(map_name)?;
        let point = find_closest_walkable_on_grid(grid, x, y, max_distance)?;
        Some(SafeWalkPoint {
            map: map_name.to_string(),
            x: point.x,
            y: point.y,
        })
    }

    pub(crate) fn can_walk_path(&self, map_name: &str, x1: f32, y1: f32, x2: f32, y2: f32) -> bool {
        let Some(map_data) = self.map_by_name(map_name) else {
            return false;
        };

        can_walk_on_map(map_data, Point2::new(x1, y1), Point2::new(x2, y2))
    }

    pub(crate) fn get_safe_walk_node(
        &self,
        map_name: &str,
        x_from: f32,
        y_from: f32,
        x_to: f32,
        y_to: f32,
    ) -> Option<SafeWalkPoint> {
        if !x_from.is_finite() || !y_from.is_finite() || !x_to.is_finite() || !y_to.is_finite() {
            return None;
        }

        let map_data = self.map_by_name(map_name)?;
        let grid = &map_data.grid;

        if !is_walkable_grid(grid, x_from, y_from) {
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

        let p1 = Point2::new(x_from, y_from);
        let p2 = Point2::new(x_to, y_to);

        // Check cheat paths, if it overlaps, consider it safe to walk (even though it's not)
        if is_cheat_segment_on_map(map_data, p1, p2) {
            return Some(SafeWalkPoint {
                map: map_name.to_string(),
                x: x_to,
                y: y_to,
            });
        }

        let dist = dist_points_f32(p1, p2);

        if dist <= f32::EPSILON {
            return Some(SafeWalkPoint {
                map: map_name.to_string(),
                x: x_from,
                y: y_from,
            });
        }

        let safe_point = raycast_safe_walk(grid, p1, p2);
        Some(SafeWalkPoint {
            map: map_name.to_string(),
            x: safe_point.x,
            y: safe_point.y,
        })
    }
}
