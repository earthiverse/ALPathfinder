use rustc_hash::{FxBuildHasher, FxHashMap};
use spade::handles::{FixedDirectedEdgeHandle, FixedFaceHandle, FixedVertexHandle, InnerTag};
use spade::{
    Intersection, LineIntersectionIterator, Point2, PositionInTriangulation, Triangulation,
};
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use crate::SafeWalkPoint;
use crate::state::{Cdt, PathfinderState};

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

#[inline]
pub(crate) fn is_fully_walkable_grid(grid: &Cdt, x: f32, y: f32) -> bool {
    is_walkable_grid(grid, x, y) && is_walkable_grid(grid, x.trunc(), y.trunc())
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

#[inline]
fn dist_sq_f64(a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    dx * dx + dy * dy
}

#[inline]
fn cross_f64(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

fn point_in_triangle_f64(p: (f64, f64), a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> bool {
    let d1 = cross_f64(a, b, p);
    let d2 = cross_f64(b, c, p);
    let d3 = cross_f64(c, a, p);
    let has_neg = d1 < -1e-9 || d2 < -1e-9 || d3 < -1e-9;
    let has_pos = d1 > 1e-9 || d2 > 1e-9 || d3 > 1e-9;
    !(has_neg && has_pos)
}

fn closest_point_on_segment_f64(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    // Handle vertical and horizontal segments directly to avoid floating-point drift along walls.
    if a.0 == b.0 {
        return (a.0, p.1.clamp(a.1.min(b.1), a.1.max(b.1)));
    }
    if a.1 == b.1 {
        return (p.0.clamp(a.0.min(b.0), a.0.max(b.0)), a.1);
    }

    let abx = b.0 - a.0;
    let aby = b.1 - a.1;
    let len_sq = abx * abx + aby * aby;
    if len_sq <= 1e-12 {
        return a;
    }
    let t = (((p.0 - a.0) * abx + (p.1 - a.1) * aby) / len_sq).clamp(0.0, 1.0);
    (a.0 + t * abx, a.1 + t * aby)
}

fn dist_sq_point_to_segment_f64(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    dist_sq_f64(p, closest_point_on_segment_f64(p, a, b))
}

fn closest_point_on_triangle_f64(
    p: (f64, f64),
    a: (f64, f64),
    b: (f64, f64),
    c: (f64, f64),
) -> (f64, f64) {
    if point_in_triangle_f64(p, a, b, c) {
        return p;
    }
    let candidates = [
        closest_point_on_segment_f64(p, a, b),
        closest_point_on_segment_f64(p, b, c),
        closest_point_on_segment_f64(p, c, a),
    ];
    candidates
        .into_iter()
        .min_by(|&q1, &q2| {
            dist_sq_f64(p, q1)
                .partial_cmp(&dist_sq_f64(p, q2))
                .unwrap_or(Ordering::Equal)
        })
        .unwrap()
}

fn ensure_fully_walkable_in_face(
    grid: &Cdt,
    face: FixedFaceHandle<InnerTag>,
    query: (f64, f64),
    raw: (f64, f64),
) -> Option<(Point2<f32>, f64)> {
    let direct = Point2::new(raw.0 as f32, raw.1 as f32);
    if is_fully_walkable_grid(grid, direct.x, direct.y) {
        let d2 = dist_sq_f64(query, (direct.x as f64, direct.y as f64));
        return Some((direct, d2));
    }

    // Rounding to f32 or truncating toward zero on a diagonal hull edge can step just outside
    // the walkable area; search nearby integer boundaries, face-interior pulls, and vertices.
    let mut best: Option<(Point2<f32>, f64)> = None;
    let mut consider = |candidate: Point2<f32>| {
        if !candidate.x.is_finite() || !candidate.y.is_finite() {
            return;
        }
        let d2 = dist_sq_f64(query, (candidate.x as f64, candidate.y as f64));
        if best.is_some_and(|(_, best_d2)| d2 >= best_d2) {
            return;
        }
        if is_fully_walkable_grid(grid, candidate.x, candidate.y) {
            best = Some((candidate, d2));
        }
    };

    let fx = raw.0.floor();
    let cx = raw.0.ceil();
    let fy = raw.1.floor();
    let cy = raw.1.ceil();
    for (cand_x, cand_y) in [
        (fx, raw.1),
        (cx, raw.1),
        (raw.0, fy),
        (raw.0, cy),
        (fx, fy),
        (fx, cy),
        (cx, fy),
        (cx, cy),
    ] {
        consider(Point2::new(cand_x as f32, cand_y as f32));
    }

    let center_pt = grid.face(face).center();
    let center = (center_pt.x as f64, center_pt.y as f64);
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

    if is_fully_walkable_grid(grid, x, y) {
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
            let d2 = dist_sq_f64(query, (pos.x as f64, pos.y as f64));
            if d2 <= max_dist_sq
                && best.is_none_or(|(_, best_d2)| d2 < best_d2)
                && is_fully_walkable_grid(grid, pos.x, pos.y)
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

    match grid.locate(Point2::new(x, y)) {
        PositionInTriangulation::OnFace(face) => {
            push_face_candidate(&mut heap, &mut best_entry, Some(face), 0.0, max_dist_sq);
        }
        PositionInTriangulation::OnEdge(edge) => {
            let e = grid.directed_edge(edge);
            push_face_candidate(
                &mut heap,
                &mut best_entry,
                e.face().as_inner().map(|f| f.fix()),
                0.0,
                max_dist_sq,
            );
            push_face_candidate(
                &mut heap,
                &mut best_entry,
                e.rev().face().as_inner().map(|f| f.fix()),
                0.0,
                max_dist_sq,
            );
        }
        PositionInTriangulation::OnVertex(vertex) => {
            for out in grid.vertex(vertex).out_edges() {
                push_face_candidate(
                    &mut heap,
                    &mut best_entry,
                    out.face().as_inner().map(|f| f.fix()),
                    0.0,
                    max_dist_sq,
                );
            }
        }
        PositionInTriangulation::OutsideOfConvexHull(_) => {
            for edge in grid.convex_hull() {
                let a = edge.from().position();
                let b = edge.to().position();
                let d2 = dist_sq_point_to_segment_f64(
                    query,
                    (a.x as f64, a.y as f64),
                    (b.x as f64, b.y as f64),
                );
                let inner_face = edge
                    .face()
                    .as_inner()
                    .or_else(|| edge.rev().face().as_inner())
                    .map(|f| f.fix());
                push_face_candidate(&mut heap, &mut best_entry, inner_face, d2, max_dist_sq);
            }
        }
        PositionInTriangulation::NoTriangulation => return None,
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
                (p0.x as f64, p0.y as f64),
                (p1.x as f64, p1.y as f64),
                (p2.x as f64, p2.y as f64),
            );
            if let Some((pt, d2)) = ensure_fully_walkable_in_face(grid, face, query, raw)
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
            let edge_d2 = dist_sq_point_to_segment_f64(
                query,
                (a.x as f64, a.y as f64),
                (b.x as f64, b.y as f64),
            );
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

impl PathfinderState {
    pub(crate) fn is_walkable(&self, map_name: &str, x: f32, y: f32) -> bool {
        if !x.is_finite() || !y.is_finite() {
            return false;
        }
        let Some(grid) = self.grid_by_name(map_name) else {
            return false;
        };

        is_walkable_grid(grid, x.trunc(), y.trunc())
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

    pub(crate) fn is_cheat_path_match(
        &self,
        grid: &Cdt,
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
        grid: &Cdt,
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

    pub(crate) fn can_walk_path(&self, map_name: &str, x1: i32, y1: i32, x2: i32, y2: i32) -> bool {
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
        if !x_from.is_finite() || !y_from.is_finite() || !x_to.is_finite() || !y_to.is_finite() {
            return None;
        }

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

        if dist <= f32::EPSILON || !is_walkable_grid(grid, p1.x, p1.y) {
            // Either effectively zero-length move, or fractional start sits just inside a wall strip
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
