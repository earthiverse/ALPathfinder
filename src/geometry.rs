use spade::Point2;

#[inline]
pub(crate) fn point_to_f64(point: Point2<f32>) -> (f64, f64) {
    (point.x as f64, point.y as f64)
}

#[inline]
pub(crate) fn dist_sq_f64(a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    dx * dx + dy * dy
}

#[inline]
pub(crate) fn dist_f64(a: (f64, f64), b: (f64, f64)) -> f64 {
    dist_sq_f64(a, b).sqrt()
}

#[inline]
pub(crate) fn dist_points_f32(a: Point2<f32>, b: Point2<f32>) -> f32 {
    dist_f64(point_to_f64(a), point_to_f64(b)) as f32
}

#[inline]
pub(crate) fn cross_f64(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

pub(crate) fn is_point_in_triangle_f64(
    p: (f64, f64),
    a: (f64, f64),
    b: (f64, f64),
    c: (f64, f64),
) -> bool {
    let d1 = cross_f64(a, b, p);
    let d2 = cross_f64(b, c, p);
    let d3 = cross_f64(c, a, p);
    let has_neg = d1 < -1e-9 || d2 < -1e-9 || d3 < -1e-9;
    let has_pos = d1 > 1e-9 || d2 > 1e-9 || d3 > 1e-9;
    !(has_neg && has_pos)
}

pub(crate) fn closest_point_on_segment_f64(
    p: (f64, f64),
    a: (f64, f64),
    b: (f64, f64),
) -> (f64, f64) {
    // Handle vertical and horizontal segments directly to avoid floating-point drift along walls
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

#[inline]
pub(crate) fn dist_sq_point_to_segment_f64(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    dist_sq_f64(p, closest_point_on_segment_f64(p, a, b))
}

pub(crate) fn closest_point_on_triangle_f64(
    p: (f64, f64),
    a: (f64, f64),
    b: (f64, f64),
    c: (f64, f64),
) -> (f64, f64) {
    // Check all three edges instead of spade's FaceHandle::distance_2, which exits on the first
    // right-side edge and can mismeasure skinny obtuse triangles
    if is_point_in_triangle_f64(p, a, b, c) {
        return p;
    }
    let candidates = [
        closest_point_on_segment_f64(p, a, b),
        closest_point_on_segment_f64(p, b, c),
        closest_point_on_segment_f64(p, c, a),
    ];
    candidates
        .into_iter()
        .min_by(|&q1, &q2| dist_sq_f64(p, q1).total_cmp(&dist_sq_f64(p, q2)))
        .unwrap()
}

pub(crate) fn point_toward_target_within(
    from: Point2<f32>,
    target: Point2<f32>,
    radius: f32,
) -> Point2<f32> {
    let (fx, fy) = point_to_f64(from);
    let (tx, ty) = point_to_f64(target);
    let r = radius as f64;
    let dx = fx - tx;
    let dy = fy - ty;
    let dist = (dx * dx + dy * dy).sqrt();
    if dist <= r || dist == 0.0 {
        return from;
    }
    let inv = 1.0 / dist;
    let ux = dx * inv;
    let uy = dy * inv;
    let mut q = Point2::new((tx + r * ux) as f32, (ty + r * uy) as f32);

    // f64->f32 rounding can leave |q - target| slightly above radius
    let mut eps = 1e-6_f64;
    while dist_f64(point_to_f64(q), (tx, ty)) > r && eps < 1.0 {
        let r_in = (r * (1.0 - eps)).max(0.0);
        q = Point2::new((tx + r_in * ux) as f32, (ty + r_in * uy) as f32);
        eps *= 4.0;
    }
    q
}

pub(crate) fn closest_point_on_segment_in_disk_f64(
    from: (f64, f64),
    a: (f64, f64),
    b: (f64, f64),
    target: (f64, f64),
    radius: f64,
) -> Option<(f64, f64, f64)> {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let fx = a.0 - target.0;
    let fy = a.1 - target.1;
    let c2 = dx * dx + dy * dy;
    let c0 = fx * fx + fy * fy - radius * radius;

    if c2 <= 1e-12 {
        if c0 <= 1e-7 * radius.max(1.0) {
            return Some((a.0, a.1, dist_sq_f64(a, from)));
        }
        return None;
    }

    let b_half = fx * dx + fy * dy;
    let disc = b_half * b_half - c2 * c0;
    if disc < -1e-7 * c2 {
        return None;
    }

    let sqrt_disc = disc.max(0.0).sqrt();
    let t0 = (-b_half - sqrt_disc) / c2;
    let t1 = (-b_half + sqrt_disc) / c2;
    let t_lo = t0.max(0.0);
    let t_hi = t1.min(1.0);
    if t_lo > t_hi + 1e-9 {
        return None;
    }
    let t_hi = t_hi.max(t_lo);

    let t_proj = ((from.0 - a.0) * dx + (from.1 - a.1) * dy) / c2;
    let t_best = t_proj.clamp(t_lo, t_hi);
    let qx = if a.0 == b.0 { a.0 } else { a.0 + t_best * dx };
    let qy = if a.1 == b.1 { a.1 } else { a.1 + t_best * dy };
    let q = (qx, qy);
    Some((q.0, q.1, dist_sq_f64(q, from)))
}
