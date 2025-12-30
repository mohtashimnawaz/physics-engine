use glam::Vec2;
use crate::shape::{Shape, Aabb};
use crate::body::RigidBody2D;

#[derive(Debug, Clone)]
pub struct Contact {
    pub normal: Vec2,
    pub penetration: f32,
    pub contact_point: Vec2,
}

pub fn aabb_for_body(b: &RigidBody2D) -> Aabb {
    match &b.shape {
        Shape::Circle { radius } => Aabb::from_circle(b.position, *radius),
        Shape::ConvexPolygon { points } => Aabb::from_polygon(points, b.position),
    }
}

/// Narrow-phase SAT collision detection (simplified)
pub fn collide(a: &RigidBody2D, b: &RigidBody2D) -> Option<Contact> {
    match (&a.shape, &b.shape) {
        (Shape::Circle { radius: ra }, Shape::Circle { radius: rb }) => {
            let ab = b.position - a.position;
            let dist2 = ab.length_squared();
            let r = ra + rb;
            if dist2 >= r * r { return None; }
            let dist = dist2.sqrt();
            let penetration = r - dist;
            let normal = if dist == 0.0 { Vec2::new(1.0, 0.0) } else { ab / dist };
            let contact_point = a.position + normal * (*ra - penetration * 0.5);
            Some(Contact { normal, penetration, contact_point })
        }
        (Shape::ConvexPolygon { points: pa }, Shape::Circle { radius: rb }) => {
            // SAT polygon vs circle
            polygon_circle_sat(pa, a.position, b.position, *rb)
        }
        (Shape::Circle { radius: ra }, Shape::ConvexPolygon { points: pb }) => {
            // reverse
            if let Some(mut c) = polygon_circle_sat(pb, b.position, a.position, *ra) {
                c.normal = -c.normal;
                Some(c)
            } else { None }
        }
        (Shape::ConvexPolygon { points: pa }, Shape::ConvexPolygon { points: pb }) => {
            polygon_polygon_sat(pa, a.position, pb, b.position)
        }
    }
}

fn polygon_circle_sat(p_pts: &[Vec2], p_pos: Vec2, c_pos: Vec2, c_r: f32) -> Option<Contact> {
    let mut penetration = f32::INFINITY;
    let mut best_axis = Vec2::ZERO;
    let mut closest_point = Vec2::ZERO;

    // Check polygon edges
    for i in 0..p_pts.len() {
        let a = p_pts[i] + p_pos;
        let b = p_pts[(i + 1) % p_pts.len()] + p_pos;
        let edge = b - a;
        let axis = Vec2::new(-edge.y, edge.x).normalize();
        let mut min_p = f32::INFINITY;
        let mut max_p = f32::NEG_INFINITY;
        for v in p_pts.iter() {
            let proj = (*v + p_pos).dot(axis);
            min_p = min_p.min(proj);
            max_p = max_p.max(proj);
        }
        let proj_c = c_pos.dot(axis);
        let overlap = (max_p - min_p) * 0.5 + c_r - (proj_c - (min_p + max_p) * 0.5).abs();
        if overlap <= 0.0 { return None; }
        if overlap < penetration {
            penetration = overlap;
            best_axis = axis;
        }
    }

    // find closest point on polygon to circle center
    let mut min_dist2 = f32::INFINITY;
    for i in 0..p_pts.len() {
        let a = p_pts[i] + p_pos;
        let b = p_pts[(i + 1) % p_pts.len()] + p_pos;
        let ab = b - a;
        let t = ((c_pos - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0);
        let cp = a + ab * t;
        let d2 = (c_pos - cp).length_squared();
        if d2 < min_dist2 {
            min_dist2 = d2;
            closest_point = cp;
        }
    }

    let d = (c_pos - closest_point).length();
    if d >= c_r { return None; }

    let normal = if d == 0.0 { best_axis } else { (c_pos - closest_point) / d };
    Some(Contact { normal, penetration: c_r - d, contact_point: closest_point })
}

fn polygon_polygon_sat(pa: &[Vec2], pa_pos: Vec2, pb: &[Vec2], pb_pos: Vec2) -> Option<Contact> {
    let mut penetration = f32::INFINITY;
    let mut best_axis = Vec2::ZERO;

    let check = |pts1: &[Vec2], pos1: Vec2, pts2: &[Vec2], pos2: Vec2, mut penetration: f32, mut best_axis: Vec2| -> Option<(f32, Vec2)> {
        for i in 0..pts1.len() {
            let a = pts1[i] + pos1;
            let b = pts1[(i + 1) % pts1.len()] + pos1;
            let edge = b - a;
            let axis = Vec2::new(-edge.y, edge.x).normalize();

            // project both polygons
            let (mut min1, mut max1) = (f32::INFINITY, f32::NEG_INFINITY);
            for v in pts1 { let proj = (*v + pos1).dot(axis); min1 = min1.min(proj); max1 = max1.max(proj); }
            let (mut min2, mut max2) = (f32::INFINITY, f32::NEG_INFINITY);
            for v in pts2 { let proj = (*v + pos2).dot(axis); min2 = min2.min(proj); max2 = max2.max(proj); }

            let overlap = (max1.min(max2) - min1.max(min2));
            if overlap <= 0.0 { return None; }
            if overlap < penetration {
                penetration = overlap;
                best_axis = axis;
            }
        }
        Some((penetration, best_axis))
    };

    if let Some((p1, a1)) = check(pa, pa_pos, pb, pb_pos, penetration, best_axis) {
        penetration = p1; best_axis = a1;
    } else { return None; }
    if let Some((p2, a2)) = check(pb, pb_pos, pa, pa_pos, penetration, best_axis) {
        if p2 < penetration { penetration = p2; best_axis = a2; }
    } else { return None; }

    // approximate contact point as midpoint of centroid-distance
    let centroid_a = pa.iter().fold(Vec2::ZERO, |s, v| s + *v) / (pa.len() as f32) + pa_pos;
    let centroid_b = pb.iter().fold(Vec2::ZERO, |s, v| s + *v) / (pb.len() as f32) + pb_pos;
    let normal = (centroid_b - centroid_a).normalize_or_zero();
    let contact_point = centroid_a + (centroid_b - centroid_a) * 0.5;

    Some(Contact { normal, penetration, contact_point })
}
