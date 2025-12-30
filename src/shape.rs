use glam::Vec2;

#[derive(Debug, Clone)]
pub enum Shape {
    Circle { radius: f32 },
    ConvexPolygon { points: Vec<Vec2> },
}

#[derive(Debug, Clone, Copy)]
pub struct Aabb {
    pub min: Vec2,
    pub max: Vec2,
}

impl Aabb {
    pub fn intersects(&self, other: &Aabb) -> bool {
        !(self.max.x < other.min.x || self.min.x > other.max.x || self.max.y < other.min.y || self.min.y > other.max.y)
    }

    pub fn from_circle(center: Vec2, r: f32) -> Self {
        Aabb { min: center - Vec2::splat(r), max: center + Vec2::splat(r) }
    }

    pub fn from_polygon(points: &[Vec2], pos: Vec2) -> Self {
        let mut min = points[0] + pos;
        let mut max = points[0] + pos;
        for p in points.iter().skip(1) {
            let wp = *p + pos;
            min = min.min(wp);
            max = max.max(wp);
        }
        Aabb { min, max }
    }
}
