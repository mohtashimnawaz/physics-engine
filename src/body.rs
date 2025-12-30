use glam::Vec2;
use crate::shape::Shape;

#[derive(Debug, Clone)]
pub struct RigidBody2D {
    pub position: Vec2,
    pub velocity: Vec2,
    pub force: Vec2,

    pub orientation: f32, // radians
    pub angular_velocity: f32,
    pub torque: f32,

    pub mass: f32,
    pub inv_mass: f32,
    pub inertia: f32,
    pub inv_inertia: f32,

    pub shape: Shape,

    pub restitution: f32,
    pub static_friction: f32,
    pub dynamic_friction: f32,

    pub is_static: bool,
}

impl RigidBody2D {
    pub fn new_circle(radius: f32, mass: f32, pos: Vec2) -> Self {
        let mut obj = RigidBody2D {
            position: pos,
            velocity: Vec2::ZERO,
            force: Vec2::ZERO,
            orientation: 0.0,
            angular_velocity: 0.0,
            torque: 0.0,
            mass: if mass <= 0.0 { f32::INFINITY } else { mass },
            inv_mass: 0.0,
            inertia: f32::INFINITY,
            inv_inertia: 0.0,
            shape: Shape::Circle { radius },
            restitution: 0.2,
            static_friction: 0.5,
            dynamic_friction: 0.3,
            is_static: false,
        };
        obj.compute_inertia();
        obj
    }

    pub fn new_polygon(points: Vec<Vec2>, mass: f32, pos: Vec2) -> Self {
        let mut obj = RigidBody2D {
            position: pos,
            velocity: Vec2::ZERO,
            force: Vec2::ZERO,
            orientation: 0.0,
            angular_velocity: 0.0,
            torque: 0.0,
            mass: if mass <= 0.0 { f32::INFINITY } else { mass },
            inv_mass: 0.0,
            inertia: f32::INFINITY,
            inv_inertia: 0.0,
            shape: Shape::ConvexPolygon { points },
            restitution: 0.2,
            static_friction: 0.5,
            dynamic_friction: 0.3,
            is_static: false,
        };
        obj.compute_inertia();
        obj
    }

    pub fn compute_inertia(&mut self) {
        if !self.mass.is_finite() {
            self.inv_mass = 0.0;
            self.inertia = f32::INFINITY;
            self.inv_inertia = 0.0;
            return;
        }
        self.inv_mass = 1.0 / self.mass;
        match &self.shape {
            Shape::Circle { radius } => {
                self.inertia = 0.5 * self.mass * radius * radius;
                self.inv_inertia = 1.0 / self.inertia;
            }
            Shape::ConvexPolygon { points } => {
                // compute centroid and inertia using polygon formula
                if points.len() < 3 {
                    self.inertia = self.mass;
                    self.inv_inertia = 1.0 / self.inertia;
                    return;
                }
                let mut area = 0.0f32;
                let mut cx = 0.0f32;
                let mut cy = 0.0f32;
                for i in 0..points.len() {
                    let p0 = points[i];
                    let p1 = points[(i + 1) % points.len()];
                    let cross = p0.x * p1.y - p1.x * p0.y;
                    area += cross;
                    cx += (p0.x + p1.x) * cross;
                    cy += (p0.y + p1.y) * cross;
                }
                area *= 0.5;
                if area == 0.0 {
                    self.inertia = self.mass; self.inv_inertia = 1.0 / self.inertia;
                    return;
                }
                let centroid = Vec2::new(cx / (6.0 * area), cy / (6.0 * area));
                // translate points to centroid
                let mut shifted = points.clone();
                for p in shifted.iter_mut() { *p -= centroid; }

                let mut ii = 0.0f32;
                for i in 0..shifted.len() {
                    let p0 = shifted[i];
                    let p1 = shifted[(i + 1) % shifted.len()];
                    let cross = p0.x * p1.y - p1.x * p0.y;
                    ii += (p0.x * p0.x + p0.x * p1.x + p1.x * p1.x + p0.y * p0.y + p0.y * p1.y + p1.y * p1.y) * cross;
                }
                ii *= 1.0 / 12.0;
                // mass density rho = mass / area
                let rho = self.mass / area.abs();
                self.inertia = rho * ii.abs();
                if self.inertia > 0.0 { self.inv_inertia = 1.0 / self.inertia; } else { self.inv_inertia = 0.0; }
            }
        }
    }

    pub fn apply_force(&mut self, f: Vec2) {
        if !self.is_static {
            self.force += f;
        }
    }

    pub fn apply_impulse(&mut self, impulse: Vec2, contact_vector: Vec2) {
        if self.is_static { return; }
        self.velocity += impulse * self.inv_mass;
        self.angular_velocity += self.inv_inertia * contact_vector.perp_dot(impulse);
    }

    pub fn clear_forces(&mut self) {
        self.force = Vec2::ZERO;
        self.torque = 0.0;
    }
}
