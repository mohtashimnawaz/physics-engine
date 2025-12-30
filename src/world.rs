use id_arena::{Arena, Id};
use glam::Vec2;
use crate::body::RigidBody2D;
use crate::collision::{aabb_for_body, collide};
use crate::quadtree::Quadtree;
use crate::shape::Aabb;
use crate::integrator::integrate;

pub struct World {
    pub bodies: Arena<RigidBody2D>,
    pub quadtree: Quadtree<RigidBody2D>,
    pub bounds: Aabb,
    pub gravity: Vec2,
    pub dt: f32,
}

impl World {
    pub fn new(bounds: Aabb, dt: f32, gravity: Vec2) -> Self {
        World { bodies: Arena::new(), quadtree: Quadtree::new(bounds, 4), bounds, gravity, dt }
    }

    pub fn add_body(&mut self, body: RigidBody2D) -> Id<RigidBody2D> {
        let id = self.bodies.alloc(body);
        id
    }

    pub fn get_body(&self, id: Id<RigidBody2D>) -> Option<&RigidBody2D> {
        self.bodies.get(id)
    }

    pub fn get_body_mut(&mut self, id: Id<RigidBody2D>) -> Option<&mut RigidBody2D> {
        self.bodies.get_mut(id)
    }

    pub fn step(&mut self) {
        // integrate forces
        for (_, b) in self.bodies.iter_mut() {
            integrate(b, self.dt, self.gravity);
        }

        // build quadtree
        self.quadtree = Quadtree::new(self.bounds, 4);
        for (id, b) in self.bodies.iter() {
            let aabb = aabb_for_body(b);
            self.quadtree.insert(id, aabb);
        }

        // broad phase -> narrow phase: collect contacts
        let mut checked = std::collections::HashSet::new();
        let mut candidates = Vec::new();
        let mut contacts: Vec<(id_arena::Id<RigidBody2D>, id_arena::Id<RigidBody2D>, crate::collision::Contact)> = Vec::new();
        for (id_a, a) in self.bodies.iter() {
            let aabb = aabb_for_body(a);
            candidates.clear();
            self.quadtree.query(&aabb, &mut candidates);
            for id_b in candidates.iter() {
                if id_a == *id_b { continue; }
                let key = if id_a.index() < id_b.index() { (id_a.index(), id_b.index()) } else { (id_b.index(), id_a.index()) };
                if checked.contains(&key) { continue; }
                checked.insert(key);
                let b = &self.bodies[*id_b];
                if let Some(contact) = collide(a, b) {
                    contacts.push((id_a, *id_b, contact));
                }
            }
        }

        // resolve: compute impulses in two passes to avoid double mutable borrows
        use std::collections::HashMap;
        let mut lin_impulses: HashMap<id_arena::Id<RigidBody2D>, glam::Vec2> = HashMap::new();
        let mut ang_impulses: HashMap<id_arena::Id<RigidBody2D>, f32> = HashMap::new();

        for (ia, ib, contact) in contacts.iter() {
            let a = &self.bodies[*ia];
            let b = &self.bodies[*ib];
            let ra = contact.contact_point - a.position;
            let rb = contact.contact_point - b.position;

            let rv = (b.velocity + Vec2::new(-b.angular_velocity * rb.y, b.angular_velocity * rb.x)) - (a.velocity + Vec2::new(-a.angular_velocity * ra.y, a.angular_velocity * ra.x));
            let vel_along_normal = rv.dot(contact.normal);
            if vel_along_normal > 0.0 { continue; }
            let e = a.restitution.min(b.restitution);
            let ra_cross_n = ra.perp_dot(contact.normal);
            let rb_cross_n = rb.perp_dot(contact.normal);
            let inv_mass_sum = a.inv_mass + b.inv_mass + ra_cross_n * ra_cross_n * a.inv_inertia + rb_cross_n * rb_cross_n * b.inv_inertia;
            let j = if inv_mass_sum > 0.0 { -(1.0 + e) * vel_along_normal / inv_mass_sum } else { 0.0 };
            let impulse = contact.normal * j;

            *lin_impulses.entry(*ia).or_insert(Vec2::ZERO) -= impulse;
            *lin_impulses.entry(*ib).or_insert(Vec2::ZERO) += impulse;

            *ang_impulses.entry(*ia).or_insert(0.0) -= ra.perp_dot(impulse) * a.inv_inertia.signum();
            *ang_impulses.entry(*ib).or_insert(0.0) += rb.perp_dot(impulse) * b.inv_inertia.signum();

            // friction (approx)
            let rv_after = (b.velocity + Vec2::new(-b.angular_velocity * rb.y, b.angular_velocity * rb.x)) - (a.velocity + Vec2::new(-a.angular_velocity * ra.y, a.angular_velocity * ra.x));
            let tangent = (rv_after - contact.normal * rv_after.dot(contact.normal)).normalize_or_zero();
            let jt = -rv_after.dot(tangent) / inv_mass_sum;
            let mu = (a.static_friction.powi(2) + b.static_friction.powi(2)).sqrt();
            let friction_impulse = if jt.abs() < j * mu { tangent * jt } else { tangent * -j * ((a.dynamic_friction.powi(2) + b.dynamic_friction.powi(2)).sqrt()) };

            *lin_impulses.entry(*ia).or_insert(Vec2::ZERO) -= friction_impulse;
            *lin_impulses.entry(*ib).or_insert(Vec2::ZERO) += friction_impulse;
            *ang_impulses.entry(*ia).or_insert(0.0) -= ra.perp_dot(friction_impulse) * a.inv_inertia.signum();
            *ang_impulses.entry(*ib).or_insert(0.0) += rb.perp_dot(friction_impulse) * b.inv_inertia.signum();
        }

        // apply accumulated impulses
        for (id, lin) in lin_impulses.into_iter() {
            if let Some(body) = self.bodies.get_mut(id) {
                if !body.is_static { body.velocity += lin * body.inv_mass; }
            }
        }
        for (id, ang) in ang_impulses.into_iter() {
            if let Some(body) = self.bodies.get_mut(id) {
                if !body.is_static { body.angular_velocity += ang; }
            }
        }

        // positional correction per contact (accumulate then apply to avoid double borrows)
        use std::collections::HashMap as StdHashMap;
        let mut pos_corrections: StdHashMap<id_arena::Id<RigidBody2D>, glam::Vec2> = StdHashMap::new();
        for (ia, ib, contact) in contacts.iter() {
            let a = &self.bodies[*ia];
            let b = &self.bodies[*ib];
            let percent: f32 = 0.2;
            let slop: f32 = 0.01;
            let correction_mag = ((contact.penetration - slop).max(0.0) / (a.inv_mass + b.inv_mass)) * percent;
            let correction = contact.normal * correction_mag;
            *pos_corrections.entry(*ia).or_insert(glam::Vec2::ZERO) -= correction * a.inv_mass;
            *pos_corrections.entry(*ib).or_insert(glam::Vec2::ZERO) += correction * b.inv_mass;
        }
        for (id, corr) in pos_corrections.into_iter() {
            if let Some(body) = self.bodies.get_mut(id) {
                if !body.is_static { body.position += corr; }
            }
        }

        // clear forces
        for (_, b) in self.bodies.iter_mut() { b.clear_forces(); }
    }
}
