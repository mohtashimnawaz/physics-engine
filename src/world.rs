use id_arena::{Arena, Id};
use glam::Vec2;
use crate::body::RigidBody2D;
use crate::collision::{aabb_for_body, collide};
use crate::quadtree::Quadtree;
use crate::shape::Aabb;
use crate::integrator::integrate;
use crate::manifold::ContactManifold;

pub struct World {
    pub bodies: Arena<RigidBody2D>,
    pub quadtree: Quadtree<RigidBody2D>,
    pub bounds: Aabb,
    pub gravity: Vec2,
    pub dt: f32,
    pub solver_iterations: usize,
    pub substeps: usize,
}

impl World {
    pub fn new(bounds: Aabb, dt: f32, gravity: Vec2) -> Self {
        World { bodies: Arena::new(), quadtree: Quadtree::new(bounds, 4), bounds, gravity, dt, solver_iterations: 8, substeps: 1 }
    }

    pub fn set_solver_iterations(&mut self, iters: usize) { self.solver_iterations = iters; }
    pub fn set_substeps(&mut self, sub: usize) { self.substeps = sub.max(1); }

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
        let sub_dt = self.dt / (self.substeps as f32);
        for _sub in 0..self.substeps {
            // integrate forces for substep
            for (_, b) in self.bodies.iter_mut() {
                integrate(b, sub_dt, self.gravity);
            }

            // build quadtree
            self.quadtree = Quadtree::new(self.bounds, 4);
            for (id, b) in self.bodies.iter() {
                let aabb = aabb_for_body(b);
                self.quadtree.insert(id, aabb);
            }

            // collect manifolds
            let mut checked = std::collections::HashSet::new();
            let mut candidates = Vec::new();
            let mut manifolds: Vec<ContactManifold> = Vec::new();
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
                        let mut m = ContactManifold::new(id_a, *id_b);
                        m.add(contact);
                        manifolds.push(m);
                    }
                }
            }

            // iterative sequential impulse solver using temporary velocity maps (avoids double mutable borrows)
            use std::collections::HashMap as StdHashMap;
            let mut vel_map: StdHashMap<id_arena::Id<RigidBody2D>, glam::Vec2> = StdHashMap::new();
            let mut ang_map: StdHashMap<id_arena::Id<RigidBody2D>, f32> = StdHashMap::new();
            // init maps
            for (id, b) in self.bodies.iter() {
                vel_map.insert(id, b.velocity);
                ang_map.insert(id, b.angular_velocity);
            }

            for _ in 0..self.solver_iterations {
                for m in manifolds.iter() {
                    for contact in m.contacts.iter() {
                        let a = self.bodies.get(m.a).unwrap();
                        let b = self.bodies.get(m.b).unwrap();
                        let ra = contact.contact_point - a.position;
                        let rb = contact.contact_point - b.position;

                        let va = *vel_map.get(&m.a).unwrap();
                        let vb = *vel_map.get(&m.b).unwrap();
                        let anga = *ang_map.get(&m.a).unwrap();
                        let angb = *ang_map.get(&m.b).unwrap();

                        let rv = (vb + glam::Vec2::new(-angb * rb.y, angb * rb.x)) - (va + glam::Vec2::new(-anga * ra.y, anga * ra.x));
                        let vel_along_normal = rv.dot(contact.normal);
                        if vel_along_normal > 0.0 { continue; }

                        let e = a.restitution.min(b.restitution);
                        let ra_cross_n = ra.perp_dot(contact.normal);
                        let rb_cross_n = rb.perp_dot(contact.normal);
                        let inv_mass_sum = a.inv_mass + b.inv_mass + ra_cross_n * ra_cross_n * a.inv_inertia + rb_cross_n * rb_cross_n * b.inv_inertia;
                        let j = if inv_mass_sum > 0.0 { -(1.0 + e) * vel_along_normal / inv_mass_sum } else { 0.0 };
                        let impulse = contact.normal * j;

                        if a.inv_mass > 0.0 { vel_map.entry(m.a).and_modify(|v| *v -= impulse * a.inv_mass); }
                        if b.inv_mass > 0.0 { vel_map.entry(m.b).and_modify(|v| *v += impulse * b.inv_mass); }
                        if a.inv_inertia > 0.0 { ang_map.entry(m.a).and_modify(|w| *w -= ra.perp_dot(impulse) * a.inv_inertia); }
                        if b.inv_inertia > 0.0 { ang_map.entry(m.b).and_modify(|w| *w += rb.perp_dot(impulse) * b.inv_inertia); }

                        // friction
                        let va_after = *vel_map.get(&m.a).unwrap();
                        let vb_after = *vel_map.get(&m.b).unwrap();
                        let anga_after = *ang_map.get(&m.a).unwrap();
                        let angb_after = *ang_map.get(&m.b).unwrap();
                        let rv_after = (vb_after + glam::Vec2::new(-angb_after * rb.y, angb_after * rb.x)) - (va_after + glam::Vec2::new(-anga_after * ra.y, anga_after * ra.x));
                        let tangent = (rv_after - contact.normal * rv_after.dot(contact.normal)).normalize_or_zero();
                        let jt = -rv_after.dot(tangent) / inv_mass_sum;
                        let mu = (a.static_friction.powi(2) + b.static_friction.powi(2)).sqrt();
                        let friction_impulse = if jt.abs() < j * mu { tangent * jt } else { tangent * -j * ((a.dynamic_friction.powi(2) + b.dynamic_friction.powi(2)).sqrt()) };

                        if a.inv_mass > 0.0 { vel_map.entry(m.a).and_modify(|v| *v -= friction_impulse * a.inv_mass); }
                        if b.inv_mass > 0.0 { vel_map.entry(m.b).and_modify(|v| *v += friction_impulse * b.inv_mass); }
                        if a.inv_inertia > 0.0 { ang_map.entry(m.a).and_modify(|w| *w -= ra.perp_dot(friction_impulse) * a.inv_inertia); }
                        if b.inv_inertia > 0.0 { ang_map.entry(m.b).and_modify(|w| *w += rb.perp_dot(friction_impulse) * b.inv_inertia); }
                    }
                }
            }

            // write back velocities
            for (id, v) in vel_map.into_iter() {
                if let Some(body) = self.bodies.get_mut(id) {
                    if !body.is_static { body.velocity = v; }
                }
            }
            for (id, w) in ang_map.into_iter() {
                if let Some(body) = self.bodies.get_mut(id) {
                    if !body.is_static { body.angular_velocity = w; }
                }
            }

            // positional correction per manifold (accumulate then apply)
            let mut pos_corrections: std::collections::HashMap<id_arena::Id<RigidBody2D>, glam::Vec2> = std::collections::HashMap::new();
            for m in manifolds.iter() {
                for contact in m.contacts.iter() {
                    let a = &self.bodies[m.a];
                    let b = &self.bodies[m.b];
                    let percent: f32 = 0.2;
                    let slop: f32 = 0.01;
                    let correction_mag = ((contact.penetration - slop).max(0.0) / (a.inv_mass + b.inv_mass)) * percent;
                    let correction = contact.normal * correction_mag;
                    *pos_corrections.entry(m.a).or_insert(glam::Vec2::ZERO) -= correction * a.inv_mass;
                    *pos_corrections.entry(m.b).or_insert(glam::Vec2::ZERO) += correction * b.inv_mass;
                }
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
}
