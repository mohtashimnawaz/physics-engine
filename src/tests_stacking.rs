#[cfg(test)]
mod stacking {
    use glam::Vec2;
    use crate::{RigidBody2D, World, Shape, Aabb};

    #[test]
    fn stacked_bodies_stable() {
        let mut world = World::new(Aabb { min: Vec2::new(0.0, 0.0), max: Vec2::new(800.0, 800.0) }, 1.0/60.0, Vec2::new(0.0, 200.0));
        world.set_solver_iterations(10);
        world.set_substeps(3);

        // ground
        let mut ground = RigidBody2D::new_polygon(vec![Vec2::new(-400.0, -10.0), Vec2::new(400.0, -10.0), Vec2::new(400.0, 10.0), Vec2::new(-400.0, 10.0)], 0.0, Vec2::new(400.0, 700.0));
        ground.is_static = true;
        world.add_body(ground);

        // stack 6 boxes (as convex polygons)
        for i in 0..6 {
            let size = 20.0;
            let y = 700.0 - (i as f32 + 1.0) * (size * 2.0 + 0.1);
            let mut b = RigidBody2D::new_polygon(vec![Vec2::new(-size, -size), Vec2::new(size, -size), Vec2::new(size, size), Vec2::new(-size, size)], 1.0, Vec2::new(400.0, y));
            b.restitution = 0.0;
            world.add_body(b);
        }

        // simulate a few seconds
        for _ in 0..(60 * 3) {
            world.step();
        }

        // positions should not sink below the ground significantly
        for (_, b) in world.bodies.iter() {
            if b.is_static { continue; }
            assert!(b.position.y < 700.0 + 50.0, "body sank too deep: {}", b.position.y);
        }
    }
}
