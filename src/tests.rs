#[cfg(test)]
mod tests {
    use glam::Vec2;
    use crate::{RigidBody2D, integrator::integrate, collision::collide};

    #[test]
    fn integrator_semi_implicit_euler() {
        let mut b = RigidBody2D::new_circle(1.0, 2.0, Vec2::ZERO);
        b.apply_force(Vec2::new(4.0, 0.0)); // acceleration = 2.0
        integrate(&mut b, 0.5, Vec2::ZERO);
        // v_next = a*dt = (4/2)*0.5 = 1.0
        assert!((b.velocity.x - 1.0).abs() < 1e-6);
        // p_next = p + v_next*dt = 1.0 * 0.5 = 0.5
        assert!((b.position.x - 0.5).abs() < 1e-6);
    }

    #[test]
    fn circle_vs_circle_collision() {
        let a = RigidBody2D::new_circle(1.0, 1.0, Vec2::new(0.0, 0.0));
        let b = RigidBody2D::new_circle(1.0, 1.0, Vec2::new(1.5, 0.0));
        let c = collide(&a, &b).expect("should collide");
        assert!(c.penetration > 0.0);
        assert!(c.normal.length() > 0.0);
    }
}
