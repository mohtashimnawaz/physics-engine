use crate::body::RigidBody2D;
use glam::Vec2;

/// Semi-implicit (symplectic) Euler integrator
pub fn integrate(body: &mut RigidBody2D, dt: f32, gravity: Vec2) {
    if body.is_static { return; }

    // linear
    let acceleration = if body.inv_mass > 0.0 {
        body.force * body.inv_mass + gravity
    } else {
        Vec2::ZERO
    };

    body.velocity += acceleration * dt; // v_next = v + a * dt
    body.position += body.velocity * dt; // p_next = p + v_next * dt

    // angular
    let angular_acc = body.torque * body.inv_inertia;
    body.angular_velocity += angular_acc * dt;
    body.orientation += body.angular_velocity * dt;
}
