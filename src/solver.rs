use crate::body::RigidBody2D;
use glam::Vec2;
use crate::collision::Contact;

pub fn resolve_collision(a: &mut RigidBody2D, b: &mut RigidBody2D, contact: &Contact) {
    let ra = contact.contact_point - a.position;
    let rb = contact.contact_point - b.position;

    // relative velocity at contact
    let rv = (b.velocity + Vec2::new(-b.angular_velocity * rb.y, b.angular_velocity * rb.x)) - (a.velocity + Vec2::new(-a.angular_velocity * ra.y, a.angular_velocity * ra.x));
    let vel_along_normal = rv.dot(contact.normal);

    if vel_along_normal > 0.0 { return; }

    let e = a.restitution.min(b.restitution);

    let ra_cross_n = ra.perp_dot(contact.normal);
    let rb_cross_n = rb.perp_dot(contact.normal);
    let inv_mass_sum = a.inv_mass + b.inv_mass + ra_cross_n * ra_cross_n * a.inv_inertia + rb_cross_n * rb_cross_n * b.inv_inertia;

    let j = if inv_mass_sum > 0.0 { -(1.0 + e) * vel_along_normal / inv_mass_sum } else { 0.0 };
    let impulse = contact.normal * j;

    a.apply_impulse(-impulse, ra);
    b.apply_impulse(impulse, rb);

    // friction (Coulomb)
    let rv_after = (b.velocity + Vec2::new(-b.angular_velocity * rb.y, b.angular_velocity * rb.x)) - (a.velocity + Vec2::new(-a.angular_velocity * ra.y, a.angular_velocity * ra.x));
    let tangent = (rv_after - contact.normal * rv_after.dot(contact.normal)).normalize_or_zero();
    let jt = -rv_after.dot(tangent) / inv_mass_sum;
    let mu = (a.static_friction.powi(2) + b.static_friction.powi(2)).sqrt();
    let friction_impulse = if jt.abs() < j * mu { tangent * jt } else { tangent * -j * ((a.dynamic_friction.powi(2) + b.dynamic_friction.powi(2)).sqrt()) };

    a.apply_impulse(-friction_impulse, ra);
    b.apply_impulse(friction_impulse, rb);

    // positional correction (Baumgarte)
    positional_correction(a, b, contact);
}

fn positional_correction(a: &mut RigidBody2D, b: &mut RigidBody2D, contact: &Contact) {
    const PERCENT: f32 = 0.2; // usually 20% to 80%
    const SLOP: f32 = 0.01; // penetration allowance
    let correction_mag = ((contact.penetration - SLOP).max(0.0) / (a.inv_mass + b.inv_mass)) * PERCENT;
    let correction = contact.normal * correction_mag;
    if !a.is_static { a.position -= correction * a.inv_mass; }
    if !b.is_static { b.position += correction * b.inv_mass; }
}
