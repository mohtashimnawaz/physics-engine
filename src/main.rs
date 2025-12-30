use macroquad::prelude::*;
use physics_engine::{World, RigidBody2D, Shape, Aabb};
use glam::Vec2;

#[macroquad::main("Physics Engine Demo")]
async fn main() {
    let mut world = World::new(Aabb { min: Vec2::new(-500.0, -500.0), max: Vec2::new(500.0, 500.0) }, 1.0 / 60.0, Vec2::new(0.0, 200.0));

    // ground (static polygon)
    let ground = RigidBody2D::new_polygon(vec![Vec2::new(-400.0, -10.0), Vec2::new(400.0, -10.0), Vec2::new(400.0, 10.0), Vec2::new(-400.0, 10.0)], 0.0, Vec2::new(400.0, 560.0));
    let mut ground = ground;
    ground.is_static = true;
    world.add_body(ground);

    // a few circles
    for i in 0..8 {
        let mut b = RigidBody2D::new_circle(16.0, 1.0, Vec2::new(200.0 + i as f32 * 24.0, 50.0 + i as f32 * 32.0));
        b.restitution = 0.2;
        world.add_body(b);
    }

    loop {
        clear_background(WHITE);

        // step multiple times to keep up (fixed-step)
        world.step();

        // draw bodies
        for (_, b) in world.bodies.iter() {
            match &b.shape {
                Shape::Circle { radius } => draw_circle(b.position.x, b.position.y, *radius, BLUE),
                Shape::ConvexPolygon { points } => {
                    let mut verts: Vec<Vec2> = points.iter().map(|p| *p + b.position).collect();
                    let v: Vec::<Vec2> = verts.clone();
                    let points_q: Vec::<Vec2> = v.iter().map(|p| *p).collect();
                    // macroquad accepts &[Vec2]
                    draw_poly_lines(&points_q, 0.0, ORANGE);
                }
            }
        }

        next_frame().await;
    }
}

// helper draw: converting to macroquad vertex drawing
fn draw_poly_lines(points: &[Vec2], _thickness: f32, color: Color) {
    if points.len() < 2 { return; }
    for i in 0..points.len() {
        let a = points[i];
        let b = points[(i + 1) % points.len()];
        draw_line(a.x, a.y, b.x, b.y, 2.0, color);
    }
}
