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

    // demo state
    let mut paused = false;
    let mut selected: Option<id_arena::Id<RigidBody2D>> = None;
    let mut mouse_down_pos = Vec2::ZERO;
    let mut mouse_drag_pos = Vec2::ZERO;

    loop {
        clear_background(WHITE);

        // Input: spawn with left click if not clicking a body; hold+drag to apply impulse on release
        let (mx, my) = mouse_position();
        let mpos = Vec2::new(mx, my);

        if is_key_pressed(KeyCode::Space) {
            paused = !paused;
        }
        if paused && is_key_pressed(KeyCode::S) {
            world.step();
        }
        if is_key_pressed(KeyCode::R) {
            // reset world
            world = World::new(Aabb { min: Vec2::new(-500.0, -500.0), max: Vec2::new(500.0, 500.0) }, world.dt, world.gravity);
            // ground
            let mut ground = RigidBody2D::new_polygon(vec![Vec2::new(-400.0, -10.0), Vec2::new(400.0, -10.0), Vec2::new(400.0, 10.0), Vec2::new(-400.0, 10.0)], 0.0, Vec2::new(400.0, 560.0));
            ground.is_static = true;
            world.add_body(ground);
        }

        if is_mouse_button_pressed(MouseButton::Left) {
            mouse_down_pos = mpos;
            // try pick nearest body
            let mut nearest: Option<(id_arena::Id<RigidBody2D>, f32)> = None;
            for (id, b) in world.bodies.iter() {
                let d2 = (b.position - mpos).length_squared();
                if d2 < 32.0 * 32.0 {
                    let d = d2.sqrt();
                    if nearest.is_none() || d < nearest.unwrap().1 {
                        nearest = Some((id, d));
                    }
                }
            }
            if let Some((id, _)) = nearest {
                selected = Some(id);
            } else {
                // spawn new circle
                let mut c = RigidBody2D::new_circle(12.0, 1.0, mpos);
                c.restitution = 0.2;
                world.add_body(c);
            }
        }

        if is_mouse_button_down(MouseButton::Left) {
            mouse_drag_pos = mpos;
            // continuous tiny push while dragging
            if let Some(id) = selected {
                if let Some(body) = world.get_body_mut(id) {
                    let dir = (mpos - body.position) * 0.5;
                    body.apply_force(dir);
                }
            }
        }

        if is_mouse_button_released(MouseButton::Left) {
            // on release, apply impulse based on drag vector
            if let Some(id) = selected.take() {
                let impulse = (mouse_down_pos - mouse_drag_pos) * 6.0;
                if let Some(body) = world.get_body_mut(id) {
                    let contact_vec = mouse_drag_pos - body.position;
                    body.apply_impulse(impulse, contact_vec);
                }
            }
        }

        // step multiple times to keep up (fixed-step) if not paused
        if !paused {
            world.step();
        }

        // draw bodies
        for (_, b) in world.bodies.iter() {
            match &b.shape {
                Shape::Circle { radius } => draw_circle(b.position.x, b.position.y, *radius, BLUE),
                Shape::ConvexPolygon { points } => {
                    let verts: Vec<Vec2> = points.iter().map(|p| *p + b.position).collect();
                    let points_q: Vec::<Vec2> = verts.iter().map(|p| *p).collect();
                    // macroquad accepts &[Vec2]
                    draw_poly_lines(&points_q, 0.0, ORANGE);
                }
            }
        }

        // draw selection/drag line
        if let Some(id) = selected {
            if let Some(b) = world.get_body(id) {
                draw_circle_lines(b.position.x, b.position.y, 16.0, 2.0, RED);
                draw_line(b.position.x, b.position.y, mouse_drag_pos.x, mouse_drag_pos.y, 2.0, RED);
            }
        }

        // HUD
        let status = if paused { "PAUSED (Space: resume, S: step)" } else { "Running (Space: pause)" };
        draw_text(&format!("{}  - Click to spawn, drag to impulse, R to reset", status), 10.0, 20.0, 20.0, BLACK);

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
