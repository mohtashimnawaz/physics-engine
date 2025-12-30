# physics-engine (2D)

A modular 2D physics engine in Rust (educational/demo).

Features implemented:
- RigidBody2D with position, velocity, mass, orientation, angular velocity
- Semi-implicit Euler integration
- AABB broad-phase, SAT narrow-phase for convex polygons and circles
- Impulse-based collision resolution, positional correction (Baumgarte)
- Quadtree spatial partitioning for broad-phase
- `id-arena` for body ownership to simplify lifetimes
- `macroquad` demo in `src/main.rs`

Run the demo:

```bash
cargo run
```

Run tests:

```bash
cargo test
```

Notes: This is an initial architecture and implementation. Improvements: stability tuning, continuous collision detection (CCD), manifold contact lists, sleeping/island generation, and better polygon handling.
