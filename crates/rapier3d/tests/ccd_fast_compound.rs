//! A fast body with one large compound collider, above a half-space ground.
//!
//! The half-space is a candidate target of every sweep. The children of the compound are only
//! prepared when its surface, or another target, is within reach.

use rapier3d::prelude::*;
use std::time::Instant;

/// A body made of `n * 10 * 10` small boxes in one compound, gliding along +X without gravity
/// above a half-space.
fn glider(n: usize, speed: Real) -> (PhysicsWorld, RigidBodyHandle) {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    world.insert_collider(
        ColliderBuilder::new(SharedShape::halfspace(Vector::Y)),
        None,
    );

    let mut children = Vec::new();
    for i in 0..n {
        for j in 0..10 {
            for k in 0..10 {
                let at = Vector::new(i as Real, j as Real, k as Real) * 0.25;
                children.push((
                    Pose::from_translation(at),
                    SharedShape::cuboid(0.05, 0.05, 0.05),
                ));
            }
        }
    }
    let body = world.insert_body(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(0.0, 1.0, 0.0))
            .linvel(Vector::new(speed, 0.0, 0.0)),
    );
    world.insert_collider(ColliderBuilder::compound(children), Some(body));
    (world, body)
}

/// Two targets in one sweep: the half-space, which is out of reach, and a thin wall, which has to
/// stop the body.
#[test]
fn fast_compound_above_half_space_is_stopped_by_thin_wall() {
    let (mut world, body) = glider(2, 100.0);
    // The compound reaches from x = -0.05 to 0.3 and moves 1.67 m per step: from [3.28, 3.63] to
    // [4.95, 5.3] in the third one. Without the sweep it would never overlap the wall.
    world.insert_collider(
        ColliderBuilder::cuboid(0.02, 50.0, 50.0).translation(Vector::new(4.2, 0.0, 0.0)),
        None,
    );
    for _ in 0..30 {
        world.step();
    }
    let x = world.bodies[body].translation().x;
    assert!(x < 4.2, "the compound tunnelled through the wall: x = {x}");
}

/// Prints the step time and the bits of the final position, to compare two builds.
#[test]
#[ignore = "timing-based perf check; run manually in release"]
fn fast_large_compound_step_time() {
    let (mut world, body) = glider(150, 5.0);
    let start = Instant::now();
    for _ in 0..300 {
        world.step();
    }
    let ms = start.elapsed().as_secs_f64() * 1e3 / 300.0;
    let at = world.bodies[body].translation();
    println!(
        "15,000 children: {ms:.3} ms per step, end {:x} {:x} {:x}",
        at.x.to_bits(),
        at.y.to_bits(),
        at.z.to_bits()
    );
}
