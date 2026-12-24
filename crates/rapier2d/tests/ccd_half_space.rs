//! Fast bodies are swept against half-spaces like against any other target.

use rapier2d::prelude::*;

/// The height of the lowest point of `shape`.
fn lowest_point(shape: &SharedShape, pose: &Pose) -> Real {
    if let Some(compound) = shape.as_compound() {
        let children = compound.shapes().iter();
        return children.fold(Real::MAX, |lowest, (child_pose, child)| {
            lowest.min(lowest_point(child, &(*pose * *child_pose)))
        });
    }
    shape.compute_aabb(pose).mins.y
}

#[test]
fn fast_bodies_do_not_sink_into_half_space() {
    let square = SharedShape::cuboid(0.05, 0.05);
    let pair = vec![
        (
            Pose::from_translation(Vector::new(-0.2, 0.0)),
            square.clone(),
        ),
        (
            Pose::from_translation(Vector::new(0.2, 0.1)),
            square.clone(),
        ),
    ];
    let shapes = [
        ("ball", SharedShape::ball(0.05)),
        ("cuboid", square),
        ("capsule", SharedShape::capsule_y(0.05, 0.05)),
        ("compound", SharedShape::compound(pair)),
    ];
    for (name, shape) in shapes {
        for speed in [50.0, 150.0, 390.0] {
            for spin in [0.0, 9.0] {
                let mut world = PhysicsWorld::new();
                world.insert_collider(
                    ColliderBuilder::new(SharedShape::halfspace(Vector::Y)),
                    None,
                );
                let body = world.insert_body(
                    RigidBodyBuilder::dynamic()
                        .translation(Vector::new(0.0, 10.0))
                        .linvel(Vector::new(0.0, -speed))
                        .angvel(spin),
                );
                world.insert_collider(ColliderBuilder::new(shape.clone()), Some(body));
                let mut lowest = Real::MAX;
                for _ in 0..60 {
                    world.step();
                    lowest = lowest.min(lowest_point(&shape, world.bodies[body].position()));
                }
                // Without the sweep, they get about as deep as they move in one step.
                assert!(
                    lowest > -0.2 * speed / 60.0,
                    "{name} at {speed} m/s, spin {spin}: {lowest} m from the surface"
                );
            }
        }
    }
}
