//! Fast bodies are swept against half-spaces like against any other target.

use rapier3d::prelude::*;
use std::sync::Mutex;

/// A world with a fixed ground whose surface goes through `at`: a half-space, or a cuboid so thick
/// and wide that it only differs by its shape.
fn world_with_ground(half_space: bool, ground: Pose) -> PhysicsWorld {
    let mut world = PhysicsWorld::new();
    let collider = if half_space {
        ColliderBuilder::new(SharedShape::halfspace(Vector::Y)).position(ground)
    } else {
        ColliderBuilder::cuboid(200.0, 20.0, 200.0)
            .position(ground * Pose::from_translation(Vector::new(0.0, -20.0, 0.0)))
    };
    world.insert_collider(collider, None);
    world
}

fn shapes() -> Vec<(&'static str, SharedShape)> {
    let tetrahedron = [
        Vector::new(0.1, -0.1, 0.0),
        Vector::new(-0.1, -0.1, 0.1),
        Vector::new(-0.1, -0.1, -0.1),
        Vector::new(0.0, 0.1, 0.0),
    ];
    let cube = SharedShape::cuboid(0.05, 0.05, 0.05);
    let pair = vec![
        (Pose::translation(-0.2, 0.0, 0.0), cube.clone()),
        (Pose::translation(0.2, 0.1, 0.0), cube.clone()),
    ];
    vec![
        ("ball", SharedShape::ball(0.05)),
        ("cuboid", cube),
        (
            "round cuboid",
            SharedShape::round_cuboid(0.05, 0.05, 0.05, 0.01),
        ),
        ("capsule", SharedShape::capsule_y(0.05, 0.05)),
        ("cylinder", SharedShape::cylinder(0.05, 0.05)),
        ("cone", SharedShape::cone(0.05, 0.05)),
        (
            "convex hull",
            SharedShape::convex_hull(&tetrahedron).unwrap(),
        ),
        ("compound", SharedShape::compound(pair)),
    ]
}

/// The height of the lowest point of `shape`.
fn lowest_point(shape: &SharedShape, local_pose: &Pose) -> Real {
    if let Some(compound) = shape.as_compound() {
        let children = compound.shapes().iter();
        return children.fold(Real::MAX, |lowest, (child_pose, child)| {
            lowest.min(lowest_point(child, &(*local_pose * *child_pose)))
        });
    }
    shape.compute_aabb(local_pose).mins.y
}

/// Throws `shape` at the ground, and returns how far its lowest point was from the surface in the
/// worst step.
fn throw(mut world: PhysicsWorld, ground: Pose, shape: &SharedShape, throw: Throw) -> Real {
    let body = world.insert_body(
        RigidBodyBuilder::dynamic()
            .pose(ground * Pose::translation(0.0, throw.start, 0.0))
            .linvel(ground.transform_vector(Vector::new(0.0, -throw.speed, 0.0)))
            .angvel(throw.spin),
    );
    world.insert_collider(ColliderBuilder::new(shape.clone()), Some(body));

    let mut worst = Real::MAX;
    for _ in 0..60 {
        world.step();
        let local_pose = ground.inverse() * *world.bodies[body].position();
        worst = worst.min(lowest_point(shape, &local_pose));
    }
    worst
}

#[derive(Copy, Clone, Debug)]
struct Throw {
    start: Real,
    speed: Real,
    spin: Vector,
}

fn grounds() -> [Pose; 2] {
    [
        Pose::IDENTITY,
        Pose::new(Vector::new(3.0, -7.0, 2.0), Vector::new(0.4, 0.0, -0.7)),
    ]
}

/// Without the sweep, bodies get as deep into a half-space as they move in one step.
///
/// The sweep only stops them where they touch the surface. Tumbling bodies touch it with one corner
/// first, and get somewhat deeper until the contacts have stopped the rest.
#[test]
fn fast_bodies_do_not_sink_into_half_space() {
    for (name, shape) in shapes() {
        for ground in grounds() {
            for speed in [20.0, 50.0, 150.0, 390.0] {
                for start in [5.0, 6.1, 7.3] {
                    for spin in [Vector::ZERO, Vector::new(9.0, start - 6.0, -7.0)] {
                        let how = Throw { start, speed, spin };
                        let lowest = throw(world_with_ground(true, ground), ground, &shape, how);
                        let motion = speed / 60.0;
                        assert!(
                            lowest > -0.4 * motion,
                            "{name}, {how:?}: {lowest} m from the surface"
                        );
                    }
                }
            }
        }
    }
}

/// A ball has no corner to tumble around, so it has to stop at the surface, like on a cuboid.
#[test]
fn fast_ball_stops_at_the_surface() {
    let ball = SharedShape::ball(0.05);
    for ground in grounds() {
        for speed in [20.0, 50.0, 150.0, 390.0] {
            for max_ccd_substeps in [1, 4] {
                let how = Throw {
                    start: 7.3,
                    speed,
                    spin: Vector::ZERO,
                };
                let [on_half_space, on_cuboid] = [true, false].map(|half_space| {
                    let mut world = world_with_ground(half_space, ground);
                    world.integration_parameters.max_ccd_substeps = max_ccd_substeps;
                    throw(world, ground, &ball, how)
                });
                assert!(
                    on_half_space > -0.05 && (on_half_space - on_cuboid).abs() < 0.01,
                    "{how:?}, {max_ccd_substeps} substeps: {on_half_space} m from the surface of \
                     the half-space, {on_cuboid} m from the surface of the cuboid"
                );
            }
        }
    }
}

/// Bullets are swept against half-spaces that move, too.
#[test]
fn bullet_is_stopped_by_moving_half_space() {
    let mut world = PhysicsWorld::new();
    let ground = world.insert_body(
        RigidBodyBuilder::kinematic_velocity_based().linvel(Vector::new(0.0, 3.0, 0.0)),
    );
    let half_space = SharedShape::halfspace(Vector::Y);
    world.insert_collider(ColliderBuilder::new(half_space), Some(ground));
    let bullet = world.insert_body(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(0.0, 7.3, 0.0))
            .linvel(Vector::new(0.0, -150.0, 0.0))
            .ccd_enabled(true),
    );
    world.insert_collider(ColliderBuilder::ball(0.05), Some(bullet));
    for _ in 0..30 {
        world.step();
        let height = world.bodies[bullet].translation().y - world.bodies[ground].translation().y;
        assert!(height > 0.0, "the bullet is {height} m from the surface");
    }
}

#[derive(Default)]
struct Events(Mutex<Vec<bool>>);

impl EventHandler for Events {
    fn handle_collision_event(
        &self,
        _: &RigidBodySet,
        _: &ColliderSet,
        event: CollisionEvent,
        _: Option<&ContactPair>,
    ) {
        self.0.lock().unwrap().push(event.started());
    }

    fn handle_soft_body_tear_event(&self, _: &SoftBodySet, _: &SoftBodyTearEvent) {}

    fn handle_contact_force_event(
        &self,
        _: Real,
        _: &RigidBodySet,
        _: &ColliderSet,
        _: &ContactPair,
        _: Real,
    ) {
    }
}

/// A half-space that is a sensor doesn't stop anything, and only reports the bodies that enter it.
#[test]
fn fast_bodies_and_half_space_sensor() {
    // Closely above the surface, then falling through it.
    for (start, velocity, expected) in [
        (0.053, Vector::new(100.0, 0.0, 0.0), &[][..]),
        (7.3, Vector::new(0.0, -100.0, 0.0), &[true][..]),
    ] {
        let mut world = PhysicsWorld::new();
        world.gravity = Vector::ZERO;
        let half_space = ColliderBuilder::new(SharedShape::halfspace(Vector::Y));
        world.insert_collider(half_space.sensor(true), None);
        let body = world.insert_body(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(0.0, start, 0.0))
                .linvel(velocity),
        );
        let cube = ColliderBuilder::cuboid(0.05, 0.05, 0.05);
        let cube = cube.active_events(ActiveEvents::COLLISION_EVENTS);
        world.insert_collider(cube, Some(body));

        let events = Events::default();
        for _ in 0..60 {
            world.step_with_events(&(), &events);
        }
        assert_eq!(*events.0.lock().unwrap(), expected, "from {start} m");
        let moved = world.bodies[body].translation() - Vector::new(0.0, start, 0.0);
        assert!((moved - velocity).length() < 0.1, "moved by {moved}");
    }
}

/// A fast body that slides on the ground, or passes closely above it, must not lose any distance
/// to the sweep.
#[test]
fn half_space_does_not_slow_down_sliding_bodies() {
    for half_space in [true, false] {
        for height in [0.05, 0.051, 0.06, 0.5] {
            for gravity in [0.0, -9.81] {
                let mut world = world_with_ground(half_space, Pose::IDENTITY);
                world.gravity = Vector::new(0.0, gravity, 0.0);
                let body = world.insert_body(
                    RigidBodyBuilder::dynamic()
                        .translation(Vector::new(-150.0, height, 0.0))
                        .linvel(Vector::new(200.0, 0.0, 0.0)),
                );
                let cube = ColliderBuilder::cuboid(0.05, 0.05, 0.05)
                    .friction(0.0)
                    .friction_combine_rule(CoefficientCombineRule::Min);
                world.insert_collider(cube, Some(body));
                for _ in 0..60 {
                    world.step();
                }
                let distance = world.bodies[body].translation().x + 150.0;
                assert!(
                    distance > 195.0,
                    "half-space: {half_space}, from {height} m, gravity {gravity}: {distance} m"
                );
            }
        }
    }
}

/// Like above for bodies that roll, so that another part of them touches the ground in every step.
#[test]
fn half_space_does_not_slow_down_rolling_bodies() {
    let radius = 0.1;
    let ball = SharedShape::ball(radius);
    let wheel = SharedShape::cylinder(0.1, radius);
    let wheels = [-0.3, 0.3].map(|z| (Pose::translation(0.0, 0.0, z), SharedShape::ball(radius)));
    let along_z = Vector::new(core::f32::consts::FRAC_PI_2, 0.0, 0.0);
    for (name, shape, rotation) in [
        ("ball", ball, Vector::ZERO),
        ("cylinder", wheel, along_z),
        (
            "two balls",
            SharedShape::compound(wheels.to_vec()),
            Vector::ZERO,
        ),
    ] {
        for speed in [20.0, 50.0] {
            let mut world = world_with_ground(true, Pose::IDENTITY);
            let body = world.insert_body(
                RigidBodyBuilder::dynamic()
                    .translation(Vector::new(0.0, radius, 0.0))
                    .rotation(rotation)
                    .linvel(Vector::new(speed, 0.0, 0.0))
                    .angvel(Vector::new(0.0, 0.0, -speed / radius))
                    .allow_fast_rotation(true),
            );
            world.insert_collider(ColliderBuilder::new(shape.clone()), Some(body));
            let mut expected = 0.0;
            for _ in 0..60 {
                world.step();
                expected += world.bodies[body].linvel().x / 60.0;
            }
            let distance = world.bodies[body].translation().x;
            assert!(
                expected > 0.5 * speed && distance > 0.95 * expected,
                "{name} at {speed} m/s: {distance} m, but {expected} m by its velocity"
            );
        }
    }
}

/// A cylinder that is flatter than wide, and stays closely above the ground during the whole step.
#[test]
fn half_space_does_not_stop_flat_cylinder_above_it() {
    let mut world = world_with_ground(true, Pose::IDENTITY);
    world.gravity = Vector::ZERO;
    let body = world.insert_body(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(0.0, 0.047, 0.0))
            .linvel(Vector::new(60.0, -0.24, 0.0)),
    );
    world.insert_collider(ColliderBuilder::cylinder(0.042, 0.2), Some(body));
    world.step();
    let x = world.bodies[body].translation().x;
    assert!(x > 0.99, "moved {x} m instead of 1 m");
}

/// Over a long distance, a tilt of a fraction of a degree makes a difference, too.
#[test]
fn long_body_is_stopped_by_slightly_tilted_half_space() {
    let normal = Vector::new(0.0005, 1.0, 0.0).normalize();
    let mut world = PhysicsWorld::new();
    world.insert_collider(ColliderBuilder::new(SharedShape::halfspace(normal)), None);
    let ends = vec![
        (Pose::translation(-60.0, 0.0, 0.0), SharedShape::ball(0.05)),
        (Pose::translation(60.0, 0.0, 0.0), SharedShape::ball(0.05)),
    ];
    let body = world.insert_body(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(0.0, 0.4, 0.0))
            .linvel(Vector::new(0.0, -60.0, 0.0)),
    );
    world.insert_collider(
        ColliderBuilder::new(SharedShape::compound(ends)),
        Some(body),
    );
    world.step();
    for x in [-60.0, 60.0] {
        let end = world.bodies[body].position() * Vector::new(x, 0.0, 0.0);
        let height = normal.dot(end) - 0.05;
        assert!(height > -0.01, "the end at x = {x} is at {height} m");
    }
}

/// A body that starts inside of the half-space is left to the contacts, also when it moves fast.
#[test]
fn body_inside_of_half_space_is_not_pinned() {
    let mut world = world_with_ground(true, Pose::IDENTITY);
    let body = world.insert_body(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(0.0, -1.0, 0.0))
            .linvel(Vector::new(0.0, 100.0, 0.0)),
    );
    world.insert_collider(ColliderBuilder::cuboid(0.05, 0.05, 0.05), Some(body));
    world.step();
    let y = world.bodies[body].translation().y;
    assert!(y > 0.5, "the body was held back at {y}");
}
