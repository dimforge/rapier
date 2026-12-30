use rapier3d::prelude::*;

#[test]
fn tapered_capsule_and_cylinder_mass_and_simulation() {
    let mut bodies = RigidBodySet::new();
    let mut colliders = ColliderSet::new();

    let floor = bodies.insert(RigidBodyBuilder::fixed().translation(Vector::new(0.0, -0.5, 0.0)));
    colliders.insert_with_parent(ColliderBuilder::cuboid(10.0, 0.5, 10.0), floor, &mut bodies);

    // 1. Official Khronos WobbyToy tapered capsule: height=0.5498, rb=0.389, rt=0.25, density=1.0
    let wobby_rb =
        bodies.insert(RigidBodyBuilder::dynamic().translation(Vector::new(-1.5, 1.0, 0.0)));
    let wobby_co = colliders.insert_with_parent(
        ColliderBuilder::tapered_capsule(0.5498 * 0.5, 0.389, 0.25).density(1.0),
        wobby_rb,
        &mut bodies,
    );
    assert!((colliders[wobby_co].mass() - 0.34655557).abs() < 1e-5);
    assert!((bodies[wobby_rb].mass() - 0.34655557).abs() < 1e-5);
    assert!((bodies[wobby_rb].local_center_of_mass().y - (-0.13553770)).abs() < 1e-5);

    // 2. TaperedCylinder (circular frustum): half_height=0.4, rb=0.35, rt=0.2, density=500.0
    let frustum_rb =
        bodies.insert(RigidBodyBuilder::dynamic().translation(Vector::new(1.5, 0.45, 0.0)));
    colliders.insert_with_parent(
        ColliderBuilder::tapered_cylinder(0.4, 0.35, 0.2).density(500.0),
        frustum_rb,
        &mut bodies,
    );

    let gravity = Vector::new(0.0, -9.81, 0.0);
    let integration_parameters = IntegrationParameters::default();
    let mut physics_pipeline = PhysicsPipeline::new();
    let mut island_manager = IslandManager::new();
    let mut broad_phase = DefaultBroadPhase::new();
    let mut narrow_phase = NarrowPhase::new();
    let mut impulse_joint_set = ImpulseJointSet::new();
    let mut multibody_joint_set = MultibodyJointSet::new();
    let mut ccd_solver = CCDSolver::new();

    for _ in 0..120 {
        physics_pipeline.step(
            gravity,
            &integration_parameters,
            &mut island_manager,
            &mut broad_phase,
            &mut narrow_phase,
            &mut bodies,
            &mut colliders,
            &mut impulse_joint_set,
            &mut multibody_joint_set,
            &mut ccd_solver,
            &(),
            &(),
        );
    }

    // Frustum rests upright on its 4-point flat bottom cap at y ≈ 0.4
    let fy = bodies[frustum_rb].translation().y;
    assert!(
        (fy - 0.4).abs() < 0.02,
        "frustum should rest upright at y≈0.4, got {fy}"
    );
    assert!(
        bodies[wobby_rb].translation().y > 0.2,
        "tapered capsule should rest supported above the floor"
    );
}
