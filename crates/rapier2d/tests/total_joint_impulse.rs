use rapier2d::prelude::*;

#[test]
fn total_joint_impulse_2d_simd_and_scalar_parity() {
    let mut pipeline = PhysicsPipeline::new();
    let gravity = Vector::new(0.0, -9.81);
    let params = IntegrationParameters::default();
    let dt = params.dt;
    let mut islands = IslandManager::new();
    let mut broad_phase = DefaultBroadPhase::new();
    let mut narrow_phase = NarrowPhase::new();
    let mut bodies = RigidBodySet::new();
    let mut colliders = ColliderSet::new();
    let mut impulse_joints = ImpulseJointSet::new();
    let mut multibody_joints = MultibodyJointSet::new();
    let mut ccd = CCDSolver::new();

    let mass = 10.0;
    let lever_x = 0.5;
    let mut handles = Vec::new();
    for i in 0..5 {
        let x0 = (i as Real) * 5.0;
        let anchor = bodies.insert(RigidBodyBuilder::fixed().translation(Vector::new(x0, 2.0)));
        let arm = bodies.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(x0 + lever_x, 2.0))
                .additional_mass(mass),
        );
        colliders.insert_with_parent(
            ColliderBuilder::cuboid(0.2, 0.2).density(0.0),
            arm,
            &mut bodies,
        );
        let joint = FixedJointBuilder::new()
            .local_anchor1(Vector::ZERO)
            .local_anchor2(Vector::new(-lever_x, 0.0))
            .build();
        handles.push(impulse_joints.insert(anchor, arm, joint, true));
    }

    let mut soft_bodies = SoftBodySet::new();
    for _ in 0..15 {
        pipeline.step(
            gravity,
            &params,
            &mut islands,
            &mut broad_phase,
            &mut narrow_phase,
            &mut bodies,
            &mut colliders,
            &mut impulse_joints,
            &mut multibody_joints,
            &mut soft_bodies,
            &mut ccd,
            &(),
            &(),
        );
    }

    let expected_force = mass * 9.81;
    let expected_torque = mass * 9.81 * lever_x;
    for (idx, h) in handles.iter().enumerate() {
        let j = impulse_joints.get(*h).unwrap();
        let force_n = j.total_force_impulse.length() / dt;
        let torque_nm = j.total_torque_impulse.abs() / dt;
        assert!(
            (force_n - expected_force).abs() / expected_force < 0.02,
            "2D joint {idx}: force={force_n} N, expected={expected_force} N"
        );
        assert!(
            (torque_nm - expected_torque).abs() / expected_torque < 0.02,
            "2D joint {idx}: torque={torque_nm} N*m, expected={expected_torque} N*m"
        );
    }
}
