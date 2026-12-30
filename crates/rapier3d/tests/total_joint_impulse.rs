use rapier3d::prelude::*;

fn step_world(
    pipeline: &mut PhysicsPipeline,
    gravity: Vector,
    params: &IntegrationParameters,
    islands: &mut IslandManager,
    broad_phase: &mut DefaultBroadPhase,
    narrow_phase: &mut NarrowPhase,
    bodies: &mut RigidBodySet,
    colliders: &mut ColliderSet,
    impulse_joints: &mut ImpulseJointSet,
    multibody_joints: &mut MultibodyJointSet,
    ccd: &mut CCDSolver,
) {
    let mut soft_bodies = SoftBodySet::new();
    pipeline.step(
        gravity,
        params,
        islands,
        broad_phase,
        narrow_phase,
        bodies,
        colliders,
        impulse_joints,
        multibody_joints,
        &mut soft_bodies,
        ccd,
        &(),
        &(),
    );
}

#[test]
fn total_joint_impulse_static_load_simd_and_scalar_parity() {
    let mut pipeline = PhysicsPipeline::new();
    let gravity = Vector::new(0.0, -9.81, 0.0);
    let mut islands = IslandManager::new();
    let mut broad_phase = DefaultBroadPhase::new();
    let mut narrow_phase = NarrowPhase::new();
    let mut bodies = RigidBodySet::new();
    let mut colliders = ColliderSet::new();
    let mut impulse_joints = ImpulseJointSet::new();
    let mut multibody_joints = MultibodyJointSet::new();
    let mut ccd = CCDSolver::new();

    // 5 identical cantilevered fixed joints: 4 batch into a SIMD chunk, 1 spills to scalar.
    let mass = 10.0;
    let lever_x = 0.5;
    let mut handles = Vec::new();
    for i in 0..5 {
        let x0 = (i as Real) * 5.0;
        let anchor =
            bodies.insert(RigidBodyBuilder::fixed().translation(Vector::new(x0, 2.0, 0.0)));
        let arm = bodies.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(x0 + lever_x, 2.0, 0.0))
                .additional_mass(mass),
        );
        colliders.insert_with_parent(
            ColliderBuilder::cuboid(0.2, 0.2, 0.2).density(0.0),
            arm,
            &mut bodies,
        );
        let joint = FixedJointBuilder::new()
            .local_anchor1(Vector::ZERO)
            .local_anchor2(Vector::new(-lever_x, 0.0, 0.0))
            .build();
        handles.push(impulse_joints.insert(anchor, arm, joint, true));
    }

    for num_substeps in [4usize, 8usize] {
        let mut params = IntegrationParameters::default();
        params.num_solver_iterations = num_substeps;
        let dt = params.dt;

        for _ in 0..10 {
            step_world(
                &mut pipeline,
                gravity,
                &params,
                &mut islands,
                &mut broad_phase,
                &mut narrow_phase,
                &mut bodies,
                &mut colliders,
                &mut impulse_joints,
                &mut multibody_joints,
                &mut ccd,
            );
        }

        let expected_force = mass * 9.81;
        let expected_torque = mass * 9.81 * lever_x;
        let f0 = impulse_joints.get(handles[0]).unwrap().total_force_impulse;
        let t0 = impulse_joints.get(handles[0]).unwrap().total_torque_impulse;

        for (idx, h) in handles.iter().enumerate() {
            let j = impulse_joints.get(*h).unwrap();
            let force_n = j.total_force_impulse.length() / dt;
            let torque_nm = j.total_torque_impulse.length() / dt;
            assert!(
                (force_n - expected_force).abs() / expected_force < 0.02,
                "joint {idx} (substeps={num_substeps}): force={force_n} N, expected={expected_force} N"
            );
            assert!(
                (torque_nm - expected_torque).abs() / expected_torque < 0.02,
                "joint {idx} (substeps={num_substeps}): torque={torque_nm} N*m, expected={expected_torque} N*m"
            );
            assert!(
                (j.total_force_impulse - f0).length() < 1e-3,
                "joint {idx} SIMD/scalar force parity mismatch: {:?} vs {:?}",
                j.total_force_impulse,
                f0
            );
            assert!(
                (j.total_torque_impulse - t0).length() < 1e-3,
                "joint {idx} SIMD/scalar torque parity mismatch: {:?} vs {:?}",
                j.total_torque_impulse,
                t0
            );
        }
    }
}

#[test]
fn total_joint_impulse_retains_substep_0_impact() {
    let mut pipeline = PhysicsPipeline::new();
    let params = IntegrationParameters::default();
    let mut islands = IslandManager::new();
    let mut broad_phase = DefaultBroadPhase::new();
    let mut narrow_phase = NarrowPhase::new();
    let mut bodies = RigidBodySet::new();
    let mut colliders = ColliderSet::new();
    let mut impulse_joints = ImpulseJointSet::new();
    let mut multibody_joints = MultibodyJointSet::new();
    let mut ccd = CCDSolver::new();

    let mass = 10.0;
    let anchor = bodies.insert(RigidBodyBuilder::fixed());
    let body = bodies.insert(
        RigidBodyBuilder::dynamic()
            .additional_mass(mass)
            .linvel(Vector::new(10.0, 0.0, 0.0)),
    );
    let joint = FixedJointBuilder::new().build();
    let h = impulse_joints.insert(anchor, body, joint, true);

    step_world(
        &mut pipeline,
        Vector::ZERO,
        &params,
        &mut islands,
        &mut broad_phase,
        &mut narrow_phase,
        &mut bodies,
        &mut colliders,
        &mut impulse_joints,
        &mut multibody_joints,
        &mut ccd,
    );

    let j = impulse_joints.get(h).unwrap();
    let impulse_ns = j.total_force_impulse.length();
    assert!(
        (impulse_ns - 100.0).abs() < 2.0,
        "substep-0 impact impulse lost: got {impulse_ns} N*s, expected ~100 N*s"
    );
}

#[test]
fn total_joint_impulse_rope_limit_tension() {
    let mut pipeline = PhysicsPipeline::new();
    let params = IntegrationParameters::default();
    let dt = params.dt;
    let gravity = Vector::new(0.0, -9.81, 0.0);
    let mut islands = IslandManager::new();
    let mut broad_phase = DefaultBroadPhase::new();
    let mut narrow_phase = NarrowPhase::new();
    let mut bodies = RigidBodySet::new();
    let mut colliders = ColliderSet::new();
    let mut impulse_joints = ImpulseJointSet::new();
    let mut multibody_joints = MultibodyJointSet::new();
    let mut ccd = CCDSolver::new();

    let mass = 10.0;
    let anchor = bodies.insert(RigidBodyBuilder::fixed().translation(Vector::new(0.0, 2.0, 0.0)));
    let weight = bodies.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::new(0.0, 1.0, 0.0))
            .additional_mass(mass),
    );
    let rope = RopeJointBuilder::new(1.0).build();
    let h = impulse_joints.insert(anchor, weight, rope, true);

    for _ in 0..10 {
        step_world(
            &mut pipeline,
            gravity,
            &params,
            &mut islands,
            &mut broad_phase,
            &mut narrow_phase,
            &mut bodies,
            &mut colliders,
            &mut impulse_joints,
            &mut multibody_joints,
            &mut ccd,
        );
    }

    let j = impulse_joints.get(h).unwrap();
    let force_n = j.total_force_impulse.length() / dt;
    let expected = mass * 9.81;
    assert!(
        (force_n - expected).abs() / expected < 0.02,
        "rope tension force={force_n} N, expected={expected} N (raw impulses={:?})",
        j.impulses
    );
}

#[test]
fn total_joint_impulse_dynamic_offset_com_warmstart_and_motor_latch() {
    let gravity = Vector::new(0.0, -9.81, 0.0);

    for coeff in [1.0, 0.5, 0.0] {
        let mut pipeline = PhysicsPipeline::new();
        let mut params = IntegrationParameters::default();
        params.warmstart_coefficient = coeff;
        let dt = params.dt;
        let mut islands = IslandManager::new();
        let mut broad_phase = DefaultBroadPhase::new();
        let mut narrow_phase = NarrowPhase::new();
        let mut bodies = RigidBodySet::new();
        let mut colliders = ColliderSet::new();
        let mut impulse_joints = ImpulseJointSet::new();
        let mut multibody_joints = MultibodyJointSet::new();
        let mut ccd = CCDSolver::new();

        // Dynamic chassis (body1) held up by a fixed root, with an offset CoM so `r1 != 0`
        // on the child joint connecting the cantilevered door/arm (body2).
        let root = bodies.insert(RigidBodyBuilder::fixed().translation(Vector::new(0.0, 4.0, 0.0)));
        let chassis = bodies.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(0.0, 4.0, 0.0))
                .can_sleep(false),
        );
        // Offset collider at (-0.8, 0.3, 0.2) shifts chassis world_com away from joint anchor (0.6, 0, 0),
        // exercising `r1 = anchor1 - world_com1 != 0`.
        colliders.insert_with_parent(
            ColliderBuilder::cuboid(0.4, 0.4, 0.4)
                .translation(Vector::new(-0.8, 0.3, 0.2))
                .density(200.0),
            chassis,
            &mut bodies,
        );
        impulse_joints.insert(root, chassis, FixedJointBuilder::new().build(), true);

        // Hinged door with a position motor latch (`max_force = 60.0 N*m`), cantilevered CoM at +0.5 m X
        // under gravity (`10 kg * 9.81 * 0.5 = 49.05 N*m < 60 N*m` latch cap).
        let door_mass = 10.0;
        let door_lever = 0.5;
        let door = bodies.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(0.6 + door_lever, 4.0, 0.0))
                .can_sleep(false),
        );
        colliders.insert_with_parent(
            ColliderBuilder::cuboid(0.25, 0.2, 0.05)
                .mass(door_mass)
                .sensor(true),
            door,
            &mut bodies,
        );
        let mut hinge = RevoluteJointBuilder::new(Vector::Z)
            .local_anchor1(Vector::new(0.6, 0.0, 0.0))
            .local_anchor2(Vector::new(-door_lever, 0.0, 0.0))
            .build();
        hinge
            .set_motor_model(MotorModel::ForceBased)
            .set_motor_position(0.0, 8000.0, 200.0)
            .set_motor_max_force(60.0);
        let h_hinge = impulse_joints.insert(chassis, door, hinge, true);

        for _ in 0..90 {
            step_world(
                &mut pipeline,
                gravity,
                &params,
                &mut islands,
                &mut broad_phase,
                &mut narrow_phase,
                &mut bodies,
                &mut colliders,
                &mut impulse_joints,
                &mut multibody_joints,
                &mut ccd,
            );
        }

        let j = impulse_joints.get(h_hinge).unwrap();
        let force_n = j.total_force_impulse.length() / dt;
        let torque_nm = j.total_torque_impulse.length() / dt;
        let expected_f = door_mass * 9.81;
        let expected_t = door_mass * 9.81 * door_lever;
        assert!(
            (force_n - expected_f).abs() / expected_f < 0.03,
            "warmstart={coeff}: hinge force={force_n} N, expected={expected_f} N"
        );
        assert!(
            (torque_nm - expected_t).abs() / expected_t < 0.03,
            "warmstart={coeff}: hinge anchor torque={torque_nm} N*m, expected={expected_t} N*m"
        );

        // Disabling the joint zeroes its reported impulses on the next step.
        impulse_joints
            .get_mut(h_hinge, true)
            .unwrap()
            .data
            .set_enabled(false);
        step_world(
            &mut pipeline,
            gravity,
            &params,
            &mut islands,
            &mut broad_phase,
            &mut narrow_phase,
            &mut bodies,
            &mut colliders,
            &mut impulse_joints,
            &mut multibody_joints,
            &mut ccd,
        );
        let j_disabled = impulse_joints.get(h_hinge).unwrap();
        assert_eq!(j_disabled.total_force_impulse, Vector::ZERO);
        assert_eq!(j_disabled.total_torque_impulse, Vector::ZERO);
    }
}
