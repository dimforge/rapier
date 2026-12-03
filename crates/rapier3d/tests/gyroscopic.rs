//! Verifies the staged solver's per-substep gyroscopic pass.
//!
//! A torque-free rigid body spun about an axis that is *not* one of its
//! principal axes has an angular momentum `I·w` that is not parallel to `w`, so
//! the gyroscopic term `w × I·w` continuously reorients the angular-velocity
//! vector (precession/nutation). With the term integrated in the substep loop
//! the world-space angular velocity must therefore change over time; with
//! gyroscopic forces disabled there is no torque at all, so it must stay fixed.
//!
//! Crucially, a torque-free body conserves its *world-space angular momentum*
//! `L = R·I_local·Rᵀ·w`, both in magnitude and direction. That invariant only
//! holds if the solver rotates the angular velocity into the true principal
//! frame — i.e. accounts for `MassProperties::principal_inertia_local_frame` —
//! before applying the diagonal inertia. It is grossly violated (tested at ~50%
//! magnitude drift) if the solver naively assumes the principal axes coincide
//! with the body's local frame.
//!
//! A spin about the major or the minor principal axis is stable: a small wobble
//! stays small, since both `|L|` and the kinetic energy are conserved. An
//! explicit Euler step of `dL/dt = -w × L` breaks that even when rescaled to the
//! old `|L|`: it multiplies the wobble by `sqrt(1 + (Ω·dt)²)` every substep, `Ω`
//! being the wobble's frequency in the body frame, so a fast-spinning disc used
//! to tumble (https://github.com/dimforge/rapier/issues/1098). A spin about the
//! intermediate axis must still flip over (the Dzhanibekov effect), so the fix
//! cannot just damp the motion.

use rapier3d::prelude::*;

/// A torque-free world with one box (half-extents 1×2×3 → three distinct
/// principal inertias) spun about a non-principal axis.
fn spinning_box(gyroscopic: bool) -> (PhysicsWorld, RigidBodyHandle) {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO; // torque-free: isolate the gyroscopic term.

    let handle = world.insert_body(
        RigidBodyBuilder::dynamic()
            .angvel(Vector::new(6.0, 6.0, 0.0)) // spans two different-inertia axes
            .gyroscopic_forces_enabled(gyroscopic)
            .can_sleep(false),
    );
    world.insert_collider(
        ColliderBuilder::cuboid(1.0, 2.0, 3.0).density(1.0),
        Some(handle),
    );
    (world, handle)
}

/// Cosine of the angle between the current and initial angular-velocity vectors.
fn cos_with_initial(w: Vector, w0: Vector) -> f32 {
    w.dot(w0) / (w.length() * w0.length())
}

/// World-space angular momentum `L = R · I_local · Rᵀ · w`.
fn angular_momentum(world: &PhysicsWorld, handle: RigidBodyHandle) -> Vector {
    let body = &world.bodies[handle];
    let rot = *body.rotation();
    let inertia_local = body
        .mass_properties()
        .local_mprops
        .reconstruct_inertia_matrix();
    let w = body.angvel();
    rot * (inertia_local * (rot.inverse() * w))
}

#[test]
fn angular_velocity_precesses_with_gyroscopic() {
    let (mut world, handle) = spinning_box(true);
    let w0 = world.bodies[handle].angvel();

    let mut min_cos = f32::INFINITY;
    for _ in 0..300 {
        world.step();
        min_cos = min_cos.min(cos_with_initial(world.bodies[handle].angvel(), w0));
    }

    // The gyroscopic torque must swing the angular-velocity direction well away
    // from its start (a ~26°+ deflection, cos < 0.9).
    assert!(
        min_cos < 0.9,
        "expected the angular-velocity direction to precess (min cos = {min_cos})"
    );
}

#[test]
fn angular_velocity_fixed_without_gyroscopic() {
    let (mut world, handle) = spinning_box(false);
    let w0 = world.bodies[handle].angvel();

    let mut min_cos = f32::INFINITY;
    let mut max_speed_err = 0.0f32;
    for _ in 0..300 {
        world.step();
        let w = world.bodies[handle].angvel();
        min_cos = min_cos.min(cos_with_initial(w, w0));
        max_speed_err = max_speed_err.max((w.length() - w0.length()).abs());
    }

    // No torque: the world-space angular velocity is rigorously constant.
    assert!(
        min_cos > 0.9999,
        "expected a fixed angular-velocity direction without gyroscopic forces (min cos = {min_cos})"
    );
    assert!(
        max_speed_err < 1.0e-3,
        "expected a fixed angular-velocity magnitude without gyroscopic forces (err = {max_speed_err})"
    );
}

#[test]
fn angular_momentum_conserved_with_tilted_principal_frame() {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;

    // Attach the box with a tilted local rotation so its principal axes do NOT
    // line up with the body's local frame (a non-identity
    // `principal_inertia_local_frame`) — exactly the configuration the "trees"
    // benchmark bodies have.
    let handle = world.insert_body(
        RigidBodyBuilder::dynamic()
            .angvel(Vector::new(3.0, 7.0, 2.0))
            .gyroscopic_forces_enabled(true)
            .can_sleep(false),
    );
    let tilt = Rotation::from_axis_angle(Vector::new(1.0, 1.0, 1.0).normalize(), 0.7);
    world.insert_collider(
        ColliderBuilder::cuboid(1.0, 2.0, 3.0)
            .density(1.0)
            .rotation(tilt.to_scaled_axis()),
        Some(handle),
    );

    // Sanity: the principal frame really is tilted (otherwise the test is moot).
    let frame = world.bodies[handle]
        .mass_properties()
        .local_mprops
        .principal_inertia_local_frame;
    let frame_angle = frame.to_axis_angle().1;
    assert!(
        frame_angle > 0.1,
        "test setup expects a tilted principal frame (angle = {frame_angle})"
    );

    let l0 = angular_momentum(&world, handle);
    let n0 = l0.length();

    let mut max_mag_err = 0.0f32;
    let mut min_cos = f32::INFINITY;
    for _ in 0..600 {
        world.step();
        let l = angular_momentum(&world, handle);
        max_mag_err = max_mag_err.max((l.length() - n0).abs() / n0);
        min_cos = min_cos.min(l.dot(l0) / (l.length() * n0));
    }

    // A torque-free body conserves world angular momentum. Only correct handling
    // of the tilted principal frame achieves this; the naive body-frame
    // assumption drifts by tens of percent.
    assert!(
        max_mag_err < 0.02,
        "world angular-momentum magnitude drifted (max relative error = {max_mag_err})"
    );
    assert!(
        min_cos > 0.999,
        "world angular-momentum direction drifted (min cos = {min_cos})"
    );
}

/// A torque-free body spun at `spin` rad/s about `axis`, 1 mrad off it towards the
/// next axis round, stepped at `dt` with the default substeps.
fn spinning_about(
    collider: ColliderBuilder,
    axis: Vector,
    spin: f32,
    dt: f32,
) -> (PhysicsWorld, RigidBodyHandle) {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    world.integration_parameters.dt = dt;
    let wobble = Vector::new(axis.z, axis.x, axis.y) * 1.0e-3;
    let handle = world.insert_body(
        RigidBodyBuilder::dynamic()
            .angvel((axis + wobble) * spin)
            .gyroscopic_forces_enabled(true)
            .allow_fast_rotation(true)
            .can_sleep(false),
    );
    world.insert_collider(collider, Some(handle));
    (world, handle)
}

/// Kinetic energy `½ w·I·w`, in the principal frame.
fn kinetic_energy(world: &PhysicsWorld, handle: RigidBodyHandle) -> f32 {
    let body = &world.bodies[handle];
    let mprops = &body.mass_properties().local_mprops;
    let axes = *body.rotation() * mprops.principal_inertia_local_frame;
    let w = axes.inverse() * body.angvel();
    0.5 * w.dot(mprops.principal_inertia() * w)
}

/// Steps for `seconds` and returns the lowest cosine between `axis` carried by the
/// body and its start, and the worst relative change of the kinetic energy.
fn spin_axis_and_energy(
    world: &mut PhysicsWorld,
    handle: RigidBodyHandle,
    axis: Vector,
    seconds: f32,
) -> (f32, f32) {
    let e0 = kinetic_energy(world, handle);
    let mut min_cos = f32::INFINITY;
    let mut max_energy_err = 0.0f32;
    let steps = (seconds / world.integration_parameters.dt) as usize;
    for _ in 0..steps {
        world.step();
        let body_axis = *world.bodies[handle].rotation() * axis;
        min_cos = min_cos.min(body_axis.dot(axis));
        let e = kinetic_energy(world, handle);
        max_energy_err = max_energy_err.max((e - e0).abs() / e0);
    }
    (min_cos, max_energy_err)
}

#[test]
fn major_axis_spin_stays_upright() {
    // A flat disc: y is its major principal axis (C/A ≈ 1.87).
    for (spin, dt) in [
        (450.0, 1.0 / 240.0),
        (450.0, 1.0 / 60.0),
        (20.0, 1.0 / 60.0),
    ] {
        let disc = ColliderBuilder::cylinder(0.005, 0.0215);
        let (mut world, handle) = spinning_about(disc, Vector::Y, spin, dt);
        let (min_cos, energy_err) = spin_axis_and_energy(&mut world, handle, Vector::Y, 10.0);

        // A 1 mrad wobble keeps the axis within about 1 mrad of where it started.
        assert!(
            min_cos > 0.999,
            "a disc spun at {spin} rad/s with dt {dt} tumbled (min cos = {min_cos})"
        );
        assert!(
            energy_err < 1.0e-2,
            "a disc spun at {spin} rad/s with dt {dt} changed its kinetic energy (relative error = {energy_err})"
        );
    }
}

#[test]
fn minor_axis_spin_stays_put() {
    // Half-extents 0.1×0.02×0.05: x is the minor principal axis.
    let cuboid = ColliderBuilder::cuboid(0.1, 0.02, 0.05);
    let (mut world, handle) = spinning_about(cuboid, Vector::X, 50.0, 1.0 / 60.0);
    let (min_cos, energy_err) = spin_axis_and_energy(&mut world, handle, Vector::X, 10.0);

    assert!(
        min_cos > 0.999,
        "a box spun about its minor axis tumbled (min cos = {min_cos})"
    );
    assert!(
        energy_err < 1.0e-2,
        "a box spun about its minor axis changed its kinetic energy (relative error = {energy_err})"
    );
}

#[test]
fn intermediate_axis_spin_flips() {
    // Half-extents 0.1×0.02×0.05: z is the intermediate principal axis.
    let cuboid = ColliderBuilder::cuboid(0.1, 0.02, 0.05);
    let (mut world, handle) = spinning_about(cuboid, Vector::Z, 50.0, 1.0 / 60.0);
    let (min_cos, energy_err) = spin_axis_and_energy(&mut world, handle, Vector::Z, 2.0);

    // The Dzhanibekov effect: the body turns over while keeping its energy.
    assert!(
        min_cos < -0.9,
        "a box spun about its intermediate axis did not flip (min cos = {min_cos})"
    );
    assert!(
        energy_err < 1.0e-2,
        "a box spun about its intermediate axis changed its kinetic energy (relative error = {energy_err})"
    );
}

/// Steps for `seconds` and returns the final `|w|` over the initial one.
fn speed_ratio_after(world: &mut PhysicsWorld, handle: RigidBodyHandle, seconds: f32) -> f32 {
    let w0 = world.bodies[handle].angvel().length();
    let steps = (seconds / world.integration_parameters.dt) as usize;
    for _ in 0..steps {
        world.step();
    }
    world.bodies[handle].angvel().length() / w0
}

#[test]
fn free_spin_keeps_its_speed() {
    // A ball: `w × I·w = 0`, so the gyroscopic step must leave `w` as it is. Rebuilding `w`
    // from the new momentum through the body's f32 rotation every substep made it drift
    // (https://github.com/dimforge/rapier/issues/1100).
    let w = Vector::new(3.0, 40.0, 7.0);
    let ball = ColliderBuilder::ball(0.5);
    let (mut world, handle) = spinning_about(ball, w.normalize(), w.length(), 1.0 / 240.0);
    world.integration_parameters.num_solver_iterations = 16;
    let ratio = speed_ratio_after(&mut world, handle, 30.0);
    assert!(
        (ratio - 1.0).abs() < 1.0e-4,
        "a free ball's angular speed drifted (ratio = {ratio})"
    );

    // A disc spinning about its major axis: the new momentum is close to the old one, where
    // the rescale to the old `|L|` must not round `|L|` in one direction every substep.
    let disc = ColliderBuilder::cylinder(0.005, 0.0215);
    let (mut world, handle) = spinning_about(disc, Vector::Y, 100.0, 1.0 / 480.0);
    let ratio = speed_ratio_after(&mut world, handle, 30.0);
    assert!(
        (ratio - 1.0).abs() < 1.0e-4,
        "a free disc's angular speed drifted (ratio = {ratio})"
    );
}
