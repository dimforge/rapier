import {
    ColliderDesc,
    Cuboid,
    init,
    RigidBodyDesc,
    RotationOps,
    Vector3,
    World,
} from "../builds/3d-deterministic/pkg";

describe("3d/World", () => {
    let world: World;

    beforeAll(init);

    afterAll(async () => {
        await Promise.resolve();
    });

    beforeEach(() => {
        world = new World(new Vector3(0, 9.8, 0));
    });

    afterEach(() => {
        world.free();
    });

    test("constructor", () => {
        expect(world.colliders.len()).toBe(0);
    });

    test("nonlinear shape and collider casts detect 3D pure rotation", () => {
        const bar = world.createCollider(
            ColliderDesc.cuboid(0.5, 0.1, 0.1),
            world.createRigidBody(RigidBodyDesc.kinematicPositionBased()),
        );
        const target = world.createCollider(
            ColliderDesc.cuboid(0.5, 0.1, 0.1).setTranslation(0, 0.3, 0),
            world.createRigidBody(RigidBodyDesc.fixed()),
        );
        world.step();

        const zero = new Vector3(0, 0, 0);
        const angvel = new Vector3(0, 0, 10);
        const hit = bar.castColliderNonlinear(
            zero,
            zero,
            angvel,
            target,
            zero,
            zero,
            zero,
            0,
            1.0,
            true,
        )!;
        expect(hit).not.toBeNull();
        expect(hit.collider.handle).toBe(target.handle);
        expect(hit.time_of_impact).toBeGreaterThan(0);
        expect(hit.time_of_impact).toBeLessThan(0.1);

        const worldHit = world.castShapeNonlinear(
            zero,
            RotationOps.identity(),
            zero,
            zero,
            angvel,
            new Cuboid(0.5, 0.1, 0.1),
            0,
            1.0,
            true,
            undefined,
            undefined,
            bar,
        )!;
        expect(worldHit).not.toBeNull();
        expect(worldHit.collider.handle).toBe(target.handle);
        expect(worldHit.time_of_impact).toBeCloseTo(hit.time_of_impact, 5);
    });
});
