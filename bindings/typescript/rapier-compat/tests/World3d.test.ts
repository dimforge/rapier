import {
    ColliderDesc,
    init,
    RigidBodyDesc,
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

    test("setAllowFastRotation lifts the angular speed cap", () => {
        const spinAfterOneStep = (allow: boolean) => {
            const body = world.createRigidBody(
                RigidBodyDesc.dynamic().setAngvel(new Vector3(0, 300, 0)),
            );
            world.createCollider(ColliderDesc.ball(0.5), body);
            expect(body.isFastRotationAllowed()).toBe(false);
            body.setAllowFastRotation(allow);
            expect(body.isFastRotationAllowed()).toBe(allow);
            world.step();
            const spin = body.angvel().y;
            world.removeRigidBody(body);
            return spin;
        };

        expect(spinAfterOneStep(false)).toBeLessThan(100);
        expect(spinAfterOneStep(true)).toBeCloseTo(300, 1);
    });
});
