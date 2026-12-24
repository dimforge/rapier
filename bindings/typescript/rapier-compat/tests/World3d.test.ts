import {
    init,
    SoftBodyDesc,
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

    test("soft contact snapshots work without force events", () => {
        const block = (z: number) =>
            world.createSoftBody(
                SoftBodyDesc.cuboid(
                    new Vector3(0, 0, z),
                    new Vector3(0.5, 0.5, 0.5),
                    3,
                    3,
                    3,
                ),
            );
        const moving = block(-0.5);
        const a = moving.meshCollider(0)!;
        const b = block(0.5).meshCollider(0)!;
        for (let i = 0; i < moving.numParticles(); ++i) {
            moving.setParticleVelocity(i, new Vector3(0, 0, 2));
        }
        world.step();
        const hit = world.softContactImpulses(a, b).find((c) => c.impulse > 0)!;
        expect(hit.normal.z).toBeGreaterThan(0);
        expect(Number.isFinite(hit.tangentImpulse.z)).toBe(true);

        const impulse = hit.impulse;
        world.step();
        world.softContactImpulses(b, a);
        expect(hit.impulse).toBe(impulse);
        expect(hit.normal.z).toBeGreaterThan(0);
    });
});
