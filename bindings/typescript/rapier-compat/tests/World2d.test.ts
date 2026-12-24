import {
    ActiveEvents,
    EventQueue,
    init,
    SoftBodyDesc,
    Vector2,
    World,
} from "../builds/2d-deterministic/pkg";

describe("2d/World", () => {
    let world: World;

    beforeAll(init);

    afterAll(async () => {
        await Promise.resolve();
    });

    beforeEach(() => {
        world = new World(new Vector2(0, 9.8));
    });

    afterEach(() => {
        world.free();
    });

    test("constructor", () => {
        expect(world.colliders.len()).toBe(0);
    });

    test("soft contact impulses account for the pair's force event", () => {
        const block = (x: number) =>
            world.createSoftBody(
                SoftBodyDesc.grid(
                    new Vector2(x, 0),
                    new Vector2(0.5, 0.5),
                    5,
                    5,
                ),
            );
        const moving = block(-0.6);
        const a = moving.meshCollider(0)!;
        const b = block(0.6).meshCollider(0)!;
        expect(world.softContactImpulses(a, b)).toEqual([]);
        for (let i = 0; i < moving.numParticles(); ++i) {
            moving.setParticleVelocity(i, new Vector2(2, 0.5));
        }
        a.setActiveEvents(ActiveEvents.CONTACT_FORCE_EVENTS);
        const events = new EventQueue(true);
        let force = 0;
        try {
            for (let i = 0; i < 20 && !force; ++i) {
                world.step(events);
                events.drainContactForceEvents((event) => {
                    force = event.totalForceMagnitude();
                });
            }
        } finally {
            events.free();
        }

        expect(force).toBeGreaterThan(0);
        const contacts = world.softContactImpulses(a, b);
        const total = contacts.reduce((sum, c) => sum + c.impulse, 0);
        expect(total).toBeCloseTo(force * world.timestep);
        expect(contacts.some((c) => Math.abs(c.tangentImpulse.y) > 0)).toBe(
            true,
        );
        const reverse = world.softContactImpulses(b, a);
        expect(reverse).toHaveLength(contacts.length);
        contacts.forEach((c, i) => {
            expect(reverse[i].impulse).toBe(c.impulse);
            expect(reverse[i].normal.x).toBeCloseTo(-c.normal.x);
            expect(reverse[i].normal.y).toBeCloseTo(-c.normal.y);
        });
    });
});
