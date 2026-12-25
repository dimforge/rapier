import {
    ActiveEvents,
    ActiveHooks,
    ColliderDesc,
    Compound,
    Cuboid,
    EventQueue,
    init,
    RigidBodyDesc,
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

    test("nonlinear shape and collider casts detect pure rotation, compound hits, and initial overlap geometry", () => {
        const bar = world.createCollider(
            ColliderDesc.cuboid(0.024, 0.009),
            world.createRigidBody(RigidBodyDesc.kinematicPositionBased()),
        );
        const shelf = world.createCollider(
            ColliderDesc.cuboid(0.024, 0.009).setTranslation(0, 0.021),
            world.createRigidBody(RigidBodyDesc.fixed()),
        );
        world.step();

        const zero = new Vector2(0, 0);
        const spin = 40;
        const expectedAngle =
            Math.asin(12 / Math.hypot(24, 9)) - Math.atan2(9, 24);

        const linearMiss = bar.castCollider(zero, shelf, zero, 0, 0.01, true);
        expect(linearMiss).toBeNull();

        const hit = bar.castColliderNonlinear(
            zero,
            zero,
            spin,
            shelf,
            zero,
            zero,
            0,
            0,
            0.01,
            true,
        )!;
        expect(hit).not.toBeNull();
        expect(hit.collider.handle).toBe(shelf.handle);
        expect(hit.time_of_impact).toBeCloseTo(expectedAngle / spin, 4);
        expect(hit.witness1.x).toBeCloseTo(0.024, 3);
        expect(hit.witness1.y).toBeCloseTo(0.009, 3);

        const worldHit = world.castShapeNonlinear(
            zero,
            0,
            zero,
            zero,
            spin,
            new Cuboid(0.024, 0.009),
            0,
            0.01,
            true,
            undefined,
            undefined,
            bar,
        )!;
        expect(worldHit).not.toBeNull();
        expect(worldHit.collider.handle).toBe(shelf.handle);
        expect(worldHit.time_of_impact).toBeCloseTo(expectedAngle / spin, 4);
        expect(worldHit.normal1.y).toBeCloseTo(-1, 3);

        const compound = new Compound(
            [new Cuboid(0.004, 0.009)],
            [new Vector2(0.02, 0)],
            [0],
        );
        const compoundHit = compound.castShapeNonlinear(
            zero,
            0,
            zero,
            zero,
            spin,
            new Cuboid(0.024, 0.009),
            new Vector2(0, 0.021),
            0,
            zero,
            zero,
            0,
            0,
            0.01,
            true,
        )!;
        expect(compoundHit).not.toBeNull();
        expect(compoundHit.time_of_impact).toBeCloseTo(expectedAngle / spin, 4);

        // Initial overlap at translated/rotated pose populates local vs world contact geometry.
        const overlapWorld = world.castShapeNonlinear(
            new Vector2(0, 0.015),
            0,
            zero,
            zero,
            0,
            new Cuboid(0.01, 0.01),
            0,
            0.01,
            true,
            undefined,
            undefined,
            bar,
        )!;
        expect(overlapWorld.time_of_impact).toBe(0);
        expect(overlapWorld.normal1.y).toBeCloseTo(-1, 3);
        expect(overlapWorld.normal2.y).toBeCloseTo(1, 3);

        // Dyadic time_of_impact (maxToi / 4) still reports impact-time corner witnesses and normals.
        const dyadicY =
            0.009 +
            Math.hypot(0.024, 0.009) *
                Math.sin(Math.atan2(9, 24) + spin * 0.0025);
        const dyadicShelf = world.createCollider(
            ColliderDesc.cuboid(0.024, 0.009).setTranslation(0, dyadicY),
            world.createRigidBody(RigidBodyDesc.fixed()),
        );
        world.propagateModifiedBodyPositionsToColliders();
        const dyadicHit = bar.castColliderNonlinear(
            zero,
            zero,
            spin,
            dyadicShelf,
            zero,
            zero,
            0,
            0,
            0.01,
            true,
        )!;
        expect(dyadicHit.time_of_impact).toBeCloseTo(0.0025, 4);
        expect(dyadicHit.witness1.x).toBeCloseTo(0.024, 3);
        expect(dyadicHit.witness1.y).toBeCloseTo(0.009, 3);

        // With stop_at_penetration = false, a compound receding from one child hits the second child with that child's witness.
        const twoSpan = new Compound(
            [new Cuboid(0.005, 0.005), new Cuboid(0.005, 0.005)],
            [new Vector2(0, 0), new Vector2(0.03, 0)],
            [0, 0],
        );
        const secondSpanHit = twoSpan.castShapeNonlinear(
            zero,
            0,
            zero,
            zero,
            0,
            new Cuboid(0.005, 0.005),
            new Vector2(0.008, 0),
            0,
            zero,
            new Vector2(1, 0),
            0,
            0,
            0.05,
            false,
        )!;
        expect(secondSpanHit.time_of_impact).toBeCloseTo(0.012, 4);
        expect(secondSpanHit.witness1.x).toBeCloseTo(0.025, 3);
    });

    test("step with EventQueue and omitted PhysicsHooks solves contacts on FILTER_CONTACT_PAIRS colliders", () => {
        const floor = world.createCollider(
            ColliderDesc.cuboid(1, 0.1)
                .setTranslation(0, 0.2)
                .setActiveHooks(ActiveHooks.FILTER_CONTACT_PAIRS)
                .setActiveEvents(ActiveEvents.CONTACT_FORCE_EVENTS),
            world.createRigidBody(RigidBodyDesc.fixed()),
        );
        const dropBody = world.createRigidBody(
            RigidBodyDesc.dynamic().setLinvel(0, 5),
        );
        world.createCollider(
            ColliderDesc.cuboid(0.1, 0.1)
                .setActiveHooks(ActiveHooks.FILTER_CONTACT_PAIRS)
                .setActiveEvents(ActiveEvents.CONTACT_FORCE_EVENTS),
            dropBody,
        );
        expect(floor).toBeDefined();

        const events = new EventQueue(true);
        let forceEvents = 0;
        try {
            for (let i = 0; i < 10; i++) {
                world.step(events);
                events.drainContactForceEvents(() => {
                    forceEvents++;
                });
            }
        } finally {
            events.free();
        }
        expect(forceEvents).toBeGreaterThan(0);
    });
});
