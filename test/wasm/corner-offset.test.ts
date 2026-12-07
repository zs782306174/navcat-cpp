import { describe, expect, test } from 'vitest';
import type { AgentParams } from '../../wasm/navcat-wasm';
import { soloOptions } from '../fixtures/meshes';
import { loadNavcatWasm, wasmAvailable } from '../helpers';

type V3 = [number, number, number];

/**
 * 20 x 20 floor with a wall from the edge at z = -10 to z = 4. Walking from x = -6 to x = 6
 * turns around the wall end, which is at z = 4.4 after erosion; the map edge is at z = 9.6.
 */
const createWallLevel = () => {
    const positions: number[] = [];
    const indices: number[] = [];
    /** quad a-b-c-d, a horizontal one given in +x, +z order faces up */
    const quad = (...corners: V3[]) => {
        const base = positions.length / 3;
        for (const corner of corners) positions.push(...corner);
        indices.push(base, base + 2, base + 1, base, base + 3, base + 2);
    };
    const box = (x0: number, z0: number, x1: number, z1: number, height: number) => {
        quad([x0, height, z0], [x1, height, z0], [x1, height, z1], [x0, height, z1]);
        const xs = [x0, x1, x1, x0];
        const zs = [z0, z0, z1, z1];
        for (let i = 0; i < 4; i++) {
            const j = (i + 1) % 4;
            quad([xs[i], 0, zs[i]], [xs[j], 0, zs[j]], [xs[j], height, zs[j]], [xs[i], height, zs[i]]);
        }
    };
    quad([-10, 0, -10], [10, 0, -10], [10, 0, 10], [-10, 0, 10]);
    box(-0.5, -10, 0.5, 4, 2);
    return { positions, indices };
};

describe.skipIf(!wasmAvailable)('AgentParams.cornerOffset', () => {
    test('pushes turn corners to the outside, centres them in a narrower gap, and the agent still arrives', async () => {
        const nc = await loadNavcatWasm();
        const mesh = createWallLevel();
        const navMesh = nc.generateSoloNavMesh(mesh.positions, mesh.indices, soloOptions)!;
        expect(navMesh).not.toBeNull();
        const start = navMesh.findNearestPoly([-6, 0, 0], [1, 1, 1])!;
        const target = navMesh.findNearestPoly([6, 0, 0], [1, 1, 1])!;

        const params: AgentParams = {
            radius: 0.4,
            height: 1.6,
            maxAcceleration: 8,
            maxSpeed: 3,
            collisionQueryRange: 2,
            separationWeight: 2,
            updateFlags: nc.CrowdUpdateFlags.ANTICIPATE_TURNS,
        };
        const crowd = nc.createCrowd(0.4);
        const id = crowd.addAgent(navMesh, start.point, params);
        crowd.requestMoveTarget(id, target.ref, target.point);
        for (let frame = 0; frame < 10 && crowd.getAgent(id)!.targetState !== nc.AgentTargetState.VALID; frame++) {
            crowd.update(navMesh, 1 / 30);
        }
        crowd.update(navMesh, 1 / 30);
        const firstCorner = () => crowd.getAgentCorners(id)[0].position;

        const plain = firstCorner();
        expect(plain[2]).toBeCloseTo(4.4, 0);

        // setAgentParams takes effect on the next update
        crowd.setAgentParams(id, { ...params, cornerOffset: 1.5 });
        crowd.update(navMesh, 1 / 30);
        const offset = firstCorner();
        expect(offset[2] - plain[2]).toBeGreaterThan(1.3);
        expect(offset[0]).toBeLessThan(plain[0]);

        // wider than the 5.2 m gap: the corner over the wall end sits on the gap's centreline (the wall end is
        // rounded into two corners, the first one is on the centreline of the slanted leg between them)
        crowd.setAgentParams(id, { ...params, cornerOffset: 10 });
        crowd.update(navMesh, 1 / 30);
        const overWall = crowd.getAgentCorners(id).find((corner) => Math.abs(corner.position[0]) < 0.5)!;
        expect(Math.abs(overWall.position[2] - 7)).toBeLessThan(0.3);

        crowd.setAgentParams(id, { ...params, cornerOffset: 1.5 });
        for (let frame = 0; frame < 900 && !crowd.getAgent(id)!.targetReached; frame++) crowd.update(navMesh, 1 / 30);
        expect(crowd.getAgent(id)!.targetReached).toBe(true);

        crowd.destroy();
        navMesh.destroy();
    });
});
