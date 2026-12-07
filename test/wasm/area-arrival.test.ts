import { describe, expect, test } from 'vitest';
import type { AgentParams, TargetArea } from '../../wasm/navcat-wasm';
import { soloOptions, testMeshes } from '../fixtures/meshes';
import { loadNavcatWasm, wasmAvailable } from '../helpers';

describe.skipIf(!wasmAvailable)('Crowd.requestMoveArea', () => {
    test('a team fills a rotated rectangle slot by slot, along a flow field or its own paths', async () => {
        const nc = await loadNavcatWasm();
        const mesh = testMeshes.flatPlaneWithBoxes();
        const navMesh = nc.generateSoloNavMesh(mesh.positions, mesh.indices, soloOptions)!;
        expect(navMesh).not.toBeNull();
        const f = nc.CrowdUpdateFlags;
        const params: AgentParams = {
            radius: 0.4,
            height: 1.6,
            maxAcceleration: 10,
            maxSpeed: 3.5,
            collisionQueryRange: 3,
            separationWeight: 2,
            updateFlags: f.ANTICIPATE_TURNS | f.OBSTACLE_AVOIDANCE | f.SEPARATION | f.LIQUID,
        };
        const area: TargetArea = { center: [8, 0, -8.5], halfWidth: 2.5, halfDepth: 2, angle: Math.PI / 8 };
        const inside = (p: ArrayLike<number>, margin: number) => {
            const x = p[0] - area.center[0];
            const z = p[2] - area.center[2];
            const cos = Math.cos(area.angle!);
            const sin = Math.sin(area.angle!);
            return Math.abs(x * cos - z * sin) <= area.halfWidth + margin && Math.abs(x * sin + z * cos) <= area.halfDepth + margin;
        };

        for (const flowField of [true, false]) {
            const crowd = nc.createCrowd(0.4);
            const ids: number[] = [];
            for (let i = 0; i < 16; i++) {
                const id = crowd.addAgent(navMesh, [-9 + (i % 4) * 0.9, 0, -10 + Math.floor(i / 4) * 0.9], params);
                expect(crowd.requestMoveArea(id, area, { flowField })).toBe(true);
                ids.push(id);
            }
            const requested = crowd.getAgentArea(ids[0])!;
            expect(requested).toMatchObject({ halfWidth: 2.5, halfDepth: 2, angle: Math.PI / 8, phase: nc.AreaPhase.REQUESTED, slot: -1 });
            expect(requested.center).toEqual([8, 0, -8.5]);
            expect(requested.slots).toHaveLength(0);

            for (let frame = 0; frame < 30 * 30; frame++) crowd.update(navMesh, 1 / 30);
            const filled = crowd.getAgentArea(ids[0])!;
            expect(filled.slots.length / 3).toBeGreaterThanOrEqual(16);
            for (const id of ids) {
                const snapshot = crowd.getAgentArea(id)!;
                expect(snapshot.phase).toBe(nc.AreaPhase.SLOT);
                expect(filled.owners[snapshot.slot]).toBe(id);
                expect(inside(crowd.getAgent(id)!.position, 0.4)).toBe(true);
            }

            // any other move request releases the slot
            const slot = crowd.getAgentArea(ids[0])!.slot;
            crowd.resetMoveTarget(ids[0]);
            expect(crowd.getAgentArea(ids[0])).toBeNull();
            expect(crowd.getAgentArea(ids[1])!.owners[slot]).toBe(-1);

            crowd.destroy();
        }
        navMesh.destroy();
    });
});
