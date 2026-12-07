import { describe, expect, test } from 'vitest';
import type { AgentParams } from '../../wasm/navcat-wasm';
import { soloOptions, testMeshes } from '../fixtures/meshes';
import { loadNavcatWasm, wasmAvailable } from '../helpers';

describe.skipIf(!wasmAvailable)('Crowd.requestMoveFlowField', () => {
    test('agents sharing a target follow one baked flow field to it', async () => {
        const nc = await loadNavcatWasm();
        const mesh = testMeshes.flatPlaneWithBoxes();
        const navMesh = nc.generateSoloNavMesh(mesh.positions, mesh.indices, soloOptions)!;
        expect(navMesh).not.toBeNull();
        const target = navMesh.findNearestPoly([9, 0, 9], [1, 1, 1])!;
        // the top of the 2.5 m box is too high to climb onto
        const island = navMesh.findNearestPoly([4, 2.5, -5], [1, 1, 1])!;
        expect(island.point[1]).toBeGreaterThan(2);

        const params: AgentParams = {
            radius: 0.4,
            height: 1.6,
            maxAcceleration: 8,
            maxSpeed: 3,
            collisionQueryRange: 2,
            separationWeight: 2,
            updateFlags:
                nc.CrowdUpdateFlags.ANTICIPATE_TURNS |
                nc.CrowdUpdateFlags.OBSTACLE_AVOIDANCE |
                nc.CrowdUpdateFlags.SEPARATION |
                nc.CrowdUpdateFlags.OPTIMIZE_VIS |
                nc.CrowdUpdateFlags.OPTIMIZE_TOPO,
        };
        const crowd = nc.createCrowd(0.4);
        const ids: number[] = [];
        for (let i = 0; i < 8; i++) {
            const id = crowd.addAgent(navMesh, [-10 + (i % 4) * 1.2, 0, -10 + Math.floor(i / 4) * 1.2], params);
            expect(crowd.requestMoveFlowField(id, target.ref, target.point)).toBe(true);
            ids.push(id);
        }
        const stranded = crowd.addAgent(navMesh, island.point, params);
        crowd.requestMoveFlowField(stranded, target.ref, target.point);

        // one field for all of them, baked by the next update
        expect(crowd.flowFieldCount).toBe(1);
        expect(crowd.getAgentFlowField(ids[0])).toMatchObject({ revision: 0, targetRef: target.ref });
        expect(crowd.getAgentFlowField(ids[0])!.polyRefs).toHaveLength(0);
        crowd.update(navMesh, 1 / 30);

        const field = crowd.getAgentFlowField(ids[0])!;
        expect(field.revision).toBe(1);
        expect(field.bakeMs).toBeGreaterThanOrEqual(0);
        expect(field.polyRefs[0]).toBe(target.ref);
        expect(field.costs[0]).toBe(0);
        expect(field.nextRefs[0]).toBe(-1);
        for (let k = 0; k < 3; k++) expect(field.exits[k]).toBeCloseTo(target.point[k], 9);
        const indexOf = new Map(Array.from(field.polyRefs, (ref, i) => [ref, i]));
        for (let i = 1; i < field.polyRefs.length; i++) {
            expect(field.costs[i - 1]).toBeLessThanOrEqual(field.costs[i]);
            const next = indexOf.get(field.nextRefs[i]);
            expect(next).toBeDefined();
            expect(field.costs[next!]).toBeLessThanOrEqual(field.costs[i]);
        }
        expect(indexOf.has(island.ref)).toBe(false);
        expect(crowd.getAgent(stranded)!.targetState).toBe(nc.AgentTargetState.FAILED);

        // each corridor is the field's route from the agent's polygon, found without a path search
        for (const id of ids) {
            expect(crowd.getAgent(id)!.targetState).toBe(nc.AgentTargetState.VALID);
            const path = crowd.getAgentPath(id);
            expect(path.at(-1)).toBe(target.ref);
            for (let k = 0; k + 1 < path.length; k++) expect(path[k + 1]).toBe(field.nextRefs[indexOf.get(path[k])!]);
        }

        const distanceToTarget = (id: number) => {
            const p = crowd.getAgent(id)!.position;
            return Math.hypot(p[0] - target.point[0], p[2] - target.point[2]);
        };
        for (let frame = 0; frame < 900 && ids.some((id) => distanceToTarget(id) > 3); frame++) crowd.update(navMesh, 1 / 30);
        for (const id of ids) expect(distanceToTarget(id)).toBeLessThanOrEqual(3);
        // the nav mesh did not change, so the field was baked once
        expect(crowd.getAgentFlowField(ids[0])!.revision).toBe(1);

        // any other move request releases the field
        crowd.requestMoveTarget(ids[0], target.ref, target.point);
        expect(crowd.getAgentFlowField(ids[0])).toBeNull();
        expect(crowd.flowFieldCount).toBe(1);
        for (const id of ids) crowd.resetMoveTarget(id);
        crowd.removeAgent(stranded);
        expect(crowd.flowFieldCount).toBe(0);

        crowd.destroy();
        navMesh.destroy();
    });

    test('CrowdUpdateFlags.LIQUID packs a flow-field team without letting it overlap, and it still arrives', async () => {
        const nc = await loadNavcatWasm();
        expect(nc.CrowdUpdateFlags.LIQUID).toBe(32);
        const mesh = testMeshes.flatPlaneWithBoxes();
        const navMesh = nc.generateSoloNavMesh(mesh.positions, mesh.indices, soloOptions)!;
        const target = navMesh.findNearestPoly([9, 0, 9], [1, 1, 1])!;
        const f = nc.CrowdUpdateFlags;
        const params: AgentParams = {
            radius: 0.4,
            height: 1.6,
            maxAcceleration: 8,
            maxSpeed: 3,
            collisionQueryRange: 2,
            separationWeight: 2,
            updateFlags: f.ANTICIPATE_TURNS | f.OBSTACLE_AVOIDANCE | f.SEPARATION | f.LIQUID,
            obstacleAvoidanceUpdateInterval: 6,
        };
        const crowd = nc.createCrowd(0.4, { maxCollisionIterations: 24 });
        const ids: number[] = [];
        for (let i = 0; i < 20; i++) {
            const id = crowd.addAgent(navMesh, [-10 + (i % 5) * 0.9, 0, -10 + Math.floor(i / 5) * 0.9], params);
            crowd.requestMoveFlowField(id, target.ref, target.point);
            ids.push(id);
        }
        const positions = new Float64Array(ids.length * 3);
        let closest = Infinity;
        const distanceToTarget = (i: number) => Math.hypot(positions[i * 3] - target.point[0], positions[i * 3 + 2] - target.point[2]);
        for (let frame = 0; frame < 900; frame++) {
            crowd.update(navMesh, 1 / 30);
            crowd.copyPositions(positions);
            for (let a = 0; a < ids.length; a++) {
                for (let b = a + 1; b < ids.length; b++) {
                    closest = Math.min(closest, Math.hypot(positions[a * 3] - positions[b * 3], positions[a * 3 + 2] - positions[b * 3 + 2]));
                }
            }
            if (ids.every((_, i) => distanceToTarget(i) < 3)) break;
        }
        expect(ids.every((_, i) => distanceToTarget(i) < 3)).toBe(true);
        // two radii apart is touching; collisions keep the packed agents from sinking into each other
        expect(closest).toBeGreaterThan(0.6);

        crowd.destroy();
        navMesh.destroy();
    });

    test('CrowdUpdateFlags.ABREAST levels a ragged front and the team still arrives', async () => {
        const nc = await loadNavcatWasm();
        expect(nc.CrowdUpdateFlags.ABREAST).toBe(64);
        // an open 40 x 12 m floor
        const navMesh = nc.generateSoloNavMesh([-20, 0, -6, 20, 0, -6, 20, 0, 6, -20, 0, 6], [0, 2, 1, 0, 3, 2], soloOptions)!;
        const target = navMesh.findNearestPoly([16, 0, 0], [1, 1, 1])!;
        const f = nc.CrowdUpdateFlags;
        /** the spread along x of the leaders of 4 lanes across z after `seconds`, and whether all arrived after 30 s */
        const walk = (flags: number, seconds: number) => {
            const crowd = nc.createCrowd(0.4);
            const ids: number[] = [];
            // 4 abreast, 3 deep, the front ragged by up to 1.5 m
            for (let i = 0; i < 12; i++) {
                const ragged = [0, 1.5, 0.4, 1.1][i % 4];
                const id = crowd.addAgent(navMesh, [-14 - Math.floor(i / 4) * 0.9 + ragged, 0, -1.35 + (i % 4) * 0.9], {
                    radius: 0.4,
                    height: 1.6,
                    maxAcceleration: 10,
                    maxSpeed: 3.5,
                    collisionQueryRange: 3,
                    separationWeight: 2,
                    updateFlags: flags,
                });
                crowd.requestMoveFlowField(id, target.ref, target.point);
                ids.push(id);
            }
            let spread = 0;
            let arrived = false;
            for (let frame = 1; frame <= 30 * 30 && !arrived; frame++) {
                crowd.update(navMesh, 1 / 30);
                if (frame === Math.round(seconds * 30)) {
                    const leaders = [-Infinity, -Infinity, -Infinity, -Infinity];
                    ids.forEach((id, i) => (leaders[i % 4] = Math.max(leaders[i % 4], crowd.getAgent(id)!.position[0])));
                    spread = Math.max(...leaders) - Math.min(...leaders);
                }
                arrived = ids.every((id) => Math.hypot(crowd.getAgent(id)!.position[0] - target.point[0], crowd.getAgent(id)!.position[2] - target.point[2]) < 4);
            }
            crowd.destroy();
            return { spread, arrived };
        };
        const flags = f.ANTICIPATE_TURNS | f.OBSTACLE_AVOIDANCE | f.SEPARATION | f.LIQUID;
        const plain = walk(flags, 3);
        const abreast = walk(flags | f.ABREAST, 3);
        expect(plain.spread).toBeGreaterThan(1);
        expect(abreast.spread).toBeLessThan(plain.spread * 0.6);
        expect(abreast.arrived).toBe(true);
        navMesh.destroy();
    });
});
