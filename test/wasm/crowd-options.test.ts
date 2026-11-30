import { describe, expect, test } from 'vitest';
import { soloOptions, testMeshes } from '../fixtures/meshes';
import { loadNavcatWasm, wasmAvailable } from '../helpers';

describe.skipIf(!wasmAvailable)('crowd neighbour and collision options', () => {
    test('maxCollisionIterations round-trips; getAgentNeighbors keeps the nearest maxObstacleAvoidanceNeighbors', async () => {
        const nc = await loadNavcatWasm();
        const mesh = testMeshes.flatPlaneWithBoxes();
        const navMesh = nc.generateSoloNavMesh(mesh.positions, mesh.indices, soloOptions)!;
        expect(navMesh).not.toBeNull();

        const defaults = nc.createCrowd(0.4);
        expect(defaults.maxCollisionIterations).toBe(8);
        expect(defaults.maxObstacleAvoidanceNeighbors).toBe(6);
        defaults.destroy();

        const crowd = nc.createCrowd(0.4, { maxCollisionIterations: 3, maxObstacleAvoidanceNeighbors: 4 });
        expect(crowd.maxCollisionIterations).toBe(3);
        expect(crowd.maxObstacleAvoidanceNeighbors).toBe(4);
        crowd.maxCollisionIterations = 24;
        expect(crowd.maxCollisionIterations).toBe(24);

        // a 4 x 3 block of agents 0.9 m apart in an open corner of the floor
        const ids: number[] = [];
        for (let i = 0; i < 12; i++) {
            ids.push(
                crowd.addAgent(navMesh, [-11 + (i % 4) * 0.9, 0, 8 + Math.floor(i / 4) * 0.9], {
                    radius: 0.4,
                    height: 1.6,
                    maxAcceleration: 8,
                    maxSpeed: 3,
                    collisionQueryRange: 2,
                    separationWeight: 2,
                    updateFlags: nc.CrowdUpdateFlags.SEPARATION | nc.CrowdUpdateFlags.OBSTACLE_AVOIDANCE,
                }),
            );
        }
        crowd.update(navMesh, 1 / 30);

        for (const id of ids) {
            const neighbours = crowd.getAgentNeighbors(id);
            expect(neighbours).toHaveLength(4);
            expect(neighbours.map((n) => n.agentId)).not.toContain(id);
            for (let i = 1; i < neighbours.length; i++) expect(neighbours[i - 1].dist).toBeLessThanOrEqual(neighbours[i].dist);
        }

        crowd.destroy();
        navMesh.destroy();
    });
});
