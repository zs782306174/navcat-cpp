import fs from 'node:fs';
import path from 'node:path';
import vm from 'node:vm';
import { describe, expect, test } from 'vitest';
import type { NavcatWasm } from '../../wasm/navcat-wasm';
import { soloOptions, testMeshes } from '../fixtures/meshes';
import { wasmAvailable } from '../helpers';

const bundlePath = path.resolve(import.meta.dirname, '../../dist-wasm/navcat-wasm.js');
const wasmPath = path.resolve(import.meta.dirname, '../../dist-wasm/navcat-wasm.wasm');

describe.skipIf(!wasmAvailable)('wasm bundle as a classic script', () => {
    test('defines createNavcatWasm on the global scope and loads the .wasm next to the script', async () => {
        // a browser-like global: no require / module / process, so the bundle takes its web code path
        // and fetches the .wasm like a page served from http://localhost/
        const requested: string[] = [];
        const fetch = async (url: string) => {
            requested.push(String(url));
            if (String(url) !== 'http://localhost/navcat-wasm.wasm') return new Response(null, { status: 404 });
            return new Response(fs.readFileSync(wasmPath), { headers: { 'Content-Type': 'application/wasm' } });
        };
        const context = vm.createContext({
            console,
            WebAssembly,
            URL,
            Response,
            fetch,
            TextDecoder,
            performance,
            setTimeout,
            clearTimeout,
            location: { href: 'http://localhost/index.html' },
            document: { currentScript: { src: 'http://localhost/navcat-wasm.js' } },
        });
        context.window = context;
        context.self = context;
        vm.runInContext(fs.readFileSync(bundlePath, 'utf8'), context, { filename: 'navcat-wasm.js' });

        expect(typeof context.createNavcatWasm).toBe('function');
        const nc = (await context.createNavcatWasm()) as NavcatWasm;
        expect(requested).toEqual(['http://localhost/navcat-wasm.wasm']);

        const mesh = testMeshes.flatPlaneWithBoxes();
        const navMesh = nc.generateSoloNavMesh(mesh.positions, mesh.indices, soloOptions)!;
        expect(navMesh).not.toBeNull();
        const start = navMesh.findNearestPoly([-10, 0, -10], [1, 1, 1])!;
        const target = navMesh.findNearestPoly([10, 0, 10], [1, 1, 1])!;

        const crowd = nc.createCrowd(0.4);
        const id = crowd.addAgent(navMesh, start.point, {
            radius: 0.4,
            height: 1.6,
            maxAcceleration: 8,
            maxSpeed: 3,
            collisionQueryRange: 2,
            separationWeight: 2,
            updateFlags: nc.CrowdUpdateFlags.ANTICIPATE_TURNS | nc.CrowdUpdateFlags.OBSTACLE_AVOIDANCE,
        });
        crowd.requestMoveTarget(id, target.ref, target.point);
        for (let frame = 0; frame < 900 && !crowd.getAgent(id)!.targetReached; frame++) crowd.update(navMesh, 1 / 30);

        const agent = crowd.getAgent(id)!;
        expect(agent.targetReached).toBe(true);
        expect(Math.hypot(agent.position[0] - target.point[0], agent.position[2] - target.point[2])).toBeLessThanOrEqual(0.4);

        crowd.destroy();
        navMesh.destroy();
    });
});
