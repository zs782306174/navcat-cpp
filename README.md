
## Quick start

Requires Node 20+, pnpm, CMake, clang++ and an activated emsdk (`emcmake` on PATH).

```sh
pnpm install
pnpm build:wasm   # produces dist-wasm/navcat-wasm.js + navcat-wasm.wasm
pnpm demo         # test scene, open http://127.0.0.1:5173/
```

| Command | Purpose |
| --- | --- |
| `pnpm check` | Full check: format, types, native build and smoke test, wasm build, vitest; add `--no-wasm` when only C++ changed |
| `pnpm demo:check` | Drives the test scene in a headless browser and takes screenshots (`build/demo-check/`) |
| `pnpm format` | Formats C++ with clang-format |
| `pnpm build:wasm` | Builds the wasm (-O3); `--size` uses -Oz, about 35% smaller, about 50% slower navmesh generation |
| `pnpm build:native` / `pnpm test:native` | Native build and run of `tests/smoke.cpp` |
| `pnpm test` | vitest: tests against the built wasm |
| `pnpm demo` | Starts the local server for the test scene |
| `pnpm check:env` | Checks that the toolchain is complete and says what is missing |

## Usage

```js
// <script src="navcat-wasm.js"></script> defines the global createNavcatWasm,
// or import createNavcatWasm from './navcat-wasm.js'
const nc = await createNavcatWasm();

const navMesh = nc.generateSoloNavMesh(positions, indices, options); // null on failure, see nc.lastBuildLog for the reason
const crowd = nc.createCrowd(0.4);
const id = crowd.addAgent(navMesh, [0, 0, 0], { radius: 0.4, height: 1.8, maxAcceleration: 8, maxSpeed: 3.5,
    collisionQueryRange: 3, separationWeight: 2, updateFlags: nc.CrowdUpdateFlags.OBSTACLE_AVOIDANCE });
const target = navMesh.findNearestPoly([10, 0, 10], [1, 2, 1]);
crowd.requestMoveTarget(id, target.ref, target.point);

// every frame
crowd.update(navMesh, dt);
crowd.copyPositions(positions);

// release when done
crowd.destroy();
navMesh.destroy();
```

See [wasm/navcat-wasm.d.ts](wasm/navcat-wasm.d.ts) for the full interface. `navcat-wasm.js` loads `navcat-wasm.wasm` from its own directory, so deploy the two files together; when they live elsewhere, pass `createNavcatWasm({ locateFile })` or `{ wasmBinary }`.


## AI coding tools

Project instructions for AI are in [AGENTS.md](AGENTS.md) (read directly by OpenCode, Cursor, Copilot and others); [CLAUDE.md](CLAUDE.md) references it. The Claude Code project config is in `.claude/` (permission allow list, hooks and skills). When the environment misbehaves, run `pnpm check:env` first. The agreed definition of done is a passing `pnpm check` (plus `pnpm demo:check` when the test scene changed).

## License

MIT, see [LICENSE](LICENSE). Original author Isaac Mason (navcat).
