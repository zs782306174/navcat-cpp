# AGENTS.md

This repository is a C++17 navmesh library compiled to WebAssembly: navmesh generation, path queries and crowd simulation, plus a three.js test scene.

## Read first

- [wasm/navcat-wasm.d.ts](wasm/navcat-wasm.d.ts): the public JS interface.
- The code map below.

## Code map

| Path | Contents |
| --- | --- |
| `include/navcat/` | Public headers: `math.h` vectors and math, `nav_mesh.h` nav mesh data structures, `generate.h` generation pipeline stages, `query.h` pathfinding and queries, `crowd.h` crowd simulation, `generators.h` one-call generators |
| `src/generate/` | Navmesh generation pipeline: heightfield → compact_heightfield → regions → contours → poly_mesh → poly_mesh_detail → tile_conversion |
| `src/query/` | Nav mesh storage and queries: nav_mesh (tiles, links, nodes), search (sliced A*, moveAlongSurface, raycast), straight_path, bv_tree, local_neighbourhood, flow_field (per-target Dijkstra fields followed by crowd agents) |
| `src/crowd/` | Crowd simulation: crowd, agent_store, path_corridor, local_boundary, obstacle_avoidance |
| `src/blocks/` | Higher-level generators generate_solo / generate_tiled, plus chunky_tri_mesh, flood_fill, merge_positions |
| `wasm/` | JS interface: `c_api.cpp` (C ABI), `api.post.js` (JS wrapper), `navcat-wasm.d.ts` (types) |
| `tests/smoke.cpp` | Native smoke test |
| `test/wasm/` | vitest, run against the built wasm |
| `demo/` | three.js test scene |
| `scripts/` | Build, check and environment diagnostic scripts |
| `.claude/` | Claude Code config: permission allow list, hooks, skills |

## Commands (run from the repo root)

| Command | Purpose |
| --- | --- |
| `pnpm check` | **Definition of done**: format → typecheck → native build + smoke test → wasm build → vitest; stops at the first failure and prints the log tail |
| `pnpm check --no-wasm` | Fast check when only C++ changed (skips the wasm build and vitest) |
| `pnpm check:env` | Checks that the toolchain is complete (clang++, cmake, mingw32-make, emcmake, ...) and says what is missing |
| `pnpm demo:check` | Drives the main interactions of the test scene in a headless browser; screenshots go to `build/demo-check/` |
| `pnpm format` | Formats C++ with clang-format |
| `pnpm build:wasm` / `pnpm build:native` / `pnpm test:native` / `pnpm test` | Individual build and test steps |
| `pnpm demo` | Starts the test scene at http://127.0.0.1:5173/ |

Check that a single file compiles: `clang++ -std=c++17 -ffp-contract=off -fno-exceptions -fno-rtti -Wall -Wextra -I include -fsyntax-only src/<file>.cpp`

## Definition of done for a change

1. `pnpm check` is all ok.
2. If `demo/` changed: `pnpm demo:check` is all ok, and `build/demo-check/*.png` has been looked at. New interactions get a check in `scripts/demo-check.mjs`.
3. Bug fix or new feature: add a test. Behavior of the wasm interface goes in `test/wasm/`; C++-only behavior goes in `tests/smoke.cpp`.
4. When reporting, name the commands that were run and their results. Do not just say "it should work".

## Rules

- **Keep the three wasm interface files in sync:** when changing the wasm interface, change `wasm/c_api.cpp` (including the comments describing the packed layout), `wasm/api.post.js` and `wasm/navcat-wasm.d.ts` together. Steps are in the skill `wasm-api-change`.
- **No exceptions:** the compile flags are `-fno-exceptions -fno-rtti`.
- **Memory:** do not hold pointers or references to `std::vector` elements across calls that may grow it; use indices.
- **Code style:** format C++ with `pnpm format`. After Claude Code edits a `.cpp` / `.h` file, a hook formats that file automatically.
- **Do not edit generated output:** `build/` and `dist-wasm/` are generated. Put throwaway scripts in `build/scratch-*`, which is gitignored. Claude Code hooks block edits to `build/` (except `build/scratch-*`), `dist-wasm/`, `node_modules/` and `pnpm-lock.yaml`.
- **Test scene:** a single file, `demo/index.html`, with the console interface `window.demo`. Commonly used members: `setTarget(x, y, z)`, `addAgentAt`, `addRandomAgents(n)`, `loadPreset(name)`, `setWorldSize(m)`, `rebuildNavMesh()`, `stats`, `cubes`, `navMeshDirty`, `camera`.

## Environment

- **Toolchain:** on Windows, Git Bash or PowerShell both work. CMake uses the "MinGW Makefiles" generator and needs clang++ (llvm-mingw), mingw32-make and the emsdk `emcmake` on PATH. When `pnpm check` fails with an environment error (command not found, CMake configure failure), run `pnpm check:env` first.
- **Build speed:** the first build is slow, later ones are incremental.
- **vitest reads `dist-wasm/`:** run `pnpm build:wasm` before a standalone `npx vitest run`, otherwise it tests the old build. `pnpm check` rebuilds by itself.
- **C++ diagnostics:** `pnpm build:native` writes `build/compile_commands.json` for VS Code and clangd.
- **Claude Code config:** `.claude/settings.json` holds the permission allow list and hooks, `.claude/hooks/` the hook scripts, `.claude/skills/` the project workflows. Changed hooks take effect after restarting the session or confirming them in `/hooks`. Personal settings go in `.claude/settings.local.json` (gitignored).
