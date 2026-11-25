---
name: wasm-api-change
description: Use when adding or changing anything the wasm module exposes to JavaScript (a function, an option, a result field, or a packed-buffer layout). Lists the three files that must change together, the tests to add and the commands to run.
---

# Changing the wasm interface

The JS interface is defined by three files, which must be changed together in the same change:

1. `wasm/c_api.cpp`: `EMSCRIPTEN_KEEPALIVE` functions inside `extern "C"`. They only convert between JS and C++; the logic belongs in `include/navcat/` and `src/`.
   - Fixed-size parameters are pointers to packed double arrays. Variable-size results are written to the shared result buffers (`g_resultF64` / `g_resultI32`); the function returns the element count, and the buffer stays valid until the next call that fills it.
   - The comment above each function states the packed layout (for example `/** out: ref, x, y, z */`). Update the comment when the layout changes.
   - NodeRefs are passed as doubles, with -1 for invalid; convert with `refFromJs` / `refToJs`.
   - No exceptions (`-fno-exceptions`); report failure through the return value (0 or null).
2. `wasm/api.post.js`: wraps the C functions as class methods. The read/write layout must match the comments in c_api.cpp: write inputs into `scratchIn()` (`writeF64`), read outputs from `scratchOut()` through `HEAPF64`, and validate arguments with the existing `checkVec3`, `assertAlive` and similar helpers.
3. `wasm/navcat-wasm.d.ts`: the public types, which are also the users' documentation.

## Steps

1. Implement the logic in the C++ core (`include/navcat/`, `src/`) first, and add a native test in `tests/smoke.cpp`.
2. Change the three files above.
3. Add a vitest test in `test/wasm/`, using `loadNavcatWasm` and `wasmAvailable` from `test/helpers.ts`.
4. Run `pnpm build:wasm` before running vitest on its own: the tests read `dist-wasm/`, and without a rebuild they test the old version.
5. If the test scene uses the interface, change `demo/index.html` and `scripts/demo-check.mjs` as well, then run `pnpm demo:check`.
6. Finish with `pnpm check`; the change is done only when everything is ok.
