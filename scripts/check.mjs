// Runs every check a change has to pass, in order, and stops at the first failure:
// format, TypeScript types, native build + smoke test, wasm build, vitest (wasm tests).
//
//   pnpm check            everything
//   pnpm check --no-wasm  skip the wasm build and vitest (C++-only edits, faster)
//
// Passing steps print one line; a failing step prints the tail of its output.

import { spawnSync } from 'node:child_process';
import path from 'node:path';

const root = path.resolve(import.meta.dirname, '..');
const isWindows = process.platform === 'win32';
const skipWasm = process.argv.includes('--no-wasm');

const steps = [
    ['format', 'node', ['scripts/format.mjs', '--check']],
    ['typecheck', 'npx', ['tsc', '-p', 'tsconfig.json']],
    ['native build + smoke test', 'node', ['scripts/build.mjs', 'test']],
    ['wasm build', 'node', ['scripts/build.mjs', 'wasm'], skipWasm ? '--no-wasm' : null],
    ['vitest', 'npx', ['vitest', 'run'], skipWasm ? '--no-wasm' : null],
];

const TAIL_LINES = 60;
let failed = false;
for (const [name, command, args, skipReason] of steps) {
    if (skipReason) {
        console.log(`-  ${name}: skipped (${skipReason})`);
        continue;
    }
    const start = Date.now();
    const result = spawnSync(command, args, { cwd: root, encoding: 'utf8', shell: isWindows, env: { ...process.env, FORCE_COLOR: '0' } });
    const seconds = ((Date.now() - start) / 1000).toFixed(1);
    if (result.status === 0) {
        console.log(`ok ${name} (${seconds}s)`);
        continue;
    }
    const output = `${result.stdout ?? ''}${result.stderr ?? ''}`.split(/\r?\n/).filter((line) => !line.includes('DEP0190'));
    console.log(`FAIL ${name} (${seconds}s, exit ${result.status ?? result.error?.message})`);
    console.log(output.slice(-TAIL_LINES).join('\n'));
    failed = true;
    break;
}

process.exit(failed ? 1 : 0);
