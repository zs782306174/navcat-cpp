// Builds the C++ port.
//
//   node scripts/build.mjs wasm     emscripten build, copies navcat-wasm.js + .wasm to dist-wasm/
//   node scripts/build.mjs native   native static library + smoke test
//   node scripts/build.mjs test     native build, then runs the smoke test
//
// Add --debug for an unoptimised build with assertions, or --size to build the
// wasm with -Oz instead of -O3 (smaller, slower; see NAVCAT_OPTIMIZE_SIZE).

import { spawnSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import zlib from 'node:zlib';

const cppRoot = path.resolve(import.meta.dirname, '..');
const repoRoot = cppRoot;
const mode = process.argv[2] ?? 'wasm';
const debug = process.argv.includes('--debug');
const optimizeSize = process.argv.includes('--size');
const buildType = debug ? 'Debug' : 'Release';
const isWindows = process.platform === 'win32';

// Ninja is not assumed to be installed; MinGW make ships with llvm-mingw and emsdk users on Windows.
const generatorArgs = isWindows ? ['-G', 'MinGW Makefiles'] : [];

const quote = (arg) => (isWindows && /[\s"]/.test(arg) ? `"${arg.replace(/"/g, '\\"')}"` : arg);

const run = (command, args) => {
    console.log(`> ${command} ${args.join(' ')}`);
    // shell is needed on Windows to resolve .bat launchers such as emcmake.bat
    const result = spawnSync(command, isWindows ? args.map(quote) : args, {
        stdio: 'inherit',
        shell: isWindows,
    });
    if (result.status !== 0) process.exit(result.status ?? 1);
};

const buildWasm = () => {
    const variant = `${buildType.toLowerCase()}${optimizeSize ? '-size' : ''}`;
    const buildDir = path.join(cppRoot, 'build', `wasm-${variant}`);
    run('emcmake', [
        'cmake',
        '-S',
        cppRoot,
        '-B',
        buildDir,
        ...generatorArgs,
        `-DCMAKE_BUILD_TYPE=${buildType}`,
        `-DNAVCAT_OPTIMIZE_SIZE=${optimizeSize ? 'ON' : 'OFF'}`,
    ]);
    run('cmake', ['--build', buildDir, '--parallel']);

    const outDir = path.join(repoRoot, 'dist-wasm');
    fs.mkdirSync(outDir, { recursive: true });
    for (const file of ['navcat-wasm.js', 'navcat-wasm.wasm']) {
        fs.copyFileSync(path.join(buildDir, file), path.join(outDir, file));
    }
    fs.copyFileSync(path.join(cppRoot, 'wasm', 'navcat-wasm.d.ts'), path.join(outDir, 'navcat-wasm.d.ts'));
    // the loader is a classic script / CommonJS module; the repo root is "type": "module"
    fs.writeFileSync(path.join(outDir, 'package.json'), `${JSON.stringify({ type: 'commonjs' }, null, 4)}\n`);

    for (const file of ['navcat-wasm.js', 'navcat-wasm.wasm']) {
        const contents = fs.readFileSync(path.join(outDir, file));
        const kib = (bytes) => `${(bytes / 1024).toFixed(1)} KiB`;
        console.log(`dist-wasm/${file}: ${kib(contents.length)} (gzip ${kib(zlib.gzipSync(contents, { level: 9 }).length)})`);
    }
};

const buildNative = () => {
    const buildDir = path.join(cppRoot, 'build', `native-${buildType.toLowerCase()}`);
    const compilerArgs = process.env.CXX ? [] : ['-DCMAKE_CXX_COMPILER=clang++'];
    run('cmake', ['-S', cppRoot, '-B', buildDir, ...generatorArgs, ...compilerArgs, `-DCMAKE_BUILD_TYPE=${buildType}`]);
    run('cmake', ['--build', buildDir, '--parallel']);
    // clangd and the VS Code C++ extension read build/compile_commands.json
    const commands = path.join(buildDir, 'compile_commands.json');
    if (fs.existsSync(commands)) fs.copyFileSync(commands, path.join(cppRoot, 'build', 'compile_commands.json'));
    return buildDir;
};

if (mode === 'wasm') {
    buildWasm();
} else if (mode === 'native') {
    buildNative();
} else if (mode === 'test') {
    const buildDir = buildNative();
    run('ctest', ['--test-dir', buildDir, '--output-on-failure']);
} else {
    console.error(`unknown mode '${mode}', expected wasm | native | test`);
    process.exit(1);
}
