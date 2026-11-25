// Checks that the tools the build scripts need are installed and says what to fix.
//
//   pnpm check:env
//
// FAIL: `pnpm check` cannot pass. WARN: something optional is missing. Exits 1 if any check FAILs.

import { spawnSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';

const root = path.resolve(import.meta.dirname, '..');
const isWindows = process.platform === 'win32';

let failures = 0;
const report = (level, name, detail) => {
    console.log(`${level.padEnd(4)} ${name}${detail ? `: ${detail}` : ''}`);
    if (level === 'FAIL') failures++;
};

const isFile = (file) => {
    try {
        return fs.statSync(file).isFile();
    } catch {
        return false;
    }
};

// PATH lookup (PATHEXT first on Windows, where extensionless files are shell scripts); a name with a separator is a path
const findExecutable = (name) => {
    const extensions = isWindows ? [...(process.env.PATHEXT ?? '.EXE;.CMD;.BAT').toLowerCase().split(';'), ''] : [''];
    const dirs = /[\\/]/.test(name) ? [''] : (process.env.PATH ?? '').split(path.delimiter);
    for (const dir of dirs) {
        for (const extension of extensions) {
            const candidate = dir ? path.join(dir, name + extension) : name + extension;
            if (isFile(candidate)) return candidate;
        }
    }
    return null;
};

const firstLine = (file) => {
    const result = spawnSync(isWindows ? `"${file}"` : file, ['--version'], { encoding: 'utf8', shell: isWindows });
    const line = result.status === 0 ? `${result.stdout}`.split(/\r?\n/).find((l) => l.trim()) : undefined;
    return line ? line.trim() : file;
};

const tool = (label, name, hint) => {
    const file = findExecutable(name);
    if (file) report('ok', label, firstLine(file));
    else report('FAIL', label, `'${name}' not found on PATH, ${hint}`);
};

const nodeMajor = Number(process.versions.node.split('.')[0]);
if (nodeMajor >= 20) report('ok', 'node', process.version);
else report('FAIL', 'node', `${process.version}, Node 20+ is required`);

tool('pnpm', 'pnpm', 'install pnpm (see packageManager in package.json)');
tool('cmake', 'cmake', 'install CMake');
tool('ctest', 'ctest', 'it ships with CMake');
tool('C++ compiler', process.env.CXX ?? 'clang++', 'install clang++ (llvm-mingw on Windows) or set CXX');
tool('clang-format', process.env.CLANG_FORMAT ?? 'clang-format', 'it ships with LLVM, or set CLANG_FORMAT to its path');
if (isWindows) tool('mingw32-make', 'mingw32-make', "the CMake generator is 'MinGW Makefiles'");
else tool('make', 'make', 'install make');
tool('emcmake', 'emcmake', 'activate emsdk (emsdk_env) so emcmake is on PATH');

if (!process.env.EMSDK) report('WARN', 'EMSDK', 'not set; only the editor include path in .vscode/settings.json needs it');

if (fs.existsSync(path.join(root, 'node_modules', 'vitest'))) report('ok', 'node_modules');
else report('FAIL', 'node_modules', 'run `pnpm install`');

const wasmFiles = ['navcat-wasm.js', 'navcat-wasm.wasm'].map((file) => path.join(root, 'dist-wasm', file));
if (wasmFiles.every(isFile)) report('ok', 'dist-wasm', 'built');
else report('WARN', 'dist-wasm', 'not built; run `pnpm build:wasm` before running vitest or the demo directly');

console.log(failures > 0 ? `\n${failures} problem(s) to fix before \`pnpm check\` can pass` : '\nenvironment ok');
process.exit(failures > 0 ? 1 : 0);
