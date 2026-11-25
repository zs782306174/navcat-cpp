// Formats the C++ sources with clang-format (style in .clang-format).
//
//   node scripts/format.mjs                 rewrite all files in place
//   node scripts/format.mjs --check         list files that need formatting, exit 1 if any
//   node scripts/format.mjs <file>...       rewrite only these files (ignores anything outside SOURCE_DIRS)
//
// clang-format is taken from $CLANG_FORMAT, or found on PATH.

import { spawnSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';

const root = path.resolve(import.meta.dirname, '..');
const check = process.argv.includes('--check');
const clangFormat = process.env.CLANG_FORMAT ?? 'clang-format';

const SOURCE_DIRS = ['include', 'src', 'wasm', 'tests'];
const isCppFile = (file) => /\.(cpp|h)$/.test(file);
const isInside = (dir, file) => {
    const relative = path.relative(dir, file);
    return relative !== '' && !relative.startsWith('..') && !path.isAbsolute(relative);
};

const requested = process.argv.slice(2).filter((arg) => !arg.startsWith('--'));
const files = [];
const walk = (dir) => {
    for (const entry of fs.readdirSync(dir, { withFileTypes: true })) {
        const full = path.join(dir, entry.name);
        if (entry.isDirectory()) walk(full);
        else if (isCppFile(entry.name)) files.push(full);
    }
};
if (requested.length > 0) {
    for (const file of requested.map((arg) => path.resolve(arg))) {
        if (isCppFile(file) && fs.existsSync(file) && SOURCE_DIRS.some((dir) => isInside(path.join(root, dir), file))) files.push(file);
    }
    if (files.length === 0) {
        console.log('nothing to format');
        process.exit(0);
    }
} else {
    for (const dir of SOURCE_DIRS) walk(path.join(root, dir));
}

const args = check ? ['--dry-run', '--Werror', '--style=file'] : ['-i', '--style=file'];
const result = spawnSync(clangFormat, [...args, ...files], { encoding: 'utf8' });
if (result.error) {
    console.error(`could not run ${clangFormat}: ${result.error.message} (set CLANG_FORMAT to its path)`);
    process.exit(2);
}

if (check) {
    const unformatted = [...new Set([...result.stderr.matchAll(/^(.+?):\d+:\d+: (?:error|warning)/gm)].map((m) => m[1]))];
    if (unformatted.length > 0) {
        console.error(`${unformatted.length} file(s) need formatting, run \`pnpm format\`:`);
        for (const file of unformatted) console.error(`  ${path.relative(root, file)}`);
        process.exit(1);
    }
    console.log(`format ok (${files.length} files)`);
} else {
    if (result.status !== 0) {
        process.stderr.write(result.stderr);
        process.exit(result.status ?? 1);
    }
    console.log(`formatted ${files.length} files`);
}
