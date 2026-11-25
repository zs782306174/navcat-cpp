// PostToolUse hook for Edit / Write: runs clang-format on the C++ file Claude just changed, so
// `pnpm check` does not fail on the format step. scripts/format.mjs decides which files are in scope.

import { spawnSync } from 'node:child_process';
import path from 'node:path';

const root = path.resolve(process.env.CLAUDE_PROJECT_DIR ?? process.cwd());

let payload;
try {
    let text = '';
    for await (const chunk of process.stdin) text += chunk;
    payload = JSON.parse(text);
} catch {
    process.exit(0);
}

const target = payload.tool_input?.file_path;
if (typeof target !== 'string' || !/\.(cpp|h)$/.test(target)) process.exit(0);

const result = spawnSync(process.execPath, [path.join(root, 'scripts', 'format.mjs'), path.resolve(root, target)], {
    cwd: root,
    encoding: 'utf8',
});
if (result.status !== 0) {
    console.error(result.stderr || result.stdout);
    process.exit(1);
}
