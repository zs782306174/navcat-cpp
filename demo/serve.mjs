// Local static server for the wasm demo (demo/index.html).
//
//   pnpm build:wasm && pnpm demo      then open http://127.0.0.1:5173/
//
// Browsers refuse to fetch the .wasm from a file:// page, so the demo has to be
// served over http. Serves the repository root (demo/, dist-wasm/, node_modules/three)
// on the loopback interface only.

import fs from 'node:fs';
import http from 'node:http';
import path from 'node:path';

const root = path.resolve(import.meta.dirname, '..');
const port = Number(process.env.PORT ?? 5173);
const host = '127.0.0.1';

const CONTENT_TYPES = {
    '.html': 'text/html; charset=utf-8',
    '.js': 'text/javascript; charset=utf-8',
    '.mjs': 'text/javascript; charset=utf-8',
    '.css': 'text/css; charset=utf-8',
    '.json': 'application/json; charset=utf-8',
    '.map': 'application/json; charset=utf-8',
    '.wasm': 'application/wasm',
    '.png': 'image/png',
    '.svg': 'image/svg+xml',
};

for (const file of ['dist-wasm/navcat-wasm.js', 'dist-wasm/navcat-wasm.wasm']) {
    if (!fs.existsSync(path.join(root, file))) console.warn(`missing ${file}, run \`pnpm build:wasm\` first`);
}

const server = http.createServer((request, response) => {
    if (request.method !== 'GET' && request.method !== 'HEAD') {
        response.writeHead(405).end();
        return;
    }

    let pathname;
    try {
        pathname = decodeURIComponent(new URL(request.url ?? '/', 'http://localhost').pathname);
    } catch {
        response.writeHead(400).end();
        return;
    }
    if (pathname === '/') {
        response.writeHead(302, { Location: '/demo/' }).end();
        return;
    }

    let filePath = path.resolve(root, `.${pathname}`);
    // never serve anything outside the repository
    if (filePath !== root && !filePath.startsWith(root + path.sep)) {
        response.writeHead(403).end();
        return;
    }
    if (fs.existsSync(filePath) && fs.statSync(filePath).isDirectory()) filePath = path.join(filePath, 'index.html');
    if (!fs.existsSync(filePath)) {
        response.writeHead(404, { 'Content-Type': 'text/plain; charset=utf-8' }).end(`not found: ${pathname}`);
        return;
    }

    response.writeHead(200, {
        'Content-Type': CONTENT_TYPES[path.extname(filePath)] ?? 'application/octet-stream',
        'Cache-Control': 'no-cache',
    });
    if (request.method === 'HEAD') {
        response.end();
        return;
    }
    fs.createReadStream(filePath).pipe(response);
});

server.listen(port, host, () => {
    console.log(`navcat wasm demo: http://${host}:${port}/`);
});
