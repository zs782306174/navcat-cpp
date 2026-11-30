// Drives demo/index.html in headless Chrome (or Edge) over the DevTools protocol, so
// a change to the demo can be verified without opening a browser:
//
//   pnpm build:wasm && pnpm demo:check
//
// Runs the main interactions (target click, drag-drawing a cube, editing it,
// generating the navmesh, resizing the map, selecting an agent), checks the
// results through `window.demo`, fails on any page error or console error, and
// saves screenshots to build/demo-check/. Set CHROME_PATH to use another browser.

import { spawn } from 'node:child_process';
import fs from 'node:fs';
import net from 'node:net';
import path from 'node:path';

const root = path.resolve(import.meta.dirname, '..');
const outDir = path.join(root, 'build', 'demo-check');
const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

const BROWSERS = {
    win32: [
        'C:/Program Files/Google/Chrome/Application/chrome.exe',
        'C:/Program Files (x86)/Google/Chrome/Application/chrome.exe',
        'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe',
        'C:/Program Files/Microsoft/Edge/Application/msedge.exe',
    ],
    darwin: [
        '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',
        '/Applications/Chromium.app/Contents/MacOS/Chromium',
        '/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge',
    ],
    linux: ['/usr/bin/google-chrome', '/usr/bin/chromium', '/usr/bin/chromium-browser', '/usr/bin/microsoft-edge'],
};
const browserPath = process.env.CHROME_PATH ?? (BROWSERS[process.platform] ?? []).find((candidate) => fs.existsSync(candidate));
if (!browserPath) {
    console.error('no Chrome / Edge found, set CHROME_PATH');
    process.exit(2);
}
for (const file of ['dist-wasm/navcat-wasm.js', 'dist-wasm/navcat-wasm.wasm']) {
    if (!fs.existsSync(path.join(root, file))) {
        console.error(`missing ${file}, run \`pnpm build:wasm\` first`);
        process.exit(2);
    }
}

const freePort = () =>
    new Promise((resolve) => {
        const server = net.createServer();
        server.listen(0, '127.0.0.1', () => {
            const { port } = server.address();
            server.close(() => resolve(port));
        });
    });

// messages the software renderer prints for screenshots; not page problems
const BENIGN = [/GPU stall due to ReadPixels/, /GL Driver Message/];

fs.rmSync(outDir, { recursive: true, force: true });
fs.mkdirSync(outDir, { recursive: true });

const port = await freePort();
const debugPort = await freePort();
const server = spawn(process.execPath, [path.join(root, 'demo/serve.mjs')], { env: { ...process.env, PORT: String(port) }, stdio: 'ignore' });
const browser = spawn(
    browserPath,
    [
        '--headless=new',
        `--remote-debugging-port=${debugPort}`,
        `--user-data-dir=${path.join(outDir, 'profile')}`,
        '--window-size=1400,900',
        '--enable-unsafe-swiftshader',
        '--use-angle=swiftshader',
        '--no-first-run',
        '--no-default-browser-check',
        'about:blank',
    ],
    { stdio: 'ignore' },
);
const watchdog = setTimeout(() => {
    console.error('demo check timed out');
    browser.kill();
    server.kill();
    process.exit(1);
}, 180_000);

const results = [];
const expect = (name, ok, detail = '') => {
    results.push({ name, ok, detail });
    console.log(`${ok ? 'ok  ' : 'FAIL'} ${name}${detail ? `  (${detail})` : ''}`);
};

try {
    let targets = [];
    for (let i = 0; i < 100 && !targets.some((t) => t.type === 'page'); i++) {
        try {
            targets = await (await fetch(`http://127.0.0.1:${debugPort}/json/list`)).json();
        } catch {
            // browser not up yet
        }
        await sleep(100);
    }
    const page = targets.find((t) => t.type === 'page');
    if (!page) throw new Error(`could not connect to ${browserPath}`);

    const ws = new WebSocket(page.webSocketDebuggerUrl);
    await new Promise((resolve, reject) => {
        ws.addEventListener('open', resolve);
        ws.addEventListener('error', reject);
    });
    let nextId = 1;
    const pending = new Map();
    const problems = [];
    ws.addEventListener('message', (event) => {
        const message = JSON.parse(event.data);
        if (message.id && pending.has(message.id)) {
            pending.get(message.id)(message);
            pending.delete(message.id);
            return;
        }
        let line = null;
        if (message.method === 'Runtime.exceptionThrown') {
            line = `exception: ${message.params.exceptionDetails.exception?.description ?? message.params.exceptionDetails.text}`;
        } else if (message.method === 'Runtime.consoleAPICalled' && ['error', 'warning', 'assert'].includes(message.params.type)) {
            line = `console.${message.params.type}: ${message.params.args.map((a) => a.value ?? a.description).join(' ')}`;
        } else if (message.method === 'Log.entryAdded' && ['error', 'warning'].includes(message.params.entry.level)) {
            line = `${message.params.entry.level}: ${message.params.entry.text} ${message.params.entry.url ?? ''}`;
        }
        if (line && !BENIGN.some((pattern) => pattern.test(line))) problems.push(line);
    });
    const send = (method, params = {}) =>
        new Promise((resolve) => {
            const id = nextId++;
            pending.set(id, resolve);
            ws.send(JSON.stringify({ id, method, params }));
        });
    const evaluate = async (expression) => {
        const response = await send('Runtime.evaluate', { expression, awaitPromise: true, returnByValue: true });
        if (response.result?.exceptionDetails) throw new Error(`${expression}: ${response.result.exceptionDetails.exception?.description}`);
        return response.result?.result?.value;
    };
    const mouse = (type, x, y, extra = {}) => send('Input.dispatchMouseEvent', { type, x, y, ...extra });
    const click = async ({ x, y }) => {
        await mouse('mouseMoved', x, y);
        await mouse('mousePressed', x, y, { button: 'left', buttons: 1, clickCount: 1 });
        await mouse('mouseReleased', x, y, { button: 'left', buttons: 0, clickCount: 1 });
    };
    const drag = async (from, to) => {
        await mouse('mouseMoved', from.x, from.y);
        await mouse('mousePressed', from.x, from.y, { button: 'left', buttons: 1, clickCount: 1 });
        for (let i = 1; i <= 8; i++) {
            await mouse('mouseMoved', from.x + ((to.x - from.x) * i) / 8, from.y + ((to.y - from.y) * i) / 8, { button: 'left', buttons: 1 });
        }
        await mouse('mouseReleased', to.x, to.y, { button: 'left', buttons: 0, clickCount: 1 });
    };
    const key = async (name, code = 0) => {
        await send('Input.dispatchKeyEvent', { type: 'keyDown', key: name, text: name.length === 1 ? name : undefined, windowsVirtualKeyCode: code });
        await send('Input.dispatchKeyEvent', { type: 'keyUp', key: name, windowsVirtualKeyCode: code });
    };
    const screenshot = async (name) => {
        const response = await send('Page.captureScreenshot', { format: 'png' });
        fs.writeFileSync(path.join(outDir, name), Buffer.from(response.result.data, 'base64'));
    };
    /** screen position of a world point, through the demo's camera */
    const project = (x, y, z) =>
        evaluate(`(() => {
            const v = new window.demo.camera.position.constructor(${x}, ${y}, ${z}).project(window.demo.camera);
            const rect = document.querySelector('#viewport canvas').getBoundingClientRect();
            return { x: Math.round(rect.left + ((v.x + 1) / 2) * rect.width), y: Math.round(rect.top + ((1 - v.y) / 2) * rect.height) };
        })()`);
    const setSlider = (label, value) =>
        evaluate(`(() => {
            const row = [...document.querySelectorAll('#panel label.row')].find((r) => r.querySelector('.name').textContent === ${JSON.stringify(label)});
            const input = row.querySelector('input');
            input.value = ${value};
            input.dispatchEvent(new Event('input'));
            return row.querySelector('.value').textContent;
        })()`);
    const setCheckbox = (label, checked) =>
        evaluate(`(() => {
            const row = [...document.querySelectorAll('#panel label.check')].find((r) => r.textContent.startsWith(${JSON.stringify(label)}));
            const input = row.querySelector('input');
            if (input.checked !== ${checked}) input.click();
        })()`);
    const stats = () => evaluate('window.demo.stats');
    const waitForDemo = async () => {
        for (let i = 0; i < 80; i++) {
            if (await evaluate('!!window.demo')) return;
            await sleep(250);
        }
        throw new Error('window.demo never appeared');
    };

    await send('Runtime.enable');
    await send('Log.enable');
    await send('Page.enable');
    await send('Emulation.setDeviceMetricsOverride', { width: 1400, height: 900, deviceScaleFactor: 1, mobile: false });
    await send('Page.navigate', { url: `http://127.0.0.1:${port}/demo/` });
    await waitForDemo();
    // start from the default scene, not a map saved by an earlier run
    await evaluate('localStorage.clear()');
    await send('Page.reload');
    await waitForDemo();
    await sleep(1000);

    let s = await stats();
    expect('loads with a navmesh and the default agents', s.polys > 0 && s.agents === 24, `${s.polys} polys, ${s.agents} agents`);
    await screenshot('1-loaded.png');

    // target mode is the default
    await click(await project(10, 0, 0));
    await sleep(200);
    const withTarget = await evaluate('window.demo.agents.filter((a) => a.target).length');
    expect('clicking the ground sets a target for every agent', withTarget === 24, `${withTarget}/24`);
    // one team of 24: half of sqrt(24) * 2.5 * radius 0.4
    const teamOffset = (Math.sqrt(24) * 2.5 * 0.4) / 2;
    const offsets = await evaluate('window.demo.agents.map((a) => a.cornerOffset)');
    expect('agents sharing a target turn wide by half the team width', offsets.every((o) => Math.abs(o - teamOffset) < 1e-9), `${offsets[0].toFixed(2)} m`);
    await setCheckbox('Wide turns', false);
    expect('unchecking "Wide turns" clears the offset', await evaluate('window.demo.agents.every((a) => a.cornerOffset === 0)'));
    await setCheckbox('Wide turns', true);
    await setSlider('Avoidance interval', 2);
    expect('the Avoidance interval slider sets how often agents re-plan', (await evaluate('window.demo.settings.agent.avoidanceInterval')) === 2);
    await setSlider('Avoidance interval', 6);
    await sleep(3000);
    s = await stats();
    expect('agents walk to the target', s.walking + s.arrived === 24, `walking ${s.walking}, arrived ${s.arrived}`);
    const statsText = await evaluate("document.getElementById('stats').textContent");
    expect('the stats panel shows crowd.update per call', /crowd\.update +[\d.]+ ms per call/.test(statsText) && s.updateMs > 0, `${s.updateMs.toFixed(2)} ms`);
    await screenshot('2-walking.png');

    await key('3');
    const cubesBefore = await evaluate('window.demo.cubes.length');
    await drag(await project(-6, 0, 16), await project(-1, 0, 16));
    await sleep(200);
    const drawn = await evaluate('window.demo.cubes.at(-1)');
    expect(
        'dragging in place mode draws a cube spanning the drag',
        (await evaluate('window.demo.cubes.length')) === cubesBefore + 1 && Math.abs(drawn.w - 5) <= 0.5,
        `w ${drawn.w}, d ${drawn.d}`,
    );
    expect('editing the map marks the navmesh stale without regenerating it', await evaluate('window.demo.navMeshDirty'));

    await key('4');
    const drawnIndex = cubesBefore;
    await click(await project(drawn.x, drawn.h * 0.5, drawn.z));
    await sleep(200);
    const hintText = await evaluate("document.getElementById('hint').textContent");
    expect('clicking a cube in edit mode selects it', hintText.startsWith(`Cube #${drawnIndex}`), hintText.slice(0, 24));
    await setSlider('Height', 3);
    expect('the Height slider resizes the selected cube', (await evaluate(`window.demo.cubes[${drawnIndex}].h`)) === 3);
    const center = await project(drawn.x, 1.5, drawn.z);
    await drag(center, { x: center.x + 60, y: center.y + 40 });
    await sleep(200);
    const moved = await evaluate(`window.demo.cubes[${drawnIndex}]`);
    expect('dragging the selected cube moves it', moved.x !== drawn.x || moved.z !== drawn.z, `(${drawn.x}, ${drawn.z}) -> (${moved.x}, ${moved.z})`);
    await screenshot('3-editing.png');
    await key('Delete', 46);
    await sleep(100);
    expect('Delete removes the selected cube', (await evaluate('window.demo.cubes.length')) === cubesBefore);

    const polysBefore = (await stats()).polys;
    await key('g');
    await sleep(500);
    expect('G regenerates the navmesh', !(await evaluate('window.demo.navMeshDirty')), `${polysBefore} -> ${(await stats()).polys} polys`);

    await setSlider('Map size', 60);
    await sleep(100);
    expect('resizing the map marks the navmesh stale', await evaluate('window.demo.navMeshDirty'));
    await key('g');
    await sleep(800);
    s = await stats();
    expect('the resized map generates', !(await evaluate('window.demo.navMeshDirty')) && s.agents === 24, `${s.polys} polys`);

    await key('6');
    // the agent nearest to the camera, so no other agent hides it
    const agent = await evaluate(`(() => {
        const d = window.demo;
        const c = d.camera.position;
        let best = null;
        for (const a of d.agents) {
            const p = d.crowd.getAgent(a.id).position;
            const dist = Math.hypot(p[0] - c.x, p[1] + 0.9 - c.y, p[2] - c.z);
            if (!best || dist < best.dist) best = { id: a.id, p, dist };
        }
        return best;
    })()`);
    await click(await project(agent.p[0], agent.p[1] + 0.9, agent.p[2]));
    await sleep(300);
    expect('clicking an agent in select mode selects it', (await evaluate('window.demo.selectedId')) === agent.id);
    await screenshot('4-final.png');

    expect('no page errors or console warnings', problems.length === 0, problems.slice(0, 5).join(' | '));
} catch (error) {
    expect('demo check ran to completion', false, error.message);
} finally {
    clearTimeout(watchdog);
    browser.kill();
    server.kill();
}

const failed = results.filter((result) => !result.ok).length;
console.log(`\n${results.length - failed}/${results.length} checks passed, screenshots in ${path.relative(root, outDir)}`);
process.exit(failed === 0 ? 0 : 1);
