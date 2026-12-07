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

// messages the software renderer prints for screenshots; not page problems (the blit one shows up for a
// screenshot taken while a target area fills, and goes away without that screenshot)
const BENIGN = [/GPU stall due to ReadPixels/, /GL Driver Message/, /glBlitFramebuffer: Blit feedback loop/];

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
    await setCheckbox('Keep abreast', false);
    const abreastOff = await evaluate('window.demo.settings.agent.abreast');
    await setCheckbox('Keep abreast', true);
    expect('the Keep abreast checkbox switches ABREAST', abreastOff === false && (await evaluate('window.demo.settings.agent.abreast')) === true);
    await setSlider('Avoidance interval', 2);
    expect('the Avoidance interval slider sets how often agents re-plan', (await evaluate('window.demo.settings.agent.avoidanceInterval')) === 2);
    await setSlider('Avoidance interval', 6);
    await sleep(3000);
    s = await stats();
    expect('agents walk to the target', s.walking + s.arrived === 24, `walking ${s.walking}, arrived ${s.arrived}`);
    const statsText = await evaluate("document.getElementById('stats').textContent");
    expect('the stats panel shows crowd.update per call', /crowd\.update +[\d.]+ ms per call/.test(statsText) && s.updateMs > 0, `${s.updateMs.toFixed(2)} ms`);
    expect('the stats panel shows the walking team width', /team width +[\d.]+ m across/.test(statsText) && s.teamWidth?.width > 0, `${s.teamWidth?.width.toFixed(2)} m`);
    await screenshot('2-walking.png');

    // with "Follow a flow field", the next target is baked once and every agent follows that field
    await setCheckbox('Follow a flow field', true);
    await click(await project(-15, 0, 8));
    await sleep(500);
    let field = await evaluate('window.demo.flowField');
    const following = await evaluate('window.demo.agents.filter((a) => a.flowField).length');
    expect(
        'with "Follow a flow field", a target bakes one flow field for all agents',
        following === 24 && field?.inUse === 1 && field.revision === 1 && field.polys > 0,
        field ? `${field.polys} polys in ${field.bakeMs.toFixed(2)} ms, ${following}/24 agents` : 'no field drawn',
    );
    expect('the flow field is drawn as one arrow per reachable polygon', field?.arrows > 0 && field.arrows <= field.polys, `${field?.arrows} arrows`);
    await sleep(2500);
    s = await stats();
    expect('agents walk along the flow field', s.walking + s.arrived === 24, `walking ${s.walking}, arrived ${s.arrived}`);
    const fieldStats = await evaluate("document.getElementById('stats').textContent");
    expect('the stats panel shows the flow field bake', /flow field +\d+ polys reachable, baked in [\d.]+ ms/.test(fieldStats));
    await screenshot('2b-flow-field.png');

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
    field = await evaluate('window.demo.flowField');
    expect('flow-field targets are baked again on the new nav mesh', field?.inUse === 1 && field.arrows > 0, `${field?.polys} polys`);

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

    // the Channel preset: a liquid flow-field team pours out of the room through the L-shaped channel
    await evaluate(`(() => {
        const d = window.demo;
        d.setWorldSize(40);
        d.loadPreset('Channel');
        d.rebuildNavMesh();
        d.clearAgents();
        for (let i = 0; i < 80; i++) d.addAgentAt(-18 + (i % 10) * 0.9, 0, -3.6 + Math.floor(i / 10) * 0.9);
        d.settings.sim.speed = 4;
        d.setTarget(15, 0, 16);
    })()`);
    const outOfChannel = `window.demo.agents.filter((a) => {
        const [x, , z] = window.demo.crowd.getAgent(a.id).position;
        return !(x < -8 || (x < 7 && z > -3 && z < 3) || (x > 1 && x < 7 && z > -3 && z < 12));
    }).length`;
    // (the stats and the drawn flow field catch up on the next frames)
    await sleep(300);
    s = await stats();
    expect('the Channel preset generates, with 80 flow-field agents in the room', s.agents === 80 && (await evaluate('window.demo.flowField?.inUse')) === 1, `${s.polys} polys`);
    await sleep(1700);
    await screenshot('5-channel.png');
    await sleep(8000);
    const out = await evaluate(outOfChannel);
    expect('a liquid team pours through the channel', out >= 72, `${out}/80 through after about 40 s of simulation at 4x`);

    // Shift+drag in target mode draws a target area out from its centre: the drag is the half axis across it,
    // the wheel sets its depth, which starts out fitting the team; the team fills it from the far end
    await evaluate(`(() => {
        const d = window.demo;
        d.loadPreset('Sample');
        d.rebuildNavMesh();
        d.clearAgents();
        for (let i = 0; i < 40; i++) d.addAgentAt(-15 + (i % 8) * 0.9, 0, -2 + Math.floor(i / 8) * 0.9);
    })()`);
    await key('1');
    const areaFrom = await project(13, 0, -14);
    const areaTo = await project(16, 0, -12.5);
    const shift = 8;
    const cameraBefore = await evaluate('window.demo.camera.position.toArray()');
    await mouse('mouseMoved', areaFrom.x, areaFrom.y);
    await mouse('mousePressed', areaFrom.x, areaFrom.y, { button: 'left', buttons: 1, clickCount: 1, modifiers: shift });
    for (let i = 1; i <= 8; i++) {
        const x = areaFrom.x + ((areaTo.x - areaFrom.x) * i) / 8;
        const y = areaFrom.y + ((areaTo.y - areaFrom.y) * i) / 8;
        await mouse('mouseMoved', x, y, { button: 'left', buttons: 1, modifiers: shift });
    }
    await send('Input.dispatchMouseEvent', { type: 'mouseWheel', x: areaTo.x, y: areaTo.y, deltaX: 0, deltaY: -100, buttons: 1, modifiers: shift });
    await sleep(100);
    await mouse('mouseReleased', areaTo.x, areaTo.y, { button: 'left', buttons: 0, clickCount: 1, modifiers: shift });
    await sleep(300);
    const areas = await evaluate('window.demo.agents.map((a) => a.area && JSON.stringify(a.area))');
    const drawnArea = areas[0] && JSON.parse(areas[0]);
    const fitted = drawnArea && (await evaluate(`window.demo.fittingHalfDepth(${drawnArea.halfWidth}, 40)`));
    expect(
        'Shift+drag from a centre sends every agent into one area, the drag setting its half width and facing',
        areas.every((a) => a === areas[0]) &&
            drawnArea &&
            Math.hypot(drawnArea.center[0] - 13, drawnArea.center[2] + 14) < 0.3 &&
            Math.abs(drawnArea.halfWidth - Math.hypot(3, 1.5)) < 0.3 &&
            Math.abs(drawnArea.angle - Math.atan2(-1.5, 3)) < 0.1,
        drawnArea ? `${(drawnArea.halfWidth * 2).toFixed(1)} x ${(drawnArea.halfDepth * 2).toFixed(1)} m at ${((drawnArea.angle * 180) / Math.PI).toFixed(0)}°` : 'no area',
    );
    expect('its depth starts out fitting the team and the wheel deepens it', drawnArea && Math.abs(drawnArea.halfDepth - fitted * 1.1) < 1e-9, `half depth ${fitted?.toFixed(2)} m fitted`);
    const cameraAfter = await evaluate('window.demo.camera.position.toArray()');
    expect('the wheel does not zoom while an area is drawn', cameraAfter.every((v, i) => Math.abs(v - cameraBefore[i]) < 1e-6));
    await evaluate('window.demo.settings.sim.speed = 4');
    await sleep(2500);
    await screenshot('6-area-filling.png');
    // the simulation runs in real time (4x), so a slow machine fills the area later: wait for it, 20 s at most
    const filled = (stats) => stats && stats.taken === Math.min(40, stats.slots) && stats.waiting === 40 - stats.taken;
    let area = await evaluate('window.demo.areaStats');
    for (let i = 0; i < 40 && !filled(area); i++) {
        await sleep(500);
        area = await evaluate('window.demo.areaStats');
    }
    expect(
        'the team fills the area slot by slot, the agents that do not fit wait outside',
        filled(area),
        `${area?.taken}/${area?.slots} slots taken, ${area?.waiting} waiting`,
    );
    await screenshot('7-area-filled.png');
    await evaluate('window.demo.settings.sim.speed = 1');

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
