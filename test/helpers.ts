import fs from 'node:fs';
import { createRequire } from 'node:module';
import path from 'node:path';
import type { NavcatWasm } from '../wasm/navcat-wasm';

// wasm test helpers

const bundlePath = path.resolve(import.meta.dirname, '../dist-wasm/navcat-wasm.js');

/** wasm tests are skipped until `pnpm build:wasm` has produced the loader and the .wasm */
export const wasmAvailable = fs.existsSync(bundlePath) && fs.existsSync(bundlePath.replace(/\.js$/, '.wasm'));

let modulePromise: Promise<NavcatWasm> | undefined;

export const loadNavcatWasm = (): Promise<NavcatWasm> => {
    if (!modulePromise) {
        const require = createRequire(import.meta.url);
        const createNavcatWasm = require(bundlePath) as () => Promise<NavcatWasm>;
        modulePromise = createNavcatWasm();
    }
    return modulePromise;
};
