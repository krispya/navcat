import { fileURLToPath } from 'node:url';
import { koota } from 'koota/vite';
import inlineFunctions from 'unplugin-inline-functions/vite';
import type { Plugin, TransformResult } from 'vite';
import { defineConfig } from 'vitest/config';
import { constantFunctions } from './vite/constant-functions.ts';
import { inlineConstants } from './vite/inline-constants.ts';
import { tableLoops } from './vite/table-loops.ts';
import { wrapIndices } from './vite/wrap-indices.ts';

const root = fileURLToPath(new URL('./', import.meta.url));
const isSource = (file: string) => file.startsWith(`${root}src/`);

/**
 * The Koota optimizer leaves code for servers as it is, and to Vite the tests are that. They should run what an app runs, so this
 * doesn't tell the plugin.
 */
function optimizeKoota(): Plugin {
    const plugin = koota({ optimize: true });
    const transform = plugin.transform as (this: unknown, code: string, id: string) => Promise<TransformResult>;
    return {
        ...plugin,
        applyToEnvironment: undefined,
        transform(code, id) {
            return transform.call(this, code, id);
        },
    };
}

export default defineConfig({
    // The source stays plain, and these prepare it for V8. The tests run what they make of it.
    plugins: [
        // The loops are called through `run`, so they don't have to stay small enough for V8 to inline them.
        inlineFunctions({ include: ['src/**/*.ts'], cwd: root, budget: false, cache: false }),
        tableLoops(isSource, { holders: ['loopsOf'] }),
        wrapIndices(isSource),
        optimizeKoota(),
        inlineConstants(),
        constantFunctions(),
    ],
    build: {
        lib: { entry: 'src/index.ts', formats: ['es'], fileName: 'index' },
        rolldownOptions: {
            external: ['koota', /^math/],
            // V8 only treats top-level variables as constants when they are declared with `const`.
            output: { topLevelVar: false },
        },
        minify: false,
    },
    test: { include: ['tests/**/*.test.ts'] },
});
