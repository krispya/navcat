import { expect, test } from 'vitest';
import { transform } from '../vite/table-loops';

const IMPORT = "import { overTables } from './tables';";
const RUN = "import { run as __run } from './tables';";
const harden = (code: string, options = {}) => transform(`${IMPORT}\n${code}`, 'test.ts', { copies: 2, ...options });

test('copies the function that makes the loops', () => {
    expect(harden('const loops = overTables([A], ({ a }) => {\n    return () => a[0];\n});')).toBe(
        `${IMPORT}\nconst loops = overTables([A], ({ a }) => {\n    return () => a[0];\n}, ({ a }) => {\n    return () => a[0];\n});`,
    );
    expect(transform(`${IMPORT}\nconst loops = overTables([A], (w) => w);`, 'test.ts')).toBe(
        `${IMPORT}\nconst loops = overTables([A], (w) => w, (w) => w, (w) => w, (w) => w);`,
    );
});

test('calls the loops through run', () => {
    const single = 'const loops = overTables([A], (w) => ({ fill(a) {}, clear() {} }));';
    expect(
        harden(`${single}\nfunction f(w) { const { fill } = loops(w); for (let z = 0; z < 4; z++) fill(z); }`, { copies: 1 }),
    ).toBe(
        `${IMPORT} ${RUN}\n${single}\nfunction f(w) { const { fill } = loops(w); for (let z = 0; z < 4; z++) __run(fill, z); }`,
    );
    expect(
        harden(`${single}\nfunction f(w) { const all = loops(w); all.fill(1); loops(w).fill(2); all.clear(); }`, { copies: 1 }),
    ).toBe(
        `${IMPORT} ${RUN}\n${single}\nfunction f(w) { const all = loops(w); __run(all.fill, 1); __run(loops(w).fill, 2); __run(all.clear); }`,
    );
    expect(
        harden('const row = overTables([A], (w) => (z) => z);\nfunction f(w) { const copy = row(w); return copy(1); }', {
            copies: 1,
        }),
    ).toBe(
        `${IMPORT} ${RUN}\nconst row = overTables([A], (w) => (z) => z);\nfunction f(w) { const copy = row(w); return __run(copy, 1); }`,
    );
});

test('leaves other calls alone', () => {
    const single =
        'const loops = overTables([A], (w) => { function fill(a) { return clear(a); } function clear(a) {} return { fill }; });';
    // Calls between the loops, other functions of the same name, too many arguments and the loops that are called directly.
    for (const code of [
        single,
        `${single}\nfunction f(w) { const { fill } = loops(w); }\nfunction g(fill) { fill(1); }`,
        `${single}\nfunction f(w) { const { fill } = loops(w); fill(1, 2, 3, 4, 5, 6, 7); fill(...w); }`,
    ]) {
        expect(harden(code, { copies: 1 })).toBe(`${IMPORT}\n${code}`);
    }
    const code = `${single}\nfunction f(w) { const { fill } = loops(w); fill(1); }`;
    expect(harden(code, { copies: 1, isCalledDirectly: (name: string) => name === 'fill' })).toBe(`${IMPORT}\n${code}`);
});

test('reads the variables of the maker first in every loop', () => {
    const maker = (loops: string) =>
        `const loops = overTables([A], ({ a, b: c }) => {\n    const d = new Int32Array(4);\n${loops}\n});`;
    const loop = (body: string) => `    function loop(n) {${body}}`;
    const body = ' for (let i = 0; i < n; i++) a[i] = c[i] + d[0]; ';
    expect(harden(maker(loop(body)), { copies: 1 })).toBe(
        `${IMPORT}\n${maker(loop(` const __ws_a = a, __ws_c = c, __ws_d = d; { const a = __ws_a, c = __ws_c, d = __ws_d;${body}}`))}`,
    );
    // Every copy has them.
    expect(harden(maker(loop(body))).match(/const __ws_a = a/g)).toHaveLength(2);
    // Not in a function that has a variable of the same name, that doesn't use any, or that is inside another one.
    for (const other of [
        '    function other(a) { return a + helper(); }\n    function helper() { return 1; }',
        '    function other() { const { c } = this; return c.b; }',
        '    const other = () => a[0];',
    ]) {
        expect(harden(maker(other), { copies: 1 })).toBe(`${IMPORT}\n${maker(other)}`);
    }
    expect(harden(maker('    function outer() { return () => a[0]; }'), { copies: 1 })).toBe(
        `${IMPORT}\n${maker('    function outer() { const __ws_a = a; { const a = __ws_a; return () => a[0]; }}')}`,
    );
});

test('calls a loop of the loops by part once per copy', () => {
    const dispatch = (code: string) => harden(code, { copies: 3, holders: ['loopsOf'] });
    const maker = 'const loops = overTables([A], (w) => w, (w) => w, (w) => w);';
    const call = '__ws_part.cast(a, b)';
    expect(dispatch('const loops = overTables([A], (w) => w);\nfunction f(n, a, b) { return loopsOf(n).ray.cast(a, b); }')).toBe(
        `${IMPORT}\n${maker}\nfunction f(n, a, b) { { const __ws_part = loopsOf(n).ray; switch (__ws_part.copy) { case 0: return ${call}; case 1: return ${call}; default: return ${call}; } } }`,
    );
    // A call that returns nothing, and one over several lines: the lines stay where they are.
    expect(
        dispatch('const loops = overTables([A], (w) => w);\nfunction f(n, a, b) { loopsOf(n).ray.cast(\n    a,\n    b,\n); }'),
    ).toBe(
        `${IMPORT}\n${maker}\nfunction f(n, a, b) { { const __ws_part = loopsOf(n).ray; switch (__ws_part.copy) { case 0: __ws_part.cast(\n    a,\n    b,\n); break; case 1: __ws_part.cast( a, b, ); break; default: __ws_part.cast( a, b, ); break; } } }`,
    );
    // Other functions, and calls that are a part of a statement.
    const others = 'function f(n, a) { other(n).ray.cast(a); if (loopsOf(n).ray.cast(a)) return; }';
    expect(dispatch(`const loops = overTables([A], (w) => w);\n${others}`)).toBe(`${IMPORT}\n${maker}\n${others}`);
});
