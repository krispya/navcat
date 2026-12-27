import { expect, test } from 'vitest';
import { transform } from '../vite/inline-constants';

const inline = (code: string) => transform(code, 'test.js');

test('writes the values of numeric constants', () => {
    expect(inline('const A = 2;\nconst B = A * 4 + (1 << 3);\nf(A + B, a[A]);')).toBe(
        'const A = 2;\nconst B = 2 * 4 + (1 << 3);\nf(2 + 16, a[2]);',
    );
    expect(inline('const A = 0x7fffffff;\nconst B = 0.5;\nf(A, B);')).toBe(
        'const A = 0x7fffffff;\nconst B = 0.5;\nf(2147483647, 0.5);',
    );
    // Without the brackets this would be `x--1`.
    expect(inline('const A = -1;\nf(x-A);')).toBe('const A = -1;\nf(x-(-1));');
});

test('keeps everything else', () => {
    for (const code of [
        "const A = 'text';\nf(A);",
        'let A = 1;\nf(A);',
        'const A = f();\ng(A);',
        'const A = -0;\nf(A);',
        'const A = 1 / 0;\nf(A);',
        'function f() { const A = 1; return A; }',
    ]) {
        expect(inline(code)).toBe(code);
    }
});

test('keeps the names that are not the constant', () => {
    expect(inline('const A = 1;\nconst o = { A, B: A, [A]: A, m() { return this.A + o.A + o[A]; } };')).toBe(
        'const A = 1;\nconst o = { A: 1, B: 1, [1]: 1, m() { return this.A + o.A + o[1]; } };',
    );
    expect(inline('const A = 1;\nA: for (;;) break A;\nexport { A, A as B };')).toBe(
        'const A = 1;\nA: for (;;) break A;\nexport { A, A as B };',
    );
    // A name that is declared twice could be either one.
    for (const code of [
        'const A = 1;\nfunction f(A) { return A; }',
        'const A = 1;\nfunction f() { const { A } = o; return A; }',
        'const A = 1;\nfunction f() { let A = 2; return A; }',
    ]) {
        expect(inline(code)).toBe(code);
    }
    expect(inline('const A = 1;\nconst { A: b } = o;\nf(A, b);')).toBe('const A = 1;\nconst { A: b } = o;\nf(1, b);');
});
