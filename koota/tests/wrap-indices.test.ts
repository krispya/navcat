import { expect, test } from 'vitest';
import { transform } from '../vite/wrap-indices';

const wrap = (code: string) => transform(code, 'test.ts');

test('wraps arithmetic in brackets', () => {
    expect(wrap('a[i * 4 + 1] = b[i];')).toBe('a[((i * 4 + 1) | 0)] = b[i];');
    expect(wrap("a[`x${i}`] = b['x' + i];")).toBe("a[`x${i}`] = b['x' + i];");
});

test('wraps the variables that are used in brackets', () => {
    expect(wrap('const at = i * 4; const size = i * 4; f(a[at], size);')).toBe(
        'const at = ((i * 4) | 0); const size = i * 4; f(a[at], size);',
    );
    expect(wrap('for (let i = 0; i < n; i++) f(a[i]);')).toBe('for (let i = 0; i < n; i = (i + 1) | 0) f(a[i]);');
    expect(wrap('for (let i = 0; i < n; i++) f(i);')).toBe('for (let i = 0; i < n; i++) f(i);');
    expect(wrap('let i = 0; i += SIZE - 1; f(a[i]);')).toBe('let i = 0; i = (i + (SIZE - 1)) | 0; f(a[i]);');
});

test('tells variables with the same name apart', () => {
    expect(wrap('{ let i = 0; i++; f(a[i]); } { let i = 0; i++; f(i); }')).toBe(
        '{ let i = 0; i = (i + 1) | 0; f(a[i]); } { let i = 0; i++; f(i); }',
    );
});

test('keeps the result of an expression', () => {
    expect(wrap('let i = 0; a[i++] = 1; f(a[i]);')).toBe('let i = 0; a[i++] = 1; f(a[i]);');
});

test('makes what is declared as int an integer', () => {
    expect(wrap('function f(count: int, scale: number) { return count * scale; }')).toBe(
        'function f(count: int, scale: number) { count = count | 0; return count * scale; }',
    );
    expect(wrap('const f = function (a: int, b: int) {a[b + 1] = 0;};')).toBe(
        'const f = function (a: int, b: int) { a = a | 0; b = b | 0;a[((b + 1) | 0)] = 0;};',
    );
    expect(wrap('const half: int = count - 1; const whole = count - 1;')).toBe(
        'const half: int = ((count - 1) | 0); const whole = count - 1;',
    );
    // A function without a block has no loop.
    expect(wrap('const f = (a: int) => a + 1;')).toBe('const f = (a: int) => a + 1;');
});
