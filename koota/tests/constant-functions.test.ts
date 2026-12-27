import { expect, test } from 'vitest';
import { transform } from '../vite/constant-functions';

const harden = (code: string) => transform(code, 'test.js');

test('turns the functions at the top level into constants', () => {
    expect(harden('function f(a) { return g(a); }\nasync function* g(a) { yield a; }\nf(1);')).toBe(
        'const f = function f(a) { return g(a); };\nconst g = async function* g(a) { yield a; };\nf(1);',
    );
    expect(harden('function f() { function inner() {} return inner; }')).toBe(
        'const f = function f() { function inner() {} return inner; };',
    );
});

test('keeps a function that code before it may call', () => {
    // Directly, through another function, and through a function that is only made there.
    for (const code of [
        'f();\nfunction f() {}',
        'const x = g();\nfunction f() {}\nfunction g() { return f(); }',
        'const later = () => f();\nfunction f() {}',
        'class A { static x = f(); }\nfunction f() {}',
        'class A { m() { f(); } }\nnew A().m();\nfunction f() {}',
    ]) {
        expect(harden(code)).toContain('\nfunction f() {}');
    }
    // Through what making an object runs, and through a method of that name.
    for (const code of [
        'class A { constructor() { f(); } }\nconst a = new A();\nfunction f() {}',
        'class A { x = f(); }\nclass B extends A {}\nconst b = new B();\nfunction f() {}',
        'var A = class { m() { f(); } };\nconst a = new A();\na.m();\nfunction f() {}',
        "class A { get m() { return f(); } }\nconst x = a['m'];\nfunction f() {}",
    ]) {
        expect(harden(code)).toContain('\nfunction f() {}');
    }
    // A method doesn't run when the class is declared or an object is made, and the name of a property is no call.
    expect(harden('class A { m() { f(); } }\nconst a = new A();\nfunction f() {}\na.m();')).toContain(
        '\nconst f = function f() {};',
    );
    expect(harden('var A = class { m() { f(); } };\nfunction f() {}')).toContain('\nconst f = function f() {};');
    expect(harden('const x = { f: 1 }.f;\nfunction f() {}')).toContain('\nconst f = function f() {};');
    // Neither is a variable of the same name inside a function or a block.
    for (const code of [
        'const g = (f) => f();',
        'const g = () => { let f = 1; return () => f; };',
        'const g = function f() { return f; };',
        'for (const f of []) f();',
        'try { g(); } catch (f) { f(); }',
        'const g = () => { if (g) { var f = 1; } return f; };',
        'f: for (;;) break f;',
        'const g = () => { let f = 1; f = 2; f++; };',
    ]) {
        expect(harden(`${code}\nfunction f() {}`)).toBe(`${code}\nconst f = function f() {};`);
    }
    expect(harden('const g = () => { { let f = 1; } return f(); };\nfunction f() {}')).toContain('\nfunction f() {}');
    expect(harden('const x = g();\nfunction f() {}\nfunction g() { return 1; }')).toBe(
        'const x = g();\nconst f = function f() {};\nfunction g() { return 1; }',
    );
});

test('keeps the functions that are exported, that get another value or that are declared twice', () => {
    for (const code of [
        'function f() {}\nexport { f };',
        'function f() {}\nexport { f as g };',
        'function f() {}\nexport default f;',
        'export function f() {}',
        'function f() {}\nf = null;',
        'function f() {}\nconst g = () => { f++; };',
        'function f() {}\nfunction f() {}',
    ]) {
        expect(harden(code)).toBe(code);
    }
});
