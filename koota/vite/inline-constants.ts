// A Vite plugin that writes the value of a numeric constant where its name is used.
//
// V8 reads a top-level `const` from the module's context, and the instruction for that grows with the number of top-level
// names in the bundle. A function that V8 would compile into its caller in a small bundle can pass the size limit for that
// in a large one. A number in place of the name always takes the same one or two bytes, in any bundle.
//
// This runs on the finished bundle, where every top-level name is unique. No line moves, so source maps still lead to the
// right line without an update.

import { type Plugin, parseSync } from 'vite';

/** a syntax tree node of any type */
type Node = any;
type Visit = (node: Node, parent: Node | undefined, key: string) => void;

type Operation = (a: number, b: number) => number;

const BINARY: Record<string, Operation> = {
    '+': (a, b) => a + b,
    '-': (a, b) => a - b,
    '*': (a, b) => a * b,
    '/': (a, b) => a / b,
    '%': (a, b) => a % b,
    '**': (a, b) => a ** b,
    '<<': (a, b) => a << b,
    '>>': (a, b) => a >> b,
    '>>>': (a, b) => a >>> b,
    '&': (a, b) => a & b,
    '|': (a, b) => a | b,
    '^': (a, b) => a ^ b,
};

const UNARY: Record<string, (a: number) => number> = { '-': (a) => -a, '+': (a) => a, '~': (a) => ~a };

export function inlineConstants(): Plugin {
    return {
        name: 'inline-constants',
        renderChunk(code, chunk) {
            return { code: transform(code, chunk.fileName), map: null };
        },
    };
}

export function transform(code: string, file: string): string {
    const { program, errors } = parseSync(file, code);
    if (errors.length > 0) throw new Error(`${file}: ${errors[0].message}`);
    const constants = findConstants(program);
    const edits: [start: number, end: number, text: string][] = [];
    walk(program, undefined, '', (node, parent, key) => {
        if (node.type !== 'Identifier' || !constants.has(node.name) || !isRead(parent, key)) return;
        const value = constants.get(node.name)!;
        // Without the brackets `a-NAME` would become `a--1`.
        const text = value < 0 ? `(${value})` : `${value}`;
        const isShorthand = parent.type === 'Property' && parent.shorthand;
        edits.push([node.start, node.end, isShorthand ? `${node.name}: ${text}` : text]);
    });

    let result = '';
    let at = 0;
    for (const [start, end, text] of edits.sort((a, b) => a[0] - b[0])) {
        result += code.slice(at, start) + text;
        at = end;
    }
    return result + code.slice(at);
}

/** The top-level constants that are numbers, by name. Leaves out every name that is declared more than once in the file. */
function findConstants(program: Node): Map<string, number> {
    const constants = new Map<string, number>();
    for (const statement of program.body) {
        const declaration = statement.type === 'ExportNamedDeclaration' ? statement.declaration : statement;
        if (declaration?.type !== 'VariableDeclaration' || declaration.kind !== 'const') continue;
        for (const { id, init } of declaration.declarations) {
            if (id.type !== 'Identifier' || !init) continue;
            const value = evaluate(init, constants);
            // The text of -0 is "0", and there is no text for the others.
            if (value !== undefined && Number.isFinite(value) && !Object.is(value, -0)) constants.set(id.name, value);
        }
    }
    const counts = new Map<string, number>();
    walk(program, undefined, '', (node, parent, key) => {
        if (node.type !== 'Identifier' || !constants.has(node.name) || !isDeclared(parent, key)) return;
        counts.set(node.name, (counts.get(node.name) ?? 0) + 1);
    });
    for (const [name, count] of counts) if (count > 1) constants.delete(name);
    return constants;
}

/** The value of an expression of numbers and known constants, or `undefined`. */
function evaluate(node: Node, constants: Map<string, number>): number | undefined {
    if (node.type === 'Literal') return typeof node.value === 'number' ? node.value : undefined;
    if (node.type === 'Identifier') return constants.get(node.name);
    if (node.type === 'ParenthesizedExpression') return evaluate(node.expression, constants);
    if (node.type === 'UnaryExpression' && node.operator in UNARY) {
        const value = evaluate(node.argument, constants);
        return value === undefined ? undefined : UNARY[node.operator](value);
    }
    if (node.type === 'BinaryExpression' && node.operator in BINARY) {
        const left = evaluate(node.left, constants);
        const right = evaluate(node.right, constants);
        return left === undefined || right === undefined ? undefined : BINARY[node.operator](left, right);
    }
    return undefined;
}

/** Whether an identifier gives a name to something: a variable, a parameter, a function, a class or an import. */
function isDeclared(parent: Node, key: string): boolean {
    switch (parent.type) {
        case 'VariableDeclarator':
            return key === 'id';
        case 'FunctionDeclaration':
        case 'FunctionExpression':
        case 'ArrowFunctionExpression':
            return key === 'id' || key === 'params';
        case 'ClassDeclaration':
        case 'ClassExpression':
            return key === 'id';
        case 'CatchClause':
            return key === 'param';
        case 'ImportSpecifier':
        case 'ImportDefaultSpecifier':
        case 'ImportNamespaceSpecifier':
            return key === 'local';
        // The parts of a pattern.
        case 'ArrayPattern':
        case 'RestElement':
            return true;
        case 'AssignmentPattern':
            return key === 'left';
        // A property of an object and of a pattern are the same type of node. The walk marks the ones of objects.
        case 'Property':
            return key === 'value' && !parent.inObject;
        default:
            return false;
    }
}

/** Whether an identifier reads the variable of its name. */
function isRead(parent: Node, key: string): boolean {
    if (isDeclared(parent, key)) return false;
    switch (parent.type) {
        case 'MemberExpression':
            return key === 'object' || parent.computed;
        case 'Property':
        case 'MethodDefinition':
        case 'PropertyDefinition':
            return key === 'value' || parent.computed;
        case 'ExportSpecifier':
        case 'ImportSpecifier':
        case 'LabeledStatement':
        case 'BreakStatement':
        case 'ContinueStatement':
        case 'MetaProperty':
            return false;
        // A constant can't be assigned to, so this only keeps the code as it is when it is wrong.
        case 'AssignmentExpression':
            return key === 'right';
        case 'UpdateExpression':
            return false;
        default:
            return true;
    }
}

function walk(node: Node, parent: Node | undefined, key: string, visit: Visit) {
    if (node.type === 'ObjectExpression') for (const property of node.properties) property.inObject = true;
    if (parent) visit(node, parent, key);
    for (const name in node) {
        const value = node[name];
        if (Array.isArray(value)) {
            for (const item of value) if (item && typeof item.type === 'string') walk(item, node, name, visit);
        } else if (value && typeof value.type === 'string') walk(value, node, name, visit);
    }
}
