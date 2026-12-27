// A Vite plugin that makes array indices wrap around like 32-bit integers.
//
// V8 checks every `i * 16 + 3` for overflow, because the result could be too large for an integer. With `| 0` it doesn't have
// to. This adds it to the arithmetic in brackets, to variables that are used in brackets, and to the steps of loops, so that
// the source doesn't have to.
//
// A parameter that the source declares as `int` is an integer from the first line on: `function f(count: int)` starts with
// `count = count | 0`. Without that, V8 checks that it is one wherever a loop uses it. The arithmetic of a variable that is
// declared as `int` gets `| 0` as well.
//
// The results only differ for indices that aren't whole numbers below 2 ** 31, which no array has, and for values that are
// declared as `int` without being one. No line moves, so source maps still lead to the right line without an update.

import { type Plugin, parseSync } from 'vite';

/** a syntax tree node of any type */
type Node = any;
/** For every block the declarations in it by name, and the declarations of the variables that are used in brackets. */
type Scopes = { declarations: Map<Node, Map<string, Node>>; indices: Set<Node> };
type Visit = (node: Node, parents: Node[]) => void;

const ARITHMETIC = new Set(['+', '-', '*']);
/** the name of the type of whole numbers that fit in 32 bits */
const INT = 'int';

/** `include` tells which files to transform. */
export function wrapIndices(include: (file: string) => boolean): Plugin {
    return {
        name: 'wrap-indices',
        enforce: 'pre',
        transform(code, id) {
            const file = id.split('?')[0];
            if (!/\.[jt]s$/.test(file) || !include(file)) return;
            return { code: transform(code, file), map: null };
        },
    };
}

export function transform(code: string, file: string): string {
    const { program, errors } = parseSync(file, code);
    if (errors.length > 0) throw new Error(`${file}: ${errors[0].message}`);
    const scopes = findIndexVariables(program);
    /** text to insert at a position */
    const inserts: [position: number, order: number, text: string][] = [];
    const wrap = (node: Node) => {
        inserts.push([node.start, 0, '(('], [node.end, 1, ') | 0)']);
    };
    const replace: [start: number, end: number, text: string][] = [];
    walk(program, [], (node, parents) => {
        const parent = parents.at(-1);
        if (node.type === 'MemberExpression' && node.computed && isArithmetic(node.property)) wrap(node.property);
        if (node.type === 'VariableDeclarator' && node.init && isArithmetic(node.init)) {
            if (isIndex(scopes, node.id, parents) || isInt(node.id)) wrap(node.init);
        }
        if (
            /^(FunctionDeclaration|FunctionExpression|ArrowFunctionExpression)$/.test(node.type) &&
            node.body?.type === 'BlockStatement'
        ) {
            const integers = node.params.filter(isInt).map(({ name }: Node) => `${name} = ${name} | 0;`);
            // Before anything else that is inserted at the start of the body.
            if (integers.length > 0) inserts.push([node.body.start + 1, 2, ` ${integers.join(' ')}`]);
        }
        const isStatement = parent?.type === 'ExpressionStatement' || (parent?.type === 'ForStatement' && parent.update === node);
        if (!isStatement) return;
        if (node.type === 'UpdateExpression' && node.argument.type === 'Identifier') {
            if (!isIndex(scopes, node.argument, parents)) return;
            const { name } = node.argument;
            replace.push([node.start, node.end, `${name} = (${name} ${node.operator[0]} 1) | 0`]);
        } else if (node.type === 'AssignmentExpression' && node.left.type === 'Identifier') {
            if (!isIndex(scopes, node.left, parents)) return;
            const { name } = node.left;
            if (node.operator === '=' && isArithmetic(node.right)) wrap(node.right);
            else if (node.operator === '+=' || node.operator === '-=') {
                inserts.push([node.left.end, 0, ` = (${name} ${node.operator[0]} (`], [node.end, 1, ')) | 0']);
                replace.push([node.left.end, node.right.start, '']);
            }
        }
    });

    let result = '';
    let at = 0;
    const edits = [
        ...inserts.map(([position, order, text]) => ({ start: position, end: position, text, order })),
        ...replace.map(([start, end, text]) => ({ start, end, text, order: 0 })),
    ].sort((a, b) => a.start - b.start || b.order - a.order || a.end - b.end);
    for (const { start, end, text } of edits) {
        result += code.slice(at, start) + text;
        at = end;
    }
    return result + code.slice(at);
}

/** Whether a parameter or the name of a variable is declared as `int`. */
function isInt(node: Node): boolean {
    const type = node.type === 'Identifier' ? node.typeAnnotation?.typeAnnotation : undefined;
    return type?.type === 'TSTypeReference' && type.typeName.type === 'Identifier' && type.typeName.name === INT;
}

function isArithmetic(node: Node): boolean {
    return node.type === 'BinaryExpression' && ARITHMETIC.has(node.operator) && !hasText(node);
}

function hasText(node: Node): boolean {
    if (node.type === 'Literal') return typeof node.value === 'string';
    if (node.type === 'TemplateLiteral') return true;
    if (node.type === 'ParenthesizedExpression') return hasText(node.expression);
    return node.type === 'BinaryExpression' && (hasText(node.left) || hasText(node.right));
}

/** Finds the variables that are used in brackets. */
function findIndexVariables(program: Node): Scopes {
    const scopes: Scopes = { declarations: new Map(), indices: new Set() };
    const { declarations, indices } = scopes;
    walk(program, [], (node, parents) => {
        if (node.type !== 'VariableDeclarator' || node.id.type !== 'Identifier' || parents.at(-1).kind === 'var') return;
        const block = parents.findLast(({ type }) =>
            /^(BlockStatement|For(Of|In)?Statement|Program|SwitchStatement)$/.test(type),
        );
        if (!declarations.has(block)) declarations.set(block, new Map());
        declarations.get(block)!.set(node.id.name, node);
    });
    walk(program, [], (node, parents) => {
        if (node.type !== 'MemberExpression' || !node.computed) return;
        const use = (index: Node) => {
            if (index.type === 'Identifier') {
                const declaration = findDeclaration(scopes, index, [...parents, node]);
                if (declaration) indices.add(declaration);
            } else if (index.type === 'BinaryExpression' && ARITHMETIC.has(index.operator)) {
                use(index.left);
                use(index.right);
            } else if (index.type === 'ParenthesizedExpression') use(index.expression);
        };
        use(node.property);
    });
    return scopes;
}

function isIndex(scopes: Scopes, identifier: Node, parents: Node[]): boolean {
    return scopes.indices.has(findDeclaration(scopes, identifier, parents));
}

function findDeclaration(scopes: Scopes, { name }: Node, parents: Node[]): Node {
    for (let i = parents.length - 1; i >= 0; i--) {
        const declaration = scopes.declarations.get(parents[i])?.get(name);
        if (declaration) return declaration;
    }
    return undefined;
}

function walk(node: Node, parents: Node[], visit: Visit) {
    visit(node, parents);
    parents.push(node);
    for (const key in node) {
        const value = node[key];
        if (Array.isArray(value)) {
            for (const item of value) if (item && typeof item.type === 'string') walk(item, parents, visit);
        } else if (value && typeof value.type === 'string') walk(value, parents, visit);
    }
    parents.pop();
}
