// A Vite plugin that prepares the loops over the columns of tables for V8, so that the source can stay plain.
//
// Copies. V8 compiles a function for the exact arrays it closes over, but only while there is one closure of it. The columns of
// a second world, or of a table that has grown, would get the slow, general code. So this repeats the function in
// `overTables(traits, function)`, which makes the loops: every copy is a different function to V8, and each of the first few
// sets of columns gets its own.
//
// Calls. The first compiler of V8 puts a small function into the code of its caller, where a loop loses the code that was
// compiled for its arrays. So this turns the calls of the loops from the outside, `loop(a, b)`, into `run(loop, a, b)`. See
// `run` in the module of `overTables`.
//
// Captures. Inside a loop, V8 only half knows an array that a function closes over: it knows which array it is, but looks up
// its length and where its memory is at every access. It knows all of it for a variable that was read before the loops. So
// every loop function starts by reading the variables of its maker that it uses, into constants of the same name.
//
// Dispatch. A query is one function for all worlds, and it calls a loop of whichever copy the world of the call has. From the
// second copy on, V8 no longer knows what that call calls, so it can't put the loop into the query, which takes as long as some
// of the short queries do. So a statement that only calls a loop, `return loopsOf(navMesh).part.loop(a, b)`, becomes a switch
// over the copy with the same call in every case: each of those calls only ever calls the loop of one copy. `overTables` writes
// the copy into the loops it makes. `holders` names the functions that return the loops by part, like `loopsOf` here.
//
// No line moves, so source maps still lead to the right line without an update.

import { type Plugin, parseSync } from 'vite';

/** a syntax tree node of any type */
type Node = any;
type Edit = [start: number, end: number, text: string];
/** a name that holds loops, inside the function from `start` to `end` */
type Binding = { name: string; start: number; end: number };

const FACTORY = 'overTables';
const RUN = '__run';
/** in front of the name of a variable of a maker, for the copy that a loop function reads first */
const CAPTURE = '__ws_';
/** the loops that a statement calls one of, for the switch over their copy */
const PART = '__ws_part';
/** the most arguments that `run` passes on */
const MAX_ARGUMENTS = 6;

export type Options = {
    /** All columns after the first `copies` sets share the loops of the last. */
    copies?: number;
    /** Tells which loops to keep as plain calls, by name: the ones that are called many times per row. */
    isCalledDirectly?: (name: string) => boolean;
    /** The names of the functions that return loops by part. A statement that only calls a loop of one gets a call per copy. */
    holders?: string[];
};

/** `include` tells which files to transform. */
export function tableLoops(include: (file: string) => boolean, options: Options = {}): Plugin {
    return {
        name: 'table-loops',
        enforce: 'pre',
        transform(code, id) {
            const file = id.split('?')[0];
            if (!/\.[jt]s$/.test(file) || !include(file) || !code.includes(FACTORY)) return;
            return { code: transform(code, file, options), map: null };
        },
    };
}

export function transform(
    code: string,
    file: string,
    { copies = 4, isCalledDirectly = () => false, holders = [] }: Options = {},
): string {
    const { program, errors } = parseSync(file, code);
    if (errors.length > 0) throw new Error(`${file}: ${errors[0].message}`);

    /** the names of the functions that `overTables` returned */
    const factories = new Set<string>();
    /** the functions given to `overTables`, which make the loops */
    const makers: Node[] = [];
    walk(program, [], (node) => {
        if (node.type !== 'VariableDeclarator' || node.id.type !== 'Identifier' || !isCallOf(node.init, FACTORY)) return;
        factories.add(node.id.name);
        if (node.init.arguments.length === 2) makers.push(node.init.arguments[1]);
    });
    const isLoops = (node: Node) =>
        node?.type === 'CallExpression' && node.callee.type === 'Identifier' && factories.has(node.callee.name);

    // The variables that hold loops: `const loops = factory(world)` and `const { loop } = factory(world)`.
    const bindings: Binding[] = [];
    walk(program, [], (node, parents) => {
        if (node.type !== 'VariableDeclarator' || !isLoops(node.init)) return;
        const scope = parents.findLast(({ type }) => /Function|Program|MethodDefinition/.test(type));
        const add = (name: string) => bindings.push({ name, start: scope.start, end: scope.end });
        if (node.id.type === 'Identifier') add(node.id.name);
        else if (node.id.type === 'ObjectPattern') {
            for (const property of node.id.properties) if (property.value?.type === 'Identifier') add(property.value.name);
        }
    });
    const holdsLoops = (node: Node) =>
        node.type === 'Identifier' &&
        bindings.some(({ name, start, end }) => name === node.name && node.start >= start && node.end <= end);

    const edits: Edit[] = [];
    for (const maker of makers) {
        const captures = readCapturesFirst(maker);
        edits.push(...captures);
        const text = applyEdits(code, captures, maker.start, maker.end);
        edits.push([maker.end, maker.end, `, ${text}`.repeat(copies - 1)]);
    }

    let hasCalls = false;
    walk(program, [], (node) => {
        if (node.type !== 'CallExpression' || makers.some(({ start, end }) => node.start >= start && node.end <= end)) return;
        const { callee } = node;
        const isMember = callee.type === 'MemberExpression' && !callee.computed;
        const isLoop = holdsLoops(callee) || (isMember && (holdsLoops(callee.object) || isLoops(callee.object)));
        if (!isLoop || isCalledDirectly(isMember ? callee.property.name : callee.name)) return;
        if (node.arguments.length > MAX_ARGUMENTS || node.arguments.some(({ type }: Node) => type === 'SpreadElement')) return;
        const bracket = code.indexOf('(', callee.end);
        edits.push([callee.start, callee.start, `${RUN}(`], [bracket, bracket + 1, node.arguments.length > 0 ? ', ' : '']);
        hasCalls = true;
    });
    if (hasCalls) {
        // From the module that the loops are made with.
        const source: Node = program.body.find(
            (statement: Node) =>
                statement.type === 'ImportDeclaration' &&
                statement.specifiers.some((specifier: Node) => specifier.imported?.name === FACTORY),
        );
        if (!source) throw new Error(`${file}: there is no import of ${FACTORY} to import run from`);
        edits.push([source.end, source.end, ` import { run as ${RUN} } from ${source.source.raw};`]);
    }

    walk(program, [], (node) => {
        if (node.type !== 'ReturnStatement' && node.type !== 'ExpressionStatement') return;
        const call = node.type === 'ReturnStatement' ? node.argument : node.expression;
        if (call?.type !== 'CallExpression' || !isMemberOf(call.callee) || !isMemberOf(call.callee.object)) return;
        const part = call.callee.object;
        if (!holders.some((name) => isCallOf(part.object, name))) return;
        // The call is repeated on the line of the statement. A comment in it would end at the end of its line.
        const text = `${PART}.${code.slice(call.callee.property.start, call.end)}`;
        if (text.includes('//')) return;
        const first = node.type === 'ReturnStatement' ? `return ${text};` : `${text}; break;`;
        // Only the first call keeps its lines.
        const other = first.replace(/\s*\n\s*/g, ' ');
        let cases = `case 0: ${first}`;
        for (let copy = 1; copy < copies - 1; copy++) cases += ` case ${copy}: ${other}`;
        const loops = code.slice(part.start, part.end);
        const dispatch = `{ const ${PART} = ${loops}; switch (${PART}.copy) { ${cases} default: ${other} } }`;
        edits.push([node.start, node.end, dispatch]);
    });

    return applyEdits(code, edits, 0, code.length);
}

/** The code from `from` to `to` with the edits, which all have to be inside it. */
function applyEdits(code: string, edits: Edit[], from: number, to: number): string {
    let result = '';
    let at = from;
    // Edits at the same position stay in the order they were made in.
    for (const [start, end, text] of [...edits].sort((a, b) => a[0] - b[0] || a[1] - b[1])) {
        result += code.slice(at, start) + text;
        at = end;
    }
    return result + code.slice(at, to);
}

/**
 * The edits that make every function in a maker read the variables of the maker that it uses before anything else:
 * `function loop() { const __ws_a = a; { const a = __ws_a; ... } }`. The block is there to give the constant the same name.
 */
function readCapturesFirst(maker: Node): Edit[] {
    const edits: Edit[] = [];
    if (!isFunction(maker)) return edits;
    // The parameters, and the constants that aren't functions. Other variables can change.
    const names = new Set<string>();
    for (const parameter of maker.params) if (parameter.type !== 'Identifier') addNames(parameter, names);
    const statements: Node[] = maker.body.type === 'BlockStatement' ? maker.body.body : [];
    for (const statement of statements) {
        if (statement.type !== 'VariableDeclaration' || statement.kind !== 'const') continue;
        for (const { id, init } of statement.declarations) if (!isFunction(init)) addNames(id, names);
    }
    if (names.size === 0) return edits;

    // The functions right inside the maker. The ones inside those can use the constants of the function around them.
    const visit = (node: Node, parents: Node[]) => {
        if (!isFunction(node) || node === maker || parents.findLast(isFunction) !== maker) return;
        if (node.body?.type !== 'BlockStatement') return;
        const used = new Set<string>();
        const declared = new Set<string>();
        walk(node, [], (inner, innerParents) => {
            const parent = innerParents.at(-1);
            if (inner.type === 'Identifier' && isRead(inner, parent)) used.add(inner.name);
            if (isFunction(inner)) {
                if (inner.id) declared.add(inner.id.name);
                for (const parameter of inner.params) addNames(parameter, declared);
            } else if (inner.type === 'VariableDeclarator') addNames(inner.id, declared);
            else if (inner.type === 'CatchClause' && inner.param) addNames(inner.param, declared);
            else if (inner.type === 'ClassDeclaration' && inner.id) declared.add(inner.id.name);
        });
        // A function with a variable of the same name is left alone, wherever in it the variable is.
        const captures = [...names].filter((name) => used.has(name) && !declared.has(name));
        if (captures.length === 0) return;
        const outer = captures.map((name) => `${CAPTURE}${name} = ${name}`).join(', ');
        const inner = captures.map((name) => `${name} = ${CAPTURE}${name}`).join(', ');
        edits.push([node.body.start + 1, node.body.start + 1, ` const ${outer}; { const ${inner};`]);
        edits.push([node.body.end - 1, node.body.end - 1, '}']);
    };
    walk(maker, [], visit);
    return edits;
}

function isFunction(node: Node): boolean {
    return /^(FunctionDeclaration|FunctionExpression|ArrowFunctionExpression)$/.test(node?.type);
}

/** Adds the names that a parameter or the left side of a declaration declares. */
function addNames(pattern: Node, names: Set<string>) {
    if (!pattern) return;
    if (pattern.type === 'Identifier') names.add(pattern.name);
    else if (pattern.type === 'ObjectPattern')
        for (const property of pattern.properties) addNames(property.value ?? property.argument, names);
    else if (pattern.type === 'ArrayPattern') for (const element of pattern.elements) addNames(element, names);
    else if (pattern.type === 'AssignmentPattern') addNames(pattern.left, names);
    else if (pattern.type === 'RestElement') addNames(pattern.argument, names);
    else if (pattern.type === 'TSParameterProperty') addNames(pattern.parameter, names);
}

/** Whether an identifier stands for a variable, and not for the name of a property or a label. */
function isRead(node: Node, parent: Node): boolean {
    if (!parent) return true;
    if (parent.type === 'MemberExpression') return parent.object === node || parent.computed;
    if (parent.type === 'Property' || parent.type === 'MethodDefinition' || parent.type === 'PropertyDefinition') {
        return parent.value === node || parent.computed;
    }
    return !/^(LabeledStatement|BreakStatement|ContinueStatement)$/.test(parent.type);
}

/** Whether a node is `object.name`. */
function isMemberOf(node: Node): boolean {
    return node.type === 'MemberExpression' && !node.computed;
}

function isCallOf(node: Node, name: string): boolean {
    return node?.type === 'CallExpression' && node.callee.type === 'Identifier' && node.callee.name === name;
}

function walk(node: Node, parents: Node[], visit: (node: Node, parents: Node[]) => void) {
    visit(node, parents);
    parents.push(node);
    for (const key in node) {
        // Names in types aren't variables.
        if (key === 'typeAnnotation' || key === 'returnType' || key === 'typeParameters' || key === 'typeArguments') continue;
        const value = node[key];
        if (Array.isArray(value)) {
            for (const item of value) if (item && typeof item.type === 'string') walk(item, parents, visit);
        } else if (value && typeof value.type === 'string') walk(value, parents, visit);
    }
    parents.pop();
}
