// A Vite plugin that turns the functions at the top level of a bundle into constants.
//
// To V8, a declared function is a variable that could get another value. So code that calls one checks at every call that it is
// still the same function, even where the call was compiled into its caller. A constant can't change, and then the check is
// gone: `function f() {}` becomes `const f = function f() {};`.
//
// A declared function can be called before the line that it is on, and a constant can't. So a function stays as it is when
// code that runs before it, while the bundle loads, may call it: directly, or through the functions and classes that it uses.
// A method counts as called when its name is used as the name of a property, whatever the object is. A method that is only
// ever called through a computed name, like `object[name]()`, is not seen. The bundle then fails right when it loads, with
// an error about a function that is used before it is defined.
//
// Exported functions stay as they are too, because another file can call them at any time, and so do functions that get
// another value.
//
// No line moves, so source maps still lead to the right line without an update.

import { type Plugin, parseSync } from 'vite';

/** a syntax tree node of any type */
type Node = any;

export function constantFunctions(): Plugin {
    return {
        name: 'constant-functions',
        renderChunk(code, chunk) {
            return { code: transform(code, chunk.fileName), map: null };
        },
    };
}

export function transform(code: string, file: string): string {
    const { program, errors } = parseSync(file, code);
    if (errors.length > 0) throw new Error(`${file}: ${errors[0].message}`);
    const statements: Node[] = program.body;

    const functions = new Map<string, Node>();
    const classes = new Map<string, Node>();
    /** the methods of all classes by name */
    const methods = new Map<string, Node[]>();
    const kept = new Set<string>();
    for (const statement of statements) {
        if (statement.type === 'FunctionDeclaration') {
            // Declared twice.
            if (functions.has(statement.id.name)) kept.add(statement.id.name);
            functions.set(statement.id.name, statement);
        }
        for (const [name, declaration] of classesIn(statement)) {
            classes.set(name, declaration);
            for (const member of declaration.body.body) {
                if (member.type !== 'MethodDefinition' || member.computed || member.kind === 'constructor') continue;
                const name = member.key.name ?? String(member.key.value);
                methods.set(name, [...(methods.get(name) ?? []), member.value]);
            }
        }
        if (statement.type === 'ExportNamedDeclaration') {
            for (const specifier of statement.specifiers) kept.add(specifier.local.name);
        } else if (statement.type === 'ExportDefaultDeclaration' && statement.declaration.type === 'Identifier') {
            kept.add(statement.declaration.name);
        }
    }
    walkNames(program, [], (name, use) => {
        if (use === 'assigned') kept.add(name);
    });

    /** the functions that the code so far may call while the bundle loads, directly or through others */
    const called = new Set<string>();
    const constructed = new Set<Node>();
    const usedProperties = new Set<string>();
    const run = (node: Node) => {
        walkNames(node, [], (name, use) => {
            if (use === 'property') {
                // It may be a method of any class.
                if (usedProperties.has(name)) return;
                usedProperties.add(name);
                for (const method of methods.get(name) ?? []) run(method);
            } else if (functions.has(name) && !called.has(name)) {
                called.add(name);
                run(functions.get(name));
            } else if (classes.has(name)) construct(classes.get(name));
        });
    };
    /** What making an object of a class runs. */
    const construct = (declaration: Node) => {
        if (constructed.has(declaration)) return;
        constructed.add(declaration);
        for (const member of declaration.body.body) {
            const isMethod = member.type === 'MethodDefinition';
            // A method with a computed name can't be told apart by name, so it counts from here on.
            if (isMethod && (member.kind === 'constructor' || member.computed)) run(member.value);
            if (member.type === 'PropertyDefinition' && !member.static && member.value) run(member.value);
        }
    };
    /** What declaring a class runs: the parts that belong to the class itself. */
    const declare = (declaration: Node) => {
        if (declaration.superClass) run(declaration.superClass);
        for (const member of declaration.body.body) {
            if (member.type === 'StaticBlock') run(member);
            else if (member.computed) run(member.key);
            if (member.type === 'PropertyDefinition' && member.static && member.value) run(member.value);
        }
    };

    let result = '';
    let at = 0;
    for (const statement of statements) {
        const declarations = classesIn(statement);
        if (declarations.length > 0) {
            for (const [, declaration] of declarations) declare(declaration);
        } else if (statement.type !== 'FunctionDeclaration') {
            // Any name in code that runs now counts, also in a function that is only made here and called later.
            if (statement.type !== 'ImportDeclaration') run(statement);
        } else if (!kept.has(statement.id.name) && !called.has(statement.id.name)) {
            result += `${code.slice(at, statement.start)}const ${statement.id.name} = ${code.slice(statement.start, statement.end)};`;
            at = statement.end;
        }
    }
    return result + code.slice(at);
}

/** The classes that a statement declares, by name: `class A {}` and `var A = class {}`, which is how a bundler writes it. */
function classesIn(statement: Node): [name: string, declaration: Node][] {
    if (statement.type === 'ClassDeclaration') return [[statement.id.name, statement]];
    if (statement.type !== 'VariableDeclaration') return [];
    const isClasses = statement.declarations.every(
        ({ id, init }: Node) => id.type === 'Identifier' && init?.type === 'ClassExpression',
    );
    return isClasses ? statement.declarations.map(({ id, init }: Node) => [id.name, init]) : [];
}

/** How a name is used: as the name of a property, or as a variable of the top level that is read or gets a value. */
type Use = 'property' | 'variable' | 'assigned';

/**
 * Calls `visit` for the names in `node` that stand for a variable of the top level or for a property. `scopes` has the names
 * that the functions and blocks around the node declare.
 */
function walkNames(node: Node, scopes: Set<string>[], visit: (name: string, use: Use) => void, parent?: Node) {
    if (node.type === 'Identifier') {
        if (!isVariable(node, parent)) visit(node.name, 'property');
        else if (!isLabel(parent) && !scopes.some((scope) => scope.has(node.name))) {
            const isAssigned =
                (parent?.type === 'AssignmentExpression' && parent.left === node) || parent?.type === 'UpdateExpression';
            visit(node.name, isAssigned ? 'assigned' : 'variable');
        }
        return;
    }
    if (node.type === 'Literal' && typeof node.value === 'string') visit(node.value, 'property');
    const scope = declaredBy(node);
    if (scope) scopes.push(scope);
    for (const key in node) {
        const value = node[key];
        if (Array.isArray(value)) {
            for (const item of value) if (item && typeof item.type === 'string') walkNames(item, scopes, visit, node);
        } else if (value && typeof value.type === 'string') walkNames(value, scopes, visit, node);
    }
    if (scope) scopes.pop();
}

/** The names that a function, a block or a loop declares for the code inside it. */
function declaredBy(node: Node): Set<string> | undefined {
    const names = new Set<string>();
    const addStatements = (statements: Node[]) => {
        for (const statement of statements) {
            if (statement.type === 'VariableDeclaration') for (const { id } of statement.declarations) addNames(id, names);
            else if (/^(Function|Class)Declaration$/.test(statement.type)) names.add(statement.id.name);
        }
    };
    if (isFunction(node)) {
        if (node.id) names.add(node.id.name);
        for (const parameter of node.params) addNames(parameter, names);
        // `var` belongs to the function, wherever it is.
        const addVars = (inner: Node) => {
            if (inner !== node && isFunction(inner)) return;
            if (inner.type === 'VariableDeclaration' && inner.kind === 'var')
                for (const { id } of inner.declarations) addNames(id, names);
            for (const key in inner) {
                const value = inner[key];
                if (Array.isArray(value)) {
                    for (const item of value) if (item && typeof item.type === 'string') addVars(item);
                } else if (value && typeof value.type === 'string') addVars(value);
            }
        };
        addVars(node);
    } else if (node.type === 'BlockStatement' || node.type === 'StaticBlock') addStatements(node.body);
    else if (node.type === 'SwitchStatement') for (const { consequent } of node.cases) addStatements(consequent);
    else if (node.type === 'ForStatement' && node.init) addStatements([node.init]);
    else if ((node.type === 'ForInStatement' || node.type === 'ForOfStatement') && node.left) addStatements([node.left]);
    else if (node.type === 'CatchClause' && node.param) addNames(node.param, names);
    else if (node.type === 'ClassExpression' && node.id) names.add(node.id.name);
    else return undefined;
    return names;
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
}

/** Whether an identifier stands for a variable, and not for the name of a property. */
function isVariable(node: Node, parent: Node): boolean {
    if (!parent) return true;
    if (parent.type === 'MemberExpression') return parent.object === node || parent.computed;
    if (/^(Property|MethodDefinition|PropertyDefinition)$/.test(parent.type)) return parent.value === node || parent.computed;
    return true;
}

function isLabel(parent: Node): boolean {
    return /^(LabeledStatement|BreakStatement|ContinueStatement)$/.test(parent?.type);
}
