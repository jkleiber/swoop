# Coding standards

These apply to all code in the repository: C++, TypeScript, JavaScript and Java. When a rule is added or
changed, update this file, and add an automatic check if a tool offers one.

## Braces

Every `if`, `else` and loop has braces, with its body on its own line.

```cpp
// No
if (path.empty()) return {};

// Yes
if (path.empty()) {
  return {};
}
```

## One step per statement

Do not nest `? :` or assign inside an expression. Name the parts of a long condition or formula.

```cpp
// No
(a > b ? a : b) = stages[std::max(a, b)].parent;

// Yes
if (a > b) {
  a = stages[a].parent;
} else {
  b = stages[b].parent;
}
```

## Blank lines between blocks

Put a blank line between blocks of code that do different things, so that each step can be seen at a glance.

## Comments

A comment tells the reader something the code does not: a reason, a unit, a threshold, an assumption, or a
step that is not obvious. Be concise and say exactly what happens.

| Problem | No | Yes |
| --- | --- | --- |
| Only labels the code | `// Joint limits and motors.` above a loop over the joints | No comment |
| Vague | `// Give up if it stays stuck.` | `// Stop after 4 iterations in a row without a 20% reduction in violation.` |

## Units

Give the unit of every number in the documentation, or say that it has none. Code uses SI units and radians; note
the unit of a constant or field where its name and type do not make it clear.

## Files

Give each file one job, and split it when it takes on a second. C++ headers go in
`core/include/swoop/`, or its `internal/` folder if they are not for users of the library. A header says what each
function promises, and helpers used by one file stay in that file's unnamed namespace.

## Automatic checks

| | Checks | Run by | Fix with |
| --- | --- | --- | --- |
| C++ | Braces, layout | `ctest`, if clang-format is installed | `clang-format -i <files>` |
| TypeScript, JavaScript | Braces, one step per statement, layout | `npm test` or `npm run lint` | `npm run lint:fix` |
| Java | Braces, one step per statement except nested `? :` | `./gradlew build` | By hand |

Naming long expressions, blank lines, comments, units and file size are left to review.
