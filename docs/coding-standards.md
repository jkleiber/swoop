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
(first > second ? first : second) = stages[std::max(first, second)].parent;

// Yes
if (first > second) {
  first = stages[first].parent;
} else {
  second = stages[second].parent;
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

## Names

These rules are for C++.

Say what a thing is, not what symbol a textbook uses for it. Every variable, parameter and member has at least three
characters. The exceptions are loop counters called `i`, `j` or `k`, and `_` for a value that is not used.

```cpp
// No
const double t = (di + dv * m.resistance) / torque_per_amp;

// Yes
const double effort_weight =
    (current_weight + voltage_weight * motor.resistance) / torque_per_amp;
```

| Kind | Style | Example |
| --- | --- | --- |
| Type, enum value, template parameter | `CamelCase` | `RobotModel` |
| Function | `camelBack` | `findPath` |
| Variable, parameter, public member | `lower_case` | `segment_time` |
| Private member | `lower_case_` | `joint_count_` |
| Constant | `kCamelCase` | `kLimitTolerance` |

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
| C++ | Braces, one step per statement, names, layout with lines of up to 100 characters | `ctest` | `.tools/clang/bin/clang-format -i <files>` for layout; names by hand |
| TypeScript, JavaScript | Braces, one step per statement, layout | `npm test` or `npm run lint` | `npm run lint:fix` |
| Java | Braces, one step per statement except nested `? :` | `./gradlew build` | By hand |

The C++ checks use clang-format and clang-tidy, set up in `.clang-format` and `.clang-tidy`. Install them once with
`./scripts/setup-clang-tools.sh`, then run CMake again. Without them, CMake warns that the checks are off. Checking
`bindings/` also needs a JDK (`JAVA_HOME`) and Emscripten. Editors that use clangd
show the same problems as you type; see [Editor setup](../README.md#editor-setup).

Naming the parts of long expressions, blank lines, comments, units and file size are left to review.
