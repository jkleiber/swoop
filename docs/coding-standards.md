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

Say what a thing is, not what symbol a textbook uses for it. Every variable, parameter and member has at least three
characters. The exceptions are:

- loop counters called `i`, `j` or `k`
- the coordinates `x`, `y` and `z` in TypeScript, JavaScript and Java
- `_` for an unused part of a C++ structured binding; leave an unused C++ parameter unnamed
- `_` for an unused TypeScript or JavaScript parameter, and the page helpers `$` and `el`

```cpp
// No
const double t = (di + dv * m.resistance) / torque_per_amp;

// Yes
const double effort_weight =
    (current_weight + voltage_weight * motor.resistance) / torque_per_amp;
```

C++ also uses these styles. The other languages keep their usual ones.

| Kind | Style | Example |
| --- | --- | --- |
| Type, enum value, template parameter | `CamelCase` | `RobotModel` |
| Function | `camelBack` | `findPath` |
| Variable, parameter, public member | `lower_case` | `segment_time` |
| Private member | `lower_case_` | `joint_count_` |
| `constexpr`, or constant outside a function | `kCamelCase` | `kLimitTolerance` |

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
| C++ | Braces, one step per statement, names, layout with lines of up to 100 characters | `ctest` | `.tools/clang/bin/clang-format -i <files>` for layout; the rest by hand |
| TypeScript, JavaScript | Braces, one step per statement, names, layout with lines of up to 160 characters | `npm test` or `npm run lint` | `npm run lint:fix` for layout; the rest by hand |
| Java | Braces, one step per statement, names | `./gradlew build` | By hand |

The C++ checks use clang-format and clang-tidy, set up in `.clang-format` and `.clang-tidy`. Install them once with
`./scripts/setup-clang-tools.sh`, then run CMake again. Without them, CMake warns that the checks are off. Checking
`bindings/jni` also needs a JDK. Checking `bindings/wasm` needs Emscripten, and does not work on macOS.

Editors that use clangd show most of these problems as you type, but `ctest` is the full check. See
[Editor setup](../README.md#editor-setup).

### Before each commit

`./scripts/setup-hooks.sh` makes git run the quick checks before each commit. It has to be run once in each clone. The
checks depend on which files are being committed:

- **C++**: the build, unit tests and formatting, and clang-tidy on the `.cpp` files being committed
- **Java**: Checkstyle
- **Visualizer**: Biome, types and the tests that need no browser

A check whose tools are not set up is skipped with a message. `git commit --no-verify` skips them all.

### On pull requests

`.github/workflows/checks.yml` runs all of these checks and every test on each pull request. Its last job,
"All checks", passes only if every other job does, so it is the only one that GitHub has to require before merging.
To add another kind of test, such as simulation, add a job and list it under `needs` in "All checks".

### Left to review

No tool checks blank lines, comments, units, file size, or whether the parts of a long expression have names. In
TypeScript and JavaScript, short member names and `one = two = 3` also go unnoticed.
