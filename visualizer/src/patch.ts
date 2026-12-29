// Edits JSON text in place, so that comments and formatting survive and a file
// under version control shows only what really changed.
import { type Node, parse, parseTree } from 'jsonc-parser';

type Json = null | boolean | number | string | Json[] | { [key: string]: Json };
type Path = (string | number)[];

const isObject = (value: unknown): value is Record<string, Json> => typeof value === 'object' && value !== null && !Array.isArray(value);

function equal(left: unknown, right: unknown): boolean {
  if (Array.isArray(left) && Array.isArray(right)) {
    return left.length === right.length && left.every((item, i) => equal(item, right[i]));
  }
  if (isObject(left) && isObject(right)) {
    const keys = Object.keys(left);
    return keys.length === Object.keys(right).length && keys.every((key) => key in right && equal(left[key], right[key]));
  }
  return left === right;
}

/** One line, spaced like the example files. */
function format(value: Json): string {
  if (Array.isArray(value)) {
    return `[${value.map(format).join(', ')}]`;
  }
  if (isObject(value)) {
    const fields = Object.entries(value).map(([key, field]) => `${JSON.stringify(key)}: ${format(field)}`);
    return fields.length ? `{ ${fields.join(', ')} }` : '{}';
  }
  return JSON.stringify(value);
}

const end = (node: Node) => node.offset + node.length;
const splice = (text: string, start: number, stop: number, insert = '') => text.slice(0, start) + insert + text.slice(stop);

const keyOf = (property: Node) => property.children![0].value;

function find(text: string, path: Path): Node {
  let node = parseTree(text)!;
  for (const step of path) {
    if (typeof step === 'number') {
      node = node.children![step];
    } else {
      const property = node.children!.find((child) => keyOf(child) === step)!;
      node = property.children![1];
    }
  }
  return node;
}

/** Position of the comma after `offset`, looking past spaces and comments, or -1. */
function commaAfter(text: string, offset: number) {
  const gap = /^(?:\s|\/\/[^\n]*|\/\*[\s\S]*?\*\/)*/.exec(text.slice(offset))![0].length;
  return text[offset + gap] === ',' ? offset + gap : -1;
}

const lineBreakOf = (text: string) => (text.includes('\r\n') ? '\r\n' : '\n');
const lineStart = (text: string, offset: number) => text.lastIndexOf('\n', offset - 1) + 1;
const lineEnd = (text: string, offset: number) => {
  const lineFeed = text.indexOf('\n', offset);
  if (lineFeed < 0) {
    return text.length;
  }
  return text[lineFeed - 1] === '\r' ? lineFeed - 1 : lineFeed;
};
const startsLine = (text: string, offset: number) => /^\s*$/.test(text.slice(lineStart(text, offset), offset));
const indentAt = (text: string, offset: number) => /^[ \t]*/.exec(text.slice(lineStart(text, offset)))![0];

/** Adds the first item of an array or object, after any comments in it. */
function fill(text: string, parent: Node, item: string): string {
  const start = parent.offset + 1;
  const inside = text.slice(start, end(parent) - 1);
  const comments = inside.trim();
  if (!comments) {
    return splice(text, parent.offset, end(parent), parent.type === 'array' ? `[${item}]` : `{ ${item} }`);
  }

  const afterComments = start + inside.trimEnd().length;
  if (!inside.includes('\n')) {
    return splice(text, afterComments, afterComments, ` ${item}`);
  }

  // Line up with the first comment. If that is on the line of the bracket, indent by one more step.
  const firstComment = start + inside.indexOf(comments);
  let indent = indentAt(text, firstComment);
  if (!startsLine(text, firstComment)) {
    indent += '  ';
  }
  return splice(text, afterComments, afterComments, `${lineBreakOf(text)}${indent}${item}`);
}

/** Adds an array item or `"key": value` after the last one. */
function append(text: string, path: Path, item: string): string {
  const parent = find(text, path);
  const last = parent.children!.at(-1);
  if (!last) {
    return fill(text, parent, item);
  }

  if (commaAfter(text, end(last)) < 0) {
    text = splice(text, end(last), end(last), ',');
  }
  const comma = commaAfter(text, end(last)) + 1;

  // A list written on one line stays on one line.
  if (!startsLine(text, last.offset)) {
    return splice(text, comma, comma, ` ${item}`);
  }

  // Leave a comment at the end of the line with the item it describes.
  const rest = text.slice(comma, lineEnd(text, comma));
  const insertAt = /^\s*(\/\/.*|\/\*.*\*\/\s*)?$/.test(rest) ? lineEnd(text, comma) : comma;

  return splice(text, insertAt, insertAt, `${lineBreakOf(text)}${indentAt(text, last.offset)}${item}`);
}

function remove(text: string, path: Path, index: number): string {
  const { children } = find(text, path);
  const node = children![index];
  const comma = commaAfter(text, end(node));
  let start = node.offset;
  let stop = comma < 0 ? end(node) : comma + 1;

  // The comma before the last item goes with it.
  const isLast = index === children!.length - 1;
  const commaBefore = index > 0 && isLast ? commaAfter(text, end(children![index - 1])) : -1;

  const rest = text.slice(stop, lineEnd(text, stop));
  if (startsLine(text, start) && /^\s*(\/\/.*)?$/.test(rest)) {
    // Alone on its line: remove the whole line, with the comment that describes it and its line break.
    start = lineStart(text, start);
    stop = text.indexOf('\n', stop) + 1 || text.length;
  } else if (commaBefore >= 0) {
    // Last of several on a line: nothing before the comma may move.
    return splice(text, commaBefore, stop);
  } else {
    stop += /^[ \t]*/.exec(rest)![0].length;
  }

  text = splice(text, start, stop);
  return commaBefore >= 0 ? splice(text, commaBefore, commaBefore + 1) : text;
}

function changeArray(text: string, path: Path, oldValue: Json[], newValue: Json[]): string {
  // Items that are equal at the start (head) and at the end (tail) keep their text.
  const shorter = Math.min(oldValue.length, newValue.length);
  let head = 0;
  while (head < shorter && equal(oldValue[head], newValue[head])) {
    head++;
  }
  let tail = 0;
  while (tail < shorter - head && equal(oldValue.at(-1 - tail), newValue.at(-1 - tail))) {
    tail++;
  }

  // Remove extra items just before the tail, last one first so that the other indices stay valid.
  const extra = Math.max(oldValue.length - newValue.length, 0);
  const tailStart = oldValue.length - tail;
  for (let i = 1; i <= extra; i++) {
    text = remove(text, path, tailStart - i);
  }
  const kept = [...oldValue.slice(0, tailStart - extra), ...oldValue.slice(tailStart)];

  for (const [i, item] of kept.entries()) {
    text = change(text, [...path, i], item, newValue[i]);
  }
  for (const item of newValue.slice(kept.length)) {
    text = append(text, path, format(item));
  }
  return text;
}

function changeObject(text: string, path: Path, oldValue: Record<string, Json>, newValue: Record<string, Json>): string {
  for (const key of Object.keys(oldValue)) {
    if (key in newValue) {
      text = change(text, [...path, key], oldValue[key], newValue[key]);
    } else {
      const properties = find(text, path).children!;
      const index = properties.findIndex((property) => keyOf(property) === key);
      text = remove(text, path, index);
    }
  }
  for (const key of Object.keys(newValue)) {
    if (!(key in oldValue)) {
      text = append(text, path, `${JSON.stringify(key)}: ${format(newValue[key])}`);
    }
  }
  return text;
}

/** Changes the value at `path` from `oldValue`, which the text holds now, to `newValue`. */
function change(text: string, path: Path, oldValue: Json, newValue: Json): string {
  if (equal(oldValue, newValue)) {
    return text;
  }
  if (Array.isArray(oldValue) && Array.isArray(newValue)) {
    return changeArray(text, path, oldValue, newValue);
  }
  if (isObject(oldValue) && isObject(newValue)) {
    return changeObject(text, path, oldValue, newValue);
  }

  const node = find(text, path);
  return splice(text, node.offset, end(node), format(newValue));
}

/** Drops empty lists and objects that an edit created without filling. */
function prune(oldValue: Json | undefined, newValue: Json): Json {
  if (Array.isArray(newValue)) {
    return newValue.map((item, i) => prune(Array.isArray(oldValue) ? oldValue[i] : undefined, item));
  }
  if (!isObject(newValue)) {
    return newValue;
  }
  const old = isObject(oldValue) ? oldValue : {};
  const isEmpty = (value: Json) => value !== null && typeof value === 'object' && Object.keys(value).length === 0;
  const kept = Object.entries(newValue).filter(([key, value]) => key in old || !isEmpty(value));
  return Object.fromEntries(kept.map(([key, value]) => [key, prune(old[key], value)]));
}

/** Rewrites `text`, which holds some JSON with comments, to hold `value`. */
export function patchJson(text: string, value: unknown): string {
  const options = { allowTrailingComma: true };
  const oldValue = parse(text, [], options) as Json;
  const wanted = prune(oldValue, JSON.parse(JSON.stringify(value)));
  try {
    const patched = change(text, [], oldValue, wanted);
    if (equal(parse(patched, [], options), wanted)) {
      return patched;
    }
  } catch {
    // Fall through: correct content matters more than keeping the layout.
  }
  return `${JSON.stringify(wanted, null, 2)}\n`;
}
