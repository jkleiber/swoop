// Edits JSON text in place, so that comments and formatting survive and a file
// under version control shows only what really changed.
import { parse, parseTree, type Node } from 'jsonc-parser';

type Json = null | boolean | number | string | Json[] | { [key: string]: Json };
type Path = (string | number)[];

const isObject = (v: unknown): v is Record<string, Json> => typeof v === 'object' && v !== null && !Array.isArray(v);

export function equal(a: unknown, b: unknown): boolean {
  if (Array.isArray(a) && Array.isArray(b)) {
    return a.length === b.length && a.every((x, i) => equal(x, b[i]));
  }
  if (isObject(a) && isObject(b)) {
    const keys = Object.keys(a);
    return keys.length === Object.keys(b).length && keys.every((k) => k in b && equal(a[k], b[k]));
  }
  return a === b;
}

/** One line, spaced like the example files. */
function format(v: Json): string {
  if (Array.isArray(v)) {
    return `[${v.map(format).join(', ')}]`;
  }
  if (isObject(v)) {
    const fields = Object.entries(v).map(([k, x]) => `${JSON.stringify(k)}: ${format(x)}`);
    return fields.length ? `{ ${fields.join(', ')} }` : '{}';
  }
  return JSON.stringify(v);
}

const end = (n: Node) => n.offset + n.length;
const splice = (text: string, from: number, to: number, insert = '') => text.slice(0, from) + insert + text.slice(to);

function find(text: string, path: Path): Node {
  let node = parseTree(text)!;
  for (const step of path) {
    if (typeof step === 'number') {
      node = node.children![step];
    } else {
      const property = node.children!.find((p) => p.children![0].value === step)!;
      node = property.children![1];
    }
  }
  return node;
}

/** Position of the comma after `at`, looking past spaces and comments, or -1. */
function commaAfter(text: string, at: number) {
  const gap = /^(?:\s|\/\/[^\n]*|\/\*[\s\S]*?\*\/)*/.exec(text.slice(at))![0].length;
  return text[at + gap] === ',' ? at + gap : -1;
}

const lineStart = (text: string, at: number) => text.lastIndexOf('\n', at - 1) + 1;
const lineEnd = (text: string, at: number) => {
  const i = text.indexOf('\n', at);
  if (i < 0) {
    return text.length;
  }
  return text[i - 1] === '\r' ? i - 1 : i;
};
const startsLine = (text: string, at: number) => /^\s*$/.test(text.slice(lineStart(text, at), at));

/** Adds an array item or `"key": value` after the last one. */
function append(text: string, path: Path, item: string): string {
  // Empty list or object: replace it with one that holds the item.
  const parent = find(text, path);
  const last = parent.children!.at(-1);
  if (!last) {
    return splice(text, parent.offset, end(parent), parent.type === 'array' ? `[${item}]` : `{ ${item} }`);
  }

  if (commaAfter(text, end(last)) < 0) {
    text = splice(text, end(last), end(last), ',');
  }
  const comma = commaAfter(text, end(last)) + 1;

  // Insert on the same line, or on a new line with the last item's indent.
  if (!startsLine(text, last.offset)) {
    return splice(text, comma, comma, ` ${item}`);
  }
  const eol = text.includes('\r\n') ? '\r\n' : '\n';
  const indent = text.slice(lineStart(text, last.offset), last.offset);

  // Leave a comment at the end of the line with the item it describes.
  const rest = text.slice(comma, lineEnd(text, comma));
  const at = /^\s*(\/\/.*|\/\*.*\*\/\s*)?$/.test(rest) ? lineEnd(text, comma) : comma;

  return splice(text, at, at, `${eol}${indent}${item}`);
}

function remove(text: string, path: Path, index: number): string {
  // Remove from the item's start to the end of its comma.
  const { children } = find(text, path);
  const node = children![index];
  const comma = commaAfter(text, end(node));
  let from = node.offset;
  let to = comma < 0 ? end(node) : comma + 1;

  const rest = text.slice(to, lineEnd(text, to));

  // The comma before the last item goes with it.
  const isLast = index === children!.length - 1;
  const before = index > 0 && isLast ? commaAfter(text, end(children![index - 1])) : -1;

  // If nothing else is on the line, remove the line. If it is the last of a one-line list, also remove the comma before it.
  if (startsLine(text, from) && /^\s*(\/\/.*)?$/.test(rest)) {
    from = lineStart(text, from); // the whole line, with its line break
    to = text.indexOf('\n', to) + 1 || text.length;
  } else if (before >= 0) {
    return splice(text, before, to);
  } else {
    to += /^[ \t]*/.exec(rest)![0].length;
  }

  // Remove the item. If it was the last, also remove the comma before it.
  text = splice(text, from, to);
  return before >= 0 ? splice(text, before, before + 1) : text;
}

function change(text: string, path: Path, from: Json, to: Json): string {
  if (equal(from, to)) {
    return text;
  }

  // Arrays: count the equal items at the start (head) and end (tail).
  if (Array.isArray(from) && Array.isArray(to)) {
    let head = 0;
    while (head < Math.min(from.length, to.length) && equal(from[head], to[head])) {
      head++;
    }
    let tail = 0;
    while (tail < Math.min(from.length, to.length) - head && equal(from.at(-1 - tail), to.at(-1 - tail))) {
      tail++;
    }

    // Remove extra items just before the tail, last one first.
    if (from.length > to.length) {
      const extra = from.length - to.length;
      for (let i = 0; i < extra; i++) {
        text = remove(text, path, from.length - tail - 1 - i);
      }
      from = [...from.slice(0, from.length - tail - extra), ...from.slice(from.length - tail)];
    }

    // Update the remaining items, then append the new ones.
    for (const [i, x] of from.entries()) {
      text = change(text, [...path, i], x, to[i]);
    }
    for (const x of to.slice(from.length)) {
      text = append(text, path, format(x));
    }
    return text;
  }

  // Objects: update or remove existing fields, then append new ones.
  if (isObject(from) && isObject(to)) {
    for (const key of Object.keys(from)) {
      if (key in to) {
        text = change(text, [...path, key], from[key], to[key]);
      } else {
        const properties = find(text, path).children!;
        const index = properties.findIndex((p) => p.children![0].value === key);
        text = remove(text, path, index);
      }
    }
    for (const key of Object.keys(to)) {
      if (!(key in from)) {
        text = append(text, path, `${JSON.stringify(key)}: ${format(to[key])}`);
      }
    }
    return text;
  }

  const node = find(text, path);
  return splice(text, node.offset, end(node), format(to));
}

/** Drops empty lists and objects that an edit created without filling. */
function prune(from: Json | undefined, to: Json): Json {
  if (Array.isArray(to)) {
    return to.map((x, i) => prune(Array.isArray(from) ? from[i] : undefined, x));
  }
  if (!isObject(to)) {
    return to;
  }
  const old = isObject(from) ? from : {};
  const isEmpty = (v: Json) => v !== null && typeof v === 'object' && Object.keys(v).length === 0;
  const kept = Object.entries(to).filter(([k, v]) => k in old || !isEmpty(v));
  return Object.fromEntries(kept.map(([k, v]) => [k, prune(old[k], v)]));
}

/** Rewrites `text`, which holds some JSON with comments, to hold `value`. */
export function patchJson(text: string, value: unknown): string {
  const options = { allowTrailingComma: true };
  const from = parse(text, [], options) as Json;
  const to = prune(from, JSON.parse(JSON.stringify(value)));
  try {
    const out = change(text, [], from, to);
    if (equal(parse(out, [], options), to)) {
      return out;
    }
  } catch {
    // Fall through: correct content matters more than keeping the layout.
  }
  return `${JSON.stringify(to, null, 2)}\n`;
}
