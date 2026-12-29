// Helpers for building the page and reporting errors.

export const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;
export const el = <K extends keyof HTMLElementTagNameMap>(tag: K, props: Record<string, unknown> = {}, ...children: (Node | string)[]) => {
  const e = Object.assign(document.createElement(tag), props);
  e.append(...children);
  return e;
};

export function showError(error: unknown) {
  const message = error instanceof Error ? error.message : String(error);
  $('error').textContent = message;
  $('error').hidden = false;
}

export const clearError = () => ($('error').hidden = true);

export const guard = (f: () => void | Promise<void>) => async () => {
  try {
    await f();
  } catch (e) {
    showError(e);
  }
};
