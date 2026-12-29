// Helpers for building the page and reporting errors.

export const $ = <T extends HTMLElement>(elementId: string) => document.getElementById(elementId) as T;

export const el = <Tag extends keyof HTMLElementTagNameMap>(tag: Tag, props: Record<string, unknown> = {}, ...children: (Node | string)[]) => {
  const element = Object.assign(document.createElement(tag), props);
  element.append(...children);
  return element;
};

export function showError(error: unknown) {
  const message = error instanceof Error ? error.message : String(error);
  $('error').textContent = message;
  $('error').hidden = false;
}

export const clearError = () => ($('error').hidden = true);

/** Wraps an event handler so that whatever it throws is shown on the page. */
export const guard = (action: () => void | Promise<void>) => async () => {
  try {
    await action();
  } catch (error) {
    showError(error);
  }
};
