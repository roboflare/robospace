import { FitAddon } from "@xterm/addon-fit";
import { Terminal } from "@xterm/xterm";
import "@xterm/xterm/css/xterm.css";

export type SerialSize = { cols: number; rows: number };

export type SerialTerm = {
  apply(raw: string, live: boolean): void;
  focus(): void;
  fit(): SerialSize;
  dispose(): void;
};

function selectedText(term: Terminal): string {
  return term.hasSelection() ? term.getSelection() : "";
}

async function writeClipboard(text: string) {
  if (!text) return;
  try {
    await navigator.clipboard.writeText(text);
    return;
  } catch {
    // Fall through to the legacy copy path when the Clipboard API is blocked.
  }
  const area = document.createElement("textarea");
  area.value = text;
  area.setAttribute("readonly", "");
  area.style.position = "fixed";
  area.style.left = "-9999px";
  document.body.appendChild(area);
  area.select();
  document.execCommand("copy");
  area.remove();
}

async function readClipboard(): Promise<string> {
  try {
    return await navigator.clipboard.readText();
  } catch {
    return "";
  }
}

export function mountSerial(
  host: HTMLElement,
  send: (data: string) => void,
  live: () => boolean,
  resized?: (size: SerialSize) => void,
): SerialTerm {
  const term = new Terminal({
    convertEol: true,
    cursorBlink: true,
    fontFamily: "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace",
    fontSize: 12,
    scrollback: 4000,
    theme: {
      background: "#0d1117",
      foreground: "#c5d4c8",
      cursor: "#c5d4c8",
      selectionBackground: "#3d4d66",
    },
  });
  const fitAddon = new FitAddon();
  term.loadAddon(fitAddon);
  term.open(host);
  fitAddon.fit();

  let written = "";

  const pasteText = (text: string) => {
    if (!live() || !text) return;
    term.paste(text.replace(/\r\n/g, "\n").replace(/\r/g, "\n"));
  };

  const copySelection = () => {
    void writeClipboard(selectedText(term));
  };

  term.attachCustomKeyEventHandler((event) => {
    if (event.type !== "keydown") return true;
    const key = event.key.toLowerCase();
    const copyChord =
      ((event.ctrlKey || event.metaKey) && event.shiftKey && key === "c") ||
      (event.metaKey && !event.ctrlKey && key === "c") ||
      (event.ctrlKey && !event.metaKey && !event.shiftKey && key === "c" && term.hasSelection());
    if (copyChord) {
      event.preventDefault();
      copySelection();
      return false;
    }
    const pasteChord =
      ((event.ctrlKey || event.metaKey) && key === "v") ||
      (event.shiftKey && event.key === "Insert");
    if (pasteChord) {
      // Let the browser emit a paste event. Ctrl+Shift+V is the Linux TTY
      // chord; swallowing it and reading the Clipboard API drops the text
      // when that API is blocked.
      return live();
    }
    return live();
  });

  term.onData((data) => {
    if (live() && data) send(data);
  });

  const onPaste = (event: ClipboardEvent) => {
    const text = event.clipboardData?.getData("text") ?? "";
    if (!text) return;
    event.preventDefault();
    pasteText(text);
  };
  host.addEventListener("paste", onPaste);
  host.parentElement?.addEventListener("paste", onPaste);

  const onContextMenu = (event: MouseEvent) => {
    event.preventDefault();
    if (!live()) return;
    if (term.hasSelection()) {
      copySelection();
      return;
    }
    void readClipboard().then(pasteText);
  };
  host.addEventListener("contextmenu", onContextMenu);

  const reportSize = () => {
    fitAddon.fit();
    resized?.({ cols: term.cols, rows: term.rows });
  };

  const observer = new ResizeObserver(() => {
    reportSize();
  });
  observer.observe(host);
  reportSize();

  return {
    apply(raw: string, isLive: boolean) {
      term.options.disableStdin = !isLive;
      if (!isLive) {
        if (written) {
          term.reset();
          written = "";
        }
        return;
      }
      if (raw === written) return;
      if (written && raw.startsWith(written)) {
        term.write(raw.slice(written.length));
      } else {
        term.reset();
        if (raw) term.write(raw);
      }
      written = raw;
      term.scrollToBottom();
    },
    focus() {
      term.focus();
    },
    fit() {
      fitAddon.fit();
      return { cols: term.cols, rows: term.rows };
    },
    dispose() {
      observer.disconnect();
      host.removeEventListener("paste", onPaste);
      host.parentElement?.removeEventListener("paste", onPaste);
      host.removeEventListener("contextmenu", onContextMenu);
      term.dispose();
    },
  };
}
