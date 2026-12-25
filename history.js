export function createHistory({ capture, restore, limit = 80, onChange = () => {} }) {
  const entries = [];
  let cursor = -1;

  function state() {
    return {
      length: entries.length,
      cursor,
      canUndo: cursor > 0,
      canRedo: cursor >= 0 && cursor < entries.length - 1,
      undoLabel: cursor > 0 ? entries[cursor].label : "",
      redoLabel: cursor >= 0 && cursor < entries.length - 1
        ? entries[cursor + 1].label
        : "",
    };
  }

  function publish() {
    onChange(state());
  }

  function record(label) {
    const snapshot = capture();
    const encoded = JSON.stringify(snapshot);
    if (cursor >= 0 && entries[cursor].encoded === encoded) {
      publish();
      return false;
    }

    entries.splice(cursor + 1);
    entries.push({ label, snapshot, encoded });
    cursor = entries.length - 1;

    if (entries.length > limit) {
      entries.shift();
      cursor -= 1;
    }
    publish();
    return true;
  }

  function undo() {
    if (cursor <= 0) return "";
    const label = entries[cursor].label;
    cursor -= 1;
    restore(entries[cursor].snapshot);
    publish();
    return label;
  }

  function redo() {
    if (cursor >= entries.length - 1) return "";
    cursor += 1;
    const label = entries[cursor].label;
    restore(entries[cursor].snapshot);
    publish();
    return label;
  }

  return Object.freeze({ record, undo, redo, state });
}
