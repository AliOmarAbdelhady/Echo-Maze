export function createScanHistory(limit = 2000) {
  const entries = [];
  let lastKey = '';
  return {
    reset() { entries.length = 0; lastKey = ''; },
    push(map, pose, coverage) {
      const snapshot = { map, pose, coverage };
      const key = JSON.stringify(snapshot);
      if (key === lastKey) return entries.length - 1;
      entries.push(snapshot); lastKey = key;
      if (entries.length > limit) entries.shift();
      return entries.length - 1;
    },
    get entries() { return entries; },
  };
}
