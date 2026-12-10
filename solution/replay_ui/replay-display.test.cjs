const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const source = fs.readFileSync(process.env.REPLAY_UI_APP || path.join(__dirname, 'app.js'), 'utf8');
// Only load named presentation functions, never execute the application bootstrap.
function declaration(name) {
  const pattern = new RegExp('^(?:async )?function ' + name + '\\([^\\n]*\\) \\{[\\s\\S]*?^\\}', 'm');
  return source.match(pattern)?.[0] || '';
}
function element() {
  return { children: [], dataset: {}, attrs: {}, classList: { toggle() {} },
    setAttribute(k, v) { this.attrs[k] = v; }, addEventListener() {},
    replaceChildren() { this.children.length = 0; }, append(...xs) { this.children.push(...xs); } };
}
function fixture() {
  const nodes = new Map();
  const $ = id => { if (!nodes.has(id)) nodes.set(id, element()); return nodes.get(id); };
  const row = { seed: 1, question: 1, eaten: 2, total: 2, complete: true, passes: false,
    time_until_strategy_stops_s: 20, seconds_per_flatbread: 7, created_at: '2026-01-01T00:00:00Z' };
  const games = ['snack-a', 'snack-b'].map(id => ({id, result: {...row}}));
  const ctx = { $, state: {game: games[1]}, document: {createElement: element},
    request: async target => { assert.equal(target, '/api/history'); return games.map(g => ({ id: g.id, ...g.result })); } };
  vm.runInNewContext(['meanAtStop','formatReplayMeans','refreshHistory','loadSeries'].map(declaration).join('\n'), ctx);
  return {ctx, games, $};
}
test('both lists mark exactly the selected synthetic replay', async () => {
  const {ctx, games, $} = fixture();
  for (const selected of [1, 0]) {
    ctx.state.game = games[selected]; ctx.loadSeries(games); await ctx.refreshHistory();
    for (const id of ['series-games', 'history']) {
      assert.deepEqual($(id).children.map(b => [b.dataset.id, b.attrs['aria-current']]),
        games.map((g, i) => [g.id, String(i === selected)]));
    }
  }
});
test('both lists distinguish stop and recorded means with their own precision', async () => {
  const {ctx, games, $} = fixture(); ctx.loadSeries(games); await ctx.refreshHistory();
  assert.match($('series-games').children[0].textContent, /停表均值 10\.00 秒\/个 · 原记录均值 7\.00 秒\/个 · 原记录未达标/);
  assert.equal($('history').children[0].children[0].children[1].textContent, '停表均值 10.0 秒/个 · 原记录均值 7.00 秒/个');
});
test('fallbacks preserve zero and distinguish equal, near-equal and absent metrics', () => {
  const {ctx} = fixture();
  const label = (elapsed, total, raw) => ctx.formatReplayMeans({time_until_strategy_stops_s: elapsed, total, seconds_per_flatbread: raw}, 2);
  assert.equal(label(0, 2, 0), '停表均值 0.00 秒/个');
  assert.equal(label(20, 2, 10), '停表均值 10.00 秒/个');
  assert.equal(label(20, 2, 10.001), '停表均值 10.00 秒/个 · 原记录均值 10.00 秒/个（差异小于 0.01 秒/个）');
  assert.equal(label(20, 0, 7), '原记录均值 7.00 秒/个');
  assert.equal(label(20, 2, undefined), '停表均值 10.00 秒/个');
  assert.equal(label(undefined, 0, undefined), '均值 —');
});

test('leaving the editor restores last-bite availability, including zero time', () => {
  for (const [hasGame, lastBite, expected] of [
    [true, null, [false, false, false, true]],
    [true, 0, [false, false, false, false]],
    [true, 7, [false, false, false, false]],
    [false, null, [true, true, true, true]]
  ]) {
    const ids = ['seek', 'restart', 'play', 'finish'];
    const nodes = new Map();
    const $ = id => { if (!nodes.has(id)) nodes.set(id, {disabled: true}); return nodes.get(id); };
    const controls = ids.map($);
    const ctx = { $, controls, state: {game: hasGame ? {} : null, lastBite},
      editorState: {}, pause() {}, tell() {}, updateEditorPanel() {}, render() {} };
    vm.runInNewContext(declaration('setEditorActive'), ctx);
    ctx.setEditorActive(true);
    assert.deepEqual(controls.map(x => x.disabled), [true, true, true, true]);
    ctx.setEditorActive(false);
    assert.deepEqual(controls.map(x => x.disabled), expected, "hasGame=" + hasGame + ", lastBite=" + lastBite);
  }
});
