const { test } = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const { TextEncoder, TextDecoder } = require('node:util');

function app(storage) {
  const elements = new Map();
  function element(id) {
    if (!elements.has(id)) elements.set(id, {
      dataset: {}, children: [], textContent: '', disabled: false,
      append(...items) { this.children.push(...items); },
      replaceChildren() { this.children = []; }, addEventListener() {},
      get childElementCount() { return this.children.length; },
      getContext() { return { fillRect() {}, strokeRect() {}, set fillStyle(v) {}, set strokeStyle(v) {}, set lineWidth(v) {} }; }
    });
    return elements.get(id);
  }
  const buttons = ['FWD', 'BACK', 'LEFT', 'RIGHT', 'HALFLEFT', 'HALFRIGHT', 'STOP', 'SCAN']
    .map(command => ({ dataset: { command }, addEventListener() {} }));
  const document = { getElementById: element, createElement: () => element(Math.random()),
    querySelector: element, querySelectorAll: () => buttons };
  const writes = [];
  const context = vm.createContext({ document, navigator: { bluetooth: { requestDevice() {} } },
    location: { protocol: 'https:' }, isSecureContext: true, window: { addEventListener() {} },
    TextEncoder, TextDecoder, setTimeout, clearTimeout, setInterval, clearInterval, writes, localStorage: storage });
  vm.runInContext(fs.readFileSync('docs/map.js', 'utf8'), context);
  const html = fs.readFileSync('docs/index.html', 'utf8');
  vm.runInContext(html.match(/<script type="text\/javascript">([\s\S]*?)<\/script>/)[1], context);
  vm.runInContext(`current = {ready: true, buffer: '', decoder: new TextDecoder(),
    writer: { writeValueWithResponse: async bytes => writes.push(new TextDecoder().decode(bytes)) }}`, context);
  return { context, element, writes, run: code => vm.runInContext(code, context),
    rx: text => vm.runInContext(`receive(current, new TextEncoder().encode(${JSON.stringify(text)}))`, context) };
}

test('waits for movement acknowledgement before updating position or accepting a scan', async () => {
  const a = app();
  const move = a.run("sendCommand('FWD')");
  await a.run("sendCommand('SCAN')");
  assert.deepEqual(a.writes, ['FWD\n']);
  assert.match(a.element('map-position').textContent, /0 cm north/);
  a.rx('OK\n');
  await move;
  assert.match(a.element('map-position').textContent, /20 cm north/);

  const scan = a.run("sendCommand('SCAN')");
  assert.deepEqual(a.writes, ['FWD\n', 'SCAN\n']);
  a.rx('SCANNING\n0: 30\n1: 0\n2: ');
  a.rx('0\n3: 0\nENDSCAN\nOK\n');
  await scan;
  assert.match(a.element('map-status').textContent, /Scan applied/);
  assert.equal(a.run('current.busy'), false);
  assert.ok(a.run('probabilityMap.obstacles[22][25]') > 0.5);
});

test('busy response and incomplete scan do not update the map', async () => {
  const busy = app();
  const move = busy.run("sendCommand('FWD')");
  busy.rx('BUSY\n');
  await move;
  assert.match(busy.element('map-position').textContent, /0 cm north/);
  assert.equal(busy.run('current'), null);
  const incomplete = app();
  const scan = incomplete.run("sendCommand('SCAN')");
  incomplete.rx('SCANNING\n0: 30\nENDSCAN\nOK\n');
  await scan;
  assert.equal(incomplete.run('probabilityMap.obstacles[23][25]'), 0.5);
  assert.equal(incomplete.run('current'), null);
});

test('command history records confirmed, rejected and uncertain outcomes', async () => {
  const confirmed = app();
  const movement = confirmed.run("sendCommand('FWD')");
  assert.equal(confirmed.run('probabilityMap.history[0].status'), 'pending');
  confirmed.rx('OK\n');
  await movement;
  assert.equal(confirmed.run('probabilityMap.history[0].status'), 'confirmed');
  assert.equal(confirmed.run('probabilityMap.history[0].position.row'), 24);
  assert.match(confirmed.element('move-history').textContent, /FWD · confirmed/);
  const rejected = app();
  const rejectedMove = rejected.run("sendCommand('FWD')");
  rejected.rx('BUSY\n');
  await rejectedMove;
  assert.equal(rejected.run('probabilityMap.history[0].status'), 'rejected');
  const disconnected = app();
  const unknownMove = disconnected.run("sendCommand('FWD')");
  disconnected.run("end(current, 'Lost connection', 'Reconnect', true)");
  await unknownMove;
  assert.equal(disconnected.run('probabilityMap.history[0].status'), 'uncertain');
  assert.ok(disconnected.run('probabilityMap.robot[24][25]') > 0.4);
});


test('stored map and command history survive a page reload', async () => {
  const values = new Map();
  const storage = { getItem: key => values.get(key) || null, setItem: (key, value) => values.set(key, value) };
  const first = app(storage);
  const movement = first.run("sendCommand('FWD')");
  first.rx('OK\n');
  await movement;
  const reloaded = app(storage);
  assert.equal(reloaded.run('probabilityMap.history[0].status'), 'confirmed');
  assert.match(reloaded.element('map-position').textContent, /20 cm north/);
  assert.match(reloaded.element('map-storage').textContent, /Restored/);
});

test('a possible revisit enables the check and uses the resulting scan', async () => {
  const a = app();
  for (let i = 0; i < 5; i++) {
    const result = a.run("sendCommand('SCAN')");
    a.rx('SCANNING\n0: 30\n1: 50\n2: 0\n3: 0\nENDSCAN\nOK\n');
    await result;
  }
  assert.equal(a.run('probabilityMap.activeLandmarks().length'), 2);
  for (const command of ['FWD', 'BACK']) {
    const result = a.run(`sendCommand('${command}')`);
    a.rx('OK\n');
    await result;
  }
  assert.equal(a.element('map-check').disabled, false);
  const check = a.element('map-check').onclick();
  a.rx('SCANNING\n0: 30\n1: 50\n2: 0\n3: 0\nENDSCAN\nOK\n');
  await check;
  assert.equal(a.run('probabilityMap.lastLoop.matched'), true);
  assert.match(a.element('map-loop').textContent, /matched at least two/);
});
