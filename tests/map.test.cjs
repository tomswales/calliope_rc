const { test } = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const ProbabilityMap = vm.runInNewContext(fs.readFileSync('docs/map.js', 'utf8') + '\nProbabilityMap');

function scan(map, readings, times) {
  for (let i = 0; i < times; i++) { map.scan(readings); map.finishScan(); }
}

test('new hits overcome older clear observations, and removed obstacles become clear', () => {
  const map = new ProbabilityMap();
  scan(map, [0, 0, 0, 0], 20);
  assert.ok(map.obstacles[23][25] < 0.2);
  scan(map, [30, 0, 0, 0], 3);
  assert.ok(map.obstacles[23][25] > 0.5, 'new obstacle becomes visible');
  scan(map, [0, 0, 0, 0], 4);
  assert.ok(map.obstacles[23][25] < 0.5, 'removed obstacle becomes clear');
  assert.equal(map.obstacles[0][0], 0.5, 'unobserved cells stay unknown');
  assert.ok(Math.abs(map.robot.flat().reduce((a, b) => a + b, 0) - 1) < 1e-10);
});

test('movement and heading uncertainty spread observations without losing probability', () => {
  const map = new ProbabilityMap();
  map.move('FWD'); map.move('RIGHT'); map.move('FWD');
  scan(map, [30, 50, 0, 0], 3);
  const probability = map.robot.flat().reduce((a, b) => a + b, 0);
  assert.ok(Math.abs(probability - 1) < 1e-10);
  assert.ok(map.robot.flat().filter(p => p > 0.001).length > 1);
  assert.ok(map.obstacles.flat().some(p => p > 0.5));
  assert.ok(map.obstacles.flat().some(p => p < 0.5));
});

test('stable hits become landmarks and contradictory observations deactivate them', () => {
  const map = new ProbabilityMap();
  scan(map, [30, 50, 0, 0], 1);
  assert.equal(map.landmarks.length, 0, 'a single hit does not establish a landmark');
  scan(map, [30, 50, 0, 0], 1);
  assert.equal(map.activeLandmarks().length, 1, 'the nearby landmark is established sooner');
  scan(map, [30, 50, 0, 0], 4);
  const landmarks = map.activeLandmarks();
  assert.equal(landmarks.length, 2);
  const originalId = landmarks[0].id;
  scan(map, [0, 0, 0, 0], 5);
  assert.equal(map.activeLandmarks().length, 0);
  assert.equal(map.landmarks[0].id, originalId, 'inactive landmark identity is retained');
  assert.ok(map.landmarks[0].probability < 0.35);
});

test('a revisit compares old landmarks to a new scan and updates the pose once', () => {
  const map = new ProbabilityMap();
  scan(map, [30, 50, 0, 0], 6);
  for (const command of ['FWD', 'BACK']) {
    const entry = map.startCommand(command);
    map.move(command);
    map.finishCommand(entry, 'confirmed');
  }
  assert.ok(map.revisitCandidate());
  const before = map.robot[25][25];
  map.scan([30, 50, 0, 0]);
  assert.equal(map.lastLoop.matched, true);
  assert.ok(map.robot[25][25] > before, 'consistent landmarks strengthen the likely position');
  assert.ok(map.robot[25][25] < 1, 'a match does not force a certain position');
  const total = map.robot.flat().reduce((a, b) => a + b, 0);
  assert.ok(Math.abs(total - 1) < 1e-10);
  map.scan([0, 0, 0, 0]);
  assert.equal(map.lastLoop.matched, false, 'no echoes cannot prove a revisit');
});

test('an unacknowledged move retains both possible outcomes, including after reload', () => {
  const map = new ProbabilityMap();
  const pending = map.startCommand('FWD');
  const restored = ProbabilityMap.restore(JSON.parse(JSON.stringify(map.snapshot())));
  assert.equal(restored.history[0].status, 'uncertain');
  assert.ok(restored.robot[25][25] > 0.4 && restored.robot[24][25] > 0.4);
  assert.ok(Math.abs(restored.robot.flat().reduce((a, b) => a + b, 0) - 1) < 1e-10);
  map.finishCommand(pending, 'rejected');
  assert.equal(map.robot[25][25], 1, 'a rejected command does not move the estimate');
});

test('an interrupted scan leaves the four quarter-turn headings possible', () => {
  const map = new ProbabilityMap();
  map.interruptedScan();
  for (const heading of [0, 2, 4, 6]) assert.equal(map.pose[map.index(25, 25, heading)], 0.25);
  assert.equal(map.robot[25][25], 1);
});


test('close hits up to 40 cm produce stronger evidence and establish landmarks sooner', () => {
  const close = new ProbabilityMap();
  const far = new ProbabilityMap();
  scan(close, [40, 0, 0, 0], 1);
  scan(far, [41, 0, 0, 0], 1);
  assert.ok(close.obstacles[23][25] > far.obstacles[22][25], 'a close hit has greater occupancy probability');
  assert.equal(close.activeLandmarks().length, 0, 'one close observation is insufficient');
  scan(close, [40, 0, 0, 0], 1);
  scan(far, [41, 0, 0, 0], 1);
  assert.equal(close.activeLandmarks().length, 1, 'two close hits establish a landmark');
  assert.equal(far.activeLandmarks().length, 0, 'two distant hits do not establish a landmark');
  scan(far, [41, 0, 0, 0], 1);
  assert.equal(far.activeLandmarks().length, 1, 'three distant hits can establish a landmark');
  scan(close, [0, 0, 0, 0], 6);
  assert.equal(close.activeLandmarks().length, 0, 'later clear observations can remove a close landmark');
});

test('close observation streaks persist and older saved maps still load', () => {
  const map = new ProbabilityMap();
  scan(map, [20, 0, 0, 0], 1);
  const snapshot = JSON.parse(JSON.stringify(map.snapshot()));
  const restored = ProbabilityMap.restore(snapshot);
  scan(restored, [20, 0, 0, 0], 1);
  assert.equal(restored.activeLandmarks().length, 1);
  delete snapshot.closeSightings;
  const old = ProbabilityMap.restore(snapshot);
  assert.ok(old);
  assert.equal(old.closeSightings[24][25], 0);
});
