'use strict';

// A small, approximate grid SLAM model. Coordinates are rows (south) and
// columns (east); heading 0 points north and increases clockwise. The two
// public 50 x 50 arrays are probabilities, not percentages.
class ProbabilityMap {
  constructor() {
    this.size = 50;
    this.cellCm = 20;
    this.headings = 8;
    this.robot = this.grid(0);
    this.obstacles = this.grid(0.5);
    // Position alone cannot tell us which way a scan points. Keep a joint
    // position/heading distribution as well, and marginalize it into robot.
    this.pose = new Float64Array(this.size * this.size * this.headings);
    this.pose[this.index(25, 25, 0)] = 1;
    this.robot[25][25] = 1;
    this.landmarks = []; // Stable IDs and their last known state, not new sensors.
    this.nextLandmarkId = 1;
    this.sightings = this.grid(0);
    this.closeSightings = this.grid(0);
    this.history = [];
    this.visits = [{ row: 25, col: 25, probability: 1, sequence: 0 }];
    this.lastLoop = null;
  }
  snapshot() {
    return { version: 1, pose: Array.from(this.pose), obstacles: this.obstacles,
      landmarks: this.landmarks, nextLandmarkId: this.nextLandmarkId,
      sightings: this.sightings, closeSightings: this.closeSightings, history: this.history, visits: this.visits };
  }
  static restore(data) {
    // Local storage can be stale or damaged; don't trust it as a valid model.
    const map = new ProbabilityMap();
    const validGrid = (grid, test) => Array.isArray(grid) && grid.length === 50 && grid.every(row =>
      Array.isArray(row) && row.length === 50 && row.every(test));
    if (!data || data.version !== 1 || !Array.isArray(data.pose) || data.pose.length !== map.pose.length ||
        !data.pose.every(p => Number.isFinite(p) && p >= 0 && p <= 1) ||
        !validGrid(data.obstacles, p => Number.isFinite(p) && p > 0 && p < 1) ||
        !validGrid(data.sightings, n => Number.isInteger(n) && n >= 0) ||
        (data.closeSightings !== undefined && !validGrid(data.closeSightings, n => Number.isInteger(n) && n >= 0)) ||
        !Array.isArray(data.landmarks) || !Array.isArray(data.history) || !Array.isArray(data.visits)) return null;
    const total = data.pose.reduce((a, b) => a + b, 0);
    if (Math.abs(total - 1) > 1e-6) return null;
    const validCell = x => Number.isInteger(x) && x >= 0 && x < 50;
    if (!data.landmarks.every(x => x && Number.isInteger(x.id) && validCell(x.row) && validCell(x.col) &&
        typeof x.active === 'boolean' && Number.isFinite(x.probability)) ||
        !Number.isInteger(data.nextLandmarkId) || data.nextLandmarkId < 1 ||
        !data.visits.every(v => v && validCell(v.row) && validCell(v.col) && Number.isFinite(v.probability) && Number.isInteger(v.sequence)) ||
        !data.history.every(e => e && typeof e.command === 'string' && Number.isFinite(e.timestamp) &&
          ['pending', 'confirmed', 'rejected', 'uncertain'].includes(e.status))) return null;
    map.pose = Float64Array.from(data.pose);
    map.obstacles = data.obstacles;
    map.sightings = data.sightings;
    // Snapshots made before range-sensitive landmarks have no close streaks.
    if (data.closeSightings) map.closeSightings = data.closeSightings;
    map.landmarks = data.landmarks;
    map.nextLandmarkId = data.nextLandmarkId;
    map.history = data.history;
    // A reload cannot establish whether an unacknowledged command ran.
    for (const entry of map.history) if (entry.status === 'pending') map.finishCommand(entry, 'uncertain');
    map.visits = data.visits;
    map.marginalize();
    return map;
  }
  grid(value) { return Array.from({ length: this.size }, () => Array(this.size).fill(value)); }
  index(row, col, heading) { return (row * this.size + col) * this.headings + heading; }
  clampCell(n) { return Math.max(0, Math.min(this.size - 1, n)); }
  marginalize() {
    for (let row = 0; row < this.size; row++) for (let col = 0; col < this.size; col++) {
      let p = 0;
      for (let h = 0; h < this.headings; h++) p += this.pose[this.index(row, col, h)];
      this.robot[row][col] = p;
    }
  }
  mostLikelyPosition() {
    let result = { row: 0, col: 0, probability: -1 };
    for (let row = 0; row < this.size; row++) for (let col = 0; col < this.size; col++) {
      if (this.robot[row][col] > result.probability) result = { row, col, probability: this.robot[row][col] };
    }
    return result;
  }
  startCommand(command) {
    // This records what the controller asked for, not measured wheel travel.
    const entry = { command, timestamp: Date.now(), status: 'pending' };
    this.history.push(entry);
    return entry;
  }
  finishCommand(entry, status) {
    if (!entry) return;
    if (status === 'uncertain' && entry.status === 'pending' && entry.command !== 'STOP') {
      // A lost acknowledgement leaves two plausible outcomes: the action ran
      // or it didn't. Preserve both rather than silently assuming no motion.
      const before = this.pose.slice();
      this.move(entry.command);
      for (let i = 0; i < this.pose.length; i++) this.pose[i] = (before[i] + this.pose[i]) / 2;
      this.marginalize();
    }
    entry.status = status;
    if (status === 'confirmed' && entry.command !== 'STOP') {
      const position = this.mostLikelyPosition();
      entry.position = position;
      this.visits.push({ ...position, sequence: this.visits.length });
    }
  }
  revisitCandidate() {
    // History is a coarse index for finding a possible loop, not a second
    // independent position sensor. Never add it to the pose probability.
    // Ignore the last action and imprecise historical modes.
    let best = null;
    for (const visit of this.visits) {
      if (this.visits.length - 1 - visit.sequence < 2 || visit.probability < 0.1) continue;
      let near = 0;
      for (let r = Math.max(0, visit.row - 1); r <= Math.min(this.size - 1, visit.row + 1); r++)
        for (let c = Math.max(0, visit.col - 1); c <= Math.min(this.size - 1, visit.col + 1); c++) near += this.robot[r][c];
      if (near >= 0.15 && (!best || near * visit.probability > best.near * best.visit.probability)) best = { visit, near };
    }
    return best;
  }
  activeLandmarks() { return this.landmarks.filter(item => item.active); }
  landmarkMatches(row, col, heading, readings, landmarkGrid) {
    // Associate each positive sonar endpoint with its nearest stored landmark,
    // within one cell. Distinct IDs are required; two rays cannot count the
    // same object twice. This is a coarse, deliberately ambiguous association.
    const found = new Set();
    let sum = 0, count = 0;
    readings.forEach((reading, direction) => {
      if (!reading) return;
      let endpoint = null;
      this.ray(row, col, (heading + direction * 2) % 8, reading, (r, c, hit) => { if (hit) endpoint = [r, c]; });
      if (!endpoint) return;
      let nearest = null, distance = Infinity;
      for (let dr = -1; dr <= 1; dr++) for (let dc = -1; dc <= 1; dc++) {
        const rr = endpoint[0] + dr, cc = endpoint[1] + dc;
        if (rr < 0 || rr >= this.size || cc < 0 || cc >= this.size) continue;
        const landmark = landmarkGrid[rr][cc];
        const d = Math.abs(dr) + Math.abs(dc);
        if (landmark && d < distance) { nearest = landmark; distance = d; }
      }
      // Misses still contribute: a mismatching scan can lower a hypothesis.
      // Bound likelihoods to avoid false certainty from noisy sonar.
      sum += Math.log(nearest ? (distance === 0 ? 0.85 : 0.65) : 0.25);
      count++;
      if (nearest) found.add(nearest.id);
    });
    return { distinct: found.size, score: count ? sum * 2 / count : 0 };
  }
  move(command) {
    // Each command is one calibrated action, independent of elapsed time.
    // Translation is in cells (20 cm); heading changes are in 45° bins.
    const moves = { FWD: [1, 0], BACK: [-1, 0], LEFT: [0, -2], RIGHT: [0, 2],
      HALFLEFT: [0, -1], HALFRIGHT: [0, 1] };
    if (!moves[command]) return;
    const [forward, turn] = moves[command];
    const next = new Float64Array(this.pose.length);
    // Interpolation handles diagonal travel without discarding probability.
    // Each action also has a small chance of position and heading error. These
    // probabilities compound over multiple commands. At the map boundary,
    // mass is retained at the edge rather than silently disappearing.
    const drift = forward ? 0.10 : 0.02;
    const headingDrift = 0.06;
    const headingChange = turn;
    for (let row = 0; row < this.size; row++) for (let col = 0; col < this.size; col++) {
      for (let h = 0; h < this.headings; h++) {
        const p = this.pose[this.index(row, col, h)];
        if (!p) continue;
        const angle = h * Math.PI / 4;
        const distance = forward;
        const y = row - Math.cos(angle) * distance, x = col + Math.sin(angle) * distance;
        const y0 = Math.floor(y), x0 = Math.floor(x), yf = y - y0, xf = x - x0;
        const targetH = ((h + headingChange) % 8 + 8) % 8;
        const h0 = Math.floor(targetH), hf = targetH - h0;
        for (const [dy, py] of [[0, 1 - yf], [1, yf]]) for (const [dx, px] of [[0, 1 - xf], [1, xf]]) {
          for (const [dh, ph] of [[0, 1 - hf], [1, hf]]) {
            const base = p * py * px * ph;
            if (!base) continue;
            const rr = this.clampCell(y0 + dy), cc = this.clampCell(x0 + dx), hh = (h0 + dh) % 8;
            const add = (r, c, head, weight) => { next[this.index(this.clampCell(r), this.clampCell(c), (head + 8) % 8)] += base * weight; };
            add(rr, cc, hh, (1 - drift) * (1 - headingDrift));
            for (const [dr, dc] of [[-1, 0], [1, 0], [0, -1], [0, 1]]) add(rr + dr, cc + dc, hh, drift * (1 - headingDrift) / 4);
            add(rr, cc, hh - 1, headingDrift / 2);
            add(rr, cc, hh + 1, headingDrift / 2);
          }
        }
      }
    }
    this.pose = next;
    this.marginalize();
  }
  interruptedScan() {
    // A disconnected scan could have stopped at any quarter-turn. Keep all
    // four possibilities instead of pretending the robot returned to north.
    const next = new Float64Array(this.pose.length);
    for (let row = 0; row < this.size; row++) for (let col = 0; col < this.size; col++) for (let h = 0; h < 8; h++) {
      const p = this.pose[this.index(row, col, h)];
      for (const turn of [0, 2, 4, 6]) next[this.index(row, col, (h + turn) % 8)] += p / 4;
    }
    this.pose = next;
    this.lastLoop = null;
    this.marginalize();
  }
  finishScan() {
    // Four nominal quarter-turns should return the robot to its original
    // heading, but motor variation can leave it pointing slightly off course.
    const next = new Float64Array(this.pose.length);
    for (let row = 0; row < this.size; row++) for (let col = 0; col < this.size; col++) for (let h = 0; h < 8; h++) {
      const p = this.pose[this.index(row, col, h)];
      next[this.index(row, col, h)] += p * 0.95;
      next[this.index(row, col, (h + 1) % 8)] += p * 0.025;
      next[this.index(row, col, (h + 7) % 8)] += p * 0.025;
    }
    this.pose = next;
    this.marginalize();
  }
  // A reading covers a thin ray, not every square in the 3 m circle. Zero
  // means no echo in range in the supplied firmware. The endpoint is the
  // first occupied cell; all preceding cells are evidence of free space.
  ray(row, col, heading, reading, visit) {
    const hitStep = reading > 0 ? Math.min(15, Math.ceil(reading / this.cellCm)) : 0;
    const steps = hitStep || 15;
    const angle = heading * Math.PI / 4;
    const cells = [];
    for (let step = 1; step <= steps; step++) {
      const r = row - Math.round(Math.cos(angle) * step);
      const c = col + Math.round(Math.sin(angle) * step);
      if (r < 0 || r >= this.size || c < 0 || c >= this.size) break;
      const cell = r * this.size + c;
      const occupied = !!hitStep && step === hitStep;
      if (cells.length && cells[cells.length - 1].cell === cell) {
        if (occupied) cells[cells.length - 1].occupied = true;
      } else cells.push({ cell, r, c, occupied });
    }
    for (const cell of cells) visit(cell.r, cell.c, cell.occupied);
  }
  scan(readings) {
    // A potential loop closure is checked against landmarks saved BEFORE this
    // scan. Require at least two distinct associations and substantial prior
    // mass near a past visit. This is not a pose-graph optimizer: correlations
    // between this map and earlier poses are not represented, so the result is
    // deliberately weak and should be regarded as an approximate estimate.
    const candidate = this.revisitCandidate();
    const landmarks = this.activeLandmarks();
    const landmarkGrid = this.grid(null), existingLandmarkGrid = this.grid(null);
    for (const item of this.landmarks) existingLandmarkGrid[item.row][item.col] = item;
    for (const item of landmarks) landmarkGrid[item.row][item.col] = item;
    let matchingMass = 0;
    if (candidate && landmarks.length >= 2 && readings.filter(n => n > 0).length >= 2) {
      for (let row = Math.max(0, candidate.visit.row - 1); row <= Math.min(this.size - 1, candidate.visit.row + 1); row++)
        for (let col = Math.max(0, candidate.visit.col - 1); col <= Math.min(this.size - 1, candidate.visit.col + 1); col++)
          for (let h = 0; h < 8; h++) {
            const p = this.pose[this.index(row, col, h)];
            if (p && this.landmarkMatches(row, col, h, readings, landmarkGrid).distinct >= 2) matchingMass += p;
          }
    }
    const loopMatched = matchingMass >= 0.05;
    const priorPose = candidate && landmarks.length >= 2 && !loopMatched ? this.pose.slice() : null;
    this.lastLoop = candidate ? { matched: loopMatched, matchingMass, visit: candidate.visit } : null;
    // Use EITHER landmark endpoint likelihoods for a supported loop OR the
    // ordinary occupancy likelihood, not both for the same measurements.
    // This avoids counting one sonar scan twice in the pose update.
    const scores = new Float64Array(this.pose.length);
    let maxScore = -Infinity;
    for (let row = 0; row < this.size; row++) for (let col = 0; col < this.size; col++) for (let h = 0; h < 8; h++) {
      const i = this.index(row, col, h), prior = this.pose[i];
      if (!prior) continue;
      let sum = 0, count = 0;
      if (loopMatched) {
        scores[i] = Math.log(prior) + this.landmarkMatches(row, col, h, readings, landmarkGrid).score;
        maxScore = Math.max(maxScore, scores[i]);
        continue;
      }
      readings.forEach((reading, direction) => this.ray(row, col, (h + direction * 2) % 8, reading, (r, c, hit) => {
        const occupied = this.obstacles[r][c];
        // Close hits (at most two 20 cm cells) are given a stronger but still
        // imperfect likelihood than distant hits. These 0.82 / 0.70 values
        // are tuning assumptions, not measured JoyCar sensor accuracies.
        const hitReliability = reading > 0 && reading <= 2 * this.cellCm ? 0.82 : 0.70;
        sum += Math.log(hit ? (1 - hitReliability) + (2 * hitReliability - 1) * occupied : 0.7 - 0.4 * occupied);
        count++;
      }));
      scores[i] = Math.log(prior) + (count ? 4 * sum / count : 0);
      maxScore = Math.max(maxScore, scores[i]);
    }
    let total = 0;
    for (let i = 0; i < this.pose.length; i++) if (this.pose[i]) {
      this.pose[i] = Math.exp(scores[i] - maxScore);
      total += this.pose[i];
    }
    for (let i = 0; i < this.pose.length; i++) {
      const posterior = this.pose[i] / total;
      // An unconfirmed revisit is ambiguous, not proof of being somewhere
      // else. Temper the update to avoid overconfidence from a weak match.
      this.pose[i] = priorPose ? 0.5 * priorPose[i] + 0.5 * posterior : posterior;
    }
    this.marginalize();

    // Accumulate the probability that each cell was traversed or was a hit
    // across ALL possible poses. Fractional log-odds evidence prevents a
    // diffuse robot location from being treated as a certain measurement.
    const free = this.grid(0), hit = this.grid(0), closeHit = this.grid(0);
    for (let row = 0; row < this.size; row++) for (let col = 0; col < this.size; col++) for (let h = 0; h < 8; h++) {
      const p = this.pose[this.index(row, col, h)];
      if (!p) continue;
      readings.forEach((reading, direction) => this.ray(row, col, (h + direction * 2) % 8, reading, (r, c, occupied) => {
        (occupied ? hit : free)[r][c] += p;
        if (occupied && reading <= 2 * this.cellCm) closeHit[r][c] += p;
      }));
    }
    const evidence = Math.log(0.7 / 0.3);
    // Log odds let independent pieces of evidence add. Only the occupied
    // endpoint gets the close-range boost; free cells along the ray do not.
    const closeEvidence = Math.log(0.82 / 0.18);
    for (let r = 0; r < this.size; r++) for (let c = 0; c < this.size; c++) {
      const old = this.obstacles[r][c];
      // A real room can change. Predict that a previously observed cell has
      // a small chance of changing before applying new evidence. Weight that
      // forgetting by the probability this scan actually observed the cell,
      // so unexplored parts of the map do not fade merely as time passes.
      // Without this step, old log odds can overwhelm many later observations.
      const observed = Math.min(1, hit[r][c] + free[r][c]);
      const previousOdds = Math.log(old / (1 - old));
      const predictedOdds = previousOdds * (1 - 0.35 * observed);
      const logOdds = predictedOdds + evidence * (hit[r][c] - free[r][c]) +
        (closeEvidence - evidence) * closeHit[r][c];
      // Bound the confidence, while retaining enough history to reject noise.
      this.obstacles[r][c] = 1 / (1 + Math.exp(-Math.max(-3, Math.min(3, logOdds))));
      // Promote persistent high-confidence hit cells to named landmarks. A
      // single sonar return is not enough; contradictory free observations
      // reset the streak. Landmarks are retained as inactive if the map later
      // says the obstacle disappeared, rather than being treated as permanent.
      const landmark = existingLandmarkGrid[r][c];
      if (hit[r][c] >= 0.1 && hit[r][c] > free[r][c] && this.obstacles[r][c] >= 0.65) {
        this.sightings[r][c]++;
        // Require two separate close observations, not a single strong hit.
        this.closeSightings[r][c] = closeHit[r][c] >= 0.1 ? this.closeSightings[r][c] + 1 : 0;
      } else if (free[r][c] > hit[r][c] + 0.05) {
        this.sightings[r][c] = 0;
        this.closeSightings[r][c] = 0;
      }
      const established = this.closeSightings[r][c] >= 2 || this.sightings[r][c] >= 3;
      if (established && this.obstacles[r][c] >= 0.8) {
        if (landmark) { landmark.active = true; landmark.probability = this.obstacles[r][c]; }
        else this.landmarks.push({ id: this.nextLandmarkId++, row: r, col: c, active: true, probability: this.obstacles[r][c] });
      } else if (landmark) {
        landmark.probability = this.obstacles[r][c];
        if (this.obstacles[r][c] < 0.35) landmark.active = false;
      }
    }
  }
}
