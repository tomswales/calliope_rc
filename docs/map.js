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
  move(command, seconds, speed, turnRate) {
    if (!seconds || !command || command === 'STOP') return;
    const moves = { FWD: [1, 0], BACK: [-1, 0], LEFT: [0, -1], RIGHT: [0, 1],
      HALFLEFT: [1, -0.5], HALFRIGHT: [1, 0.5] };
    if (!moves[command]) return;
    const [forward, turn] = moves[command];
    const next = new Float64Array(this.pose.length);
    // Linear interpolation spreads mass between cells and headings instead of
    // rounding a small movement away. A little random drift models imperfect
    // speed/course. Probability that reaches the map edge stays at the edge.
    const drift = Math.min(0.2, 0.10 * seconds);
    const headingDrift = Math.min(0.2, 0.06 * seconds);
    const headingChange = turn * turnRate * seconds / 45;
    for (let row = 0; row < this.size; row++) for (let col = 0; col < this.size; col++) {
      for (let h = 0; h < this.headings; h++) {
        const p = this.pose[this.index(row, col, h)];
        if (!p) continue;
        const angle = (h * 45 + turn * turnRate * seconds / 2) * Math.PI / 180;
        const distance = forward * speed * seconds / this.cellCm;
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
    // First use the previous map as a weak likelihood for each possible pose.
    // Averaging log-likelihood over the ray avoids overconfidence in long rays.
    const scores = new Float64Array(this.pose.length);
    let maxScore = -Infinity;
    for (let row = 0; row < this.size; row++) for (let col = 0; col < this.size; col++) for (let h = 0; h < 8; h++) {
      const i = this.index(row, col, h), prior = this.pose[i];
      if (!prior) continue;
      let sum = 0, count = 0;
      readings.forEach((reading, direction) => this.ray(row, col, (h + direction * 2) % 8, reading, (r, c, hit) => {
        const occupied = this.obstacles[r][c];
        // A sensor is deliberately imperfect: P(observation | matching cell)
        // is 0.7, versus 0.3 for a contradictory cell.
        sum += Math.log(hit ? 0.3 + 0.4 * occupied : 0.7 - 0.4 * occupied);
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
    for (let i = 0; i < this.pose.length; i++) this.pose[i] /= total;
    this.marginalize();

    // Accumulate the probability that each cell was traversed or was a hit
    // across ALL possible poses. Fractional log-odds evidence prevents a
    // diffuse robot location from being treated as a certain measurement.
    const free = this.grid(0), hit = this.grid(0);
    for (let row = 0; row < this.size; row++) for (let col = 0; col < this.size; col++) for (let h = 0; h < 8; h++) {
      const p = this.pose[this.index(row, col, h)];
      if (!p) continue;
      readings.forEach((reading, direction) => this.ray(row, col, (h + direction * 2) % 8, reading, (r, c, occupied) => {
        (occupied ? hit : free)[r][c] += p;
      }));
    }
    const evidence = Math.log(0.7 / 0.3);
    for (let r = 0; r < this.size; r++) for (let c = 0; c < this.size; c++) {
      const old = this.obstacles[r][c];
      const logOdds = Math.log(old / (1 - old)) + evidence * (hit[r][c] - free[r][c]);
      // Clamping avoids numerical certainty and allows later scans to correct it.
      this.obstacles[r][c] = 1 / (1 + Math.exp(-Math.max(-5, Math.min(5, logOdds))));
    }
  }
}
