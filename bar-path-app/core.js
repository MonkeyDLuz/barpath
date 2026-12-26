/* Bar path core: plate tracker (normalized cross-correlation) + metrics + phase detection.
   Pure functions, no DOM, so they can be tested in node and inlined in the page. */
const BP = (() => {
  const TPL = 44; // template size (downscaled px) the plate diameter is scaled to

  // RGBA -> gray at a given scale (nearest-ish box sample)
  function gray(data, w, h, s) {
    const gw = Math.max(1, Math.round(w * s)), gh = Math.max(1, Math.round(h * s));
    const out = new Float32Array(gw * gh), inv = 1 / s;
    for (let y = 0; y < gh; y++) {
      const sy = Math.min(h - 1, Math.floor((y + 0.5) * inv));
      for (let x = 0; x < gw; x++) {
        const sx = Math.min(w - 1, Math.floor((x + 0.5) * inv)), i = (sy * w + sx) * 4;
        out[y * gw + x] = 0.299 * data[i] + 0.587 * data[i + 1] + 0.114 * data[i + 2];
      }
    }
    return { g: out, w: gw, h: gh };
  }

  function patch(img, cx, cy, half, mask) {
    const n = 2 * half + 1, p = new Float32Array(n * n);
    let sum = 0, cnt = 0;
    for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) {
      const ix = Math.min(img.w - 1, Math.max(0, Math.round(cx - half + x)));
      const iy = Math.min(img.h - 1, Math.max(0, Math.round(cy - half + y)));
      const v = img.g[iy * img.w + ix]; p[y * n + x] = v;
      if (mask[y * n + x]) { sum += v; cnt++; }
    }
    const m = sum / cnt; let ss = 0;
    for (let i = 0; i < p.length; i++) { if (mask[i]) { p[i] -= m; ss += p[i] * p[i]; } else p[i] = 0; }
    const sd = Math.sqrt(ss) || 1;
    for (let i = 0; i < p.length; i++) p[i] /= sd;
    return p;
  }

  // rotation-invariant version of a patch: every pixel replaced by the mean of its ring (plates spin)
  function radialize(p, rad, mask) {
    const sum = new Float64Array(512), cnt = new Float64Array(512);
    for (let i = 0; i < p.length; i++) if (mask[i]) { sum[rad[i]] += p[i]; cnt[rad[i]]++; }
    const out = new Float32Array(p.length); let ss = 0, m = 0, c = 0;
    for (let i = 0; i < p.length; i++) if (mask[i]) { out[i] = sum[rad[i]] / cnt[rad[i]]; m += out[i]; c++; }
    m /= c; for (let i = 0; i < p.length; i++) if (mask[i]) { out[i] -= m; ss += out[i] * out[i]; }
    const sd = Math.sqrt(ss) || 1; for (let i = 0; i < p.length; i++) out[i] /= sd;
    return out;
  }
  class Tracker {
    // w,h: full frame size; cx,cy,r: plate centre and radius in full-frame px
    constructor(w, h, r) {
      this.s = Math.min(1, TPL / (2 * r));
      this.r = r * this.s;
      this.half = Math.ceil(this.r);
      const n = 2 * this.half + 1; this.n = n;
      this.mask = new Uint8Array(n * n);
      const mr = this.r * 0.97; // plate only: the background changes as the bar moves
      this.rad = new Int16Array(n * n);
      for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) this.rad[y * n + x] = Math.round(Math.hypot(x - this.half, y - this.half) * 1.5);
      for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) {
        const dx = x - this.half, dy = y - this.half;
        this.mask[y * n + x] = dx * dx + dy * dy <= mr * mr ? 1 : 0;
      }
      this.cnt = this.mask.reduce((a, b) => a + b, 0);
    }
    init(rgba, w, h, cx, cy) {
      const img = gray(rgba, w, h, this.s);
      this.pos = [cx * this.s, cy * this.s]; this.vel = [0, 0];
      this.orig = radialize(patch(img, this.pos[0], this.pos[1], this.half, this.mask), this.rad, this.mask);
      this.tpl = this.orig.slice();
      return { x: cx, y: cy, score: 1 };
    }
    track(rgba, w, h) {
      const img = gray(rgba, w, h, this.s);
      const px = this.pos[0] + this.vel[0], py = this.pos[1] + this.vel[1];
      const R = Math.ceil(this.r * 0.9 + Math.hypot(this.vel[0], this.vel[1]) * 0.6 + 3);
      const W = 2 * R + 1, sc = new Float32Array(W * W);
      let best = -2, bx = 0, by = 0;
      const { half, n, mask, tpl } = this, g = img.g, iw = img.w, ih = img.h;
      const idx = []; for (let i = 0; i < n * n; i++) if (mask[i]) idx.push(i);
      const ox = Math.round(px), oy = Math.round(py);
      for (let dy = -R; dy <= R; dy++) for (let dx = -R; dx <= R; dx++) {
        const cx = ox + dx, cy = oy + dy;
        let s1 = 0, s2 = 0, st = 0;
        for (let k = 0; k < idx.length; k++) {
          const i = idx[k], x = i % n, y = (i / n) | 0;
          let ix = cx - half + x, iy = cy - half + y;
          if (ix < 0) ix = 0; else if (ix >= iw) ix = iw - 1;
          if (iy < 0) iy = 0; else if (iy >= ih) iy = ih - 1;
          const v = g[iy * iw + ix]; s1 += v; s2 += v * v; st += v * tpl[i];
        }
        const varr = s2 - s1 * s1 / idx.length;
        const ncc = varr > 1e-6 ? st / Math.sqrt(varr) : 0; // tpl is zero-mean, unit norm
        // small motion prior keeps it from jumping to look-alike plates
        const d2 = (cx - px) ** 2 + (cy - py) ** 2;
        const v = ncc - 0.25 * d2 / (this.r * this.r);
        sc[(dy + R) * W + dx + R] = v;
        if (v > best) { best = v; bx = dx; by = dy; }
      }
      // sub-pixel parabola fit
      const at = (dx, dy) => (Math.abs(dx) > R || Math.abs(dy) > R) ? best : sc[(dy + R) * W + dx + R];
      const sub = (a, b, c) => { const d = a - 2 * b + c; return d < 0 ? 0.5 * (a - c) / d : 0; };
      const fx = ox + bx + sub(at(bx - 1, by), best, at(bx + 1, by));
      const fy = oy + by + sub(at(bx, by - 1), best, at(bx, by + 1));
      this.vel = [0.6 * (fx - this.pos[0]) + 0.4 * this.vel[0], 0.6 * (fy - this.pos[1]) + 0.4 * this.vel[1]];
      this.pos = [fx, fy];
      if (best > 0.4) { // slow template refresh, anchored to the original
        const cur = radialize(patch(img, fx, fy, half, mask), this.rad, mask);
        for (let i = 0; i < tpl.length; i++) tpl[i] = 0.75 * this.orig[i] + 0.25 * (0.6 * tpl[i] + 0.4 * cur[i]);
        let ss = 0; for (let i = 0; i < tpl.length; i++) ss += tpl[i] * tpl[i];
        const sd = Math.sqrt(ss) || 1; for (let i = 0; i < tpl.length; i++) tpl[i] /= sd;
      }
      return { x: fx / this.s, y: fy / this.s, score: best };
    }
    // one-off search around a predicted point (used to fill a skipped frame) without changing the track
    trackAt(rgba, w, h, x, y) {
      const keep = [this.pos, this.vel, this.tpl.slice()];
      this.pos = [x * this.s, y * this.s]; this.vel = [0, 0];
      const r = this.track(rgba, w, h);
      [this.pos, this.vel] = keep; this.tpl.set(keep[2]);
      return r;
    }
  }


  // Follows a few textured background patches (away from the bar) to measure camera movement.
  class CamTracker {
    constructor(w, h, plateX, plateR) { this.s = Math.min(1, 480 / w); this.px = plateX; this.pr = plateR; }
    init(rgba, w, h) {
      const img = gray(rgba, w, h, this.s), s = this.s, half = 24, g = img.g, iw = img.w, ih = img.h;
      const cands = [];
      for (let cy = half + 16; cy < ih - half - 16; cy += 10) for (let cx = half + 16; cx < iw - half - 16; cx += 10) {
        if (Math.abs(cx - this.px * s) < this.pr * s * 3.2 + half) continue; // keep clear of the lifter and the bar
        if (cy - half < 0 || cy + half >= ih) continue;
        let gx = 0, gy = 0;
        for (let y = cy - half; y < cy + half; y++) for (let x = cx - half; x < cx + half; x++) {
          const v = g[y * iw + x]; gx += Math.abs(g[y * iw + x + 1] - v); gy += Math.abs(g[(y + 1) * iw + x] - v);
        }
        cands.push({cx, cy, q: Math.min(gx, gy)});
      }
      cands.sort((a, b) => b.q - a.q);
      this.p = [];
      for (const c of cands) { if (this.p.length >= 4) break; if (this.p.every(p => Math.hypot(p.cx - c.cx, p.cy - c.cy) > half * 3)) this.p.push(c); }
      this.half = half;
      this.p.forEach(p => { p.t = this.cut(img, p.cx, p.cy); p.dx = 0; p.dy = 0; });
      this.last = [0, 0];
      return [0, 0];
    }
    cut(img, cx, cy) {
      const n = 2 * this.half, t = new Float32Array(n * n); let m = 0;
      for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) { const v = img.g[(cy - this.half + y) * img.w + cx - this.half + x]; t[y * n + x] = v; m += v; }
      m /= t.length; let ss = 0; for (let i = 0; i < t.length; i++) { t[i] -= m; ss += t[i] * t[i]; }
      const sd = Math.sqrt(ss) || 1; for (let i = 0; i < t.length; i++) t[i] /= sd; return t;
    }
    track(rgba, w, h) {
      const img = gray(rgba, w, h, this.s), n = 2 * this.half, R = 14, out = [];
      for (const p of this.p) {
        let best = -2, bx = 0, by = 0;
        for (let dy = -R; dy <= R; dy++) for (let dx = -R; dx <= R; dx++) {
          const x0 = Math.round(p.cx + p.dx + dx) - this.half, y0 = Math.round(p.cy + p.dy + dy) - this.half;
          if (x0 < 0 || y0 < 0 || x0 + n >= img.w || y0 + n >= img.h) continue;
          let s1 = 0, s2 = 0, st = 0;
          for (let y = 0; y < n; y++) { const row = (y0 + y) * img.w + x0; for (let x = 0; x < n; x++) { const v = img.g[row + x]; s1 += v; s2 += v * v; st += v * p.t[y * n + x]; } }
          const va = s2 - s1 * s1 / (n * n); const c = va > 1e-6 ? st / Math.sqrt(va) : 0;
          if (c > best) { best = c; bx = dx; by = dy; }
        }
        if (best > 0.8 && Math.hypot(bx, by) <= 8) out.push([p.dx + bx, p.dy + by, p]);
      }
      // accept only when at least two patches agree (an athlete walking past one patch is ignored)
      let ok = null;
      for (const a of out) { const agree = out.filter(b => Math.hypot(a[0] - b[0], a[1] - b[1]) <= 2.5); if (agree.length >= Math.min(2, this.p.length) && (!ok || agree.length > ok.length)) ok = agree; }
      if (ok) {
        const mx = ok.reduce((q, o) => q + o[0], 0) / ok.length, my = ok.reduce((q, o) => q + o[1], 0) / ok.length;
        this.p.forEach(p => { p.dx = mx; p.dy = my; });
        this.last = [mx / this.s, my / this.s];
      }
      return this.last; // camera shift in full-frame px (image content moved by this much)
    }
  }


  // Find the plate edge around a tap: cast rays, take the strongest light/dark edge on each,
  // fit a circle to those edge points (robustly), repeat from the new centre. Returns {x, y, r} in px.
  function fitPlate(rgba, w, h, tx, ty) {
    const img = gray(rgba, w, h, 1), g = img.g;
    const at = (x, y) => { const xi = Math.max(0, Math.min(w - 2, x | 0)), yi = Math.max(0, Math.min(h - 2, y | 0)), fx = x - xi, fy = y - yi, i = yi * w + xi;
      return g[i] * (1 - fx) * (1 - fy) + g[i + 1] * fx * (1 - fy) + g[i + w] * (1 - fx) * fy + g[i + w + 1] * fx * fy; };
    const rMin = Math.max(6, 0.02 * Math.min(w, h)), rMax = 0.3 * Math.min(w, h);
    let cx = tx, cy = ty, r = null;
    for (let it = 0; it < 3; it++) {
      const pts = [], radii = [], NR = 72;
      for (let k = 0; k < NR; k++) {
        const a = k / NR * Math.PI * 2, ca = Math.cos(a), sa = Math.sin(a);
        const lo = r ? r * 0.7 : rMin, hi = r ? r * 1.3 : rMax;
        let best = 0, br = 0, prev = null;
        const prof = []; for (let q = lo; q <= hi; q += 1) prof.push([q, at(cx + ca * q, cy + sa * q)]);
        for (let i = 2; i < prof.length - 2; i++) {
          const d = Math.abs((prof[i + 1][1] + prof[i + 2][1]) - (prof[i - 1][1] + prof[i - 2][1]));
          if (d > best) { best = d; br = prof[i][0]; }
        }
        if (best > 12) { radii.push(br); pts.push([cx + ca * br, cy + sa * br]); }
      }
      if (pts.length < 12) break;
      // keep points near the median radius (drops edges of arms, bar, background)
      const med = radii.slice().sort((a, b) => a - b)[radii.length >> 1];
      const keep = pts.filter((p, i) => Math.abs(radii[i] - med) < med * 0.15);
      if (keep.length < 10) { r = med; continue; }
      // algebraic circle fit (Kasa)
      let sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, sxz = 0, syz = 0, sz = 0; const n = keep.length;
      keep.forEach(([x, y]) => { const z = x * x + y * y; sx += x; sy += y; sxx += x * x; syy += y * y; sxy += x * y; sxz += x * z; syz += y * z; sz += z; });
      const M = [[sxx, sxy, sx], [sxy, syy, sy], [sx, sy, n]], B = [sxz, syz, sz];
      const det = m => m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
      const D = det(M); if (Math.abs(D) < 1e-9) { r = med; continue; }
      const col = (c) => M.map((row, i) => row.map((v, j) => j === c ? B[i] : v));
      const A = det(col(0)) / D, Bc = det(col(1)) / D, Cc = det(col(2)) / D;
      const ncx = A / 2, ncy = Bc / 2, nr = Math.sqrt(Math.max(0, Cc + ncx * ncx + ncy * ncy));
      if (!(nr > rMin && nr < rMax) || Math.hypot(ncx - tx, ncy - ty) > nr * 0.6) { r = med; continue; }
      cx = ncx; cy = ncy; r = nr;
    }
    return r ? {x: cx, y: cy, r} : null;
  }


  /* ---------- stick-figure refinement ----------
     poses: per frame a flat array [x, y, visibility] × 15 joints (normalised to the video) or null.
     Steps: fill short gaps, One-Euro smoothing (steady when still, responsive when fast),
     constant bone lengths with two-bone IK for arms and legs, hands held on the bar. */
  const PJ = {nose: 0, ls: 1, rs: 2, le: 3, re: 4, lw: 5, rw: 6, lh: 7, rh: 8, lk: 9, rk: 10, la: 11, ra: 12, lf: 13, rf: 14};
  function oneEuro(xs, ts, minCut, beta) {
    const out = xs.slice(); let px = null, pdx = 0, pt = null;
    const alpha = (cut, dt) => { const tau = 1 / (2 * Math.PI * cut); return 1 / (1 + tau / dt); };
    for (let i = 0; i < xs.length; i++) {
      if (xs[i] == null) { px = null; continue; }
      if (px == null) { out[i] = px = xs[i]; pdx = 0; pt = ts[i]; continue; }
      const dt = Math.max(1e-3, ts[i] - pt), dx = (xs[i] - px) / dt;
      const edx = pdx + alpha(1, dt) * (dx - pdx);
      const cut = minCut + beta * Math.abs(edx);
      out[i] = px = px + alpha(cut, dt) * (xs[i] - px); pdx = edx; pt = ts[i];
    }
    return out;
  }
  // place the middle joint B of chain A-B-C with fixed lengths l1, l2, on the side `sign`
  function ik(A, C, l1, l2, sign) {
    const dx = C[0] - A[0], dy = C[1] - A[1], d = Math.max(1e-6, Math.min(Math.hypot(dx, dy), l1 + l2 - 1e-6));
    const a = (l1 * l1 - l2 * l2 + d * d) / (2 * d), h = Math.sqrt(Math.max(0, l1 * l1 - a * a));
    const ux = dx / Math.hypot(dx, dy), uy = dy / Math.hypot(dx, dy);
    return [A[0] + ux * a - uy * h * sign, A[1] + uy * a + ux * h * sign];
  }
  const side = (A, C, B) => Math.sign((C[0] - A[0]) * (B[1] - A[1]) - (C[1] - A[1]) * (B[0] - A[0])) || 1;
  // bar: [{x, y}] normalised bar centre per frame; plateR in px; vw, vh video size; ts seconds; facing ±1
  function refinePose(poses, bar, ts, vw, vh, plateR, facing) {
    const n = poses.length; if (!n) return poses;
    const NJ = 15, VIS = 0.45;
    // per joint series in px
    const X = [], Y = [], Vv = [];
    for (let j = 0; j < NJ; j++) {
      X.push(poses.map(p => p && p[j * 3 + 2] >= 0.2 ? p[j * 3] * vw : null));
      Y.push(poses.map(p => p && p[j * 3 + 2] >= 0.2 ? p[j * 3 + 1] * vh : null));
      Vv.push(poses.map(p => p ? p[j * 3 + 2] : 0));
    }
    const fill = a => { let i = 0; while (i < n) { if (a[i] != null) { i++; continue; } let k = i; while (k < n && a[k] == null) k++; if (i > 0 && k < n && k - i <= 8) for (let q = i; q < k; q++) a[q] = a[i - 1] + (a[k] - a[i - 1]) * (q - i + 1) / (k - i + 1); i = k; } return a; };
    const scale = Math.max(vw, vh), cm = plateR * 2 / 45; // px per cm
    // 1. left/right swaps: from the side the near and far limbs often trade labels for a frame or two
    const groups = [[['lk', 'rk'], ['la', 'ra'], ['lf', 'rf']], [['le', 're'], ['lw', 'rw']]];
    const swapPair = (i, pairs) => pairs.forEach(([a, b]) => { const A = PJ[a], B = PJ[b]; [X[A][i], X[B][i]] = [X[B][i], X[A][i]]; [Y[A][i], Y[B][i]] = [Y[B][i], Y[A][i]]; [Vv[A][i], Vv[B][i]] = [Vv[B][i], Vv[A][i]]; });
    for (const pairs of groups) {
      const last = {}; // last seen position per joint
      for (let i = 0; i < n; i++) {
        let keep = 0, swap = 0, cnt = 0;
        for (const [a, b] of pairs) {
          const A = PJ[a], B = PJ[b], la = last[a], lb = last[b];
          if (X[A][i] == null || X[B][i] == null || !la || !lb) continue;
          const d = (x, y, p) => Math.hypot(x - p[0], y - p[1]);
          keep += d(X[A][i], Y[A][i], la) + d(X[B][i], Y[B][i], lb);
          swap += d(X[A][i], Y[A][i], lb) + d(X[B][i], Y[B][i], la); cnt++;
        }
        if (cnt && keep > 6 * cm * cnt && swap < keep * 0.5) swapPair(i, pairs);
        for (const [a, b] of pairs) for (const k of [a, b]) { const J = PJ[k]; if (X[J][i] != null) last[k] = [X[J][i], Y[J][i]]; }
      }
    }
    for (let j = 0; j < NJ; j++) { fill(X[j]); fill(Y[j]); }
    // 2. feet stay on the floor: while an ankle is down and still, hold ankle and toe where they are
    for (const sd of ['l', 'r']) {
      const A = PJ[sd + 'a'], F = PJ[sd + 'f'];
      const ys = Y[A].slice(0, 10).filter(v => v != null).sort((a, b) => a - b); if (ys.length < 3) continue;
      const floor = ys[ys.length >> 1];
      const down = Y[A].map((y, i) => y != null && Math.abs(y - floor) < 3 * cm && (i === 0 || Y[A][i - 1] == null || Math.hypot(X[A][i] - X[A][i - 1], y - Y[A][i - 1]) < 2 * cm));
      let i = 0;
      while (i < n) {
        if (!down[i]) { i++; continue; }
        let k = i; while (k < n && down[k]) k++;
        if (k - i >= 4) for (const J of [A, F]) {
          const med = arr => { const v = arr.slice(i, k).filter(q => q != null).sort((a, b) => a - b); return v.length ? v[v.length >> 1] : null; };
          const mx = med(X[J]), my = med(Y[J]); if (mx == null) continue;
          for (let q = i; q < k; q++) { X[J][q] = mx; Y[J][q] = my; if (Vv[J][q] < 0.5) Vv[J][q] = 0.5; }
        }
        i = k;
      }
    }
    // 3. smoothing in both directions (the video is recorded, so later frames can help too): no lag
    const tr = ts.map(t => ts[n - 1] - t).reverse();
    const twoWay = a => { const f = oneEuro(a, ts, 2.0, 0.9 / scale * 400); return oneEuro(f.slice().reverse(), tr, 2.0, 0.9 / scale * 400).reverse(); };
    for (let j = 0; j < NJ; j++) { X[j] = twoWay(X[j]); Y[j] = twoWay(Y[j]); }
    const P = (j, i) => X[j][i] == null || Y[j][i] == null ? null : [X[j][i], Y[j][i]];
    // bone lengths: median over frames where both ends are clearly seen
    const len = (a, b) => { const L = []; for (let i = 0; i < n; i++) if (Vv[a][i] > 0.7 && Vv[b][i] > 0.7 && P(a, i) && P(b, i)) L.push(Math.hypot(X[a][i] - X[b][i], Y[a][i] - Y[b][i])); L.sort((p, q) => p - q); return L.length >= 5 ? L[L.length >> 1] : null; };
    const out = poses.map(p => p ? p.slice() : null);
    for (let i = 0; i < n; i++) {
      if (!out[i]) { if (!(P(PJ.ls, i) || P(PJ.rs, i))) continue; out[i] = new Array(NJ * 3).fill(0); }
      const o = out[i];
      for (let j = 0; j < NJ; j++) if (P(j, i)) { o[j * 3] = X[j][i] / vw; o[j * 3 + 1] = Y[j][i] / vh; if (o[j * 3 + 2] < 0.2) o[j * 3 + 2] = 0.3; }
    }
    const grip = plateR * 2 * 0.16; // wrist sits ~7 cm from the bar axis
    for (const sd of ['l', 'r']) {
      const S = PJ[sd + 's'], E = PJ[sd + 'e'], Wr = PJ[sd + 'w'], H = PJ[sd + 'h'], K = PJ[sd + 'k'], A = PJ[sd + 'a'];
      const lu = len(S, E), lf = len(E, Wr), lt = len(H, K), ls = len(K, A);
      let eSign = null, kSign = null, eFlip = 0;
      for (let i = 0; i < n; i++) {
        const o = out[i]; if (!o) continue;
        const set = (j, pt, v) => { o[j * 3] = pt[0] / vw; o[j * 3 + 1] = pt[1] / vh; o[j * 3 + 2] = Math.max(o[j * 3 + 2], v); };
        // hands on the bar
        const b = bar[i] ? [bar[i].x * vw, bar[i].y * vh] : null, s = P(S, i), e = P(E, i);
        let w = P(Wr, i);
        if (b && s) {
          const ref = e || s, d = Math.hypot(ref[0] - b[0], ref[1] - b[1]) || 1;
          const pinned = [b[0] + (ref[0] - b[0]) / d * Math.min(grip, d * 0.5), b[1] + (ref[1] - b[1]) / d * Math.min(grip, d * 0.5)];
          if (!w || Vv[Wr][i] < VIS || Math.hypot(w[0] - b[0], w[1] - b[1]) > grip * 2.2) w = pinned;
          else w = [w[0] * 0.5 + pinned[0] * 0.5, w[1] * 0.5 + pinned[1] * 0.5];
          set(Wr, w, 0.8);
          if (lu && lf) {
            // elbow bend side: follow what was seen, but only flip after 3 frames in a row (no flicker)
            const seen = e ? side(s, w, e) : null;
            if (eSign == null) eSign = seen || -facing;
            else if (seen && seen !== eSign) { if (++eFlip >= 3) { eSign = seen; eFlip = 0; } } else eFlip = 0;
            set(E, ik(s, w, lu, lf, eSign), 0.8);
          }
        }
        // legs: constant thigh and shin
        const h = P(H, i), a = P(A, i), k = P(K, i);
        if (h && a && lt && ls) {
          // knees always bend forward (towards where the athlete faces), never backwards
          const uy = a[1] - h[1]; kSign = -(Math.sign(uy) || 1) * facing;
          set(K, ik(h, a, lt, ls, kSign), 0.8);
        }
      }
    }
    return out.map(o => o && o.map(v => Math.round(v * 10000) / 10000));
  }

  // centred moving average
  function smooth(a, k) {
    const out = new Array(a.length);
    for (let i = 0; i < a.length; i++) {
      let s = 0, c = 0;
      for (let j = Math.max(0, i - k); j <= Math.min(a.length - 1, i + k); j++) { s += a[j]; c++; }
      out[i] = s / c;
    }
    return out;
  }
  function deriv(v, t) {
    return v.map((_, i) => {
      const a = Math.max(0, i - 1), b = Math.min(v.length - 1, i + 1);
      return t[b] > t[a] ? (v[b] - v[a]) / (t[b] - t[a]) : 0;
    });
  }

  const OLY = ['snatch', 'clean', 'cj'];
  // phase names per lift (the positions used in the Lift app)
  const PULL = ['Setup', 'First pull', 'Transition', 'Second pull'];
  const LIFT_PHASES = {
    snatch: [...PULL, 'Turnover', 'Catch', 'Recovery'],
    clean: [...PULL, 'Pull under', 'Catch', 'Recovery'],
    cj: [...PULL, 'Pull under', 'Catch', 'Recovery', 'Pause', 'Dip', 'Drive', 'Split catch', 'Jerk recovery'],
  };
  const NAMES = { oly: LIFT_PHASES.snatch, down: ['Eccentric', 'Concentric'], dl: ['Concentric', 'Lowering'] };
  const phaseNames = lift => LIFT_PHASES[lift] || NAMES[kind(lift)];
  const kind = lift => OLY.includes(lift) ? 'oly' : lift === 'deadlift' ? 'dl' : 'down';
  const imax = (a, s, e) => { let b = s; for (let i = s; i <= e; i++) if (a[i] > a[b]) b = i; return b; };
  const imin = (a, s, e) => { let b = s; for (let i = s; i <= e; i++) if (a[i] < a[b]) b = i; return b; };

  // frames: [{t (video s), x, y (video px)}]; plateR video px; facing 1 = athlete faces right, -1 left
  // clip: slow-motion factor (real time = video time / clip)
  function series(frames, plateR, facing, clip) {
    const m = 0.45 / (2 * plateR); // metres per px (45 cm bumper)
    const t = frames.map(f => (f.t - frames[0].t) / clip);
    const X = smooth(frames.map(f => (f.x - frames[0].x) * m * facing), 1);
    const Y = smooth(frames.map(f => -(f.y - frames[0].y) * m), 1);
    const vy = smooth(deriv(Y, t), 2), vx = smooth(deriv(X, t), 2);
    return { t, X, Y, vy, vx, m };
  }

  // returns boundary indices b (phases[i] = b[i]..b[i+1]); kneeH = bar height (m) of the knee at lift-off, or null
  function autoPhases(S, lift, kneeH) {
    const { Y, vy } = S, last = Y.length - 1, k = kind(lift);
    if (last < 4) return k === 'oly' ? [...new Array(phaseNames(lift).length).fill(0), last] : [0, 0, last];
    if (k === 'oly') {
      // b = [start, lift-off, knee, power position, peak speed (full extension), top of the pull, bottom of the catch, standing]
      //     (+ for the jerk: dip start, dip bottom, end of drive, bar fixed overhead, end)
      const dt = (S.t[last] - S.t[0]) / last || 1 / 30, fr = sec => Math.max(1, Math.round(sec / dt));
      let lo = 0; while (lo < last && vy[lo] < 0.1) lo++;               // lift-off (Setup ends)
      let a1 = lo; while (a1 < last && vy[a1] < 0.5) a1++;               // clearly moving up
      let t0 = a1; while (t0 < last && vy[t0] > 0) t0++;                 // bar stops rising
      const top = imax(Y, a1, Math.min(last, t0 + 1));                   // top of the pull: athlete is under the bar
      const vpk = imax(vy, lo, top);                                     // end of second pull = peak bar speed
      const kh = kneeH != null && kneeH > 0.05 ? kneeH : Y[top] * 0.33;
      let knee = lo; while (knee < vpk && Y[knee] < kh) knee++;
      // transition (knee → power position): the bar slows or holds speed while the knees re-bend;
      // second pull starts at the last speed dip before the peak, else when the bar is halfway from knee to full extension
      let pw = -1;
      for (let i = vpk - 1; i > knee; i--) if (vy[i] <= vy[i - 1] && vy[i] <= vy[i + 1] && vy[i] < vy[vpk] * 0.9) { pw = i; break; }
      if (pw < 0) { pw = knee; while (pw < vpk && Y[pw] < Y[knee] + 0.5 * (Y[vpk] - Y[knee])) pw++; }
      pw = Math.max(knee, Math.min(pw, vpk));
      // bottom of the catch: lowest point after the top, before the athlete stands up
      let c = top;
      for (let i = top + 1; i <= last; i++) { if (Y[i] < Y[c]) c = i; if (Y[i] > Y[c] + 0.03) break; }
      if (c === top) c = Math.min(last, top + 1);
      const still = (i, n) => { for (let j = i; j <= Math.min(last, i + n); j++) if (Math.abs(vy[j]) > 0.06) return false; return i + n <= last; };
      let fin;
      if (lift === 'cj') {
        // clean recovery ends at the first still stand after the bottom (the jerk comes after)
        fin = -1; const rise = Math.max(0.03, Math.min(0.1, (Y[top] - Y[c]) * 0.5));
        for (let i = c + 1; i <= last; i++) if (Y[i] > Y[c] + rise && still(i, fr(0.15))) { fin = i; break; }
        if (fin < 0) fin = last;
      } else {
        fin = c; for (let i = c; i <= last; i++) if (Y[i] > Y[fin] - 0.005) fin = i;
        while (fin < last && Math.abs(vy[fin]) > 0.05) fin++;
      }
      const b = [0, lo, knee, pw, vpk, top, c, fin];
      if (lift !== 'cj') return b;
      // jerk: pause (standing with the bar racked) → dip → drive → split catch → jerk recovery
      let d0 = -1; for (let i = fin + 1; i <= last; i++) if (Y[i] < Y[fin] - 0.015 && vy[i] < -0.1) { d0 = i; break; }
      if (d0 < 0) return [...b, last, last, last, last, last];
      while (d0 > fin + 1 && vy[d0 - 1] < -0.03) d0--;                     // start of the dip
      let db = d0; while (db < last && vy[db] < 0) db++;                   // bottom of the dip: bar stops going down
      const drv = imax(vy, db, Math.min(last, db + fr(0.5)));              // end of drive: peak bar speed up
      let jt = drv; while (jt < last && vy[jt] > 0) jt++;                  // bar stops rising: athlete is under it
      let sc = jt; while (sc < last && !still(sc, fr(0.1))) sc++;          // split catch: bar fixed overhead
      if (sc >= last) sc = Math.min(last, jt + fr(0.2));
      return [...b, d0, db, drv, sc, last];
    }
    if (k === 'dl') {
      let lo = 0; while (lo < last && vy[lo] < 0.05) lo++;
      const hi = imax(Y, lo, last);
      return [lo, hi, last];
    }
    const bot = imin(Y, 0, last);
    let s0 = bot; while (s0 > 0 && vy[s0 - 1] < -0.03) s0--;
    let hi = imax(Y, bot, last); while (hi > bot && vy[hi] < 0.03 && Y[hi - 1] > Y[hi] - 0.005) hi--;
    return [s0, bot, Math.max(bot + 1, hi)];
  }

  // ang: optional {knee:[], hip:[]} degrees per frame
  function metrics(S, lift, b, ang) {
    const { t, X, Y, vy } = S, k = kind(lift);
    const cm = v => Math.round(v * 1000) / 10, r2 = v => Math.round(v * 100) / 100, dg = v => v == null ? null : Math.round(v);
    const out = [];
    const angAt = (name, i) => ang && ang[name] && ang[name][i] != null ? dg(ang[name][i]) : null;
    if (k === 'oly') {
      const [, lo, , , vpk, , c] = b;
      const top = imax(Y, vpk, Math.max(vpk, c));
      const pk = imax(vy, lo, Math.max(lo, c));
      const fwd = imax(X, lo, Math.max(lo, c)), back = imin(X, vpk, Math.max(vpk, c));
      out.push(['Peak bar speed', r2(vy[pk]), 'm/s', pk], ['Max pull height', cm(Y[top]), 'cm', top],
        ['Catch height', cm(Y[c]), 'cm', c], ['Drop under', cm(Y[top] - Y[c]), 'cm', c],
        ['Max forward of start', cm(Math.max(0, X[fwd])), 'cm', fwd], ['Bar vs start at catch', cm(X[c]), 'cm', c],
        ['Loop (fwd → back)', cm(X[fwd] - X[back]), 'cm', back]);
      const kc = angAt('knee', c), hc = angAt('hip', c);
      if (kc != null) out.push(['Knee angle at catch', kc, '°', c]);
      if (hc != null) out.push(['Hip angle at catch', hc, '°', c]);
      if (b.length > 9 && b[9] > b[8]) {
        const [d0, db, drv, sc] = b.slice(8);
        out.push(['Dip depth', cm(Y[d0] - Y[db]), 'cm', db], ['Drive speed', r2(vy[drv]), 'm/s', drv],
          ['Jerk height', cm(Y[sc]), 'cm', sc], ['Jerk bar travel (fwd +)', cm(X[sc] - X[d0]), 'cm', sc]);
      }
      // time of each phase (Setup left out)
      phaseNames(lift).forEach((n, p) => { if (p > 0 && b[p + 1] > b[p]) out.push([n + ' time', r2(t[b[p + 1]] - t[b[p]]), 's', b[p + 1]]); });
    } else {
      const dl = k === 'dl';
      const s = dl ? b[0] : b[1], e = dl ? b[1] : b[2];
      let sum = 0; for (let i = s; i <= e; i++) sum += vy[i];
      const mean = e > s ? sum / (e - s + 1) : 0;
      const pk = imax(vy, s, e);
      const mid = Math.round((s + e) / 2), p1 = imax(vy, s, mid), p2 = imax(vy, mid, e), stick = imin(vy, p1, Math.max(p1, p2));
      let xs = [Infinity, -Infinity]; for (let i = b[0]; i <= b[b.length - 1]; i++) { xs[0] = Math.min(xs[0], X[i]); xs[1] = Math.max(xs[1], X[i]); }
      out.push(['Mean concentric speed', r2(mean), 'm/s', null], ['Peak concentric speed', r2(vy[pk]), 'm/s', pk],
        ['Range of motion', cm(Math.abs(Y[e] - Y[s])), 'cm', s], ['Sticking point speed', r2(vy[stick]), 'm/s', stick],
        ['Horizontal travel', cm(xs[1] - xs[0]), 'cm', null], ['Concentric time', r2(t[e] - t[s]), 's', e]);
      if (!dl) { const kd = ang && ang.knee ? imin(ang.knee.map(v => v == null ? 999 : v), b[0], b[2]) : null;
        if (kd != null && ang.knee[kd] != null) out.push(['Deepest knee angle', dg(ang.knee[kd]), '°', kd]); }
      else { const ks = angAt('knee', s), hs = angAt('hip', s);
        if (ks != null) out.push(['Knee angle at lift-off', ks, '°', s]); if (hs != null) out.push(['Hip angle at lift-off', hs, '°', s]); }
    }
    return out;
  }

  const angle = (a, b, c) => { // angle at b, degrees
    const v1 = [a[0] - b[0], a[1] - b[1]], v2 = [c[0] - b[0], c[1] - b[1]];
    const d = Math.hypot(...v1) * Math.hypot(...v2);
    return d ? Math.acos(Math.max(-1, Math.min(1, (v1[0] * v2[0] + v1[1] * v2[1]) / d))) * 180 / Math.PI : null;
  };

  // Coach's joint fixes. edits = {frame: {joint: [x, y]}} (normalised).
  // Where the tracker found the joint, a fix is an offset that blends linearly between fixed frames and fades out
  // over `fade` frames outside them. Where it found nothing, the fix places the joint, and the gaps between
  // placed/found points (up to `gap` frames) are filled in a straight line.
  function applyEdits(pose, edits, n, fade = 8, gap = 15) {
    if (!edits) return pose;
    n = pose ? pose.length : n;
    const keys = Object.keys(edits).map(Number).filter(i => i >= 0 && i < n).sort((a, b) => a - b);
    if (!keys.length) return pose;
    const base = pose || new Array(n).fill(null);
    const out = base.map(p => p && p.slice());
    const has = (p, j) => p && p[j * 3 + 2] > 0.25;
    for (let j = 0; j < 15; j++) {
      const ks = keys.filter(i => edits[i][j]);
      if (!ks.length) continue;
      const K = ks.filter(i => has(base[i], j)).map(i => ({i, dx: edits[i][j][0] - base[i][j * 3], dy: edits[i][j][1] - base[i][j * 3 + 1]}));
      if (K.length) for (let i = 0; i < n; i++) {
        if (!has(out[i], j)) continue;
        let dx, dy, w;
        if (i <= K[0].i) { w = Math.max(0, 1 - (K[0].i - i) / fade); dx = K[0].dx * w; dy = K[0].dy * w; }
        else if (i >= K[K.length - 1].i) { const k = K[K.length - 1]; w = Math.max(0, 1 - (i - k.i) / fade); dx = k.dx * w; dy = k.dy * w; }
        else { let a = 0; while (K[a + 1].i < i) a++; const A = K[a], B = K[a + 1], u = (i - A.i) / (B.i - A.i); dx = A.dx + (B.dx - A.dx) * u; dy = A.dy + (B.dy - A.dy) * u; w = 1; }
        if (!w) continue;
        out[i][j * 3] += dx; out[i][j * 3 + 1] += dy; out[i][j * 3 + 2] = Math.max(out[i][j * 3 + 2], 0.9 * w);
      }
      // joints placed by hand where the tracker had nothing
      const placed = new Set();
      for (const i of ks) if (!has(base[i], j)) { if (!out[i]) out[i] = new Array(45).fill(0); out[i][j * 3] = edits[i][j][0]; out[i][j * 3 + 1] = edits[i][j][1]; out[i][j * 3 + 2] = 1; placed.add(i); }
      if (!placed.size) continue;
      // fill the gaps next to placed joints from the nearest known points on each side
      const known = []; for (let i = 0; i < n; i++) if (has(out[i], j)) known.push(i);
      for (let q = 0; q < known.length - 1; q++) {
        const a = known[q], b = known[q + 1]; if (b - a < 2 || b - a > gap || !(placed.has(a) || placed.has(b))) continue;
        for (let i = a + 1; i < b; i++) { const u = (i - a) / (b - a); if (!out[i]) out[i] = new Array(45).fill(0);
          out[i][j * 3] = out[a][j * 3] + (out[b][j * 3] - out[a][j * 3]) * u; out[i][j * 3 + 1] = out[a][j * 3 + 1] + (out[b][j * 3 + 1] - out[a][j * 3 + 1]) * u; out[i][j * 3 + 2] = 0.8; }
      }
    }
    return out;
  }
  // bottom of the catch: lowest bar point in the Catch phase (snatch / clean)
  const catchIdx = an => an.b[6]; // bottom of the catch (snatch / clean)
  return { Tracker, CamTracker, fitPlate, refinePose, applyEdits, catchIdx, phaseNames, LIFT_PHASES, series, autoPhases, metrics, angle, smooth, gray, NAMES, kind };
})();
if (typeof module !== 'undefined') module.exports = BP;
