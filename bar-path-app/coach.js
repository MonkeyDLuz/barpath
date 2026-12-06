/* Coaching engine: reads key positions of a snatch or clean from the bar path and the refined stick figure,
   measures them, and checks them against fault rules whose limits, cues and drills the coach can edit.
   Pure functions, no DOM. */
const BPC = (() => {
  const J = {nose: 0, ls: 1, rs: 2, le: 3, re: 4, lw: 5, rw: 6, lh: 7, rh: 8, lk: 9, rk: 10, la: 11, ra: 12, lf: 13, rf: 14};
  const deg = r => r * 180 / Math.PI;
  const angle = (a, b, c) => { const v1 = [a[0] - b[0], a[1] - b[1]], v2 = [c[0] - b[0], c[1] - b[1]], d = Math.hypot(...v1) * Math.hypot(...v2); return d ? deg(Math.acos(Math.max(-1, Math.min(1, (v1[0] * v2[0] + v1[1] * v2[1]) / d)))) : null; };
  const imax = (a, s, e) => { let b = s; for (let i = s; i <= e; i++) if (a[i] != null && (a[b] == null || a[i] > a[b])) b = i; return b; };
  const imin = (a, s, e) => { let b = s; for (let i = s; i <= e; i++) if (a[i] != null && (a[b] == null || a[i] < a[b])) b = i; return b; };
  const r1 = v => v == null || !isFinite(v) ? null : Math.round(v * 10) / 10;

  // Per-frame body measurements. an: {frames, pose (refined), S, vw, vh, facing, side}
  function measure(an) {
    const n = an.frames.length, f = an.facing, m = an.S.m * 100; // cm per px
    const sd = an.side || (f === 1 ? 'r' : 'l');
    const P = (i, k) => { const p = an.pose && an.pose[i]; if (!p) return null; const q = J[sd + k] * 3; return p[q + 2] >= 0.3 ? [p[q] * an.vw, p[q + 1] * an.vh] : null; };
    const bar = i => [an.frames[i].x * an.vw, an.frames[i].y * an.vh];
    const out = {torso: [], shin: [], knee: [], hip: [], elbow: [], hipH: [], shH: [], shVsBar: [], barToHip: [], footX: [], barVsFoot: [], upperArm: [], barAboveKnee: [], barAboveHip: []};
    for (let i = 0; i < n; i++) {
      const s = P(i, 's'), h = P(i, 'h'), k = P(i, 'k'), a = P(i, 'a'), ft = P(i, 'f'), e = P(i, 'e'), w = P(i, 'w'), b = bar(i);
      out.torso.push(s && h ? deg(Math.atan2(f * (s[0] - h[0]), h[1] - s[1])) : null);      // 0 = upright, + = leaning forward
      out.shin.push(k && a ? deg(Math.atan2(f * (k[0] - a[0]), a[1] - k[1])) : null);       // + = knees forward of ankles
      out.knee.push(h && k && a ? angle(h, k, a) : null);
      out.hip.push(s && h && k ? angle(s, h, k) : null);
      out.elbow.push(s && e && w ? angle(s, e, w) : null);
      out.upperArm.push(s && e ? deg(Math.atan2(e[1] - s[1], Math.abs(e[0] - s[0]) + 1e-6)) : null); // degrees the elbow sits below the shoulder
      out.hipH.push(h && a ? (a[1] - h[1]) * m : null);
      out.shH.push(s && a ? (a[1] - s[1]) * m : null);
      out.shVsBar.push(s ? f * (s[0] - b[0]) * m : null);
      out.barToHip.push(h ? f * (b[0] - h[0]) * m : null);
      const mid = a && ft ? [(a[0] + ft[0]) / 2, (a[1] + ft[1]) / 2] : a;
      out.footX.push(mid ? mid[0] : null);
      out.barVsFoot.push(mid ? f * (b[0] - mid[0]) * m : null);
      out.barAboveKnee.push(k ? (k[1] - b[1]) * m : null);
      out.barAboveHip.push(h ? (h[1] - b[1]) * m : null);
    }
    return out;
  }

  // Key frames of a snatch/clean. b = phase boundaries [lift-off, knee, 2nd pull end, catch, catch end, finish]
  function positions(an, M) {
    const S = an.S, b = an.b, last = an.frames.length - 1, Y = S.Y, vy = S.vy;
    const lo = b[0];
    const top = imax(Y, b[2], Math.max(b[2], b[3]));
    let kneeIdx = null; for (let i = lo; i <= top; i++) if (M.barAboveKnee[i] != null && M.barAboveKnee[i] >= 0) { kneeIdx = i; break; }
    if (kneeIdx == null) kneeIdx = b[1];
    // power position: bar reaches the upper thigh (just below the hip crease)
    let powIdx = null; for (let i = kneeIdx; i <= top; i++) if (M.barAboveHip[i] != null && M.barAboveHip[i] >= -12) { powIdx = i; break; }
    if (powIdx == null) powIdx = Math.round((kneeIdx + b[2]) / 2);
    const extIdx = imax(M.hip, powIdx, Math.max(powIdx, Math.min(top, b[2] + 3)));
    // when the bar stops falling (end of the drop)
    const vmin = imin(vy, top, Math.max(top, b[3]));
    let settle = vmin; while (settle < b[3] && vy[settle] < -0.25) settle++;
    // receive: snatch = arms locked overhead, clean = bar on the shoulders; else the moment the bar stops falling
    let recv = null;
    for (let i = top; i <= settle; i++) {
      if (an.lift === 'snatch' && M.elbow[i] != null && M.elbow[i] >= 165 && M.barAboveHip[i] != null && M.barAboveHip[i] > 40) { recv = i; break; }
      // clean: bar resting near the shoulders (shoulders within 12 cm of the bar, both horizontally and in height)
      if (an.lift === 'clean' && i > top && M.shVsBar[i] != null && Math.abs(M.shVsBar[i]) < 12 && M.shH[i] != null && M.hipH[i] != null && M.barAboveHip[i] != null && Math.abs((M.shH[i] - M.hipH[i]) - M.barAboveHip[i]) < 12) { recv = i; break; }
    }
    if (recv == null) recv = settle;
    return {
      settle,
      list: [
        {k: 'start', name: 'Start', i: lo}, {k: 'knee', name: 'Knee pass', i: kneeIdx}, {k: 'power', name: 'Power position', i: powIdx},
        {k: 'ext', name: 'Full extension', i: extIdx}, {k: 'recv', name: 'Receive', i: recv}, {k: 'bottom', name: 'Bottom of catch', i: b[3]},
        {k: 'finish', name: 'Recovery', i: b[5]}],
      lo, kneeIdx, powIdx, extIdx, top, recv, bottom: b[3], finish: b[5], last
    };
  }

  /* ---------- rules ----------
     dir: 'gt' = fault when value is above the limit, 'lt' = below. Units shown to the coach. */
  const RULES = [
    {id: 'shoulders_behind', group: 'First pull', name: 'Shoulders behind the bar at the start', lifts: ['snatch', 'clean'], unit: 'cm', dir: 'lt', minor: -2, major: -6,
      what: 'Shoulders vs bar at lift-off (+ = in front)',
      cue: 'Shoulders over or slightly in front of the bar before it leaves the floor.',
      why: 'With the shoulders behind the bar the hips sit too low, so they shoot up first and the bar swings forward.',
      drills: ['Positional snatch/clean deadlift: set up, hold the start 3 s, lift', 'Pause pull: 2 s pause just off the floor', 'Start-position holds with a dowel against the shins']},
    {id: 'hips_first', group: 'First pull', name: 'Hips rise before the shoulders', lifts: ['snatch', 'clean'], unit: '°', dir: 'gt', minor: 8, major: 15,
      what: 'Extra forward lean of the back from lift-off to knee pass',
      cue: 'Push the floor away — chest and hips rise together.',
      why: 'When the hips go first the back angle closes, the bar drifts forward and the athlete arrives at the hips without a strong power position.',
      drills: ['Halting deadlift to the knee (2 s pause, back angle unchanged)', 'Tempo pull: 3 s from floor to knee', 'Segment pull: pause below the knee and above the knee']},
    {id: 'drift_first_pull', group: 'First pull', name: 'Bar drifts forward off the floor', lifts: ['snatch', 'clean'], unit: 'cm', dir: 'gt', minor: 4, major: 7,
      what: 'How far the bar travels forward before the knees',
      cue: 'Sweep the bar back towards you — knees out of the way, lats on.',
      why: 'A bar that moves forward early pulls the athlete onto the toes and makes the contact and catch drift forward too.',
      drills: ['Snatch/clean deadlift: "bend the bar" to keep it on the shins', 'Pause at the knee checking the bar is over the midfoot', 'Floor-to-knee pulls filmed from the side']},
    {id: 'early_arm_bend', group: 'Second pull', name: 'Arms bend before full extension', lifts: ['snatch', 'clean'], unit: '°', dir: 'lt', minor: 160, major: 150,
      what: 'Smallest elbow angle before full extension (180° = straight)',
      cue: 'Long arms — the legs and hips finish the pull, then the arms pull you under.',
      why: 'Bending the arms early cuts the leg drive short and takes power away from the hips.',
      drills: ['Snatch/clean pull with straight arms', 'Hang snatch/clean from the power position, arms loose like ropes', 'Jump shrug']},
    {id: 'bar_away', group: 'Second pull', name: 'Bar away from the hips at contact', lifts: ['snatch', 'clean'], unit: 'cm', dir: 'gt', minor: 20, major: 26,
      what: 'Bar in front of the hip joint at the power position',
      cue: 'Keep the bar close — brush the hips (snatch) or upper thighs (clean).',
      why: 'If the bar is far from the hips, hip extension pushes it forward instead of up.',
      drills: ['Hang snatch/clean from mid-thigh, focus on contact', 'Snatch/clean pull with a pause at the power position', 'Dip snatch/clean (dip and drive)']},
    {id: 'incomplete_ext', group: 'Second pull', name: 'Incomplete extension', lifts: ['snatch', 'clean'], unit: '°', dir: 'lt', minor: 170, major: 160,
      what: 'Largest hip angle at the top of the pull (180° = fully open)',
      cue: 'Finish tall — legs and hips all the way through before you pull under.',
      why: 'Cutting the pull short leaves power on the floor and the bar does not get high enough.',
      drills: ['Pull with a 1 s hold at full extension', 'Jump shrug', 'Hang power snatch/clean, focus on standing tall']},
    {id: 'loop', group: 'Turnover and catch', name: 'Big loop (bar swings out)', lifts: ['snatch', 'clean'], unit: 'cm', dir: 'gt', minor: 10, major: 15,
      what: 'Bar travel forward then back after contact',
      cue: 'Up, not out — keep the bar close after contact and pull yourself under.',
      why: 'A big loop means the bar swings away and has to be chased, which costs time and balance.',
      drills: ['Muscle snatch / muscle clean', 'Hang snatch/clean from above the knee', 'High pull with the bar brushing the body']},
    {id: 'jump_forward', group: 'Turnover and catch', name: 'Jumping forward', lifts: ['snatch', 'clean'], unit: 'cm', dir: 'gt', minor: 5, major: 10,
      what: 'How far the feet land in front of where they started',
      cue: 'Stay over the midfoot and pull yourself down, not forward.',
      why: 'Jumping forward usually follows a bar that swung forward; the athlete chases it and loses balance.',
      drills: ['No-feet snatch/clean (feet stay put)', 'Tall snatch / tall clean', 'Tape lines on the floor to see the landing']},
    {id: 'jump_back', group: 'Turnover and catch', name: 'Jumping far back', lifts: ['snatch', 'clean'], unit: 'cm', dir: 'gt', minor: 15, major: 25,
      what: 'How far the feet land behind where they started',
      cue: 'Feet out to the sides, not back — land where you can stand up.',
      why: 'A small step back is normal; a big one often comes from leaning back and pulling the bar over the head.',
      drills: ['No-feet snatch/clean', 'Snatch/clean from the power position with footprints taped on the floor', 'Pull to full extension with balance over the midfoot']},
    {id: 'bar_forward_catch', group: 'Turnover and catch', name: 'Bar forward in the catch', lifts: ['snatch', 'clean'], unit: 'cm', dir: 'gt', minor: 10, major: 16,
      what: 'Bar in front of the midfoot at the receive',
      cue: 'Receive the bar over the middle of the foot.',
      why: 'A bar caught in front of the base is hard to hold and often lost forward.',
      drills: ['Snatch balance / tall clean', 'Overhead squat with a pause / front squat with a pause', 'Hang snatch/clean from the power position']},
    {id: 'slow_turnover', group: 'Turnover and catch', name: 'Slow turnover', lifts: ['snatch', 'clean'], unit: 's', dir: 'gt', minor: 0.35, major: 0.5,
      what: 'Time from full extension to the receive',
      cue: 'Finish the pull, then pull yourself under fast and aggressively.',
      why: 'A slow turnover lets the bar drop and crash on the athlete.',
      drills: ['Tall snatch / tall clean', 'Drop snatch / drop clean', 'Muscle snatch / muscle clean']},
    {id: 'catch_high', group: 'Turnover and catch', name: 'Catching high', lifts: ['snatch', 'clean'], unit: '°', dir: 'gt', minor: 100, major: 120, notForPower: true,
      what: 'Knee angle at the bottom of the catch (smaller = deeper)',
      cue: 'Pull under and sit straight into the bottom.',
      why: 'Catching high and riding down later is slower and less stable with heavy weights.',
      drills: ['Overhead squat with a pause / front squat with a pause', 'Snatch balance / tall clean', 'Drop snatch']},
    {id: 'press_out', group: 'Turnover and catch', name: 'Press-out', lifts: ['snatch'], unit: '°', dir: 'gt', minor: 10, major: 20,
      what: 'How much the elbows straighten after the receive',
      cue: 'Punch and lock the arms as the feet land.',
      why: 'Finishing the lockout after the receive is a no-lift in competition and unstable overhead.',
      drills: ['Snatch balance', 'Muscle snatch', 'Sots press / overhead squat with a pause']},
    {id: 'low_elbows', group: 'Turnover and catch', name: 'Slow or low elbows', lifts: ['clean'], unit: '°', dir: 'gt', minor: 45, major: 60,
      what: 'Upper arm below horizontal at the receive',
      cue: 'Fast elbows — meet the bar with the shoulders, elbows up.',
      why: 'Low elbows let the bar roll forward off the shoulders and pull the chest down.',
      drills: ['Tall clean', 'Muscle clean', 'Front squat with elbows high, pause in the bottom']}
  ];

  // "Muscle snatch / muscle clean" -> the one for this lift; "snatch/clean" -> lift name
  function liftify(t, lift) {
    const L = lift === 'snatch' ? 'snatch' : 'clean';
    t = t.replace(/([^;/,()]*\bsnatch\b[^;/,()]*) \/ ([^;/,()]*\bclean\b[^;/,()]*)/gi, (m, a, b) => (lift === 'snatch' ? a : b).trim());
    t = t.replace(/overhead squat([^/;]*) \/ front squat([^/;]*)/gi, (m, a, b) => lift === 'snatch' ? 'Overhead squat' + a : 'Front squat' + b);
    t = t.replace(/Snatch\/clean/g, L[0].toUpperCase() + L.slice(1)).replace(/snatch\/clean/g, L);
    return t.replace(/^./, c => c.toUpperCase());
  }
  const rulesFor = (lift, over) => RULES.filter(r => r.lifts.includes(lift)).map(r => { const o = {...r, ...(over && over[r.id] || {})}; const dr = (over && over[r.id] && over[r.id].drills) || r.drills; return {...o, cue: liftify(o.cue, lift), why: liftify(o.why, lift), drills: dr.map(d => liftify(d, lift))}; });

  // returns {faults:[], passed:[], skipped:[], pos, M}
  function evaluate(an, over, opts = {}) {
    if (!['snatch', 'clean'].includes(an.lift)) return {unsupported: true};
    const M = measure(an), pos = positions(an, M), S = an.S, m = S.m * 100, lift = an.lift;
    const firstOf = (arr, s, e) => { for (let i = s; i <= e; i++) if (arr[i] != null) return [arr[i], i]; return [null, s]; };
    const val = {
      shoulders_behind: () => firstOf(M.shVsBar, pos.lo, pos.lo + 2),
      hips_first: () => { const a = firstOf(M.torso, pos.lo, pos.lo + 2), b = firstOf(M.torso, pos.kneeIdx, pos.kneeIdx + 2); return a[0] == null || b[0] == null ? [null] : [b[0] - a[0], b[1]]; },
      drift_first_pull: () => { const i = imax(S.X, pos.lo, Math.max(pos.lo, pos.kneeIdx)); return [S.X[i] * 100, i]; },
      early_arm_bend: () => { // need 3 frames in a row below the limit to count
        let end = pos.extIdx; for (let i = pos.powIdx; i < pos.extIdx; i++) if (M.hip[i] != null && M.hip[i] >= 165) { end = i; break; }
        let best = null, bi = pos.lo; for (let i = pos.lo; i + 2 < end; i++) {
          const w = [M.elbow[i], M.elbow[i + 1], M.elbow[i + 2]]; if (w.some(v => v == null)) continue; const mx = Math.max(...w);
          if (best == null || mx < best) { best = mx; bi = i; } }
        return [best, bi]; },
      bar_away: () => [M.barToHip[pos.powIdx], pos.powIdx],
      incomplete_ext: () => [M.hip[pos.extIdx], pos.extIdx],
      loop: () => { const fwd = imax(S.X, pos.powIdx, Math.max(pos.powIdx, pos.recv)), back = imin(S.X, fwd, Math.max(fwd, pos.recv)); return [(S.X[fwd] - S.X[back]) * 100, back]; },
      jump_forward: () => { const a = firstOf(M.footX, pos.lo, pos.lo + 3), b = firstOf(M.footX, pos.bottom, Math.min(pos.last, pos.bottom + 3)); return a[0] == null || b[0] == null ? [null] : [Math.max(0, an.facing * (b[0] - a[0]) * m), b[1]]; },
      jump_back: () => { const a = firstOf(M.footX, pos.lo, pos.lo + 3), b = firstOf(M.footX, pos.bottom, Math.min(pos.last, pos.bottom + 3)); return a[0] == null || b[0] == null ? [null] : [Math.max(0, -an.facing * (b[0] - a[0]) * m), b[1]]; },
      bar_forward_catch: () => [M.barVsFoot[pos.recv], pos.recv],
      slow_turnover: () => [S.t[pos.recv] - S.t[pos.extIdx], pos.recv],
      catch_high: () => [M.knee[pos.bottom], pos.bottom],
      press_out: () => { const e0 = M.elbow[pos.settle]; if (e0 == null) return [null]; const end = Math.min(pos.last, pos.settle + Math.round(0.4 * (an.fps || 30)));
        let mx = e0; for (let i = pos.settle; i <= end; i++) if (M.elbow[i] != null) mx = Math.max(mx, M.elbow[i]); return [e0 < 165 ? mx - e0 : 0, pos.settle]; },
      low_elbows: () => [M.upperArm[pos.recv], pos.recv]
    };
    const faults = [], passed = [], skipped = [];
    for (const r of rulesFor(lift, over)) {
      if (r.enabled === false) continue;
      if (r.notForPower && opts.power) { skipped.push({...r, reason: 'Power variant — catch height not judged'}); continue; }
      const [v, i] = val[r.id]();
      if (v == null || !isFinite(v)) { skipped.push({...r, reason: 'Body not clear enough at this moment'}); continue; }
      const bad = lim => r.dir === 'gt' ? v > lim : v < lim;
      const sev = bad(r.major) ? 'major' : bad(r.minor) ? 'minor' : null;
      const item = {...r, value: r1(v), frame: i, severity: sev};
      (sev ? faults : passed).push(item);
    }
    faults.sort((a, b) => (a.severity === 'major' ? 0 : 1) - (b.severity === 'major' ? 0 : 1) || a.frame - b.frame);
    return {faults, passed, skipped, pos, M};
  }

  // numbers shown under each key position
  function snapshot(M, i) {
    const g = (a) => a[i] == null ? null : Math.round(a[i]);
    return {torso: g(M.torso), shin: g(M.shin), knee: g(M.knee), hip: g(M.hip), elbow: g(M.elbow), shVsBar: r1(M.shVsBar[i]), barToHip: r1(M.barToHip[i])};
  }

  return {RULES, rulesFor, evaluate, measure, positions, snapshot, liftify};
})();
if (typeof module !== 'undefined') module.exports = BPC;
