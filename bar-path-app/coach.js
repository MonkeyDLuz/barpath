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
    const P = (i, k) => { const p = an.pose && an.pose[i]; if (!p) return null; const q = J[sd + k] * 3; return p[q + 2] >= 0.3 ? [p[q] * an.vw * (an.sx || 1), p[q + 1] * an.vh] : null; };
    const bar = i => [an.frames[i].x * an.vw * (an.sx || 1), an.frames[i].y * an.vh];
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

  // Key frames of a snatch/clean. b = phase boundaries
  // [start, lift-off, knee, power position, peak speed, top of pull, bottom of catch, standing, (jerk ...)]
  function positions(an, M) {
    const S = an.S, b = an.b, cB = BP.catchIdx(an), last = an.frames.length - 1, Y = S.Y, vy = S.vy;
    const lo = b[1];
    const top = imax(Y, b[4], Math.max(b[4], cB));
    let kneeIdx = null; for (let i = lo; i <= top; i++) if (M.barAboveKnee[i] != null && M.barAboveKnee[i] >= 0) { kneeIdx = i; break; }
    if (kneeIdx == null) kneeIdx = b[2];
    // power position: bar reaches the upper thigh (just below the hip crease)
    let powIdx = null; for (let i = kneeIdx; i <= top; i++) if (M.barAboveHip[i] != null && M.barAboveHip[i] >= -12) { powIdx = i; break; }
    if (powIdx == null) powIdx = b[3];
    const extIdx = imax(M.hip, powIdx, Math.max(powIdx, Math.min(top, b[4] + 3)));
    // when the bar stops falling (end of the drop)
    const vmin = imin(vy, top, Math.max(top, cB));
    let settle = vmin; while (settle < cB && vy[settle] < -0.25) settle++;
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
        {k: 'ext', name: 'Full extension', i: extIdx}, {k: 'recv', name: 'Receive', i: recv}, {k: 'bottom', name: 'Bottom of catch', i: cB},
        {k: 'finish', name: 'Recovery', i: b[7]}],
      lo, kneeIdx, powIdx, extIdx, top, recv, bottom: cB, finish: b[7], last
    };
  }

  /* ---------- rules ----------
     dir: 'gt' = fault when value is above the limit, 'lt' = below. Units shown to the coach. */
  const RULES = [
    {id: 'shoulders_behind', group: 'First pull', name: 'Shoulders behind the bar at the start', lifts: ['snatch', 'clean'], unit: 'cm', dir: 'lt', minor: -2, major: -6,
      what: 'Shoulders vs bar at lift-off (+ = in front)',
      cue: 'Shoulders over or slightly in front of the bar before it leaves the floor.',
      why: 'With the shoulders behind the bar the hips sit too low, so they shoot up first and the bar swings forward.',
      drills: {"snatch": ["Power snatch – paused below the knee (#13): 2 s pause to check position and balance off the floor", "Snatch deadlift – pause below knee (#109): builds the position and checks the first pull", "Snatch from risers, no touch (#3): feel the start position and pressure through the feet"], "clean": ["Power clean – paused below the knee (#72): reach the right position before the second pull", "Clean deadlift – pause below knee (#131): position strength and balance check off the floor", "Clean from risers, no touch (#62): feel the tension you should have in the start position"]}},
    {id: 'hips_first', group: 'First pull', name: 'Hips rise before the shoulders', lifts: ['snatch', 'clean'], unit: '°', dir: 'gt', minor: 8, major: 15,
      what: 'Extra forward lean of the back from lift-off to knee pass',
      cue: 'Push the floor away — chest and hips rise together.',
      why: 'When the hips go first the back angle closes, the bar drifts forward and the athlete arrives at the hips without a strong power position.',
      drills: {"snatch": ["Snatch deadlift with extension – from risers (#115): leg drive with an upright torso", "Snatch from risers, bar touches (#2): longer pull that makes the legs work longer", "Trap bar deadlift (#154): hips low, chest up, push with the legs not the back"], "clean": ["Clean from blocks – below the knee (#67): keep the hips low when the hips rise too high", "Clean deadlift with extension – from risers (#140): leg drive and glute strength off the floor", "Trap bar deadlift (#154): hips low, chest up, push with the legs not the back"]}},
    {id: 'drift_first_pull', group: 'First pull', name: 'Bar drifts forward off the floor', lifts: ['snatch', 'clean'], unit: 'cm', dir: 'gt', minor: 4, major: 7,
      what: 'How far the bar travels forward before the knees',
      cue: 'Sweep the bar back towards you — knees out of the way, lats on.',
      why: 'A bar that moves forward early pulls the athlete onto the toes and makes the contact and catch drift forward too.',
      drills: {"snatch": ["Snatch from blocks – below the knee (#8): drag the bar inside the knee, closes the gap after the first pull", "Snatch deadlift – pause at the knee (#110): stay over the bar with the knees out", "Hang snatch pull – at the knee (#44): stay over the bar and keep it on the body"], "clean": ["Clean from blocks – below the knee (#67): fixes a gap with the bar after the first pull", "Clean deadlift – pause at the knee (#132): stay forward and close, knees out", "Hang clean pull – at the knee (#96): stay over the bar past the knee"]}},
    {id: 'early_arm_bend', group: 'Second pull', name: 'Arms bend before full extension', lifts: ['snatch', 'clean'], unit: '°', dir: 'lt', minor: 160, major: 150,
      what: 'Smallest elbow angle before full extension (180° = straight)',
      cue: 'Long arms — the legs and hips finish the pull, then the arms pull you under.',
      why: 'Bending the arms early cuts the leg drive short and takes power away from the hips.',
      drills: {"snatch": ["Snatch pull from blocks – above the knee (#48): wait for hip contact before extending", "Snatch deadlift with extension – from floor (#116): legs first, then traps and arms", "Hang snatch – below the knee with straps (#4): straps keep the arms long"], "clean": ["Clean pull from blocks – above the knee (#100): wait for hip contact before extending", "Clean deadlift with extension – from floor (#137): timing of legs first, then arms", "Sumo clean deadlift with extension (#150): narrow grip makes early arm bend hard"]}},
    {id: 'bar_away', group: 'Second pull', name: 'Bar away from the hips at contact', lifts: ['snatch', 'clean'], unit: 'cm', dir: 'gt', minor: 20, major: 26,
      what: 'Bar in front of the hip joint at the power position',
      cue: 'Keep the bar close — brush the hips (snatch) or upper thighs (clean).',
      why: 'If the bar is far from the hips, hip extension pushes it forward instead of up.',
      drills: {"snatch": ["Hang snatch – above the knee (#6): corrects pulling away from the bar early", "Snatch deadlift with extension – pause above knee (#119): stay forward and close through the extension", "Snatch deadlift – pause above knee (#111): strong chest, bar close above the knee"], "clean": ["Hang clean – above the knee (#65): corrects pulling away from the bar early", "Clean deadlift – pause above knee (#133): keep the bar close, do not pull the body away", "Clean deadlift from blocks – above the knee (#136): stay on the balls of the feet, bar close when heavy"]}},
    {id: 'incomplete_ext', group: 'Second pull', name: 'Incomplete extension', lifts: ['snatch', 'clean'], unit: '°', dir: 'lt', minor: 170, major: 160,
      what: 'Largest hip angle at the top of the pull (180° = fully open)',
      cue: 'Finish tall — legs and hips all the way through before you pull under.',
      why: 'Cutting the pull short leaves power on the floor and the bar does not get high enough.',
      drills: {"snatch": ["Snatch deadlift with extension – from floor (#116): overloads the extension", "Hang snatch – from the hip (#7): vertical jump extension without leaning back", "Jump squat – reset (#189): focus on a full, powerful extension"], "clean": ["Clean deadlift with extension – from floor (#137): builds timing for the extension", "Hang clean – from the “hip” (#66): vertical jump extension without leaning back", "Clean deadlift with extension – blocks above the knee (#144): push hard and wait for the contact point"]}},
    {id: 'loop', group: 'Turnover and catch', name: 'Big loop (bar swings out)', lifts: ['snatch', 'clean'], unit: 'cm', dir: 'gt', minor: 10, major: 15,
      what: 'Bar travel forward then back after contact',
      cue: 'Up, not out — keep the bar close after contact and pull yourself under.',
      why: 'A big loop means the bar swings away and has to be chased, which costs time and balance.',
      drills: {"snatch": ["Slow-motion snatch (#35): keep the bar close all the way up", "Snatch pull – paused at chest (#41): any drift from vertical makes you lose balance", "Muscle snatch (#29): pull the bar overhead actively and close"], "clean": ["Clean pull – paused at navel (#94): find balance and pull the elbows up close", "Hang power clean without split – above the knee (#84): for leaning away from the bar", "Hang power clean – above the knee (#76): pull the elbows up vertically to rack"]}},
    {id: 'jump_forward', group: 'Turnover and catch', name: 'Jumping forward', lifts: ['snatch', 'clean'], unit: 'cm', dir: 'gt', minor: 5, major: 10,
      what: 'How far the feet land in front of where they started',
      cue: 'Stay over the midfoot and pull yourself down, not forward.',
      why: 'Jumping forward usually follows a bar that swung forward; the athlete chases it and loses balance.',
      drills: {"snatch": ["Power snatch without split – blocks above the knee (#28): jump hard but stay connected to the ground", "Power snatch without split – from floor (#22): heels down right after the extension, same stance", "Snatch speed pull with split – from floor (#57): slide the feet down into the squat stance"], "clean": ["Power clean without split – blocks above the knee (#87): stops jumping off the ground at extension", "Hang power clean without split – below the knee (#82): accelerate vertically, stay connected to the ground", "Clean speed pull with split – from floor (#105): slide the feet down and out into the squat stance"]}},
    {id: 'jump_back', group: 'Turnover and catch', name: 'Jumping far back', lifts: ['snatch', 'clean'], unit: 'cm', dir: 'gt', minor: 15, major: 25,
      what: 'How far the feet land behind where they started',
      cue: 'Feet out to the sides, not back — land where you can stand up.',
      why: 'A small step back is normal; a big one often comes from leaning back and pulling the bar over the head.',
      drills: {"snatch": ["Standing snatch (#42): slide the feet outward instead of jumping", "Power snatch without split – from floor (#22): heels down, keep the stance", "Snatch speed pull with split – hang above the knee (#58): extend and slide out while staying connected"], "clean": ["Power clean without split – from floor (#81): helps athletes who jump back", "Clean speed pull with split – hang above the knee (#106): slide out, stay connected to the ground", "Power clean without split – blocks below the knee (#85): no jumping off the ground or wide catch"]}},
    {id: 'bar_forward_catch', group: 'Turnover and catch', name: 'Bar forward in the catch', lifts: ['snatch', 'clean'], unit: 'cm', dir: 'gt', minor: 10, major: 16,
      what: 'Bar in front of the midfoot at the receive',
      cue: 'Receive the bar over the middle of the foot.',
      why: 'A bar caught in front of the base is hard to hold and often lost forward.',
      drills: {"snatch": ["Overhead squat – snatch grip, bottom up (#204): stable catch position with the bar over the midfoot", "Snatch press – quarter squat (#224): bar balanced over the midfoot, elbows under the bar", "Drop snatch – full squat (#212): drop straight down into the catch"], "clean": ["Front squat – no hands (#194): for leaning forward in the rack position", "Front squat (#191): upright squat with the bar over the midfoot", "Hang power clean without split – above the knee (#84): for leaning away or a slow rack"]}},
    {id: 'slow_turnover', group: 'Turnover and catch', name: 'Slow turnover', lifts: ['snatch', 'clean'], unit: 's', dir: 'gt', minor: 0.35, major: 0.5,
      what: 'Time from full extension to the receive',
      cue: 'Finish the pull, then pull yourself under fast and aggressively.',
      why: 'A slow turnover lets the bar drop and crash on the athlete.',
      drills: {"snatch": ["Snatch speed pull (panda pull) – from floor (#53): speed and coordination pulling under the bar", "Snatch turnover (#36): pull under and drop straight down from navel height", "Drop snatch – full squat (#212): drop speed and confidence in the catch"], "clean": ["Clean speed pull (panda pull) – from floor (#101): pull and drop simultaneously after extension", "Clean speed pull – hang above the knee (#103): power and rhythm under the bar", "Power clean without split – blocks above the knee (#87): reversal speed, avoids bar crash"]}},
    {id: 'catch_high', group: 'Turnover and catch', name: 'Catching high', lifts: ['snatch', 'clean'], unit: '°', dir: 'gt', minor: 100, major: 120, notForPower: true,
      what: 'Knee angle at the bottom of the catch (smaller = deeper)',
      cue: 'Pull under and sit straight into the bottom.',
      why: 'Catching high and riding down later is slower and less stable with heavy weights.',
      drills: {"snatch": ["Drop snatch – full squat (#212): drop straight into the deepest catch position", "3-level snatch (#31): catch at quarter, half and full squat with the same rhythm", "Overhead squat – snatch grip, bottom up (#204): comfort and stability in the bottom"], "clean": ["3-level clean (#89): get used to catching deeper with the same rhythm", "Half clean (#88): acclimates to catching lower instead of riding the bar down", "Front squat – 1¼ (#195): rebound strength right after receiving the clean"]}},
    {id: 'press_out', group: 'Turnover and catch', name: 'Press-out', lifts: ['snatch'], unit: '°', dir: 'gt', minor: 10, major: 20,
      what: 'How much the elbows straighten after the receive',
      cue: 'Punch and lock the arms as the feet land.',
      why: 'Finishing the lockout after the receive is a no-lift in competition and unstable overhead.',
      drills: {"snatch": ["Snatch press – quarter squat (#224): press straight with the elbows under the bar", "Push press – wide grip, behind the neck (#217): land and lock out at the same time", "Snatch press – full squat (#222): stable lockout in a deep upright squat"]}},
    {id: 'low_elbows', group: 'Turnover and catch', name: 'Slow or low elbows', lifts: ['clean'], unit: '°', dir: 'gt', minor: 45, major: 60,
      what: 'Upper arm below horizontal at the receive',
      cue: 'Fast elbows — meet the bar with the shoulders, elbows up.',
      why: 'Low elbows let the bar roll forward off the shoulders and pull the chest down.',
      drills: {"clean": ["Hang power clean – above the knee (#76): pull the elbows vertically to rack the bar", "Clean pull – paused at navel (#94): pull the elbows up and stay balanced", "Hang power clean without split – above the knee (#84): for a slow rack"]}}
  ];

  // "Muscle snatch / muscle clean" -> the one for this lift; "snatch/clean" -> lift name
  function liftify(t, lift) {
    const L = lift === 'snatch' ? 'snatch' : 'clean';
    t = t.replace(/([^;/,()]*\bsnatch\b[^;/,()]*) \/ ([^;/,()]*\bclean\b[^;/,()]*)/gi, (m, a, b) => (lift === 'snatch' ? a : b).trim());
    t = t.replace(/overhead squat([^/;]*) \/ front squat([^/;]*)/gi, (m, a, b) => lift === 'snatch' ? 'Overhead squat' + a : 'Front squat' + b);
    t = t.replace(/Snatch\/clean/g, L[0].toUpperCase() + L.slice(1)).replace(/snatch\/clean/g, L);
    return t.replace(/^./, c => c.toUpperCase());
  }
  const drillsOf = (r, lift) => Array.isArray(r.drills) ? r.drills : (r.drills[lift] || []);
  const rulesFor = (lift, over) => RULES.filter(r => r.lifts.includes(lift)).map(r => { const ov = (over && over[r.id]) || {}, o = {...r, ...ov}; const dr = ov['drills_' + lift] || ov.drills || drillsOf(r, lift); return {...o, cue: liftify(o.cue, lift), why: liftify(o.why, lift), drills: dr.map(d => liftify(d, lift))}; });

  // returns {faults:[], passed:[], skipped:[], pos, M}
  function evaluate(an, over, opts = {}) {
    if (an.lift === 'cj') an = {...an, lift: 'clean'}; // clean & jerk: the clean part is checked like a clean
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


  /* ---------- root causes (Snatch Error Correction Manual, Greg Everett / Catalyst Athletics) ----------
     Principles from the manual: fix errors in the order they happen and core before peripheral,
     one or two at a time; later faults often disappear once the earlier cause is fixed.
     Causes are chosen from what the video measured; wording is ours, exercise names are the manual's. */
  const CAT = 'Snatch Error Correction Manual (Catalyst Athletics)';
  // which earlier faults can produce a later one
  const LINKS = {
    hips_first: ['shoulders_behind'],
    drift_first_pull: ['shoulders_behind'],
    early_arm_bend: ['hips_first', 'drift_first_pull', 'bar_away'],
    bar_away: ['drift_first_pull', 'hips_first'],
    incomplete_ext: ['early_arm_bend'],
    loop: ['bar_away', 'drift_first_pull', 'incomplete_ext', 'early_arm_bend'],
    jump_forward: ['drift_first_pull', 'hips_first', 'bar_away', 'loop', 'incomplete_ext', 'shoulders_behind'],
    jump_back: ['loop'],
    bar_forward_catch: ['loop', 'bar_away', 'jump_forward', 'slow_turnover'],
    slow_turnover: ['loop', 'bar_away', 'incomplete_ext'],
    catch_high: ['slow_turnover'],
    press_out: ['slow_turnover', 'loop'],
    low_elbows: ['slow_turnover', 'loop']
  };
  // per fault: list of causes, each with a test on the measurements / other faults (first match wins)
  const CAUSES = {
    shoulders_behind: [{name: 'Start position: shoulders behind the bar', why: 'The bar swings back into the shins and the hips sit too low to keep the back angle.',
      drills: ['Halting snatch deadlift', 'Segment snatch deadlift (pause just off the floor and at the knee)', 'Floating snatch deadlift'], cues: ['Shoulders over the bar', 'Stay over it']}],
    hips_first: [
      {name: 'Rushing off the floor', test: x => true, why: 'The lift starts too fast to hold the back angle, so the hips take over from the legs.',
       drills: ['Slow-pull snatch', 'Segment snatch pull (pause at the knee)', 'Snatch lift-off + snatch'], cues: ['Squeeze it off the floor', 'Chest up off the floor']},
      {name: 'If it only happens when heavy: legs weaker than hips', alt: true, why: 'Strengthen knee extension in the first-pull posture.',
       drills: ['Halting snatch deadlift (pause at the knee or mid-thigh)', 'Snatch pull on riser', 'Pause front squat'], cues: ['Start with the legs']}],
    drift_first_pull: [{name: 'Weight not shifted back off the floor', why: 'The balance should move from the front of the foot towards mid-foot as the bar leaves the floor; if not, the bar drifts forward.',
      drills: ['Snatch segment deadlift (pause just off the floor and below the knee)', 'Halting snatch deadlift', 'Slow-pull snatch'], cues: ['Back off the floor', 'Shift back right away']}],
    early_arm_bend: [
      {name: 'Forward imbalance in the pull', test: x => x.flag.hips_first || x.flag.drift_first_pull, why: 'When the bar pulls the lifter forward, the arms row it back in to rescue the balance.',
       drills: ['Snatch segment deadlift + snatch', 'Snatch pull + snatch', 'Snatch from power position'], cues: ['Chest up', 'Stay back in the finish']},
      {name: 'Under-extension: pulling under too soon', test: x => x.flag.incomplete_ext, why: 'The pull is cut short and turns into an upright row.',
       drills: ['Snatch deadlift with a hold in the finish position', 'Hang snatch (knee or above)', 'Dip snatch'], cues: ['Open up', 'Hips through the bar']},
      {name: 'Too far over the bar / second pull too early', test: x => x.v('shVsBar', 'power') > 12, why: 'The bar is low on the thighs when the knees come forward, so the arms lift it to the hips.',
       drills: ['Halting snatch deadlift (mid-thigh)', 'Segment snatch (pause at mid-thigh)', 'Halting snatch deadlift (mid-thigh) + snatch'], cues: ['Be patient', 'Wait on it']},
      {name: 'Arms not relaxed (also check grip width and a too-tight grip)', test: x => true, why: 'Train relaxed, passively straight arms and add speed gradually.',
       drills: ['Hang snatch pull from the knee (slow, then faster)', '1–3 hang snatch pulls + 1 hang snatch', 'Snatch from power position'], cues: ['Tight back, loose arms', 'Relax the arms']}],
    bar_away: [{name: 'Distance between bar and body before contact', why: 'The further the bar is from the hips before contact, the harder it bounces away at contact.',
      drills: ['Segment snatch (pause at the knee and mid-thigh)', 'Snatch transition deadlift', 'Halting snatch deadlift + snatch'], cues: ['Keep it close', 'Bring it into your hips']}],
    incomplete_ext: [
      {name: 'Not knowing the finish position', test: x => true, why: 'Practise the finish in a controlled way, then carry it into the lift.',
       drills: ['Snatch deadlift to a held finish position', 'Hang snatch deadlift to finish position + hang snatch', 'Dip snatch'], cues: ['Shoulders behind your hips at the top', 'Open up all the way']},
      {name: 'If it only happens when heavy: confidence or power', alt: true, why: 'Build an explosive, confident finish.',
       drills: ['Hang snatch (mid-thigh or higher)', 'Hip snatch', 'Hang power snatch'], cues: ['Attack the finish']}],
    loop: [
      {name: 'Excessive hip extension (leaning back)', test: x => x.v('torso', 'ext') < -10, why: 'Driving the hips through past the line of ankle–hip–shoulder pushes the bar forward.',
       drills: ['Dip snatch', 'Snatch from power position', 'Snatch pull + snatch'], cues: ['Get tall', 'Hips straight up']},
      {name: 'Incomplete leg drive', test: x => x.v('knee', 'ext') != null && x.v('knee', 'ext') < 168, why: 'Without the legs pushing all the way, the hips slide forward through the bar.',
       drills: ['Dip snatch', 'Jumping squat', 'Snatch from power position'], cues: ['Keep pushing with the legs', 'Push all the way up']},
      {name: 'Bar away from the body before contact', test: x => x.flag.bar_away, why: 'A gap before contact makes the bar bounce off the hips.',
       drills: ['Segment snatch (pause at knee and mid-thigh)', 'Slow-pull snatch', 'Dip snatch + snatch'], cues: ['Keep it close', 'Smooth finish']},
      {name: 'Stiff arms / third-pull mechanics', test: x => true, why: 'Locked elbows make the bar pivot around the shoulders and swing out; the elbows must lift high and out in the pull under.',
       drills: ['Snatch high-pull + snatch', 'Muscle snatch', 'Tall snatch'], cues: ['Elbows high and out', 'Bar close']}],
    jump_forward: [
      {name: 'Weight not shifted back / start position', test: x => x.flag.drift_first_pull || x.flag.shoulders_behind || x.flag.hips_first, why: 'The forward imbalance starts in the first pull.',
       drills: ['Snatch segment deadlift (pause just off the floor and at the knee)', 'Halting snatch deadlift + snatch', 'Slow-pull snatch'], cues: ['Back off the floor', 'Bring it back']},
      {name: 'Bar moving straight up past the knees', test: x => x.flag.bar_away, why: 'The bar stays out in front of the thighs instead of coming back into the hips.',
       drills: ['Hang snatch (knee or mid-thigh)', 'Snatch deadlift to power position + snatch', 'Segment snatch (pause at knee and mid-thigh)'], cues: ['Bring it in', 'Keep it close past the knees']},
      {name: 'Bar swinging forward in the second pull and turnover', test: x => x.flag.loop || x.v('torso', 'ext') < -10, why: 'The bar moving forward pulls the lifter after it.',
       drills: ['Dip snatch', 'Snatch from power position', 'Snatch high-pull + snatch'], cues: ['Get tall', 'Bar close']},
      {name: 'Not clear from this lift — non-specific fixes', test: x => true, why: 'A low mat or a tape line in front of the toes, and occasional snatches with no jump, help while the cause is found.',
       drills: ['Snatch with a thin mat or tape line in front of the toes', 'Snatch with no jump (as a primer, not every session)', 'Halting snatch deadlift + snatch'], cues: ['Balance over the whole foot']}],
    jump_back: [
      {name: 'Leaning back at the finish (excessive hip extension)', test: x => x.v('torso', 'ext') < -10, why: 'The shoulders go too far behind the hips while the legs are still vertical.',
       drills: ['Snatch deadlift with a hold in the extension position', 'Dip snatch', 'Snatch from power position'], cues: ['Finish straight up', 'Get tall']},
      {name: 'Weight too far back in the pull', test: x => true, why: 'Balance should stay just behind mid-foot; further back sends the whole lift backwards.',
       drills: ['Segment snatch pull', 'Snatch pull + snatch', 'Halting snatch deadlift'], cues: ['Balance across the whole foot', 'Drive straight up with the legs']}],
    bar_forward_catch: [{name: 'Bar swinging forward / diving under the bar', why: 'Work back to the earliest error in the lift; then squat straight down under the bar with the elbows high.',
      drills: ['Tall snatch', 'Snatch balance', 'Snatch high-pull + hang snatch'], cues: ['Squat straight under it', 'Head and chest up']}],
    slow_turnover: [
      {name: 'Timing of the turnover', test: x => true, why: 'The turnover should finish as high and as early as possible, not when the athlete reaches the bottom.',
       drills: ['Tall snatch', 'Power snatch + snatch (finish the turnover at the same height)', 'Dip snatch'], cues: ['Lock it overhead as your feet hit', 'Turn it over as high as possible']},
      {name: 'Third-pull mechanics', alt: true, why: 'Pull the elbows high and out before turning the bar over.',
       drills: ['Muscle snatch', 'Snatch high-pull + snatch', 'Snatch long pull'], cues: ['Elbows high before you turn it over']}],
    press_out: [
      {name: 'Late or slow turnover', test: x => x.flag.slow_turnover || x.flag.loop, why: 'If the turnover is late, the lockout cannot happen as the feet land.',
       drills: ['Tall snatch', 'Drop snatch', 'Snatch balance'], cues: ['Punch it up right away', 'Lock it out as your feet hit']},
      {name: 'Overhead strength or aggression', test: x => true, why: 'More overhead strength and an aggressive, locked position.',
       drills: ['Overhead squat (hold 2–5 s in the bottom)', 'Snatch push press', 'Heaving snatch balance'], cues: ['Squeeze the elbows locked', 'Push up on the bar']}]
  };
  function diagnose(an, res) {
    if (!res || res.unsupported) return res;
    const flag = {}; res.faults.forEach(f => flag[f.id] = f);
    const key = {start: res.pos.lo, power: res.pos.powIdx, ext: res.pos.extIdx, recv: res.pos.recv};
    const x = {flag, v: (m, at) => { const a = res.M[m]; const i = key[at]; return a && a[i] != null ? a[i] : null; }};
    // order of occurrence
    res.faults.sort((a, b) => a.frame - b.frame || (a.severity === 'major' ? -1 : 1));
    res.faults.forEach(f => {
      f.from = (LINKS[f.id] || []).filter(id => flag[id] && flag[id].frame <= f.frame).map(id => flag[id].name);
      if (an.lift === 'snatch' && CAUSES[f.id]) {
        const list = CAUSES[f.id], main = list.find(c => !c.alt && (!c.test || c.test(x))) || list[0];
        f.cause = {...main, src: CAT}; f.alt = list.find(c => c.alt && c !== main) || null;
      }
    });
    // focus: up to two faults that are not explained by an earlier one, earliest first (majors win ties)
    const roots = res.faults.filter(f => !f.from.length);
    const pick = [...roots].sort((a, b) => a.frame - b.frame).slice(0, 2);
    res.faults.forEach(f => f.focus = pick.includes(f));
    res.faults.sort((a, b) => (b.focus - a.focus) || a.frame - b.frame);
    return res;
  }

  // numbers shown under each key position
  function snapshot(M, i) {
    const g = (a) => a[i] == null ? null : Math.round(a[i]);
    return {torso: g(M.torso), shin: g(M.shin), knee: g(M.knee), hip: g(M.hip), elbow: g(M.elbow), shVsBar: r1(M.shVsBar[i]), barToHip: r1(M.barToHip[i])};
  }

  return {RULES, rulesFor, evaluate, diagnose, CAUSES, measure, positions, snapshot, liftify, drillsOf, SOURCE: 'Chinese Weightlifting Exercise Guide (344 exercises)'};
})();
if (typeof module !== 'undefined') module.exports = BPC;
