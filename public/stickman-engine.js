(function (root, factory) {
  if (typeof module === 'object' && module.exports) {
    module.exports = factory();
  } else {
    root.StickmanCombatEngine = factory();
  }
}(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const ARENA_W = 680;
  const ARENA_H = 185;
  const FLOOR_Y = 156;
  const LEFT_WALL = 44;
  const RIGHT_WALL = 636;
  const MIN_SEP = 28;

  // Anatomical segment lengths (proportional 66px tall stickman)
  const PELVIS_H = 34;
  const TORSO_LEN = 21;
  const NECK_LEN = 4;
  const HEAD_R = 7;
  const UPPER_ARM = 13.5;
  const FOREARM = 13.5;
  const THIGH = 17.5;
  const SHIN = 17.5;

  function clamp(v, lo, hi) {
    return v < lo ? lo : (v > hi ? hi : v);
  }

  function lerp(a, b, t) {
    return a + (b - a) * t;
  }

  function easeOutCubic(t) {
    const u = 1 - clamp(t, 0, 1);
    return 1 - u * u * u;
  }

  function easeInCubic(t) {
    const u = clamp(t, 0, 1);
    return u * u * u;
  }

  function easeInOutCubic(t) {
    const u = clamp(t, 0, 1);
    return u < 0.5 ? 4 * u * u * u : 1 - Math.pow(-2 * u + 2, 3) / 2;
  }

  function applyEase(t, mode) {
    if (mode === 'out') return easeOutCubic(t);
    if (mode === 'in') return easeInCubic(t);
    if (mode === 'snap') return Math.pow(clamp(t, 0, 1), 0.35);
    return easeInOutCubic(t);
  }

  function mulberry32(seed) {
    let a = (seed >>> 0) || 1337;
    return function () {
      a |= 0;
      a = (a + 0x6D2B79F5) | 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  /**
   * 2-bone analytical Inverse Kinematics solver.
   * Returns { jx, jy, ex, ey } with guaranteed finite values.
   */
  function solveIK2Bone(rx, ry, tx, ty, L1, L2, bendDir) {
    let dx = tx - rx;
    let dy = ty - ry;
    let d = Math.hypot(dx, dy);
    const minD = Math.abs(L1 - L2) + 0.5;
    const maxD = L1 + L2 - 0.15;
    if (d < 0.0001) {
      dx = 1;
      dy = 0;
      d = minD;
    }
    const clampedD = clamp(d, minD, maxD);
    const ux = dx / d;
    const uy = dy / d;
    const ex = rx + ux * clampedD;
    const ey = ry + uy * clampedD;

    const cosA = clamp((L1 * L1 + clampedD * clampedD - L2 * L2) / (2 * L1 * clampedD), -1, 1);
    const sinA = Math.sqrt(Math.max(0, 1 - cosA * cosA));
    const px = -uy * bendDir;
    const py = ux * bendDir;
    const jx = rx + (ux * cosA + px * sinA) * L1;
    const jy = ry + (uy * cosA + py * sinA) * L1;

    return { jx, jy, ex, ey };
  }

  function makePose(p) {
    return {
      pelvisX: p.pelvisX || 0,
      pelvisY: p.pelvisY || 0,
      torsoLean: p.torsoLean || 0,
      shoulderTwist: p.shoulderTwist || 0,
      headTilt: p.headTilt || 0,
      handF: p.handF ? [p.handF[0], p.handF[1]] : [14, -10],
      handB: p.handB ? [p.handB[0], p.handB[1]] : [6, -12],
      footF: p.footF ? [p.footF[0], p.footF[1]] : [10, 0],
      footB: p.footB ? [p.footB[0], p.footB[1]] : [-10, 0],
      plantF: p.plantF !== undefined ? p.plantF : 1,
      plantB: p.plantB !== undefined ? p.plantB : 1
    };
  }

  function clonePose(p) {
    return {
      pelvisX: p.pelvisX,
      pelvisY: p.pelvisY,
      torsoLean: p.torsoLean,
      shoulderTwist: p.shoulderTwist,
      headTilt: p.headTilt,
      handF: [p.handF[0], p.handF[1]],
      handB: [p.handB[0], p.handB[1]],
      footF: [p.footF[0], p.footF[1]],
      footB: [p.footB[0], p.footB[1]],
      plantF: p.plantF,
      plantB: p.plantB
    };
  }

  function blendPose(a, b, t) {
    const u = clamp(t, 0, 1);
    return {
      pelvisX: lerp(a.pelvisX, b.pelvisX, u),
      pelvisY: lerp(a.pelvisY, b.pelvisY, u),
      torsoLean: lerp(a.torsoLean, b.torsoLean, u),
      shoulderTwist: lerp(a.shoulderTwist, b.shoulderTwist, u),
      headTilt: lerp(a.headTilt, b.headTilt, u),
      handF: [lerp(a.handF[0], b.handF[0], u), lerp(a.handF[1], b.handF[1], u)],
      handB: [lerp(a.handB[0], b.handB[0], u), lerp(a.handB[1], b.handB[1], u)],
      footF: [lerp(a.footF[0], b.footF[0], u), lerp(a.footF[1], b.footF[1], u)],
      footB: [lerp(a.footB[0], b.footB[0], u), lerp(a.footB[1], b.footB[1], u)],
      plantF: lerp(a.plantF, b.plantF, u),
      plantB: lerp(a.plantB, b.plantB, u)
    };
  }

  // Authored multi-keyframe animation library
  // Coordinates are relative to fighter origin (x, FLOOR_Y), facing +1 (right).
  // Negative Y is UP.
  const CLIPS = {
    idle_bounce: {
      duration: 720,
      loop: true,
      category: 'move',
      keys: [
        { t: 0.0, ease: 'inout', pose: makePose({ pelvisY: 0, torsoLean: 0.10, shoulderTwist: 0.25, handF: [14, -46], handB: [4, -48], footF: [11, 0], footB: [-11, 0] }) },
        { t: 0.5, ease: 'inout', pose: makePose({ pelvisY: 3.2, torsoLean: 0.14, shoulderTwist: 0.30, handF: [15, -43], handB: [5, -45], footF: [11, 0], footB: [-11, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 0, torsoLean: 0.10, shoulderTwist: 0.25, handF: [14, -46], handB: [4, -48], footF: [11, 0], footB: [-11, 0] }) }
      ]
    },
    idle_guard: {
      duration: 640,
      loop: true,
      category: 'move',
      keys: [
        { t: 0.0, ease: 'inout', pose: makePose({ pelvisY: 2.5, torsoLean: 0.18, shoulderTwist: 0.45, handF: [16, -50], handB: [8, -52], footF: [13, 0], footB: [-12, 0] }) },
        { t: 0.5, ease: 'inout', pose: makePose({ pelvisY: 0.5, torsoLean: 0.14, shoulderTwist: 0.40, handF: [15, -52], handB: [7, -53], footF: [13, 0], footB: [-12, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 2.5, torsoLean: 0.18, shoulderTwist: 0.45, handF: [16, -50], handB: [8, -52], footF: [13, 0], footB: [-12, 0] }) }
      ]
    },
    walk_fwd: {
      duration: 460,
      loop: true,
      category: 'move',
      keys: [
        { t: 0.0, ease: 'inout', pose: makePose({ pelvisY: 1.5, torsoLean: 0.22, shoulderTwist: 0.3, handF: [15, -46], handB: [3, -47], footF: [13, 0], footB: [-10, -4], plantF: 1, plantB: 0 }) },
        { t: 0.25, ease: 'out', pose: makePose({ pelvisY: -1.5, torsoLean: 0.24, shoulderTwist: 0.1, handF: [12, -48], handB: [8, -46], footF: [2, 0], footB: [10, -8], plantF: 1, plantB: 0 }) },
        { t: 0.5, ease: 'inout', pose: makePose({ pelvisY: 1.5, torsoLean: 0.22, shoulderTwist: -0.2, handF: [10, -47], handB: [14, -45], footF: [-10, -4], footB: [13, 0], plantF: 0, plantB: 1 }) },
        { t: 0.75, ease: 'out', pose: makePose({ pelvisY: -1.5, torsoLean: 0.24, shoulderTwist: 0.1, handF: [14, -46], handB: [6, -48], footF: [10, -8], footB: [2, 0], plantF: 0, plantB: 1 }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1.5, torsoLean: 0.22, shoulderTwist: 0.3, handF: [15, -46], handB: [3, -47], footF: [13, 0], footB: [-10, -4], plantF: 1, plantB: 0 }) }
      ]
    },
    sprint: {
      duration: 320,
      loop: true,
      category: 'move',
      keys: [
        { t: 0.0, ease: 'out', pose: makePose({ pelvisY: 4, torsoLean: 0.45, shoulderTwist: 0.5, handF: [18, -44], handB: [-8, -40], footF: [16, -2], footB: [-16, -9], plantF: 1, plantB: 0 }) },
        { t: 0.25, ease: 'in', pose: makePose({ pelvisY: 0, torsoLean: 0.48, shoulderTwist: 0.0, handF: [6, -42], handB: [8, -43], footF: [-2, 0], footB: [14, -12], plantF: 1, plantB: 0 }) },
        { t: 0.5, ease: 'out', pose: makePose({ pelvisY: 4, torsoLean: 0.45, shoulderTwist: -0.5, handF: [-8, -40], handB: [18, -44], footF: [-16, -9], footB: [16, -2], plantF: 0, plantB: 1 }) },
        { t: 0.75, ease: 'in', pose: makePose({ pelvisY: 0, torsoLean: 0.48, shoulderTwist: 0.0, handF: [8, -43], handB: [6, -42], footF: [14, -12], footB: [-2, 0], plantF: 0, plantB: 1 }) },
        { t: 1.0, ease: 'out', pose: makePose({ pelvisY: 4, torsoLean: 0.45, shoulderTwist: 0.5, handF: [18, -44], handB: [-8, -40], footF: [16, -2], footB: [-16, -9], plantF: 1, plantB: 0 }) }
      ]
    },
    sudden_stop: {
      duration: 240,
      loop: false,
      category: 'move',
      keys: [
        { t: 0.0, ease: 'out', pose: makePose({ pelvisY: 6, torsoLean: -0.20, shoulderTwist: 0.3, handF: [18, -45], handB: [-6, -42], footF: [17, 0], footB: [-9, 0] }) },
        { t: 0.55, ease: 'inout', pose: makePose({ pelvisY: 4, torsoLean: -0.08, shoulderTwist: 0.2, handF: [15, -47], handB: [3, -46], footF: [14, 0], footB: [-11, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.12, shoulderTwist: 0.25, handF: [14, -46], handB: [5, -48], footF: [11, 0], footB: [-11, 0] }) }
      ]
    },
    walk_back: {
      duration: 440,
      loop: true,
      category: 'move',
      keys: [
        { t: 0.0, ease: 'inout', pose: makePose({ pelvisY: 2, torsoLean: 0.05, shoulderTwist: 0.35, handF: [16, -49], handB: [6, -50], footF: [12, 0], footB: [-12, -4], plantF: 1, plantB: 0 }) },
        { t: 0.5, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.08, shoulderTwist: 0.35, handF: [15, -49], handB: [7, -51], footF: [4, -6], footB: [-14, 0], plantF: 0, plantB: 1 }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 2, torsoLean: 0.05, shoulderTwist: 0.35, handF: [16, -49], handB: [6, -50], footF: [12, 0], footB: [-12, -4], plantF: 1, plantB: 0 }) }
      ]
    },
    side_dodge: {
      duration: 300,
      loop: false,
      category: 'defense',
      keys: [
        { t: 0.0, ease: 'out', pose: makePose({ pelvisY: 8, torsoLean: 0.2, shoulderTwist: -0.6, handF: [10, -44], handB: [-4, -44], footF: [10, 0], footB: [-10, 0] }) },
        { t: 0.4, ease: 'out', pose: makePose({ pelvisX: -8, pelvisY: 10, torsoLean: -0.25, shoulderTwist: -0.9, handF: [12, -48], handB: [-6, -42], footF: [8, -4], footB: [-14, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 2, torsoLean: 0.14, shoulderTwist: 0.3, handF: [15, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    jump_up: {
      duration: 420,
      loop: false,
      category: 'move',
      keys: [
        { t: 0.0, ease: 'in', pose: makePose({ pelvisY: 11, torsoLean: 0.32, shoulderTwist: 0.2, handF: [10, -35], handB: [-10, -34], footF: [10, 0], footB: [-10, 0] }) },
        { t: 0.35, ease: 'out', pose: makePose({ pelvisY: -10, torsoLean: 0.15, shoulderTwist: 0.3, handF: [16, -58], handB: [4, -56], footF: [10, -14], footB: [-8, -16], plantF: 0, plantB: 0 }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: -6, torsoLean: 0.20, shoulderTwist: 0.35, handF: [15, -52], handB: [4, -50], footF: [12, -16], footB: [-10, -18], plantF: 0, plantB: 0 }) }
      ]
    },
    land_recover: {
      duration: 210,
      loop: false,
      category: 'move',
      keys: [
        { t: 0.0, ease: 'snap', pose: makePose({ pelvisY: 12, torsoLean: 0.35, shoulderTwist: 0.3, handF: [16, -34], handB: [-6, -36], footF: [13, 0], footB: [-12, 0] }) },
        { t: 1.0, ease: 'out', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.25, handF: [14, -47], handB: [5, -48], footF: [11, 0], footB: [-11, 0] }) }
      ]
    },

    // --- ATTACKS ---
    jab: {
      duration: 250,
      loop: false,
      category: 'attack',
      hitWindow: [0.30, 0.56],
      attackLimb: 'handF',
      targetPart: 'head',
      reach: 42,
      damage: 5,
      knockback: 18,
      hitstopMs: 36,
      isHeavy: false,
      keys: [
        { t: 0.0, ease: 'in', pose: makePose({ pelvisY: 2, torsoLean: 0.16, shoulderTwist: 0.4, handF: [12, -49], handB: [6, -51], footF: [13, 0], footB: [-11, 0] }) },
        { t: 0.28, ease: 'snap', pose: makePose({ pelvisX: 4, pelvisY: 2.5, torsoLean: 0.26, shoulderTwist: 0.65, handF: [36, -54], handB: [6, -50], footF: [15, 0], footB: [-12, 0] }) },
        { t: 0.55, ease: 'out', pose: makePose({ pelvisX: 4, pelvisY: 2.5, torsoLean: 0.26, shoulderTwist: 0.65, handF: [36, -54], handB: [6, -50], footF: [15, 0], footB: [-12, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    cross: {
      duration: 330,
      loop: false,
      category: 'attack',
      hitWindow: [0.34, 0.60],
      attackLimb: 'handB',
      targetPart: 'head',
      reach: 46,
      damage: 9,
      knockback: 38,
      hitstopMs: 55,
      isHeavy: false,
      keys: [
        { t: 0.0, ease: 'in', pose: makePose({ pelvisX: -3, pelvisY: 3, torsoLean: 0.05, shoulderTwist: -0.45, handF: [17, -49], handB: [-6, -47], footF: [13, 0], footB: [-13, 0] }) },
        { t: 0.35, ease: 'snap', pose: makePose({ pelvisX: 7, pelvisY: 4, torsoLean: 0.36, shoulderTwist: 0.90, handF: [8, -46], handB: [40, -53], footF: [16, 0], footB: [-14, 0] }) },
        { t: 0.62, ease: 'out', pose: makePose({ pelvisX: 6, pelvisY: 3.5, torsoLean: 0.32, shoulderTwist: 0.80, handF: [10, -47], handB: [36, -52], footF: [16, 0], footB: [-14, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1.5, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    hook: {
      duration: 360,
      loop: false,
      category: 'attack',
      hitWindow: [0.38, 0.62],
      attackLimb: 'handF',
      targetPart: 'head',
      reach: 41,
      damage: 11,
      knockback: 46,
      hitstopMs: 68,
      isHeavy: true,
      keys: [
        { t: 0.0, ease: 'in', pose: makePose({ pelvisX: -4, pelvisY: 4, torsoLean: 0.02, shoulderTwist: 0.75, handF: [-6, -48], handB: [10, -50], footF: [13, 0], footB: [-13, 0] }) },
        { t: 0.38, ease: 'snap', pose: makePose({ pelvisX: 6, pelvisY: 3, torsoLean: 0.30, shoulderTwist: -0.65, handF: [34, -55], handB: [6, -48], footF: [15, 0], footB: [-12, 0] }) },
        { t: 0.65, ease: 'out', pose: makePose({ pelvisX: 5, pelvisY: 3, torsoLean: 0.24, shoulderTwist: -0.75, handF: [24, -53], handB: [8, -48], footF: [15, 0], footB: [-12, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    uppercut: {
      duration: 420,
      loop: false,
      category: 'attack',
      hitWindow: [0.36, 0.60],
      attackLimb: 'handB',
      targetPart: 'head',
      reach: 40,
      damage: 14,
      knockback: 42,
      launchVy: -210,
      hitstopMs: 85,
      isHeavy: true,
      keys: [
        { t: 0.0, ease: 'in', pose: makePose({ pelvisX: -2, pelvisY: 11, torsoLean: 0.22, shoulderTwist: -0.5, handF: [14, -40], handB: [-2, -26], footF: [14, 0], footB: [-13, 0] }) },
        { t: 0.36, ease: 'snap', pose: makePose({ pelvisX: 6, pelvisY: -5, torsoLean: -0.14, shoulderTwist: 0.75, handF: [8, -45], handB: [28, -74], footF: [14, 0], footB: [-12, 0] }) },
        { t: 0.65, ease: 'out', pose: makePose({ pelvisX: 5, pelvisY: -3, torsoLean: -0.10, shoulderTwist: 0.60, handF: [10, -46], handB: [24, -70], footF: [14, 0], footB: [-12, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    straight_punch: {
      duration: 310,
      loop: false,
      category: 'attack',
      hitWindow: [0.32, 0.58],
      attackLimb: 'handF',
      targetPart: 'chest',
      reach: 45,
      damage: 8,
      knockback: 34,
      hitstopMs: 50,
      isHeavy: false,
      keys: [
        { t: 0.0, ease: 'in', pose: makePose({ pelvisX: -4, pelvisY: 4, torsoLean: 0.08, shoulderTwist: 0.5, handF: [-2, -45], handB: [10, -48], footF: [13, 0], footB: [-12, 0] }) },
        { t: 0.34, ease: 'snap', pose: makePose({ pelvisX: 8, pelvisY: 4, torsoLean: 0.38, shoulderTwist: 0.85, handF: [39, -46], handB: [4, -46], footF: [17, 0], footB: [-14, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    low_kick: {
      duration: 340,
      loop: false,
      category: 'attack',
      hitWindow: [0.34, 0.58],
      attackLimb: 'footF',
      targetPart: 'legs',
      reach: 44,
      damage: 7,
      knockback: 22,
      hitstopMs: 42,
      isHeavy: false,
      keys: [
        { t: 0.0, ease: 'in', pose: makePose({ pelvisX: -3, pelvisY: 3, torsoLean: -0.05, shoulderTwist: 0.3, handF: [14, -48], handB: [6, -50], footF: [4, -12], footB: [-10, 0], plantF: 0, plantB: 1 }) },
        { t: 0.36, ease: 'snap', pose: makePose({ pelvisX: 5, pelvisY: 4, torsoLean: -0.18, shoulderTwist: 0.5, handF: [10, -48], handB: [-4, -46], footF: [36, -12], footB: [-10, 0], plantF: 0, plantB: 1 }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    mid_kick: {
      duration: 390,
      loop: false,
      category: 'attack',
      hitWindow: [0.35, 0.60],
      attackLimb: 'footB',
      targetPart: 'ribs',
      reach: 47,
      damage: 10,
      knockback: 45,
      hitstopMs: 65,
      isHeavy: true,
      keys: [
        { t: 0.0, ease: 'in', pose: makePose({ pelvisX: -2, pelvisY: 3, torsoLean: -0.08, shoulderTwist: -0.3, handF: [15, -48], handB: [4, -49], footF: [10, 0], footB: [-2, -16], plantF: 1, plantB: 0 }) },
        { t: 0.38, ease: 'snap', pose: makePose({ pelvisX: 6, pelvisY: 2, torsoLean: -0.34, shoulderTwist: 0.6, handF: [8, -46], handB: [-8, -42], footF: [8, 0], footB: [40, -34], plantF: 1, plantB: 0 }) },
        { t: 0.65, ease: 'out', pose: makePose({ pelvisX: 5, pelvisY: 2, torsoLean: -0.25, shoulderTwist: 0.4, handF: [10, -47], handB: [-4, -45], footF: [8, 0], footB: [32, -26], plantF: 1, plantB: 0 }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    high_kick: {
      duration: 430,
      loop: false,
      category: 'attack',
      hitWindow: [0.38, 0.62],
      attackLimb: 'footB',
      targetPart: 'head',
      reach: 48,
      damage: 13,
      knockback: 54,
      hitstopMs: 78,
      isHeavy: true,
      keys: [
        { t: 0.0, ease: 'in', pose: makePose({ pelvisX: -3, pelvisY: 4, torsoLean: -0.10, shoulderTwist: -0.4, handF: [14, -49], handB: [3, -50], footF: [9, 0], footB: [0, -22], plantF: 1, plantB: 0 }) },
        { t: 0.39, ease: 'snap', pose: makePose({ pelvisX: 5, pelvisY: 1, torsoLean: -0.52, shoulderTwist: 0.7, handF: [6, -42], handB: [-12, -38], footF: [6, 0], footB: [38, -56], plantF: 1, plantB: 0 }) },
        { t: 0.66, ease: 'out', pose: makePose({ pelvisX: 4, pelvisY: 2, torsoLean: -0.38, shoulderTwist: 0.5, handF: [8, -44], handB: [-6, -42], footF: [8, 0], footB: [28, -42], plantF: 1, plantB: 0 }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    spinning_kick: {
      duration: 480,
      loop: false,
      category: 'attack',
      hitWindow: [0.40, 0.64],
      attackLimb: 'footB',
      targetPart: 'head',
      reach: 50,
      damage: 15,
      knockback: 72,
      hitstopMs: 92,
      isHeavy: true,
      keys: [
        { t: 0.0, ease: 'in', pose: makePose({ pelvisX: -2, pelvisY: 5, torsoLean: 0.15, shoulderTwist: -0.85, handF: [-4, -46], handB: [-10, -48], footF: [10, 0], footB: [-8, -10], plantF: 1, plantB: 0 }) },
        { t: 0.22, ease: 'inout', pose: makePose({ pelvisX: 3, pelvisY: 2, torsoLean: -0.25, shoulderTwist: -1.0, handF: [-8, -44], handB: [8, -44], footF: [6, 0], footB: [-14, -30], plantF: 1, plantB: 0 }) },
        { t: 0.42, ease: 'snap', pose: makePose({ pelvisX: 8, pelvisY: 0, torsoLean: -0.48, shoulderTwist: 0.95, handF: [-6, -44], handB: [10, -46], footF: [6, 0], footB: [42, -52], plantF: 1, plantB: 0 }) },
        { t: 0.72, ease: 'out', pose: makePose({ pelvisX: 6, pelvisY: 2, torsoLean: -0.22, shoulderTwist: 0.4, handF: [10, -46], handB: [2, -46], footF: [8, 0], footB: [20, -18], plantF: 1, plantB: 0 }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    flying_kick: {
      duration: 500,
      loop: false,
      category: 'attack',
      hitWindow: [0.34, 0.66],
      attackLimb: 'footF',
      targetPart: 'chest',
      reach: 52,
      damage: 14,
      knockback: 68,
      hitstopMs: 88,
      isHeavy: true,
      vxImpulse: 185,
      keys: [
        { t: 0.0, ease: 'in', pose: makePose({ pelvisY: 10, torsoLean: 0.34, shoulderTwist: 0.3, handF: [12, -38], handB: [-8, -36], footF: [10, 0], footB: [-10, 0] }) },
        { t: 0.32, ease: 'snap', pose: makePose({ pelvisX: 8, pelvisY: -18, torsoLean: -0.46, shoulderTwist: 0.5, handF: [4, -52], handB: [-14, -48], footF: [42, -38], footB: [-14, -22], plantF: 0, plantB: 0 }) },
        { t: 0.68, ease: 'out', pose: makePose({ pelvisX: 6, pelvisY: -10, torsoLean: -0.32, shoulderTwist: 0.4, handF: [8, -48], handB: [-10, -44], footF: [36, -32], footB: [-12, -16], plantF: 0, plantB: 0 }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 4, torsoLean: 0.22, shoulderTwist: 0.3, handF: [14, -46], handB: [4, -47], footF: [13, 0], footB: [-11, 0] }) }
      ]
    },
    sweep_kick: {
      duration: 430,
      loop: false,
      category: 'attack',
      hitWindow: [0.34, 0.62],
      attackLimb: 'footF',
      targetPart: 'legs',
      reach: 46,
      damage: 9,
      knockback: 26,
      hitstopMs: 58,
      isHeavy: true,
      keys: [
        { t: 0.0, ease: 'in', pose: makePose({ pelvisY: 12, torsoLean: 0.25, shoulderTwist: -0.4, handF: [12, -36], handB: [-6, -34], footF: [6, 0], footB: [-10, 0] }) },
        { t: 0.36, ease: 'snap', pose: makePose({ pelvisX: 6, pelvisY: 16, torsoLean: -0.58, shoulderTwist: 0.8, handF: [-8, -16], handB: [4, -24], footF: [38, -2], footB: [-8, 0], plantF: 0, plantB: 1 }) },
        { t: 0.68, ease: 'out', pose: makePose({ pelvisX: 4, pelvisY: 12, torsoLean: -0.30, shoulderTwist: 0.5, handF: [8, -32], handB: [-4, -32], footF: [24, -2], footB: [-10, 0], plantF: 0, plantB: 1 }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 2, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    elbow_strike: {
      duration: 300,
      loop: false,
      category: 'attack',
      hitWindow: [0.32, 0.58],
      attackLimb: 'handF',
      targetPart: 'head',
      reach: 34,
      damage: 10,
      knockback: 30,
      hitstopMs: 62,
      isHeavy: false,
      keys: [
        { t: 0.0, ease: 'in', pose: makePose({ pelvisX: -2, pelvisY: 4, torsoLean: 0.10, shoulderTwist: 0.65, handF: [6, -54], handB: [10, -50], footF: [14, 0], footB: [-11, 0] }) },
        { t: 0.35, ease: 'snap', pose: makePose({ pelvisX: 8, pelvisY: 3, torsoLean: 0.38, shoulderTwist: -0.70, handF: [25, -56], handB: [8, -48], footF: [16, 0], footB: [-12, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    knee_strike: {
      duration: 340,
      loop: false,
      category: 'attack',
      hitWindow: [0.34, 0.60],
      attackLimb: 'footB',
      targetPart: 'ribs',
      reach: 38,
      damage: 11,
      knockback: 34,
      hitstopMs: 68,
      isHeavy: true,
      keys: [
        { t: 0.0, ease: 'in', pose: makePose({ pelvisX: 2, pelvisY: 4, torsoLean: 0.25, shoulderTwist: 0.2, handF: [18, -52], handB: [12, -52], footF: [10, 0], footB: [-10, 0] }) },
        { t: 0.36, ease: 'snap', pose: makePose({ pelvisX: 8, pelvisY: -2, torsoLean: -0.18, shoulderTwist: 0.4, handF: [14, -44], handB: [6, -44], footF: [6, 0], footB: [24, -26], plantF: 1, plantB: 0 }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    aerial_kick: {
      duration: 440,
      loop: false,
      category: 'attack',
      hitWindow: [0.28, 0.65],
      attackLimb: 'footB',
      targetPart: 'head',
      reach: 48,
      damage: 13,
      knockback: 58,
      hitstopMs: 76,
      isHeavy: true,
      keys: [
        { t: 0.0, ease: 'out', pose: makePose({ pelvisY: -18, torsoLean: -0.15, shoulderTwist: 0.3, handF: [10, -56], handB: [-8, -52], footF: [12, -24], footB: [-8, -28], plantF: 0, plantB: 0 }) },
        { t: 0.32, ease: 'snap', pose: makePose({ pelvisX: 6, pelvisY: -22, torsoLean: -0.52, shoulderTwist: 0.6, handF: [4, -50], handB: [-14, -48], footF: [8, -26], footB: [40, -48], plantF: 0, plantB: 0 }) },
        { t: 0.72, ease: 'in', pose: makePose({ pelvisY: -8, torsoLean: -0.20, shoulderTwist: 0.3, handF: [12, -46], handB: [-4, -46], footF: [12, -12], footB: [-8, -10], plantF: 0, plantB: 0 }) },
        { t: 1.0, ease: 'out', pose: makePose({ pelvisY: 6, torsoLean: 0.25, shoulderTwist: 0.3, handF: [14, -44], handB: [4, -45], footF: [12, 0], footB: [-12, 0] }) }
      ]
    },

    // --- DEFENSE ---
    block_high: {
      duration: 300,
      loop: false,
      category: 'defense',
      keys: [
        { t: 0.0, ease: 'snap', pose: makePose({ pelvisX: -2, pelvisY: 5, torsoLean: -0.06, shoulderTwist: 0.45, handF: [12, -58], handB: [8, -56], footF: [12, 0], footB: [-14, 0] }) },
        { t: 0.65, ease: 'inout', pose: makePose({ pelvisX: -2, pelvisY: 5, torsoLean: -0.06, shoulderTwist: 0.45, handF: [12, -58], handB: [8, -56], footF: [12, 0], footB: [-14, 0] }) },
        { t: 1.0, ease: 'out', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    block_low: {
      duration: 300,
      loop: false,
      category: 'defense',
      keys: [
        { t: 0.0, ease: 'snap', pose: makePose({ pelvisX: -2, pelvisY: 10, torsoLean: 0.24, shoulderTwist: 0.4, handF: [14, -34], handB: [8, -38], footF: [12, 0], footB: [-13, 0] }) },
        { t: 0.65, ease: 'inout', pose: makePose({ pelvisX: -2, pelvisY: 10, torsoLean: 0.24, shoulderTwist: 0.4, handF: [14, -34], handB: [8, -38], footF: [12, 0], footB: [-13, 0] }) },
        { t: 1.0, ease: 'out', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    head_slip: {
      duration: 280,
      loop: false,
      category: 'defense',
      keys: [
        { t: 0.0, ease: 'snap', pose: makePose({ pelvisX: 2, pelvisY: 6, torsoLean: 0.25, shoulderTwist: -0.65, headTilt: 0.35, handF: [14, -50], handB: [6, -50], footF: [14, 0], footB: [-11, 0] }) },
        { t: 0.55, ease: 'inout', pose: makePose({ pelvisX: 3, pelvisY: 7, torsoLean: 0.28, shoulderTwist: -0.70, headTilt: 0.35, handF: [15, -50], handB: [7, -50], footF: [14, 0], footB: [-11, 0] }) },
        { t: 1.0, ease: 'out', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    lean_back: {
      duration: 290,
      loop: false,
      category: 'defense',
      keys: [
        { t: 0.0, ease: 'snap', pose: makePose({ pelvisX: -4, pelvisY: 4, torsoLean: -0.45, shoulderTwist: 0.3, headTilt: -0.25, handF: [10, -48], handB: [-2, -46], footF: [14, 0], footB: [-12, 0] }) },
        { t: 0.55, ease: 'inout', pose: makePose({ pelvisX: -5, pelvisY: 4, torsoLean: -0.48, shoulderTwist: 0.3, headTilt: -0.25, handF: [10, -48], handB: [-2, -46], footF: [14, 0], footB: [-12, 0] }) },
        { t: 1.0, ease: 'out', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    duck: {
      duration: 300,
      loop: false,
      category: 'defense',
      keys: [
        { t: 0.0, ease: 'snap', pose: makePose({ pelvisY: 15, torsoLean: 0.38, shoulderTwist: 0.3, handF: [13, -36], handB: [5, -38], footF: [14, 0], footB: [-14, 0] }) },
        { t: 0.55, ease: 'inout', pose: makePose({ pelvisY: 16, torsoLean: 0.40, shoulderTwist: 0.3, handF: [13, -35], handB: [5, -37], footF: [14, 0], footB: [-14, 0] }) },
        { t: 1.0, ease: 'out', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    parry: {
      duration: 250,
      loop: false,
      category: 'defense',
      keys: [
        { t: 0.0, ease: 'snap', pose: makePose({ pelvisX: 2, pelvisY: 3, torsoLean: 0.12, shoulderTwist: -0.5, handF: [24, -54], handB: [8, -50], footF: [13, 0], footB: [-12, 0] }) },
        { t: 0.45, ease: 'out', pose: makePose({ pelvisX: 4, pelvisY: 2, torsoLean: 0.18, shoulderTwist: -0.7, handF: [26, -42], handB: [10, -52], footF: [13, 0], footB: [-12, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    counter_strike: {
      duration: 290,
      loop: false,
      category: 'attack',
      hitWindow: [0.24, 0.54],
      attackLimb: 'handB',
      targetPart: 'head',
      reach: 45,
      damage: 11,
      knockback: 48,
      hitstopMs: 70,
      isHeavy: true,
      keys: [
        { t: 0.0, ease: 'snap', pose: makePose({ pelvisX: 3, pelvisY: 5, torsoLean: 0.12, shoulderTwist: -0.4, handF: [18, -52], handB: [-4, -48], footF: [14, 0], footB: [-12, 0] }) },
        { t: 0.28, ease: 'snap', pose: makePose({ pelvisX: 9, pelvisY: 3, torsoLean: 0.36, shoulderTwist: 0.85, handF: [8, -48], handB: [39, -54], footF: [16, 0], footB: [-13, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },

    // --- REACTIONS ---
    hit_light_head: {
      duration: 230,
      loop: false,
      category: 'reaction',
      keys: [
        { t: 0.0, ease: 'snap', pose: makePose({ pelvisX: -4, pelvisY: 2, torsoLean: -0.34, shoulderTwist: -0.2, headTilt: -0.55, handF: [8, -44], handB: [-6, -46], footF: [10, 0], footB: [-14, 0] }) },
        { t: 0.45, ease: 'out', pose: makePose({ pelvisX: -5, pelvisY: 3, torsoLean: -0.28, shoulderTwist: -0.1, headTilt: -0.40, handF: [10, -45], handB: [-4, -46], footF: [10, 0], footB: [-14, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    hit_light_body: {
      duration: 240,
      loop: false,
      category: 'reaction',
      keys: [
        { t: 0.0, ease: 'snap', pose: makePose({ pelvisX: -5, pelvisY: 7, torsoLean: 0.36, shoulderTwist: 0.2, headTilt: 0.25, handF: [6, -38], handB: [-4, -38], footF: [11, 0], footB: [-13, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    hit_heavy_head: {
      duration: 360,
      loop: false,
      category: 'reaction',
      keys: [
        { t: 0.0, ease: 'snap', pose: makePose({ pelvisX: -7, pelvisY: 3, torsoLean: -0.58, shoulderTwist: -0.5, headTilt: -0.75, handF: [4, -42], handB: [-14, -46], footF: [12, -3], footB: [-16, 0], plantF: 0, plantB: 1 }) },
        { t: 0.55, ease: 'out', pose: makePose({ pelvisX: -6, pelvisY: 5, torsoLean: -0.35, shoulderTwist: -0.3, headTilt: -0.35, handF: [8, -42], handB: [-8, -42], footF: [12, 0], footB: [-15, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    hit_heavy_body: {
      duration: 370,
      loop: false,
      category: 'reaction',
      keys: [
        { t: 0.0, ease: 'snap', pose: makePose({ pelvisX: -8, pelvisY: 10, torsoLean: 0.52, shoulderTwist: 0.4, headTilt: 0.45, handF: [2, -32], handB: [-10, -34], footF: [10, 0], footB: [-15, 0] }) },
        { t: 0.55, ease: 'out', pose: makePose({ pelvisX: -6, pelvisY: 8, torsoLean: 0.32, shoulderTwist: 0.2, headTilt: 0.20, handF: [6, -36], handB: [-4, -38], footF: [10, 0], footB: [-14, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    hit_leg: {
      duration: 320,
      loop: false,
      category: 'reaction',
      keys: [
        { t: 0.0, ease: 'snap', pose: makePose({ pelvisX: -3, pelvisY: 10, torsoLean: 0.28, shoulderTwist: -0.3, handF: [14, -42], handB: [-6, -42], footF: [4, -10], footB: [-12, 0], plantF: 0, plantB: 1 }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    stagger: {
      duration: 460,
      loop: false,
      category: 'reaction',
      keys: [
        { t: 0.0, ease: 'out', pose: makePose({ pelvisX: -6, pelvisY: 6, torsoLean: -0.40, shoulderTwist: -0.3, handF: [12, -46], handB: [-12, -42], footF: [8, 0], footB: [-18, -4], plantF: 1, plantB: 0 }) },
        { t: 0.5, ease: 'inout', pose: makePose({ pelvisX: -4, pelvisY: 8, torsoLean: 0.22, shoulderTwist: 0.4, handF: [16, -44], handB: [-6, -40], footF: [16, -3], footB: [-16, 0], plantF: 0, plantB: 1 }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 2, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    knockdown: {
      duration: 620,
      loop: false,
      category: 'reaction',
      keys: [
        { t: 0.0, ease: 'out', pose: makePose({ pelvisX: -6, pelvisY: -6, torsoLean: -0.75, shoulderTwist: 0.2, handF: [8, -44], handB: [-14, -38], footF: [14, -14], footB: [-10, -8], plantF: 0, plantB: 0 }) },
        { t: 0.45, ease: 'in', pose: makePose({ pelvisX: -10, pelvisY: 22, torsoLean: -1.35, shoulderTwist: 0.1, handF: [-8, -12], handB: [-20, -6], footF: [18, -4], footB: [6, -2], plantF: 0, plantB: 0 }) },
        { t: 1.0, ease: 'out', pose: makePose({ pelvisX: -12, pelvisY: 26, torsoLean: -1.48, shoulderTwist: 0.0, handF: [-14, -4], handB: [-24, -2], footF: [22, 0], footB: [12, 0], plantF: 0, plantB: 0 }) }
      ]
    },
    get_up: {
      duration: 460,
      loop: false,
      category: 'reaction',
      keys: [
        { t: 0.0, ease: 'inout', pose: makePose({ pelvisX: -10, pelvisY: 26, torsoLean: -1.45, shoulderTwist: 0.0, handF: [-12, -4], handB: [-22, -2], footF: [20, 0], footB: [10, 0], plantF: 0, plantB: 0 }) },
        { t: 0.45, ease: 'out', pose: makePose({ pelvisX: -2, pelvisY: 16, torsoLean: 0.42, shoulderTwist: 0.2, handF: [10, -2], handB: [-8, -4], footF: [12, 0], footB: [-10, 0] }) },
        { t: 1.0, ease: 'inout', pose: makePose({ pelvisY: 1, torsoLean: 0.14, shoulderTwist: 0.3, handF: [14, -48], handB: [5, -49], footF: [12, 0], footB: [-11, 0] }) }
      ]
    },
    ko_ragdoll: {
      duration: 900,
      loop: false,
      category: 'reaction',
      keys: [
        { t: 0.0, ease: 'out', pose: makePose({ pelvisX: -4, pelvisY: -10, torsoLean: -0.95, shoulderTwist: 0.4, handF: [12, -38], handB: [-18, -44], footF: [16, -16], footB: [-8, -12], plantF: 0, plantB: 0 }) },
        { t: 0.55, ease: 'in', pose: makePose({ pelvisX: -12, pelvisY: 22, torsoLean: -1.42, shoulderTwist: 0.1, handF: [-10, -10], handB: [-26, -6], footF: [22, -4], footB: [10, -3], plantF: 0, plantB: 0 }) },
        { t: 1.0, ease: 'out', pose: makePose({ pelvisX: -14, pelvisY: 26, torsoLean: -1.52, shoulderTwist: 0.0, handF: [-16, -3], handB: [-28, -2], footF: [26, 0], footB: [16, 0], plantF: 0, plantB: 0 }) }
      ]
    }
  };

  const COMBO_CHAINS = [
    ['jab', 'cross', 'hook', 'spinning_kick'],
    ['low_kick', 'high_kick', 'flying_kick'],
    ['jab', 'elbow_strike', 'knee_strike', 'uppercut'],
    ['straight_punch', 'sweep_kick', 'mid_kick'],
    ['jump_up', 'aerial_kick', 'cross'],
    ['hook', 'cross', 'spinning_kick']
  ];

  const FINISHER_TYPES = [
    'uppercut_launch',
    'spinning_wall_rocket',
    'wall_slam_bounce',
    'aerial_meteor',
    'brutal_combo'
  ];

  function sampleClipPose(clipName, normT) {
    const clip = CLIPS[clipName] || CLIPS.idle_bounce;
    const keys = clip.keys;
    const t = clip.loop ? (normT % 1 + 1) % 1 : clamp(normT, 0, 1);
    let k0 = keys[0];
    let k1 = keys[keys.length - 1];
    for (let i = 0; i < keys.length - 1; i++) {
      if (t >= keys[i].t && t <= keys[i + 1].t) {
        k0 = keys[i];
        k1 = keys[i + 1];
        break;
      }
    }
    const span = Math.max(0.0001, k1.t - k0.t);
    const localT = applyEase((t - k0.t) / span, k1.ease);
    return blendPose(k0.pose, k1.pose, localT);
  }

  function createFighter(side, name, color, accent) {
    const x = side === 1 ? 235 : 445;
    const facing = side === 1 ? 1 : -1;
    return {
      side,
      name,
      color,
      accent,
      x,
      y: FLOOR_Y,
      vx: 0,
      vy: 0,
      facing,
      hp: 100,
      maxHp: 100,
      clip: 'idle_bounce',
      clipTime: 0,
      prevPose: clonePose(CLIPS.idle_bounce.keys[0].pose),
      blendTimer: 0,
      blendDuration: 80,
      currentPose: clonePose(CLIPS.idle_bounce.keys[0].pose),
      hitRegisteredInClip: false,
      // Foot planting world anchors
      plantedFootF: { x: x + facing * 11, y: FLOOR_Y, active: true },
      plantedFootB: { x: x - facing * 11, y: FLOOR_Y, active: true },
      // Secondary spring motion for head lag & impact squash
      headLagX: 0,
      headLagY: 0,
      headVelX: 0,
      headVelY: 0,
      squash: 1,
      // AI state
      aiQueue: [],
      aiCooldown: 0,
      lastComboIdx: -1,
      guardUp: false,
      koLocked: false,
      // Cached world joints for exact collision/IK targeting and rendering
      joints: null
    };
  }

  function computeWorldJoints(f, opp) {
    const p = f.currentPose;
    const dir = f.facing;
    const rootX = f.x + p.pelvisX * dir;
    const pelvisY = f.y - PELVIS_H + p.pelvisY;

    const leanAngle = p.torsoLean * dir;
    const shoulderX = rootX + Math.sin(leanAngle) * TORSO_LEN;
    const shoulderY = pelvisY - Math.cos(leanAngle) * TORSO_LEN;

    // 2.5D shoulder offset from twist
    const twistPx = p.shoulderTwist * 4.5 * dir;
    const shFX = shoulderX + twistPx;
    const shFY = shoulderY;
    const shBX = shoulderX - twistPx;
    const shBY = shoulderY + 1;

    const headAngle = leanAngle + p.headTilt * dir;
    const headX = shoulderX + Math.sin(headAngle) * (NECK_LEN + HEAD_R) + f.headLagX;
    const headY = shoulderY - Math.cos(headAngle) * (NECK_LEN + HEAD_R) + f.headLagY;

    // Target coordinates for hands & feet
    let handFTx = shFX + p.handF[0] * dir;
    let handFTy = f.y + p.handF[1];
    let handBTx = shBX + p.handB[0] * dir;
    let handBTy = f.y + p.handB[1];

    // Foot planting: blend between planted world X and pose foot target when grounded
    let footFTx = f.x + p.footF[0] * dir;
    let footFTy = f.y + p.footF[1];
    let footBTx = f.x + p.footB[0] * dir;
    let footBTy = f.y + p.footB[1];

    if (f.y >= FLOOR_Y - 1 && !f.koLocked) {
      if (p.plantF > 0.65 && f.plantedFootF.active) {
        const plantWeight = clamp((p.plantF - 0.65) / 0.35, 0, 1);
        footFTx = lerp(footFTx, f.plantedFootF.x, plantWeight * 0.85);
        footFTy = Math.min(FLOOR_Y, lerp(footFTy, FLOOR_Y, plantWeight));
      }
      if (p.plantB > 0.65 && f.plantedFootB.active) {
        const plantWeight = clamp((p.plantB - 0.65) / 0.35, 0, 1);
        footBTx = lerp(footBTx, f.plantedFootB.x, plantWeight * 0.85);
        footBTy = Math.min(FLOOR_Y, lerp(footBTy, FLOOR_Y, plantWeight));
      }
    }

    // Target-locked IK during active attack hitWindow so strikes visually connect
    const clip = CLIPS[f.clip];
    if (opp && opp.joints && clip && clip.category === 'attack' && clip.hitWindow) {
      const normT = clamp(f.clipTime / clip.duration, 0, 1);
      if (normT >= clip.hitWindow[0] - 0.06 && normT <= clip.hitWindow[1] + 0.04) {
        const tAnchor = getTargetPartPos(opp, clip.targetPart);
        const distToOpp = Math.abs(f.x - opp.x);
        if (distToOpp <= (clip.reach || 48) + 8) {
          const lockWeight = normT < clip.hitWindow[0]
            ? clamp((normT - (clip.hitWindow[0] - 0.06)) / 0.06, 0, 1)
            : (normT > clip.hitWindow[1]
              ? clamp(1 - (normT - clip.hitWindow[1]) / 0.04, 0, 1)
              : 1);
          if (clip.attackLimb === 'handF') {
            handFTx = lerp(handFTx, tAnchor.x, lockWeight * 0.92);
            handFTy = lerp(handFTy, tAnchor.y, lockWeight * 0.92);
          } else if (clip.attackLimb === 'handB') {
            handBTx = lerp(handBTx, tAnchor.x, lockWeight * 0.92);
            handBTy = lerp(handBTy, tAnchor.y, lockWeight * 0.92);
          } else if (clip.attackLimb === 'footF') {
            footFTx = lerp(footFTx, tAnchor.x, lockWeight * 0.90);
            footFTy = lerp(footFTy, tAnchor.y, lockWeight * 0.90);
          } else if (clip.attackLimb === 'footB') {
            footBTx = lerp(footBTx, tAnchor.x, lockWeight * 0.90);
            footBTy = lerp(footBTy, tAnchor.y, lockWeight * 0.90);
          }
        }
      }
    }

    // Solve 2-bone IK (elbows bend backward `-dir`, knees bend forward `+dir`)
    const armF = solveIK2Bone(shFX, shFY, handFTx, handFTy, UPPER_ARM, FOREARM, -dir);
    const armB = solveIK2Bone(shBX, shBY, handBTx, handBTy, UPPER_ARM, FOREARM, -dir);
    const legF = solveIK2Bone(rootX + 2 * dir, pelvisY, footFTx, footFTy, THIGH, SHIN, dir);
    const legB = solveIK2Bone(rootX - 2 * dir, pelvisY, footBTx, footBTy, THIGH, SHIN, dir);

    f.joints = {
      pelvis: { x: rootX, y: pelvisY },
      shoulder: { x: shoulderX, y: shoulderY },
      shF: { x: shFX, y: shFY },
      shB: { x: shBX, y: shBY },
      head: { x: headX, y: headY },
      elbowF: { x: armF.jx, y: armF.jy },
      handF: { x: armF.ex, y: armF.ey },
      elbowB: { x: armB.jx, y: armB.jy },
      handB: { x: armB.ex, y: armB.ey },
      kneeF: { x: legF.jx, y: legF.jy },
      footF: { x: legF.ex, y: legF.ey },
      kneeB: { x: legB.jx, y: legB.jy },
      footB: { x: legB.ex, y: legB.ey }
    };
    return f.joints;
  }

  function getTargetPartPos(opp, part) {
    if (!opp.joints) {
      return { x: opp.x, y: opp.y - 45 };
    }
    if (part === 'head') return opp.joints.head;
    if (part === 'chest') {
      return {
        x: lerp(opp.joints.pelvis.x, opp.joints.shoulder.x, 0.72),
        y: lerp(opp.joints.pelvis.y, opp.joints.shoulder.y, 0.72)
      };
    }
    if (part === 'ribs') {
      return {
        x: lerp(opp.joints.pelvis.x, opp.joints.shoulder.x, 0.42),
        y: lerp(opp.joints.pelvis.y, opp.joints.shoulder.y, 0.42)
      };
    }
    return {
      x: lerp(opp.joints.kneeF.x, opp.joints.footF.x, 0.35),
      y: lerp(opp.joints.kneeF.y, opp.joints.footF.y, 0.35)
    };
  }

  function createFight(canvas, fightData, onHpUpdate) {
    const ctx = canvas ? canvas.getContext('2d') : null;
    const script = (fightData && fightData.fightScript) || {};
    const seed = script.seed || 424242;
    const winnerSide = script.winnerSide === 2 ? 2 : 1;
    const durationMs = clamp(script.durationMs || 12400, 9000, 16000);
    const rng = mulberry32(seed);

    const f1Name = (fightData && fightData.fighter1 && fightData.fighter1.username) || 'P1';
    const f2Name = (fightData && fightData.fighter2 && fightData.fighter2.username) || 'P2';
    const f1 = createFighter(1, f1Name, '#7dd3fc', '#bae6fd');
    const f2 = createFighter(2, f2Name, '#f87171', '#fecaca');

    computeWorldJoints(f1, f2);
    computeWorldJoints(f2, f1);

    const finisherType = FINISHER_TYPES[Math.floor(rng() * FINISHER_TYPES.length)];
    const finisherTriggerMs = durationMs - 2250;

    const state = {
      elapsedMs: 0,
      durationMs,
      winnerSide,
      finisherType,
      finisherStarted: false,
      finisherHitDone: false,
      finisherTimeMs: 0,
      koReached: false,
      slowMoFactor: 1,
      hitstopMs: 0,
      camX: 340,
      camY: ARENA_H * 0.5,
      camZoom: 1,
      shake: 0,
      particles: [],
      starbursts: [],
      smears: [],
      wallCracks: [],
      dusts: [],
      popups: [],
      rafId: null,
      lastFrameTs: 0,
      stopped: false,
      winnerName: null,
      // QA telemetry
      metrics: {
        nanDetected: false,
        minSeparation: 999,
        landedHits: 0,
        maxContactDistOnLanded: 0,
        movesUsed: new Set(),
        finisherUsed: finisherType
      }
    };

    function playClip(f, clipName, blendMs) {
      if (!CLIPS[clipName]) return;
      if (f.clip === clipName && CLIPS[clipName].loop) return;
      f.prevPose = clonePose(f.currentPose);
      f.clip = clipName;
      f.clipTime = 0;
      f.blendTimer = 0;
      f.blendDuration = blendMs !== undefined ? blendMs : 75;
      f.hitRegisteredInClip = false;
      state.metrics.movesUsed.add(clipName);

      // Update foot anchors cleanly when transitioning
      if (f.y >= FLOOR_Y - 1 && !f.koLocked) {
        f.plantedFootF.x = f.x + f.facing * 12;
        f.plantedFootB.x = f.x - f.facing * 12;
      }

      const clip = CLIPS[clipName];
      if (clip.vxImpulse) {
        f.vx = f.facing * clip.vxImpulse;
      }
      if (clipName === 'jump_up') {
        f.vy = -215;
        spawnDust(f.x, FLOOR_Y, 5, '#94a3b8');
      }
    }

    function spawnParticles(x, y, count, color, speedScale) {
      for (let i = 0; i < count; i++) {
        const ang = rng() * Math.PI * 2;
        const spd = (40 + rng() * 140) * (speedScale || 1);
        state.particles.push({
          x,
          y,
          vx: Math.cos(ang) * spd,
          vy: Math.sin(ang) * spd - 35,
          life: 0,
          maxLife: 240 + rng() * 220,
          r: 1.5 + rng() * 2.2,
          color
        });
      }
    }

    function spawnDust(x, y, count, color) {
      for (let i = 0; i < count; i++) {
        state.dusts.push({
          x: x + (rng() - 0.5) * 14,
          y: y - 1,
          vx: (rng() - 0.5) * 55,
          vy: -12 - rng() * 28,
          life: 0,
          maxLife: 260 + rng() * 180,
          r: 2.5 + rng() * 3.5,
          color: color || 'rgba(148,163,184,0.45)'
        });
      }
    }

    function spawnStarburst(x, y, scale, color) {
      state.starbursts.push({
        x,
        y,
        scale: scale || 1,
        rot: rng() * Math.PI,
        life: 0,
        maxLife: 190,
        color: color || '#f8fafc'
      });
    }

    function spawnSmear(x1, y1, x2, y2, color) {
      state.smears.push({
        x1, y1, x2, y2,
        life: 0,
        maxLife: 120,
        color
      });
    }

    function spawnWallCrack(wallX, y) {
      const lines = [];
      for (let i = 0; i < 6; i++) {
        const ang = (wallX < 340 ? 0 : Math.PI) + (rng() - 0.5) * 1.6;
        const len = 10 + rng() * 18;
        lines.push({
          x2: wallX + Math.cos(ang) * len,
          y2: y + Math.sin(ang) * len
        });
      }
      state.wallCracks.push({ x: wallX, y, lines, alpha: 0.9 });
    }

    function spawnPopup(x, y, text, color) {
      state.popups.push({
        x,
        y,
        text,
        color,
        life: 0,
        maxLife: 620
      });
    }

    function chooseNextAIAction(me, opp) {
      if (state.finisherStarted || me.koLocked) return;
      const dist = Math.abs(me.x - opp.x);
      const oppClip = CLIPS[opp.clip];
      const oppAttacking = oppClip && oppClip.category === 'attack';

      // Reactive defense when opponent is attacking within strike range
      if (oppAttacking && dist < 68) {
        const normT = opp.clipTime / oppClip.duration;
        if (normT < 0.36 && rng() < 0.52) {
          const defRoll = rng();
          if (defRoll < 0.28) {
            playClip(me, oppClip.targetPart === 'legs' ? 'block_low' : 'block_high', 45);
            me.guardUp = true;
            me.aiCooldown = 190;
            return;
          }
          if (defRoll < 0.50) {
            playClip(me, oppClip.targetPart === 'head' ? 'head_slip' : 'lean_back', 45);
            me.aiCooldown = 200;
            return;
          }
          if (defRoll < 0.72) {
            playClip(me, 'duck', 45);
            me.aiCooldown = 200;
            return;
          }
          if (defRoll < 0.90) {
            playClip(me, 'parry', 40);
            me.aiQueue = ['counter_strike'];
            me.aiCooldown = 150;
            return;
          }
          playClip(me, 'side_dodge', 45);
          me.vx = -me.facing * 120;
          me.aiCooldown = 220;
          return;
        }
      }

      me.guardUp = false;

      if (me.aiQueue.length > 0) {
        const nextMove = me.aiQueue.shift();
        playClip(me, nextMove, 55);
        me.aiCooldown = 100;
        return;
      }

      if (dist > 115) {
        playClip(me, 'sprint', 80);
        me.aiCooldown = 160;
        return;
      }
      if (dist > 56) {
        if (rng() < 0.28) {
          playClip(me, 'flying_kick', 65);
          me.aiCooldown = 280;
        } else {
          playClip(me, 'walk_fwd', 75);
          me.aiCooldown = 140;
        }
        return;
      }

      // Close combat: select varied non-repeating combo or single strike
      if (rng() < 0.68) {
        let idx = Math.floor(rng() * COMBO_CHAINS.length);
        if (idx === me.lastComboIdx) {
          idx = (idx + 1 + Math.floor(rng() * (COMBO_CHAINS.length - 1))) % COMBO_CHAINS.length;
        }
        me.lastComboIdx = idx;
        const chain = COMBO_CHAINS[idx].slice();
        const first = chain.shift();
        me.aiQueue = chain;
        playClip(me, first, 55);
        me.aiCooldown = 110;
      } else {
        const singles = ['jab', 'cross', 'hook', 'low_kick', 'mid_kick', 'high_kick', 'sweep_kick', 'elbow_strike', 'knee_strike'];
        const pick = singles[Math.floor(rng() * singles.length)];
        playClip(me, pick, 55);
        me.aiCooldown = 140;
      }
    }

    function applyHit(attacker, defender, clip, limbPos, targetPos) {
      const contactDist = Math.hypot(limbPos.x - targetPos.x, limbPos.y - targetPos.y);
      state.metrics.landedHits += 1;
      if (contactDist > state.metrics.maxContactDistOnLanded) {
        state.metrics.maxContactDistOnLanded = contactDist;
      }

      // Check block/parry/dodge
      const defClip = CLIPS[defender.clip];
      const isBlocking = defender.clip === 'block_high' || defender.clip === 'block_low';
      const isDodging = defender.clip === 'head_slip' || defender.clip === 'lean_back' || defender.clip === 'duck' || defender.clip === 'side_dodge';
      const isParry = defender.clip === 'parry';

      if (isParry) {
        spawnStarburst(limbPos.x, limbPos.y, 1.15, '#7dd3fc');
        spawnParticles(limbPos.x, limbPos.y, 10, '#bae6fd', 0.9);
        spawnPopup(defender.x, defender.y - 72, 'PARRY!', '#7dd3fc');
        state.hitstopMs = 60;
        state.shake = Math.max(state.shake, 4);
        attacker.vx = -attacker.facing * 65;
        playClip(attacker, 'stagger', 45);
        defender.aiQueue = ['counter_strike'];
        return;
      }

      if (isDodging && (clip.targetPart === 'head' || defender.clip === 'side_dodge')) {
        spawnPopup(defender.x, defender.y - 72, 'SLIP!', '#cbd5e1');
        return;
      }

      let dmg = clip.damage || 8;
      // Keep HP balanced so fights never end before finisherTriggerMs
      const timeRemaining = Math.max(1000, finisherTriggerMs - state.elapsedMs);
      const isWinnerTakingDmg = defender.side === winnerSide;
      if (isWinnerTakingDmg && defender.hp - dmg < 24) {
        dmg = Math.max(1, Math.floor((defender.hp - 22) * 0.45));
      } else if (!isWinnerTakingDmg && defender.hp - dmg < 14 && state.elapsedMs < finisherTriggerMs - 500) {
        dmg = Math.max(1, Math.floor((defender.hp - 12) * 0.5));
      }

      if (isBlocking) {
        dmg = Math.max(1, Math.round(dmg * 0.25));
        defender.hp = clamp(defender.hp - dmg, 1, 100);
        defender.vx = attacker.facing * (clip.knockback || 30) * 0.45;
        spawnStarburst(limbPos.x, limbPos.y, 0.7, '#94a3b8');
        spawnParticles(limbPos.x, limbPos.y, 6, '#cbd5e1', 0.6);
        state.hitstopMs = Math.max(state.hitstopMs, 26);
        state.shake = Math.max(state.shake, 2.5);
        return;
      }

      defender.hp = clamp(defender.hp - dmg, isWinnerTakingDmg ? 18 : 8, 100);
      defender.vx = attacker.facing * (clip.knockback || 36) * 2.2;
      if (clip.launchVy) {
        defender.vy = clip.launchVy;
      }

      // Secondary head-lag whip
      defender.headVelX += attacker.facing * (clip.isHeavy ? 120 : 65);
      defender.headVelY -= clip.isHeavy ? 45 : 20;
      defender.squash = clip.isHeavy ? 0.84 : 0.92;

      // Interrupt defender's current animation
      defender.aiQueue = [];
      let reactClip = 'hit_light_body';
      if (clip.targetPart === 'legs') reactClip = 'hit_leg';
      else if (clip.targetPart === 'head') reactClip = clip.isHeavy ? 'hit_heavy_head' : 'hit_light_head';
      else reactClip = clip.isHeavy ? 'hit_heavy_body' : 'hit_light_body';
      playClip(defender, reactClip, 35);
      defender.aiCooldown = clip.isHeavy ? 320 : 210;

      state.hitstopMs = Math.max(state.hitstopMs, clip.hitstopMs || 45);
      state.shake = Math.max(state.shake, clip.isHeavy ? 6.5 : 3.2);

      spawnStarburst(limbPos.x, limbPos.y, clip.isHeavy ? 1.25 : 0.8, attacker.accent);
      spawnParticles(limbPos.x, limbPos.y, clip.isHeavy ? 14 : 7, attacker.color, clip.isHeavy ? 1.15 : 0.8);
      if (clip.isHeavy && rng() < 0.55) {
        spawnPopup(limbPos.x, limbPos.y - 18, '-' + dmg, attacker.accent);
      }

      if (onHpUpdate) onHpUpdate(f1.hp, f2.hp);
    }

    function updateFighter(f, opp, dtMs) {
      const dt = dtMs / 1000;
      const clip = CLIPS[f.clip] || CLIPS.idle_bounce;

      // Face opponent unless knocked down / KO
      if (!f.koLocked && f.clip !== 'ko_ragdoll' && f.clip !== 'knockdown') {
        f.facing = opp.x >= f.x ? 1 : -1;
      }

      f.clipTime += dtMs;
      f.blendTimer += dtMs;

      // Loop or complete clip
      if (clip.loop) {
        f.clipTime = f.clipTime % clip.duration;
      } else if (f.clipTime >= clip.duration) {
        f.clipTime = clip.duration;
        if (f.clip === 'ko_ragdoll') {
          f.koLocked = true;
        } else if (!state.finisherStarted) {
          if (f.clip === 'knockdown') {
            playClip(f, 'get_up', 60);
          } else {
            playClip(f, 'idle_guard', 70);
          }
        }
      }

      const normT = clamp(f.clipTime / clip.duration, 0, 1);
      const sampled = sampleClipPose(f.clip, normT);
      const blendT = f.blendDuration > 0 ? clamp(f.blendTimer / f.blendDuration, 0, 1) : 1;
      f.currentPose = blendPose(f.prevPose, sampled, blendT);

      // Locomotion velocity
      if (f.clip === 'walk_fwd') f.vx = lerp(f.vx, f.facing * 92, 0.25);
      else if (f.clip === 'sprint') f.vx = lerp(f.vx, f.facing * 175, 0.3);
      else if (f.clip === 'walk_back') f.vx = lerp(f.vx, -f.facing * 75, 0.25);
      else if (f.y >= FLOOR_Y - 0.5) f.vx *= Math.pow(0.0025, dt);

      // Gravity & vertical physics
      if (f.y < FLOOR_Y || f.vy < 0) {
        f.vy += 680 * dt;
        f.y += f.vy * dt;
        if (f.y >= FLOOR_Y) {
          f.y = FLOOR_Y;
          const impactVy = f.vy;
          f.vy = 0;
          if (impactVy > 110) {
            spawnDust(f.x, FLOOR_Y, 6, '#94a3b8');
            f.squash = 0.85;
            if (!f.koLocked && f.clip !== 'ko_ragdoll' && !state.finisherStarted) {
              playClip(f, 'land_recover', 40);
            }
          }
        }
      }

      f.x += f.vx * dt;

      // Wall collision + bounce
      if (f.x < LEFT_WALL + 14) {
        f.x = LEFT_WALL + 14;
        if (f.vx < -140) {
          spawnWallCrack(LEFT_WALL, f.y - 36);
          spawnParticles(LEFT_WALL + 4, f.y - 36, 12, '#cbd5e1', 1);
          state.shake = Math.max(state.shake, 7);
          f.vx = -f.vx * 0.35;
        } else {
          f.vx = Math.max(0, f.vx);
        }
      } else if (f.x > RIGHT_WALL - 14) {
        f.x = RIGHT_WALL - 14;
        if (f.vx > 140) {
          spawnWallCrack(RIGHT_WALL, f.y - 36);
          spawnParticles(RIGHT_WALL - 4, f.y - 36, 12, '#cbd5e1', 1);
          state.shake = Math.max(state.shake, 7);
          f.vx = -f.vx * 0.35;
        } else {
          f.vx = Math.min(0, f.vx);
        }
      }

      // Secondary spring physics for head lag & squash
      const springK = 190;
      const damp = 15;
      f.headVelX += (-springK * f.headLagX - damp * f.headVelX) * dt;
      f.headVelY += (-springK * f.headLagY - damp * f.headVelY) * dt;
      f.headLagX = clamp(f.headLagX + f.headVelX * dt, -7, 7);
      f.headLagY = clamp(f.headLagY + f.headVelY * dt, -5, 5);
      f.squash = lerp(f.squash, 1, clamp(dt * 12, 0, 1));

      // AI cadence
      f.aiCooldown -= dtMs;
      if (f.aiCooldown <= 0 && (clip.loop || normT >= 0.92) && !state.finisherStarted && !f.koLocked) {
        chooseNextAIAction(f, opp);
      }

      // Footstep dust
      if ((f.clip === 'sprint' || f.clip === 'walk_fwd') && Math.abs(Math.sin(normT * Math.PI * 2)) < 0.08 && rng() < 0.45) {
        spawnDust(f.x, FLOOR_Y, 1, 'rgba(148,163,184,0.35)');
      }

      // Smear trail on fast limbs
      if (clip.category === 'attack' && clip.hitWindow && normT >= clip.hitWindow[0] - 0.08 && normT <= clip.hitWindow[1] && f.joints) {
        const limb = f.joints[clip.attackLimb];
        if (limb) {
          spawnSmear(limb.x - f.facing * 12, limb.y + 3, limb.x, limb.y, f.color);
        }
      }
    }

    function runFinisherSequence(dtMs) {
      const winner = winnerSide === 1 ? f1 : f2;
      const loser = winnerSide === 1 ? f2 : f1;
      state.finisherTimeMs += dtMs;
      const ft = state.finisherTimeMs;

      if (!state.finisherStarted) {
        state.finisherStarted = true;
        winner.aiQueue = [];
        loser.aiQueue = [];
        // Reposition subtly if too far for finisher
        if (Math.abs(winner.x - loser.x) > 58) {
          playClip(winner, 'sprint', 50);
          winner.vx = winner.facing * 240;
        }
      }

      if (finisherType === 'uppercut_launch') {
        if (ft < 240) {
          winner.x = lerp(winner.x, loser.x - winner.facing * 32, 0.16);
          playClip(winner, 'uppercut', 45);
        } else if (!state.finisherHitDone && ft >= 240) {
          state.finisherHitDone = true;
          loser.hp = 0;
          loser.vy = -310;
          loser.vx = winner.facing * 115;
          state.slowMoFactor = 0.42;
          state.hitstopMs = 110;
          state.shake = 10;
          playClip(loser, 'ko_ragdoll', 30);
          spawnStarburst(loser.x, loser.y - 54, 1.8, '#f8fafc');
          spawnParticles(loser.x, loser.y - 54, 24, winner.color, 1.4);
          spawnPopup(loser.x, loser.y - 78, 'K.O.!', '#f8fafc');
          if (onHpUpdate) onHpUpdate(f1.hp, f2.hp);
        }
      } else if (finisherType === 'spinning_wall_rocket') {
        if (ft < 260) {
          winner.x = lerp(winner.x, loser.x - winner.facing * 36, 0.16);
          playClip(winner, 'spinning_kick', 45);
        } else if (!state.finisherHitDone && ft >= 260) {
          state.finisherHitDone = true;
          loser.hp = 0;
          loser.vx = winner.facing * 390;
          loser.vy = -95;
          state.slowMoFactor = 0.45;
          state.hitstopMs = 115;
          state.shake = 11;
          playClip(loser, 'ko_ragdoll', 30);
          spawnStarburst(loser.x, loser.y - 48, 1.85, '#f8fafc');
          spawnParticles(loser.x, loser.y - 48, 24, winner.color, 1.5);
          spawnPopup(loser.x, loser.y - 74, 'K.O.!', '#f8fafc');
          if (onHpUpdate) onHpUpdate(f1.hp, f2.hp);
        }
      } else if (finisherType === 'wall_slam_bounce') {
        if (ft < 240) {
          winner.x = lerp(winner.x, loser.x - winner.facing * 30, 0.18);
          playClip(winner, 'knee_strike', 45);
        } else if (!state.finisherHitDone && ft >= 240) {
          state.finisherHitDone = true;
          loser.hp = 0;
          loser.vx = winner.facing * 360;
          loser.vy = -70;
          state.slowMoFactor = 0.45;
          state.hitstopMs = 100;
          state.shake = 10;
          playClip(loser, 'ko_ragdoll', 30);
          spawnStarburst(loser.x, loser.y - 42, 1.7, '#f8fafc');
          spawnParticles(loser.x, loser.y - 42, 22, winner.color, 1.35);
          spawnPopup(loser.x, loser.y - 70, 'WALL SLAM!', '#f8fafc');
          if (onHpUpdate) onHpUpdate(f1.hp, f2.hp);
        }
      } else if (finisherType === 'aerial_meteor') {
        if (ft < 260) {
          winner.x = lerp(winner.x, loser.x - winner.facing * 42, 0.16);
          playClip(winner, 'flying_kick', 45);
        } else if (!state.finisherHitDone && ft >= 260) {
          state.finisherHitDone = true;
          loser.hp = 0;
          loser.vx = winner.facing * 240;
          loser.vy = -170;
          state.slowMoFactor = 0.40;
          state.hitstopMs = 120;
          state.shake = 11;
          playClip(loser, 'ko_ragdoll', 30);
          spawnStarburst(loser.x, loser.y - 45, 1.9, '#f8fafc');
          spawnParticles(loser.x, loser.y - 45, 26, winner.color, 1.45);
          spawnPopup(loser.x, loser.y - 76, 'METEOR K.O.!', '#f8fafc');
          if (onHpUpdate) onHpUpdate(f1.hp, f2.hp);
        }
      } else {
        // brutal_combo
        if (ft < 200) {
          winner.x = lerp(winner.x, loser.x - winner.facing * 32, 0.18);
          playClip(winner, 'hook', 40);
        } else if (ft >= 200 && ft < 420) {
          if (winner.clip !== 'cross') {
            playClip(winner, 'cross', 40);
            spawnStarburst(loser.x, loser.y - 52, 1.2, winner.accent);
            loser.hp = Math.max(4, loser.hp - 6);
            playClip(loser, 'hit_heavy_head', 30);
            state.shake = 6;
          }
        } else if (!state.finisherHitDone && ft >= 420) {
          state.finisherHitDone = true;
          loser.hp = 0;
          loser.vx = winner.facing * 280;
          loser.vy = -150;
          state.slowMoFactor = 0.38;
          state.hitstopMs = 125;
          state.shake = 12;
          playClip(loser, 'ko_ragdoll', 30);
          spawnStarburst(loser.x, loser.y - 50, 2.0, '#f8fafc');
          spawnParticles(loser.x, loser.y - 50, 28, winner.color, 1.5);
          spawnPopup(loser.x, loser.y - 78, 'FINISH!', '#f8fafc');
          if (onHpUpdate) onHpUpdate(f1.hp, f2.hp);
        }
      }

      if (state.finisherHitDone && ft > 1150) {
        state.slowMoFactor = lerp(state.slowMoFactor, 1, 0.08);
        if (loser.y >= FLOOR_Y - 1 && !state.koReached) {
          state.koReached = true;
          spawnDust(loser.x, FLOOR_Y, 10, '#cbd5e1');
        }
      }
    }

    function step(rawDtMs) {
      const clampedRaw = clamp(rawDtMs || 16.6667, 1, 50);
      state.elapsedMs += clampedRaw;

      // Hitstop pauses character animation & physics briefly for visceral weight
      if (state.hitstopMs > 0) {
        state.hitstopMs -= clampedRaw;
        state.shake *= 0.88;
        return;
      }

      const simDtMs = clampedRaw * state.slowMoFactor;
      const simDt = simDtMs / 1000;

      if (state.elapsedMs >= finisherTriggerMs) {
        runFinisherSequence(simDtMs);
      }

      updateFighter(f1, f2, simDtMs);
      updateFighter(f2, f1, simDtMs);

      // Enforce grounded separation so fighters never pass through each other
      const bothGrounded = f1.y >= FLOOR_Y - 4 && f2.y >= FLOOR_Y - 4;
      const allowPass = f1.clip === 'flying_kick' || f2.clip === 'flying_kick' || f1.koLocked || f2.koLocked;
      const sep = Math.abs(f1.x - f2.x);
      if (bothGrounded && !allowPass && sep < MIN_SEP) {
        const push = (MIN_SEP - sep) * 0.5;
        if (f1.x <= f2.x) {
          f1.x -= push;
          f2.x += push;
        } else {
          f1.x += push;
          f2.x -= push;
        }
      }
      if (bothGrounded && !allowPass) {
        const afterSep = Math.abs(f1.x - f2.x);
        if (afterSep < state.metrics.minSeparation) {
          state.metrics.minSeparation = afterSep;
        }
      }

      // Compute IK joints
      computeWorldJoints(f1, f2);
      computeWorldJoints(f2, f1);

      // Check active attack hit windows
      [
        [f1, f2],
        [f2, f1]
      ].forEach(([att, def]) => {
        if (state.finisherStarted || att.hitRegisteredInClip) return;
        const clip = CLIPS[att.clip];
        if (!clip || clip.category !== 'attack' || !clip.hitWindow) return;
        const normT = att.clipTime / clip.duration;
        if (normT >= clip.hitWindow[0] && normT <= clip.hitWindow[1]) {
          const limbPos = att.joints && att.joints[clip.attackLimb];
          const targetPos = getTargetPartPos(def, clip.targetPart);
          if (limbPos && targetPos) {
            const dist = Math.hypot(limbPos.x - targetPos.x, limbPos.y - targetPos.y);
            if (dist <= 22) {
              att.hitRegisteredInClip = true;
              applyHit(att, def, clip, limbPos, targetPos);
            }
          }
        }
      });

      // NaN guard for QA
      const checkJoints = (j) => {
        for (const k in j) {
          if (!Number.isFinite(j[k].x) || !Number.isFinite(j[k].y)) {
            state.metrics.nanDetected = true;
          }
        }
      };
      if (f1.joints) checkJoints(f1.joints);
      if (f2.joints) checkJoints(f2.joints);

      // Update particles, dusts, starbursts, smears, popups
      for (let i = state.particles.length - 1; i >= 0; i--) {
        const p = state.particles[i];
        p.life += simDtMs;
        p.vy += 320 * simDt;
        p.x += p.vx * simDt;
        p.y += p.vy * simDt;
        if (p.life >= p.maxLife) state.particles.splice(i, 1);
      }
      for (let i = state.dusts.length - 1; i >= 0; i--) {
        const d = state.dusts[i];
        d.life += simDtMs;
        d.x += d.vx * simDt;
        d.y += d.vy * simDt;
        d.r += 4 * simDt;
        if (d.life >= d.maxLife) state.dusts.splice(i, 1);
      }
      for (let i = state.starbursts.length - 1; i >= 0; i--) {
        const s = state.starbursts[i];
        s.life += simDtMs;
        if (s.life >= s.maxLife) state.starbursts.splice(i, 1);
      }
      for (let i = state.smears.length - 1; i >= 0; i--) {
        const sm = state.smears[i];
        sm.life += simDtMs;
        if (sm.life >= sm.maxLife) state.smears.splice(i, 1);
      }
      for (let i = state.popups.length - 1; i >= 0; i--) {
        const pop = state.popups[i];
        pop.life += simDtMs;
        pop.y -= 26 * simDt;
        if (pop.life >= pop.maxLife) state.popups.splice(i, 1);
      }

      // Dynamic cinematic camera
      const midX = clamp((f1.x + f2.x) * 0.5, 160, 520);
      const span = Math.abs(f1.x - f2.x);
      let targetZoom = clamp(1.24 - span * 0.0009, 1.0, 1.22);
      if (state.finisherStarted) {
        targetZoom = 1.28;
      }
      state.camX = lerp(state.camX, midX, clamp(simDt * 6.5, 0, 1));
      state.camZoom = lerp(state.camZoom, targetZoom, clamp(simDt * 4.5, 0, 1));
      state.shake *= Math.pow(0.015, simDt);
    }

    function drawStickman(f) {
      if (!ctx || !f.joints) return;
      const j = f.joints;

      // Ground contact shadow
      const heightAboveFloor = Math.max(0, FLOOR_Y - f.y);
      const shadowScale = clamp(1 - heightAboveFloor / 140, 0.35, 1);
      ctx.save();
      ctx.fillStyle = 'rgba(2, 6, 23, 0.65)';
      ctx.beginPath();
      ctx.ellipse(j.pelvis.x, FLOOR_Y + 2, 17 * shadowScale, 4 * shadowScale, 0, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();

      const drawLimb = (ax, ay, bx, by, cx, cy, width, color) => {
        ctx.strokeStyle = color;
        ctx.lineWidth = width;
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';
        ctx.beginPath();
        ctx.moveTo(ax, ay);
        ctx.lineTo(bx, by);
        ctx.lineTo(cx, cy);
        ctx.stroke();
      };

      // Back limbs (slightly darker for 2.5D depth)
      ctx.save();
      ctx.globalAlpha = 0.72;
      drawLimb(j.pelvis.x, j.pelvis.y, j.kneeB.x, j.kneeB.y, j.footB.x, j.footB.y, 4.4, f.color);
      drawLimb(j.shB.x, j.shB.y, j.elbowB.x, j.elbowB.y, j.handB.x, j.handB.y, 3.8, f.color);
      ctx.restore();

      // Torso
      ctx.strokeStyle = f.color;
      ctx.lineWidth = 5.4;
      ctx.lineCap = 'round';
      ctx.beginPath();
      ctx.moveTo(j.pelvis.x, j.pelvis.y);
      ctx.lineTo(j.shoulder.x, j.shoulder.y);
      ctx.stroke();

      // Front limbs
      drawLimb(j.pelvis.x, j.pelvis.y, j.kneeF.x, j.kneeF.y, j.footF.x, j.footF.y, 4.6, f.color);
      drawLimb(j.shF.x, j.shF.y, j.elbowF.x, j.elbowF.y, j.handF.x, j.handF.y, 4.0, f.color);

      // Head with crisp rim highlight
      ctx.fillStyle = f.color;
      ctx.beginPath();
      ctx.arc(j.head.x, j.head.y, HEAD_R, 0, Math.PI * 2);
      ctx.fill();

      ctx.strokeStyle = f.accent;
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.arc(j.head.x, j.head.y, HEAD_R - 0.5, -Math.PI * 0.7, Math.PI * 0.25);
      ctx.stroke();
    }

    function render() {
      if (!ctx) return;
      ctx.clearRect(0, 0, ARENA_W, ARENA_H);

      // Background room
      const bgGrad = ctx.createLinearGradient(0, 0, 0, ARENA_H);
      bgGrad.addColorStop(0, '#090d14');
      bgGrad.addColorStop(0.76, '#0f1623');
      bgGrad.addColorStop(1, '#080c12');
      ctx.fillStyle = bgGrad;
      ctx.fillRect(0, 0, ARENA_W, ARENA_H);

      const shakeX = (Math.random() - 0.5) * state.shake * 2;
      const shakeY = (Math.random() - 0.5) * state.shake * 2;

      ctx.save();
      ctx.translate(ARENA_W * 0.5 + shakeX, ARENA_H * 0.56 + shakeY);
      ctx.scale(state.camZoom, state.camZoom);
      ctx.translate(-state.camX, -ARENA_H * 0.56);

      // 3D Perspective floor & wall panels
      ctx.strokeStyle = 'rgba(148, 163, 184, 0.11)';
      ctx.lineWidth = 1;
      // Back wall horizontal molding
      ctx.beginPath();
      ctx.moveTo(LEFT_WALL, FLOOR_Y);
      ctx.lineTo(RIGHT_WALL, FLOOR_Y);
      ctx.moveTo(LEFT_WALL, 24);
      ctx.lineTo(LEFT_WALL, FLOOR_Y);
      ctx.moveTo(RIGHT_WALL, 24);
      ctx.lineTo(RIGHT_WALL, FLOOR_Y);
      ctx.stroke();

      // Floor perspective grid lines
      for (let gx = LEFT_WALL; gx <= RIGHT_WALL; gx += 42) {
        const bottomX = 340 + (gx - 340) * 1.24;
        ctx.beginPath();
        ctx.moveTo(gx, FLOOR_Y);
        ctx.lineTo(bottomX, ARENA_H + 10);
        ctx.stroke();
      }

      // Wall cracks
      for (const wc of state.wallCracks) {
        ctx.strokeStyle = `rgba(226, 232, 240, ${wc.alpha})`;
        ctx.lineWidth = 1.6;
        for (const ln of wc.lines) {
          ctx.beginPath();
          ctx.moveTo(wc.x, wc.y);
          ctx.lineTo(ln.x2, ln.y2);
          ctx.stroke();
        }
      }

      // Dust puffs
      for (const d of state.dusts) {
        const alpha = 1 - d.life / d.maxLife;
        ctx.fillStyle = `rgba(148, 163, 184, ${(alpha * 0.45).toFixed(3)})`;
        ctx.beginPath();
        ctx.arc(d.x, d.y, d.r, 0, Math.PI * 2);
        ctx.fill();
      }

      // Smear arcs
      for (const sm of state.smears) {
        const alpha = (1 - sm.life / sm.maxLife) * 0.65;
        ctx.save();
        ctx.globalAlpha = alpha;
        ctx.strokeStyle = sm.color;
        ctx.lineWidth = 4.5;
        ctx.lineCap = 'round';
        ctx.beginPath();
        ctx.moveTo(sm.x1, sm.y1);
        ctx.lineTo(sm.x2, sm.y2);
        ctx.stroke();
        ctx.restore();
      }

      // Fighters
      drawStickman(f1);
      drawStickman(f2);

      // Starbursts
      for (const sb of state.starbursts) {
        const t = sb.life / sb.maxLife;
        const alpha = 1 - t;
        const rad = (10 + t * 22) * sb.scale;
        ctx.save();
        ctx.translate(sb.x, sb.y);
        ctx.rotate(sb.rot);
        ctx.globalAlpha = alpha;
        ctx.strokeStyle = sb.color;
        ctx.lineWidth = 2;
        for (let i = 0; i < 6; i++) {
          const a = (i / 6) * Math.PI * 2;
          ctx.beginPath();
          ctx.moveTo(Math.cos(a) * rad * 0.25, Math.sin(a) * rad * 0.25);
          ctx.lineTo(Math.cos(a) * rad, Math.sin(a) * rad);
          ctx.stroke();
        }
        ctx.restore();
      }

      // Particles
      for (const p of state.particles) {
        const alpha = 1 - p.life / p.maxLife;
        ctx.fillStyle = p.color;
        ctx.globalAlpha = alpha;
        ctx.beginPath();
        ctx.arc(p.x, p.y, p.r, 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.globalAlpha = 1;

      // Damage / Action Popups
      for (const pop of state.popups) {
        const alpha = 1 - pop.life / pop.maxLife;
        ctx.save();
        ctx.globalAlpha = alpha;
        ctx.font = '800 11px Inter, system-ui, sans-serif';
        ctx.textAlign = 'center';
        ctx.fillStyle = pop.color;
        ctx.fillText(pop.text, pop.x, pop.y);
        ctx.restore();
      }

      // Winner Banner (screen space, unaffected by camera pan)
      if (state.winnerName) {
        ctx.fillStyle = 'rgba(9, 13, 22, 0.92)';
        ctx.fillRect(190, 18, 300, 44);
        ctx.strokeStyle = 'rgba(186, 230, 253, 0.55)';
        ctx.lineWidth = 1;
        ctx.strokeRect(190, 18, 300, 44);
        ctx.fillStyle = '#bae6fd';
        ctx.font = '700 11px "Chakra Petch", Inter, sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText('WINNER', 340, 34);
        ctx.fillStyle = '#ffffff';
        ctx.font = '700 18px "Chakra Petch", Inter, sans-serif';
        ctx.fillText(state.winnerName, 340, 54);
      }
    }

    function loop(ts) {
      if (state.stopped) return;
      if (!state.lastFrameTs) state.lastFrameTs = ts;
      const dt = ts - state.lastFrameTs;
      state.lastFrameTs = ts;
      step(dt);
      render();
      state.rafId = requestAnimationFrame(loop);
    }

    return {
      step,
      render,
      setWinner(name) {
        state.winnerName = name || 'WINNER';
      },
      start() {
        if (state.rafId) return;
        state.stopped = false;
        state.lastFrameTs = 0;
        if (typeof requestAnimationFrame === 'function') {
          state.rafId = requestAnimationFrame(loop);
        }
      },
      stop() {
        state.stopped = true;
        if (state.rafId && typeof cancelAnimationFrame === 'function') {
          cancelAnimationFrame(state.rafId);
          state.rafId = null;
        }
      },
      getMetrics() {
        return {
          elapsedMs: state.elapsedMs,
          durationMs: state.durationMs,
          winnerSide: state.winnerSide,
          f1Hp: f1.hp,
          f2Hp: f2.hp,
          f1X: f1.x,
          f2X: f2.x,
          koReached: state.koReached,
          finisherStarted: state.finisherStarted,
          finisherHitDone: state.finisherHitDone,
          nanDetected: state.metrics.nanDetected,
          minSeparation: state.metrics.minSeparation,
          landedHits: state.metrics.landedHits,
          maxContactDistOnLanded: state.metrics.maxContactDistOnLanded,
          distinctMovesCount: state.metrics.movesUsed.size,
          movesUsed: Array.from(state.metrics.movesUsed),
          finisherUsed: state.metrics.finisherUsed
        };
      }
    };
  }

  return {
    createFight,
    solveIK2Bone,
    CLIPS,
    COMBO_CHAINS,
    FINISHER_TYPES
  };
}));
