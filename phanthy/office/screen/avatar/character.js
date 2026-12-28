// Placeholder character: a small white robot barista, drawn in code so that it needs no model file.
// Interface: see main.js.
import * as THREE from './vendor/three.min.js';
import { RoomEnvironment } from './vendor/three.min.js';
import { LOGO } from './logo.js';
const A = 1.52,
  B = 1.16,
  C = 1.22,
  N = 2.45;
const INK = '#1c0e08',
  GLOW = '#2e150b',
  HALO = '#ff9d5c',
  CORAL = '#ff7d5e',
  TEAL = 0x07a596;
const V3 = (x, y, z) => new THREE.Vector3(x, y, z);
const surf = (x, y) => {
  const r = 1 - Math.abs(x / A) ** N - Math.abs(y / B) ** N;
  return r > 0 ? C * r ** (1 / N) : 0;
};
const norm = (x, y, z) =>
  V3(
    (Math.sign(x) * Math.abs(x / A) ** (N - 1)) / A,
    (Math.sign(y) * Math.abs(y / B) ** (N - 1)) / B,
    (Math.sign(z) * Math.abs(z / C) ** (N - 1)) / C,
  ).normalize();
function headGeo() {
  const g = new THREE.SphereGeometry(1, 144, 108),
    p = g.attributes.position,
    n = g.attributes.normal;
  for (let i = 0; i < p.count; i++) {
    let x = p.getX(i),
      y = p.getY(i),
      z = p.getZ(i);
    const r = (Math.abs(x / A) ** N + Math.abs(y / B) ** N + Math.abs(z / C) ** N) ** (-1 / N);
    x *= r;
    y *= r;
    z *= r;
    const m = norm(x, y, z);
    p.setXYZ(i, x, y, z);
    n.setXYZ(i, m.x, m.y, m.z);
  }
  return g;
}
// 屏幕：贴着头面的一块鼓起的玻璃
const SW = 1.21,
  SH = 0.83,
  SY = -0.05,
  M = 3.1,
  sp = (c, e) => Math.sign(c) * Math.abs(c) ** (2 / e);
const edge = (t, k = 1) => [SW * k * sp(Math.cos(t), M), SH * k * sp(Math.sin(t), M)];
const onHead = (x, y, o) => {
  const z = surf(x, y + SY),
    m = norm(x, y + SY, z);
  return V3(x + m.x * o, y + SY + m.y * o, z + m.z * o);
};
function screenGeo() {
  const R = 56,
    T = 180,
    pos = [0, 0, 0],
    uv = [0.5, 0.5],
    idx = [];
  const c = onHead(0, 0, 0.004);
  pos[0] = c.x;
  pos[1] = c.y;
  pos[2] = c.z;
  for (let i = 1; i <= R; i++) {
    const r = 1 - (1 - i / R) ** 1.4;
    for (let j = 0; j < T; j++) {
      const [x, y] = edge((j / T) * 2 * Math.PI, r),
        q = onHead(x, y, 0.004);
      pos.push(q.x, q.y, q.z);
      uv.push(x / (2 * SW) + 0.5, y / (2 * SH) + 0.5);
    }
  }
  const at = (i, j) => 1 + (i - 1) * T + (j % T);
  for (let j = 0; j < T; j++) idx.push(0, at(1, j), at(1, j + 1));
  for (let i = 1; i < R; i++)
    for (let j = 0; j < T; j++)
      idx.push(at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j), at(i + 1, j + 1), at(i, j + 1));
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  g.setIndex(idx);
  g.computeVertexNormals();
  return g;
}
const S = 430;
export function createCharacter(canvas) {
  const R = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true, preserveDrawingBuffer: true });
  R.setPixelRatio(Math.min(2, devicePixelRatio || 1));
  R.toneMapping = THREE.NeutralToneMapping;
  R.toneMappingExposure = 1;
  R.shadowMap.enabled = true;
  R.shadowMap.type = THREE.VSMShadowMap;
  const scene = new THREE.Scene(),
    cam = new THREE.PerspectiveCamera(26, 16 / 9, 0.1, 60);
  cam.position.set(0, 0.35, 13);
  cam.lookAt(0, 0, 0);
  let steelEnv;
  // 摄影棚：暖色穹顶 + 三块柔光箱，玻璃和奶缸的高光都来自这里
  {
    const e = new THREE.Scene(),
      g = new THREE.SphereGeometry(20, 48, 32),
      col = [],
      p = g.attributes.position,
      a = new THREE.Color(1.05, 1.04, 1.02),
      b = new THREE.Color(0.86, 0.77, 0.7),
      d = new THREE.Color(0.5, 0.33, 0.25);
    for (let i = 0; i < p.count; i++) {
      const y = p.getY(i) / 20,
        c = y > 0 ? b.clone().lerp(a, Math.min(1, y * 1.5)) : b.clone().lerp(d, Math.min(1, -y * 1.6));
      col.push(c.r, c.g, c.b);
    }
    g.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
    e.add(new THREE.Mesh(g, new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.BackSide })));
    const box = (x, y, z, w, h, k, c = 0xffffff) => {
      const m = new THREE.Mesh(
        new THREE.PlaneGeometry(w, h),
        new THREE.MeshBasicMaterial({ color: new THREE.Color(c).multiplyScalar(k), side: THREE.DoubleSide }),
      );
      m.position.set(x, y, z);
      m.lookAt(0, 0, 0);
      e.add(m);
    };
    box(-7, 9, 8, 8, 4, 7, 0xfff4e6);
    box(11, 3, 3, 2.4, 10, 5, 0xffe2c8);
    box(-11, 1, -2, 3, 9, 3.5);
    const pm = new THREE.PMREMGenerator(R);
    scene.environment = pm.fromScene(e, 0.012).texture;
    scene.environmentIntensity = 0.8;
    steelEnv = pm.fromScene(new RoomEnvironment(), 0.01).texture;
  }
  const key = new THREE.DirectionalLight(0xfff6ec, 2.25);
  key.position.set(-4.5, 7.5, 8);
  key.castShadow = true;
  key.shadow.mapSize.set(2048, 2048);
  Object.assign(key.shadow.camera, { left: -6, right: 8, top: 6, bottom: -6, near: 1, far: 30 });
  key.shadow.radius = 8;
  key.shadow.blurSamples = 20;
  key.shadow.bias = -0.0006;
  key.shadow.normalBias = 0.03;
  scene.add(key, key.target);
  const rim = new THREE.DirectionalLight(0xffd0a8, 2.6);
  rim.position.set(5, 4, -5);
  scene.add(rim);
  const rim2 = new THREE.DirectionalLight(0xffffff, 1.2);
  rim2.position.set(-6, 2, -4);
  scene.add(rim2);
  const wall = new THREE.Mesh(
    new THREE.PlaneGeometry(40, 24),
    new THREE.ShadowMaterial({ opacity: 0.24, color: 0x4a1a08 }),
  );
  wall.position.z = -2.4;
  wall.receiveShadow = true;
  scene.add(wall);
  const phys = (o) => new THREE.MeshPhysicalMaterial(o);
  const white = phys({ color: 0xffffff, roughness: 0.34, clearcoat: 0.8, clearcoatRoughness: 0.14 }),
    teal = phys({ color: TEAL, roughness: 0.3, clearcoat: 0.9, clearcoatRoughness: 0.1 }),
    grey = phys({ color: 0x8c857e, roughness: 0.42, metalness: 0.35 }),
    rubber = phys({ color: 0x2a1a14, roughness: 0.7 }),
    chrome = new THREE.MeshStandardMaterial({
      color: 0xf1eeea,
      metalness: 1,
      roughness: 0.13,
      envMap: steelEnv,
      envMapIntensity: 1.9,
      side: THREE.DoubleSide,
    });
  const mk = (g, m, p, x = 0, y = 0, z = 0) => {
    const o = new THREE.Mesh(g, m);
    o.castShadow = o.receiveShadow = true;
    o.position.set(x, y, z);
    if (p) p.add(o);
    return o;
  };
  const root = new THREE.Group();
  root.position.set(2.3, 0, 0);
  root.scale.setScalar(1.08);
  scene.add(root);
  // ── 头 ──
  const neck = new THREE.Group();
  neck.position.set(0, -0.52, 0);
  root.add(neck);
  const head = new THREE.Group();
  head.position.y = 1.22;
  neck.add(head);
  mk(headGeo(), white, head);
  const cv = document.createElement('canvas');
  cv.width = Math.round(2 * SW * S);
  cv.height = Math.round(2 * SH * S);
  const x2 = cv.getContext('2d'),
    tex = new THREE.CanvasTexture(cv);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  const glass = mk(
    screenGeo(),
    phys({ map: tex, transparent: true, roughness: 0.34, clearcoat: 0.8, clearcoatRoughness: 0.14 }),
    head,
  );
  glass.castShadow = false;
  glass.receiveShadow = false;
  // ── 耳机：扁头梁 + 圆耳罩 + 状态灯圈 ──
  {
    const pts = [];
    for (let i = 0; i <= 80; i++) {
      const t = Math.PI * (1 - i / 80);
      pts.push(V3(sp(Math.cos(t), 2.3) * (A + 0.13), -0.1 + sp(Math.sin(t), 2.3) * (B + 0.26), 0));
    }
    const g = new THREE.TubeGeometry(new THREE.CatmullRomCurve3(pts), 160, 0.07, 20);
    g.scale(1, 1, 2.7);
    g.computeVertexNormals();
    mk(g, teal, head);
  }
  const rings = [];
  const lathe = (p, seg = 72) =>
    new THREE.LatheGeometry(new THREE.SplineCurve(p.map((v) => new THREE.Vector2(...v))).getPoints(90), seg);
  for (const s of [-1, 1]) {
    const g = new THREE.Group();
    g.position.set(s * (A - 0.03), -0.12, 0);
    g.rotation.z = (-s * Math.PI) / 2;
    head.add(g);
    mk(new THREE.CylinderGeometry(0.47, 0.44, 0.13, 72), rubber, g, 0, 0.05, 0);
    mk(
      lathe([
        [0.0, 0.36],
        [0.3, 0.355],
        [0.46, 0.32],
        [0.56, 0.22],
        [0.57, 0.12],
        [0.53, 0.06],
      ]),
      teal,
      g,
    );
    const m = new THREE.MeshStandardMaterial({
        color: 0xfff6ea,
        emissive: 0xfff0dc,
        emissiveIntensity: 0.25,
        roughness: 0.35,
      }),
      r = mk(new THREE.TorusGeometry(0.3, 0.032, 16, 72), m, g, 0, 0.352, 0);
    r.rotation.x = Math.PI / 2;
    rings.push(m);
  }
  {
    const c = new THREE.CatmullRomCurve3([
      V3(A + 0.12, -0.5, 0.12),
      V3(A + 0.06, -0.74, 0.5),
      V3(A - 0.16, -0.9, 0.86),
      V3(A - 0.36, -0.92, 1.02),
    ]);
    mk(new THREE.TubeGeometry(c, 60, 0.03, 12), rubber, head);
    const t = mk(new THREE.CapsuleGeometry(0.075, 0.13, 10, 24), teal, head, A - 0.43, -0.915, 1.06);
    t.rotation.z = Math.PI / 2 - 0.05;
    t.rotation.y = 0.6;
  }
  // ── 身体 ──
  const P = [
      [0.36, -0.5],
      [0.6, -0.62],
      [0.86, -0.9],
      [1.02, -1.3],
      [1.1, -1.8],
      [1.12, -2.4],
      [1.08, -3.2],
    ].map((p) => new THREE.Vector2(...p)),
    prof = new THREE.SplineCurve(P).getPoints(90),
    ZS = 0.84;
  const body = new THREE.Group();
  root.add(body);
  const bm = mk(new THREE.LatheGeometry([...prof].reverse(), 96), white, body);
  bm.scale.z = ZS;
  mk(new THREE.CylinderGeometry(0.34, 0.38, 0.22, 48), grey, body, 0, -0.47, 0);
  // 围裙：贴身曲面 + 画出来的布料、走线、标志
  {
    const c = document.createElement('canvas');
    c.width = 1400;
    c.height = 1000;
    const g = c.getContext('2d');
    const shape = (i) => {
      g.beginPath();
      g.moveTo(430 + i, 70 + i);
      g.quadraticCurveTo(700, 110 + i, 970 - i, 70 + i);
      g.quadraticCurveTo(985 - i, 250, 1130 - i * 0.6, 390 + i);
      g.quadraticCurveTo(1290 - i, 450 + i, 1400, 470 + i);
      g.lineTo(1400, 1000);
      g.lineTo(0, 1000);
      g.lineTo(0, 470 + i);
      g.quadraticCurveTo(110 + i, 450 + i, 270 + i * 0.6, 390 + i);
      g.quadraticCurveTo(415 + i, 250, 430 + i, 70 + i);
      g.closePath();
    };
    shape(0);
    g.fillStyle = '#4b2413';
    g.fill();
    g.save();
    g.clip();
    g.globalAlpha = 0.07;
    g.strokeStyle = '#fff';
    g.lineWidth = 2;
    for (let i = -1000; i < 1400; i += 9) {
      g.beginPath();
      g.moveTo(i, 0);
      g.lineTo(i + 1000, 1000);
      g.stroke();
    }
    g.restore();
    shape(20);
    g.setLineDash([20, 13]);
    g.lineCap = 'round';
    g.lineWidth = 5;
    g.strokeStyle = '#e9a676';
    g.stroke();
    g.setLineDash([]);
    g.save();
    g.translate(700, 330);
    g.scale(9.4, 9.4);
    g.translate(-18.1, -20.5);
    g.fillStyle = '#fff3e4';
    g.fill(new Path2D(LOGO), 'evenodd');
    g.restore();
    const t = new THREE.CanvasTexture(c);
    t.colorSpace = THREE.SRGBColorSpace;
    t.anisotropy = 8;
    const pp = prof
        .filter((p) => p.y < -0.78 && p.y > -2.6)
        .map((p) => new THREE.Vector2(p.x + 0.028, p.y))
        .reverse(),
      w = 2.3,
      ge = new THREE.LatheGeometry(pp, 96, -w / 2, w);
    const uv = ge.attributes.uv,
      po = ge.attributes.position,
      y0 = pp[0].y,
      y1 = pp.at(-1).y;
    for (let i = 0; i < uv.count; i++) uv.setY(i, (po.getY(i) - y0) / (y1 - y0));
    const ap = mk(ge, phys({ map: t, transparent: true, alphaTest: 0.02, roughness: 0.86 }), body);
    ap.scale.z = ZS;
    ap.castShadow = false;
    for (const s of [-1, 1]) {
      const cc = new THREE.CatmullRomCurve3([
        V3(s * 0.33, -0.82, 0.68),
        V3(s * 0.36, -0.66, 0.5),
        V3(s * 0.34, -0.52, 0.22),
      ]);
      mk(new THREE.TubeGeometry(cc, 24, 0.045, 12), phys({ color: 0x4b2413, roughness: 0.86 }), body);
    }
  }
  // 领结
  {
    const b = new THREE.Group();
    b.position.set(0, -0.6, 0.56);
    b.rotation.x = -0.25;
    body.add(b);
    for (const s of [-1, 1]) {
      const l = mk(new THREE.SphereGeometry(0.17, 36, 28), teal, b, s * 0.19, 0, 0);
      l.scale.set(1.15, 0.8, 0.5);
      l.rotation.z = s * 0.12;
    }
    const k = mk(new THREE.SphereGeometry(0.085, 28, 22), teal, b, 0, 0, 0.05);
    k.scale.set(0.9, 1.05, 0.8);
  }
  // ── 手臂 ──
  const limb = (p, a, b, r0, r1) => {
    const d = b.clone().sub(a),
      g = new THREE.Group();
    g.position.copy(a);
    g.quaternion.setFromUnitVectors(V3(0, 1, 0), d.clone().normalize());
    p.add(g);
    const L = d.length();
    mk(new THREE.CylinderGeometry(r1, r0, L, 48, 1, true), white, g, 0, L / 2, 0);
    return [g, L];
  };
  const band = (g, y, r, h = 0.07) => mk(new THREE.CylinderGeometry(r, r, h, 48), grey, g, 0, y, 0);
  const hand = (p, y) => {
    const h = new THREE.Group();
    h.position.y = y;
    p.add(h);
    const m = mk(new THREE.SphereGeometry(0.25, 40, 30), white, h, 0, 0.12, 0);
    m.scale.set(1, 0.95, 0.72);
    for (let i = 0; i < 3; i++) {
      const f = mk(
        new THREE.CapsuleGeometry(0.082, 0.17, 10, 20),
        white,
        h,
        (i - 1) * 0.155,
        0.36 - Math.abs(i - 1) * 0.035,
        0,
      );
      f.rotation.z = -(i - 1) * 0.2;
    }
    return h;
  };
  const sL = V3(-0.9, -1.0, 0.08),
    eL = V3(-1.4, -1.42, 0.36);
  mk(new THREE.SphereGeometry(0.25, 40, 32), white, root).position.copy(sL);
  {
    const [g, L] = limb(root, sL, eL, 0.215, 0.2);
    band(g, L * 0.5, 0.222);
  }
  mk(new THREE.SphereGeometry(0.225, 40, 32), white, root).position.copy(eL);
  const aL = new THREE.Group();
  aL.position.copy(eL);
  root.add(aL);
  limb(aL, V3(0, 0, 0), V3(0, 0.62, 0), 0.2, 0.165);
  band(aL, 0.2, 0.203);
  band(aL, 0.6, 0.172, 0.06);
  const hL = hand(aL, 0.66);
  {
    const t = mk(new THREE.CapsuleGeometry(0.08, 0.13, 10, 20), white, hL, 0.25, 0.14, 0.05);
    t.rotation.z = -0.85;
  }
  const sR = V3(0.9, -1.0, 0.08),
    eR = V3(1.42, -1.5, 0.42),
    gR = V3(-0.02, 0.36, 0.62);
  mk(new THREE.SphereGeometry(0.25, 40, 32), white, root).position.copy(sR);
  {
    const [g, L] = limb(root, sR, eR, 0.215, 0.2);
    band(g, L * 0.5, 0.222);
  }
  mk(new THREE.SphereGeometry(0.225, 40, 32), white, root).position.copy(eR);
  const aR = new THREE.Group();
  aR.position.copy(eR);
  root.add(aR);
  {
    const [g, L] = limb(aR, V3(0, 0, 0), gR, 0.2, 0.17);
    band(g, L * 0.45, 0.196);
    band(g, L * 0.98, 0.176, 0.06);
  }
  // 奶缸 + 握把的手
  const jug = new THREE.Group();
  jug.position.set(-0.6, 0.0, 0.86);
  aR.add(jug);
  const lip = (x, y, z) => {
    const q = Math.max(0, Math.min(1, (y - 0.56) / 0.34)),
      c = Math.max(0, -x / Math.hypot(x, z || 1e-6)) ** 10 * q * q;
    return [x - 0.17 * c, y + 0.05 * c, z * (1 - 0.45 * c)];
  };
  {
    const g = lathe(
        [
          [0, 0],
          [0.34, 0],
          [0.39, 0.04],
          [0.42, 0.2],
          [0.39, 0.45],
          [0.31, 0.66],
          [0.3, 0.78],
          [0.34, 0.9],
        ],
        180,
      ),
      p = g.attributes.position;
    for (let i = 0; i < p.count; i++) p.setXYZ(i, ...lip(p.getX(i), p.getY(i), p.getZ(i)));
    g.computeVertexNormals();
    mk(g, chrome, jug);
    const e = [];
    for (let i = 0; i < 120; i++) {
      const a = (i / 120) * 2 * Math.PI;
      e.push(V3(...lip(0.34 * Math.cos(a), 0.9, 0.34 * Math.sin(a))));
    }
    mk(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(e, true), 240, 0.016, 10, true), chrome, jug);
  }
  mk(
    new THREE.CylinderGeometry(0.33, 0.33, 0.01, 60),
    phys({ color: 0xfffaf1, roughness: 0.25 }),
    jug,
    0,
    0.83,
    0,
  );
  mk(
    new THREE.TubeGeometry(
      new THREE.CatmullRomCurve3([V3(0.31, 0.74, 0), V3(0.56, 0.76, 0), V3(0.62, 0.5, 0), V3(0.42, 0.2, 0)]),
      48,
      0.04,
      14,
    ),
    chrome,
    jug,
  );
  {
    const h = mk(new THREE.SphereGeometry(0.23, 40, 30), white, jug, 0.66, 0.42, -0.05);
    h.scale.set(0.82, 1.05, 0.95);
    for (let i = 0; i < 3; i++) {
      const f = mk(new THREE.CapsuleGeometry(0.078, 0.16, 10, 20), white, jug, 0.56, 0.26 + i * 0.15, 0.15);
      f.rotation.z = Math.PI / 2;
      f.rotation.y = -0.35;
    }
    const t = mk(new THREE.CapsuleGeometry(0.075, 0.13, 10, 20), white, jug, 0.55, 0.72, 0.06);
    t.rotation.z = 0.95;
  }
  // ── 脸（屏幕上发光的五官）──
  const PX = (x, y) => [(x + SW) * S, (SH - y) * S],
    EX = 0.5,
    EY = 0.16;
  const glow = (b = 0.09) => {
    x2.strokeStyle = x2.fillStyle = GLOW;
    x2.lineCap = x2.lineJoin = 'round';
  };
  function eye(cx, kind, o, look) {
    const [x, y] = PX(cx + look[0], EY + look[1]);
    x2.save();
    x2.translate(x, y);
    glow();
    const W = 0.24 * S,
      H = 0.49 * S,
      s = cx > 0 ? 1 : -1;
    if (kind === 'wink') {
      x2.lineWidth = 0.12 * S;
      x2.beginPath();
      x2.moveTo(s * 0.12 * S, -0.15 * S);
      x2.lineTo(-s * 0.09 * S, 0);
      x2.lineTo(s * 0.12 * S, 0.15 * S);
      x2.stroke();
    } else if (kind === 'happy') {
      x2.lineWidth = 0.115 * S;
      x2.beginPath();
      x2.arc(0, 0.1 * S, 0.185 * S, Math.PI * 1.1, Math.PI * 1.9);
      x2.stroke();
    } else {
      const h = Math.max(0.075 * S, H * o),
        w = W * (1 + 0.18 * (1 - o));
      x2.beginPath();
      x2.roundRect(-w / 2, -h / 2, w, h, Math.min(w, h) / 2);
      x2.fill();
      if (o > 0.6) {
        x2.fillStyle = '#fff';
        x2.beginPath();
        x2.arc(-w * 0.14, -h * 0.26, 0.034 * S, 0, 7);
        x2.fill();
      }
    }
    x2.restore();
  }
  // 嘴：上下两条唇线，闭合时重合成一条微笑线，张开时连续变形，不跳
  function mouth(m, smile) {
    const [x, y] = PX(0, -0.31);
    x2.save();
    x2.translate(x, y);
    glow(0.07);
    const o = m.open,
      wd = m.wide,
      rd = Math.max(0, -wd) * Math.min(1, o * 4),
      sp_ = Math.max(0, wd);
    const w = (0.2 + 0.05 * smile * (1 - o) + 0.07 * sp_ * Math.min(1, o * 3) - 0.085 * rd) * S,
      cy = -(0.035 + 0.03 * smile) * (1 - o * 0.6) * S,
      sag = (0.075 + 0.07 * smile) * S,
      up = sag * (1 - Math.min(1, o * 2.2)) - (0.05 + 0.11 * rd) * Math.min(1, o * 2.2) * S,
      lo = sag + o * (0.29 + 0.06 * rd) * S,
      q = Math.min(1, o * 2.6),
      k = 0.62 + 0.36 * Math.max(rd, q * 0.55),
      k2 = 0.7 + 0.32 * q;
    const path = () => {
      x2.beginPath();
      x2.moveTo(-w, cy);
      x2.bezierCurveTo(-w * k, cy + up * 1.33, w * k, cy + up * 1.33, w, cy);
      x2.bezierCurveTo(w * k2, cy + lo * 1.33, -w * k2, cy + lo * 1.33, -w, cy);
      x2.closePath();
    };
    x2.lineWidth = 0.052 * S;
    path();
    x2.stroke();
    if (o > 0.03) {
      x2.shadowBlur = 0;
      x2.save();
      path();
      x2.clip();
      x2.fillStyle = `rgba(120,28,18,${Math.min(1, o * 7)})`;
      x2.fillRect(-S, -S, 2 * S, 2 * S);
      x2.fillStyle = CORAL;
      x2.globalAlpha = Math.min(1, o * 4);
      x2.beginPath();
      x2.ellipse(0, cy + lo * 1.06, w * 0.7, Math.max(1, (lo - up) * 0.42), 0, 0, 7);
      x2.fill();
      x2.restore();
      path();
      x2.stroke();
    }
    x2.restore();
  }
  function drawFace(f) {
    x2.clearRect(0, 0, cv.width, cv.height);
    for (const s of [-1, 1]) {
      const [x, y] = PX(s * 0.83 + f.look[0] * 0.6, -0.17 + f.look[1] * 0.6);
      const g = x2.createRadialGradient(0, 0, 0, 0, 0, 0.19 * S);
      g.addColorStop(0, 'rgba(255,120,92,.62)');
      g.addColorStop(0.5, 'rgba(255,120,92,.34)');
      g.addColorStop(1, 'rgba(255,120,92,0)');
      x2.save();
      x2.translate(x, y);
      x2.scale(1, 0.62);
      x2.fillStyle = g;
      x2.beginPath();
      x2.arc(0, 0, 0.19 * S, 0, 7);
      x2.fill();
      x2.restore();
    }
    eye(-EX, f.eyes === 'happy' ? 'happy' : 'bar', f.blink, f.look);
    eye(EX, f.eyes === 'happy' ? 'happy' : f.eyes === 'wink' ? 'wink' : 'bar', f.blink, f.look);
    x2.save();
    x2.translate(f.look[0] * 0.6 * S, -f.look[1] * 0.6 * S);
    mouth(f.mouth, f.smile);
    x2.restore();
    tex.needsUpdate = true;
  }
  // ── 动作 ──
  let vw = 0,
    vh = 0,
    blinkAt = 1.6;
  const st = { rx: 0, ry: 0, rz: 0, lz: 0.55, lx: 0, look: [0, 0], smile: 0.8, ar: 0 },
    ez = (a, b, k) => a + (b - a) * k;
  function update(t, dt, state, m, opt = {}) {
    if (canvas.clientWidth !== vw || canvas.clientHeight !== vh) resize();
    const k = 1 - Math.exp(-dt * 7),
      talk = m.open;
    const T =
      {
        idle: {
          ry: -0.2 + 0.1 * Math.sin(t * 0.5),
          rz: 0.03 * Math.sin(t * 0.9),
          rx: 0.03,
          look: [-0.03, 0],
          smile: 1,
        },
        listening: { ry: -0.32, rz: 0.13, rx: 0.06, look: [-0.06, 0.02], smile: 0.5 },
        thinking: { ry: 0.08, rz: -0.09, rx: -0.12, look: [0.12, 0.14], smile: 0.15 },
        speaking: {
          ry: -0.22 + 0.09 * Math.sin(t * 1.3),
          rz: 0.045 * Math.sin(t * 1.9),
          rx: 0.04,
          look: [-0.03, 0],
          smile: 0.75,
        },
      }[state] || {};
    st.ry = ez(st.ry, T.ry, k);
    st.rz = ez(st.rz, T.rz, k);
    st.rx = ez(st.rx, T.rx + talk * -0.05, k * 1.4);
    st.smile = ez(st.smile, T.smile, k);
    st.look = st.look.map((v, i) => ez(v, T.look[i], k));
    const g = state === 'speaking' ? Math.sin(t * 2.3) * 0.5 + Math.sin(t * 3.7) * 0.3 : 0;
    st.lz = ez(
      st.lz,
      opt.wave
        ? 0.35 + 0.3 * Math.sin(t * 9)
        : state === 'listening'
          ? 0.12
          : state === 'thinking'
            ? -0.42
            : 0.42 + g * 0.26,
      k * 1.3,
    );
    st.lx = ez(st.lx, state === 'thinking' ? 0.45 : 0.12, k);
    st.ar = ez(st.ar, g * 0.05 + 0.03 * Math.sin(t * 1.5), k);
    let b = 1;
    if (t > blinkAt) {
      const q = (t - blinkAt) / 0.17;
      b = q > 1 ? 1 : Math.abs(1 - 2 * q);
      if (q > 1) blinkAt = t + (Math.random() < 0.18 ? 0.14 : 2 + Math.random() * 2.6);
    }
    neck.rotation.set(st.rx, st.ry, st.rz);
    root.position.y = Math.sin(t * 1.7) * 0.026 + talk * 0.025;
    neck.position.y = -0.52 + Math.sin(t * 1.7 + 0.5) * 0.018;
    body.rotation.y = st.ry * 0.3;
    aL.rotation.set(st.lx, 0, st.lz);
    aR.rotation.set(0, 0, st.ar);
    jug.rotation.z = -st.ar;
    const pu =
      state === 'listening' ? 1 + 0.9 * Math.sin(t * 6.5) : state === 'speaking' ? 0.3 + talk * 0.9 : 0.25;
    rings.forEach((r) => (r.emissiveIntensity = Math.max(0.05, pu)));
    drawFace({
      blink: opt.noBlink ? 1 : b,
      look: st.look,
      smile: st.smile,
      eyes: opt.eyes || 'bar',
      mouth: m,
    });
    R.render(scene, cam);
  }
  function resize() {
    vw = canvas.clientWidth;
    vh = canvas.clientHeight;
    const w = vw || innerWidth,
      h = vh || innerHeight;
    R.setSize(w, h, false);
    cam.aspect = w / h;
    cam.updateProjectionMatrix();
  }
  resize();
  addEventListener('resize', resize);
  return { update, resize };
}
