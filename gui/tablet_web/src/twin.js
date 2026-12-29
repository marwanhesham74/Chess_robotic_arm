import * as T from 'three';
import { matrices, bench, tipAt, squares } from './rig.js';
import platform from '../assets/cad/controle_box_refined.STL';
import base from '../assets/cad/base_link_bench_500.STL';
import l1 from '../assets/cad/link1.STL';
import l2 from '../assets/cad/link2.STL';
import l3 from '../assets/cad/link3.STL';
import l4 from '../assets/cad/link4.STL';
import l5 from '../assets/cad/link5.STL';

function stl(data) {
  const v = new DataView(data.buffer, data.byteOffset, data.byteLength),
    count = v.getUint32(80, true);
  const positions = new Float32Array(count * 9);
  for (let i = 0; i < count; i++)
    for (let j = 0; j < 9; j++) positions[i * 9 + j] = v.getFloat32(96 + i * 50 + j * 4, true);
  const g = new T.BufferGeometry();
  g.setAttribute('position', new T.BufferAttribute(positions, 3));
  g.computeVertexNormals();
  return g;
}
const palette = {
  Onyx: [0xecc783, 0xead7b4, 0x76523e, 0x48505e],
  Ivory: [0x67aa93, 0xf9f4dc, 0x638673, 0x899891],
  Ion: [0x5edcf5, 0xd0e5ef, 0x42688c, 0x344e69],
};
const material = (color, metalness = 0.17) =>
  new T.MeshStandardMaterial({
    color: new T.Color(color).convertSRGBToLinear(),
    metalness,
    roughness: 0.42,
    side: T.DoubleSide,
  });
const block = (x, y, z) => new T.BoxGeometry(x, y, z);
function chessman(type) {
  const h = { p: 18, r: 22, b: 24, n: 24, q: 26, k: 27 }[type] / 1000;
  const r = type === 'p' ? 0.0066 : 0.0087;
  const t = {
    p: [
      [0.34, 0.65],
      [0.65, 0.76],
      [0.65, 0.9],
      [0, 1],
    ],
    k: [
      [0.65, 0.68],
      [0.58, 0.82],
      [0, 0.82],
    ],
    q: [
      [0.45, 0.66],
      [0.86, 0.88],
      [0.3, 0.94],
      [0, 1],
    ],
    r: [
      [0.57, 0.7],
      [0.92, 0.74],
      [0.95, 0.96],
      [0, 0.96],
    ],
    b: [
      [0.35, 0.65],
      [0.63, 0.79],
      [0.05, 1],
    ],
    n: [
      [0.6, 0.7],
      [0.49, 0.98],
      [0, 1],
    ],
  }[type];
  const outline = [
    [0, 0],
    [1, 0],
    [1, 0.12],
    [0.8, 0.18],
    [0.83, 0.24],
    [0.5, 0.32],
    [0.35, 0.55],
    [0.6, 0.61],
    ...t,
  ].map(([x, y]) => new T.Vector2(x * r, y * h));
  return new T.LatheGeometry(outline, 12).rotateX(Math.PI / 2);
}
export class Twin {
  constructor() {
    this.az = 0.37;
    this.elev = 0.39;
    this.zoom = 1;
    this.contextLost = false;
    this.observer = null;
    this.canvas = document.createElement('canvas');
    this.canvas.setAttribute('aria-label', 'SCARA model. Drag to orbit.');
    this.canvas.addEventListener('pointerdown', (e) => {
      this.drag = [e.clientX, e.clientY];
      this.canvas.setPointerCapture(e.pointerId);
    });
    this.canvas.addEventListener('pointermove', (e) => {
      if (!this.drag) return;
      this.az -= (e.clientX - this.drag[0]) * 0.009;
      this.elev = Math.min(1.51, Math.max(0.05, this.elev + (e.clientY - this.drag[1]) * 0.008));
      this.drag = [e.clientX, e.clientY];
      this.paint();
    });
    this.canvas.addEventListener('lostpointercapture', () => (this.drag = null));
    this.canvas.addEventListener('pointerup', () => (this.drag = null));
    this.canvas.addEventListener('pointercancel', () => (this.drag = null));
    try {
      const ctx = this.canvas.getContext('webgl', {
        antialias: true,
        alpha: true,
        powerPreference: 'low-power',
      });
      if (!ctx) throw Error('Graphics unavailable');
      this.renderer = new T.WebGLRenderer({
        canvas: this.canvas,
        context: ctx,
        alpha: true,
        antialias: true,
      });
      this.renderer.outputEncoding = T.sRGBEncoding;
      this.init();
      this.canvas.addEventListener('webglcontextlost', (e) => {
        e.preventDefault();
        this.contextLost = true;
      });

      this.canvas.addEventListener('webglcontextrestored', () => {
        this.contextLost = false;
        this.resize();
        this.paint();
      });
    } catch (e) {
      this.renderer = null;
      this.ctx = this.canvas.getContext('2d');
    }
  }
  init() {
    this.scene = new T.Scene();
    this.camera = new T.OrthographicCamera(-1, 1, 1, -1, 0.02, 12);
    this.camera.up.set(0, 0, 1);
    const add = (g, m, x = 0, y = 0, z = 0, parent = this.scene) => {
      const item = new T.Mesh(g, m);
      item.position.set(x, y, z);
      parent.add(item);
      return item;
    };
    const panel = material(0x34373e),
      al = material(0xb1bdc9, 0.43),
      dark = material(0x313744),
      white = material(0xe1e2e1),
      black = material(0x53657b);
    this.mats = [
      material(0xffffff, 0.35),
      material(0xffffff),
      material(0xffffff),
      material(0xffffff),
    ];
    const floor = add(stl(platform), this.mats[3]);
    floor.matrixAutoUpdate = false;
    floor.matrix.copy(bench);
    const geos = [base, l1, l2, l3, l4, l5].map(stl);
    this.arms = [0, 1].map((a) =>
      geos.map((geo, i) => {
        const obj = add(
          geo,
          [al, dark, a ? black : white, a ? black : white, this.mats[0], dark][i],
        );
        obj.matrixAutoUpdate = false;
        obj.frustumCulled = false;
        return obj;
      }),
    );
    add(block(0.296, 0.296, 0.01), panel, 0, 0, 0.075);
    const tile = block(0.035, 0.035, 0.001);
    for (let f = 0; f < 8; f++)
      for (let r = 0; r < 8; r++)
        add(tile, this.mats[1 + ((f + r + 1) % 2)], (r - 3.5) * 0.035, (3.5 - f) * 0.035, 0.0804);
    // Bounding corners of the fixed bench and columns give stable framing even during motion.
    this.corners = [];
    for (const [geo, transform] of [
      [floor.geometry, bench],
      [geos[0], matrices(0, [0, 0, 0])[0]],
      [geos[0], matrices(1, [0, 0, 0])[0]],
    ]) {
      geo.computeBoundingBox();
      const { min, max } = geo.boundingBox;
      for (const x of [min.x, max.x])
        for (const y of [min.y, max.y])
          for (const z of [min.z, max.z])
            this.corners.push(new T.Vector3(x, y, z).applyMatrix4(transform));
    }
    this.geos = {};
    for (const p of 'prnbqk') this.geos[p] = chessman(p);
    const men = [material(0xfff8df, 0.04), material(0x17171c, 0.12)];
    this.pieces = Array.from({ length: 32 }, () => {
      const g = new T.Group();
      this.scene.add(g);
      const body = add(this.geos.p, men[0], 0, 0, 0, g);
      const stem = add(block(0.002, 0.002, 0.007), men[0], 0, 0, 0.024, g);
      const top = add(block(0.002, 0.007, 0.002), men[0], 0, 0, 0.025, g);
      const nose = add(block(0.012, 0.006, 0.005), men[0], 0.004, 0, 0.019, g);
      return {
        obj: g,
        put(p, x, y, z) {
          g.visible = true;
          g.position.set(x, y, z);
          body.geometry = g.userData.geos[p.type];
          stem.visible = top.visible = p.type === 'k';
          nose.visible = p.type === 'n';
          nose.position.x = p.color === 'w' ? 0.004 : -0.004;
          body.material =
            stem.material =
            top.material =
            nose.material =
              men[p.color === 'w' ? 0 : 1];
        },
      };
    });
    this.pieces.forEach((p) => (p.obj.userData.geos = this.geos));
    this.light = new T.MeshBasicMaterial({ color: 0xffc76b, transparent: true, opacity: 0.55 });
    this.spot = add(block(0.034, 0.034, 0.001), this.light, 0, 0, 0.0115);
    this.projection = add(
      new T.CylinderGeometry(0.00085, 0.00085, 1, 7).rotateX(Math.PI / 2),
      this.light,
    );
    this.scene.add(new T.HemisphereLight(0xeaf5ff, 0xb5a18f, 0.63));
    for (const [x, y, z, c, i] of [
      [-1, -2, 3, 0xfff4e6, 0.78],
      [1, 2, 1, 0xd5e6ff, 0.52],
      [2, -0.5, 0.7, 0xaecbff, 0.26],
    ]) {
      const l = new T.DirectionalLight(c, i);
      l.position.set(x, y, z);
      this.scene.add(l);
    }
  }
  attach(node) {
    if (this.observer) {
      this.observer.disconnect();
      this.observer = null;
    }

    if (!node) {
      this.canvas.remove();
      return;
    }
    node.appendChild(this.canvas);
    this.canvas.className = 'model';

    if (typeof ResizeObserver !== 'undefined') {
      this.observer = new ResizeObserver(() => this.resize());
      this.observer.observe(node);
    }

    this.resize();

    requestAnimationFrame(() => this.resize());
  }
  resize() {
    const p = this.canvas.parentElement;
    if (!p || p.clientWidth < 2 || p.clientHeight < 2)
      return;
    const d = Math.min(1.4, window.devicePixelRatio || 1, 1500 / Math.max(1, p.clientWidth));
    this.w = Math.max(1, Math.floor(p.clientWidth * d));
    this.h = Math.max(1, Math.floor(p.clientHeight * d));
    if (this.renderer) this.renderer.setSize(this.w, this.h, false);
    else {
      this.canvas.width = this.w;
      this.canvas.height = this.h;
    }
    this.paint();
  }
  view(command) {
    if (command === 'reset') {
      this.az = 0.37;
      this.elev = 0.39;
      this.zoom = 1;
    } else if (command === 'top') {
      this.az = 0;
      this.elev = 1.5;
    } else
      this.zoom = Math.max(0.65, Math.min(2.75, this.zoom * (command === 'in' ? 1.2 : 1 / 1.2)));
    this.paint();
  }
  show(q, board, theme, motion, which = 0) {
    this.state = { q, board, theme, motion, which };
    this.paint();
  }
  paint() {
    if (
      this.contextLost ||
      !this.state ||
      !this.canvas.parentElement ||
      !this.w ||
      !this.h
    ) return;
    const { q, board, theme, motion, which } = this.state;
    const sets = q.map((pose, a) => matrices(a, pose)),
      tool = tipAt(sets[which]);
    if (!this.renderer) {
      this.flat(sets, board, theme);
      return;
    }
    const aspect = this.w / this.h,
      c = this.camera;
    const v = 3 * Math.cos(this.elev);
    c.position.set(v * Math.sin(this.az), -v * Math.cos(this.az), 0.135 + 3 * Math.sin(this.elev));
    c.lookAt(0, 0, 0.135);
    c.updateMatrixWorld();
    const bounds = new T.Box3().setFromPoints(
      this.corners.map((p) => p.clone().applyMatrix4(c.matrixWorldInverse)),
    );
    const mid = bounds.getCenter(new T.Vector3()),
      size = bounds.getSize(new T.Vector3());
    const h = (Math.max(size.y, size.x / aspect) * 0.545) / this.zoom;
    c.left = mid.x - h * aspect;
    c.right = mid.x + h * aspect;
    c.top = mid.y + h;
    c.bottom = mid.y - h;
    c.updateProjectionMatrix();
    this.mats.forEach((m, i) => m.color.setHex(palette[theme][i]).convertSRGBToLinear());
    this.arms.forEach((arm, a) =>
      arm.forEach((obj, i) => {
        obj.matrix.copy(sets[a][i]);
        obj.matrixWorldNeedsUpdate = true;
      }),
    );
    const pieces = {};
    if (board)
      for (const row of board.board())
        for (const piece of row) if (piece) pieces[piece.square] = piece;
    for (const op of motion?.changes || []) {
      if (op.to) pieces[op.to] = pieces[op.from];
      delete pieces[op.from];
    }
    let n = 0;
    for (const name of Object.keys(pieces)) {
      const p = pieces[name];
      if (!p || n >= 32) continue;
      const [x, y] = squares(name);
      if (motion?.carried === name) this.pieces[n++].put(p, tool.x, tool.y, 0.045);
      else this.pieces[n++].put(p, x, y, 0.081);
    }
    for (; n < 32; n++) this.pieces[n].obj.visible = false;
    this.spot.visible = !!motion?.target;
    if (this.spot.visible) {
      const [x, y] = squares(motion.target);
      this.spot.position.set(x, y, 0.0816);
    }
    this.projection.visible = !!motion?.target && tool.z > 0.081;
    this.projection.position.set(tool.x, tool.y, (tool.z + 0.081) / 2);
    this.projection.scale.z = Math.max(0.001, tool.z - 0.081);
    this.renderer.render(this.scene, c);
  }
  // A clearly marked top view on devices without WebGL.
  flat(sets, board, theme) {
    const ctx = this.ctx;
    if (!ctx) return;
    const a = theme === 'Ivory' ? '#24614c' : theme === 'Ion' ? '#60e3f7' : '#edc782';
    const s = Math.min(this.w / 1.05, this.h / 0.82) * this.zoom;
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.clearRect(0, 0, this.w, this.h);
    ctx.translate(this.w / 2, this.h / 2);
    ctx.scale(s, -s);
    ctx.rotate(0.37 - this.az);
    for (let f = 0; f < 8; f++)
      for (let r = 0; r < 8; r++) {
        ctx.fillStyle = (r + f) % 2 ? '#dacdb4' : '#877461';
        ctx.fillRect((r - 4) * 0.035, (3 - f) * 0.035, 0.035, 0.035);
      }
    if (board)
      for (const row of board.board())
        for (const p of row)
          if (p) {
            const [x, y] = squares(p.square);
            ctx.fillStyle = p.color === 'w' ? '#fffffc' : '#091320';
            ctx.beginPath();
            ctx.arc(x, y, 0.012, 0, 7);
            ctx.fill();
          }
    for (const [i, ms] of sets.entries()) {
      const pts = [0, 2, 3]
        .map((j) => new T.Vector3().setFromMatrixPosition(ms[j]))
        .concat(tipAt(ms));
      ctx.lineCap = 'round';
      ctx.strokeStyle = i ? '#728aa6' : a;
      ctx.lineJoin = 'round';
      ctx.lineWidth = 0.026;
      ctx.beginPath();
      pts.forEach((p) => ctx.lineTo(p.x, p.y));
      ctx.stroke();
      for (const p of pts) {
        ctx.fillStyle = a;
        ctx.beginPath();
        ctx.arc(p.x, p.y, 0.017, 0, 7);
        ctx.fill();
      }
    }
  }
}
