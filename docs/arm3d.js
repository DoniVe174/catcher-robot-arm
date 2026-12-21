// Catcher arm viewer: loads the real CadQuery meshes (m/*.stl) and hangs them on the joint chain.
// CAD frame: millimetres, Z up, X toward the cup, J1 axis at the origin. Needs THREE r128 and
// THREE.OrbitControls. m/meshes.json holds every mesh as 16-bit quantised vertices plus indices (base64).
function buildArm(host, parts, meta, onPick, onProgress) {
  const W = () => host.clientWidth, H = () => host.clientHeight;
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.setSize(W(), H());
  renderer.shadowMap.enabled = true;
  host.appendChild(renderer.domElement);
  const scene = new THREE.Scene();
  const cam = new THREE.PerspectiveCamera(32, W() / H(), 10, 20000);
  const ctl = new THREE.OrbitControls(cam, renderer.domElement);
  ctl.enableDamping = true; ctl.minDistance = 250; ctl.maxDistance = 6000;
  scene.add(new THREE.HemisphereLight(0xffffff, 0x445566, 0.8));
  const sun = new THREE.DirectionalLight(0xffffff, 0.8);
  sun.position.set(500, 1400, 700); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048); sun.shadow.bias = -0.0008; sun.shadow.normalBias = 1.5;
  Object.assign(sun.shadow.camera, { left: -900, right: 900, top: 900, bottom: -900, near: 100, far: 4000 });
  scene.add(sun);
  const fill = new THREE.DirectionalLight(0xffffff, 0.25); fill.position.set(-800, 300, -600); scene.add(fill);

  // CAD is Z-up; three.js is Y-up. Everything below is built in CAD coordinates inside `cad`.
  const world = new THREE.Group(); scene.add(world);
  const cad = new THREE.Group(); cad.rotation.x = -Math.PI / 2; world.add(cad);
  const floor = new THREE.Mesh(new THREE.CircleGeometry(1400, 64), new THREE.ShadowMaterial({ opacity: 0.16 }));
  floor.rotation.x = -Math.PI / 2; floor.position.y = -18.5; floor.receiveShadow = true; world.add(floor);

  // joint chain: pivot group at the axis, inner group shifted back so meshes keep CAD world coordinates
  const HS = meta.H_S, ZE = meta.Z_EL, XW = meta.X_WR;
  const piv = [[0, 0, 0], [0, 0, HS], [0, 0, ZE], [0, 0, ZE], [XW, 0, ZE], [XW, 0, ZE]];
  const axis = ['z', 'y', 'y', 'x', 'y', 'x'];
  const jEx = [[0, 0, 50], [0, 0, 90], [0, 0, 90], [60, 0, 0], [200, 0, 0], [120, 0, 0]];
  // each inner group undoes its pivot's offset, so every link (and the next pivot) uses absolute CAD coordinates
  const links = [cad], pivots = [];
  let parentInner = cad;
  for (let k = 0; k < 6; k++) {
    const p = new THREE.Group(), inner = new THREE.Group();
    p.position.set(...piv[k]); p.userData.home = p.position.clone();
    inner.position.set(-piv[k][0], -piv[k][1], -piv[k][2]);
    p.add(inner); parentInner.add(p);
    pivots.push(p); links.push(inner); parentInner = inner;
  }

  const mats = {};
  const MAT = c => mats[c] || (mats[c] = new THREE.MeshStandardMaterial({
    color: c, roughness: c === '#1b1d22' ? 0.35 : 0.62,
    metalness: c === '#9aa0a8' ? 0.75 : 0.04, side: THREE.DoubleSide }));
  const glow = new THREE.MeshStandardMaterial({ color: 0xffd23f, emissive: 0x8a5a00, roughness: 0.4, side: THREE.DoubleSide });
  const holders = [];  // one per mesh: {obj, i, ex}

  // the HTD belt is not a CAD body: draw it as the hull of the two pitch circles, 25 mm wide
  function beltMesh() {
    const hull = (r1, r2) => {
      const pts = [];
      for (let a = 0; a < 96; a++) { const t = a / 96 * Math.PI * 2; pts.push([r1 * Math.cos(t), HS + r1 * Math.sin(t)], [r2 * Math.cos(t), ZE + r2 * Math.sin(t)]); }
      pts.sort((p, q) => p[0] - q[0] || p[1] - q[1]);
      const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
      const lo = [], up = [];
      for (const p of pts) { while (lo.length > 1 && cr(lo[lo.length - 2], lo[lo.length - 1], p) <= 0) lo.pop(); lo.push(p); }
      for (const p of pts.slice().reverse()) { while (up.length > 1 && cr(up[up.length - 2], up[up.length - 1], p) <= 0) up.pop(); up.push(p); }
      return lo.slice(0, -1).concat(up.slice(0, -1)).map(p => new THREE.Vector2(p[0], p[1]));
    };
    const shape = new THREE.Shape(hull(23.9 + 1.6, 47.7 + 1.6));
    shape.holes.push(new THREE.Path(hull(23.9 - 1.2, 47.7 - 1.2).reverse()));
    const g = new THREE.ExtrudeGeometry(shape, { depth: 25, bevelEnabled: false, curveSegments: 4 });
    const m = new THREE.Mesh(g, MAT('#111214'));
    m.rotation.x = Math.PI / 2; m.position.y = 12.5;   // shape (x, z) in the XZ plane, extruded across y
    return m;
  }

  const b64 = s => Uint8Array.from(atob(s), c => c.charCodeAt(0)).buffer;
  function geom(m) {
    const q = new Uint16Array(b64(m.p)), pos = new Float32Array(q.length);
    for (let k = 0; k < q.length; k++) pos[k] = m.lo[k % 3] + q[k] * m.sc[k % 3];
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    g.setIndex(new THREE.BufferAttribute(m.w === 2 ? new Uint16Array(b64(m.i)) : new Uint32Array(b64(m.i)), 1));
    const flat = g.toNonIndexed(); flat.computeVertexNormals();   // faceted, like the CAD tessellation
    return flat;
  }
  const ready = fetch('m/meshes.json').then(r => { if (!r.ok) throw new Error(r.status); return r.json(); }).then(lib => {
    const files = [];
    parts.forEach((p, i) => Object.keys(p.f).forEach(f => files.push([f, p, i])));
    files.forEach(([f, p, i], n) => {
      const obj = f === 'belt' ? beltMesh() : lib[f] && new THREE.Mesh(geom(lib[f]), MAT(p.c));
      if (!obj) return;
      obj.castShadow = obj.receiveShadow = true; obj.userData.i = i;
      const h = new THREE.Group(); h.add(obj);
      h.userData = { i, ex: new THREE.Vector3(...p.f[f]) };
      links[p.link].add(h); holders.push(h);
      onProgress && onProgress(n + 1, files.length);
    });
  });

  function frame() {
    const box = new THREE.Box3().setFromObject(cad);   // not the floor disc
    const c = box.getCenter(new THREE.Vector3()), r = box.getSize(new THREE.Vector3()).length() / 2;
    const d = r / Math.sin(cam.fov * Math.PI / 360) * (W() / H() < 1 ? 1.15 : 0.82);
    ctl.target.copy(c); cam.position.copy(c).add(new THREE.Vector3(0.62, 0.42, 0.66).normalize().multiplyScalar(d));
  }

  // poses in degrees. J2 + : upper arm leans toward the cup side; J3 + : forearm folds down;
  // J5 − : cup mouth tilts up. Ranges checked against the CAD sweep (J2 ±115°, J3 +60/−180°).
  const D = Math.PI / 180;
  const poses = {
    home: [0, 0, 0, 0, 0, 0], ready: [0, -10, 15, 0, -35, 0], catch: [22, 22, -32, 0, -28, 0],
    wind: [-20, -45, 58, 0, -100, 0], release: [0, 35, -58, 0, -22, 0],
  };
  let q = poses.ready.map(v => v * D), qT = q.slice(), ex = 1, exT = 1, spin = true, demo = false, tDemo = 0;
  const orig = new Map();
  function highlight(i) {
    holders.forEach(h => h.traverse(m => {
      if (!m.isMesh) return; if (!orig.has(m)) orig.set(m, m.material);
      m.material = h.userData.i === i ? glow : orig.get(m);
    }));
  }
  const ray = new THREE.Raycaster(), ptr = new THREE.Vector2();
  let down = null;
  renderer.domElement.addEventListener('pointerdown', e => { down = [e.clientX, e.clientY]; spin = false; });
  renderer.domElement.addEventListener('pointerup', e => {
    if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 5) return;
    const r = renderer.domElement.getBoundingClientRect();
    ptr.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
    ray.setFromCamera(ptr, cam);
    const hit = ray.intersectObjects(holders, true)[0];
    const i = hit ? hit.object.userData.i : -1; highlight(i); onPick(i);
  });
  const ro = new ResizeObserver(() => { renderer.setSize(W(), H()); cam.aspect = W() / H(); cam.updateProjectionMatrix(); });
  ro.observe(host);
  if (matchMedia('(prefers-reduced-motion: reduce)').matches) spin = false;
  const seq = [['wind', 1.3], ['release', 0.35], ['ready', 1.2], ['catch', 0.45], ['ready', 1.4]];

  function apply() {
    for (let k = 0; k < 6; k++) {
      const p = pivots[k]; p.rotation.set(0, 0, 0); p.rotation[axis[k]] = q[k];
      p.position.copy(p.userData.home).add(new THREE.Vector3(...jEx[k]).multiplyScalar(ex));
    }
    holders.forEach(h => h.position.copy(h.userData.ex).multiplyScalar(ex));
  }
  const clock = new THREE.Clock();
  ready.then(() => { apply(); frame(); });
  (function loop() {
    requestAnimationFrame(loop);
    const dt = Math.min(clock.getDelta(), 0.05);
    if (demo) {
      tDemo += dt; let acc = 0;
      for (const [name, d] of seq) { acc += d; if (tDemo < acc) { qT = poses[name].map(v => v * D); break; } }
      if (tDemo >= acc) tDemo = 0;
    }
    const k = 1 - Math.exp(-dt * (demo ? 9 : 5));
    for (let i = 0; i < 6; i++) q[i] += (qT[i] - q[i]) * k;
    ex += (exT - ex) * (1 - Math.exp(-dt * 6));
    apply();
    if (spin) world.rotation.y += dt * 0.12;
    ctl.update(); renderer.render(scene, cam);
  })();
  return {
    ready, setExplode: v => { exT = v; }, pose: n => { demo = false; qT = poses[n].map(v => v * D); },
    demo: () => { demo = true; tDemo = 0; exT = 0; }, select: i => highlight(i), stopSpin: () => { spin = false; },
  };
}
