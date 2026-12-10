// v2.0 picture of the collapsed building. Every solid in building.js BOXES is drawn face by face (merged per
// material, photo textures at real scale, per-piece tint and UV offset, dust on upward faces). Dressing the robot
// can never reach (rebar, cables, furniture, neighbours, dust, light shafts) is picture only.
import * as THREE from 'three';
import {BOXES, BUILD, FLOOR, rng, SCN, TESTBAY, VICTIMS, victimPts} from './building.js';
import {FIRE, smokeDensity} from './fire.js';
import {TEX, TEX_SIZE_M} from './textures.js';

const DUST = new THREE.Color('#bdb5a8');

function texSet(key, aniso) {
  const L = new THREE.TextureLoader();
  const t = (uri, srgb) => {
    const x = L.load(uri);
    x.wrapS = x.wrapT = THREE.RepeatWrapping;
    x.anisotropy = aniso;
    if (srgb) x.colorSpace = THREE.SRGBColorSpace;
    return x;
  };
  const s = TEX[key];
  return {map: t(s.map, true), normalMap: t(s.normal), aoMap: t(s.arm), roughnessMap: t(s.arm)};
}

function dusty(mat, amt) {
  mat.onBeforeCompile = (sh) => {
    sh.uniforms.uDust = {value: DUST};
    sh.uniforms.uDustAmt = {value: amt};
    sh.vertexShader = `varying float vUpY;\n${sh.vertexShader.replace('#include <beginnormal_vertex>', '#include <beginnormal_vertex>\n  vUpY = normalize(mat3(modelMatrix) * objectNormal).y;')}`;
    sh.fragmentShader = `uniform vec3 uDust;\nuniform float uDustAmt;\nvarying float vUpY;\n${sh.fragmentShader.replace(
      '#include <map_fragment>',
      '#include <map_fragment>\n  diffuseColor.rgb = mix(diffuseColor.rgb, uDust, uDustAmt * (0.2 + 0.8 * smoothstep(0.35, 0.95, vUpY)));',
    )}`;
  };
  mat.customProgramCacheKey = () => 'dusty';
  return mat;
}

// face-by-face geometry of oriented boxes, accumulated per material key
function makeFaceSink() {
  const sink = {};
  const get = (k) => (sink[k] ??= {p: [], n: [], uv: [], c: []});
  const add = (b, faceMat, tile, tint, seed) => {
    const r = rng(seed);
    const off = [r() * 7, r() * 7];
    const R = b.R;
    const ax = (i) => [R[3 * i], R[3 * i + 1], R[3 * i + 2]];
    const A = [ax(0), ax(1), ax(2)];
    const W = (l) => [0, 1, 2].map((k) => b.c[k] + A[0][k] * l[0] + A[1][k] * l[1] + A[2][k] * l[2]);
    for (let a = 0; a < 3; a++)
      for (const s of [1, -1]) {
        let ua = (a + 1) % 3;
        let va = (a + 2) % 3;
        if (s < 0) [ua, va] = [va, ua];
        const nW = A[a].map((v) => v * s);
        const key = faceMat(nW);
        if (!key) continue;
        const g = get(key);
        const hu = b.h[ua];
        const hv = b.h[va];
        const corner = (i, j) => {
          const l = [0, 0, 0];
          l[a] = s * b.h[a];
          l[ua] = (2 * i - 1) * hu;
          l[va] = (2 * j - 1) * hv;
          return W(l);
        };
        // texture "up" follows the world-vertical axis on side faces
        const swap = Math.abs(A[ua][1]) > 0.7;
        const T = tile[key] ?? 2;
        const uvOf = (i, j) => {
          const u = (i * 2 * hu) / T;
          const v = (j * 2 * hv) / T;
          return swap ? [v + off[0], u + off[1]] : [u + off[0], v + off[1]];
        };
        for (const [i, j] of [[0, 0], [1, 0], [1, 1], [0, 0], [1, 1], [0, 1]]) {
          g.p.push(...corner(i, j));
          g.n.push(...nW);
          g.uv.push(...uvOf(i, j));
          g.c.push(tint[0], tint[1], tint[2]);
        }
      }
  };
  const meshes = (mats) =>
    Object.entries(sink).map(([k, g]) => {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.Float32BufferAttribute(g.p, 3));
      geo.setAttribute('normal', new THREE.Float32BufferAttribute(g.n, 3));
      geo.setAttribute('uv', new THREE.Float32BufferAttribute(g.uv, 2));
      geo.setAttribute('color', new THREE.Float32BufferAttribute(g.c, 3));
      geo.computeBoundingSphere();
      const m = new THREE.Mesh(geo, mats[k]);
      m.castShadow = m.receiveShadow = true;
      return m;
    });
  return {add, meshes};
}

export function buildWorld(renderer) {
  const root = new THREE.Group();
  const aniso = Math.min(8, renderer.capabilities.getMaxAnisotropy());
  const T = {};
  for (const k of Object.keys(TEX)) T[k] = texSet(k, aniso);
  const pbr = (k, color, amt, extra = {}) =>
    dusty(new THREE.MeshStandardMaterial({...T[k], color, roughness: 1, metalness: 0, aoMapIntensity: 0.85, vertexColors: true, ...extra}), amt);
  const M = {
    plaster: pbr('plaster', new THREE.Color(1.12, 1.07, 0.97), 0.16), // off-white / cream painted plaster, cracked
    concrete: pbr('concrete', new THREE.Color(1.05, 1.03, 1.0), 0.25),
    blocks: pbr('blocks', new THREE.Color(1.75, 1.72, 1.66), 0.22), // light-grey hollow blocks
    debris: pbr('debris', new THREE.Color(1.0, 0.98, 0.95), 0.3),
    char: pbr('debris', new THREE.Color(0.22, 0.2, 0.19), 0.1), // burnt furniture
    tiles: pbr('tiles', new THREE.Color(1.0, 0.97, 0.92), 0.45),
    asphalt: pbr('asphalt', new THREE.Color(0.95, 0.95, 0.95), 0.12),
  };
  const tile = {...TEX_SIZE_M};
  tile.blocks = 2.0; // 40 x 20 cm blocks in the source image
  tile.plaster = 2.5; // larger crack pattern on whole walls

  // ---------------------------------------------------------------- solids (merged per material)
  const faceMatOf = (b) => (n) => {
    const up = n[1] > 0.7;
    if (b.kind === 'floor') return up ? 'tiles' : 'concrete';
    if (b.kind === 'wall' && b.mat === 'plaster') return up ? 'blocks' : 'plaster';
    if (b.kind === 'column' || b.kind === 'slab') return 'concrete';
    return b.mat in M ? b.mat : 'debris';
  };
  const sink = makeFaceSink();
  BOXES.forEach((b, i) => {
    if (b.kind === 'victim') return;
    const r = rng(1000 + i);
    const k = 0.92 + 0.16 * r();
    sink.add(b, faceMatOf(b), tile, [k, k * (0.98 + 0.03 * r()), k * (0.96 + 0.04 * r())], 77 + i);
  });
  // ground-floor tiles, pavement and street (y <= 0; the y = 0 plane is the sensors' floor)
  const flat = (x0, x1, z0, z1, mat, seed) => ({c: [(x0 + x1) / 2, -0.03, (z0 + z1) / 2], h: [(x1 - x0) / 2, 0.03, (z1 - z0) / 2], R: Float64Array.from([1, 0, 0, 0, 1, 0, 0, 0, 1]), kind: 'deco', mat, seed});
  for (const f of [flat(SCN.door, SCN.end, -SCN.half - 0.2, SCN.half + 0.2, 'tiles', 3), flat(-10.1, SCN.door, -4, 4, 'concrete', 5), flat(-24, -10.1, -8, 8, 'asphalt', 7), flat(SCN.door, 14, SCN.half + 0.2, 9, 'debris', 9)])
    sink.add(f, (n) => (n[1] > 0.7 ? f.mat : null), tile, [1, 1, 1], f.seed);
  for (const m of sink.meshes(M)) root.add(m);

  // test-bay block strip (shown only in test-bay crawl)
  const tb = makeFaceSink();
  TESTBAY.forEach((b, i) => tb.add(b, () => 'blocks', tile, [1, 1, 1], 300 + i));
  const testbay = new THREE.Group();
  for (const m of tb.meshes(M)) testbay.add(m);
  testbay.visible = false;

  // ---------------------------------------------------------------- dressing
  const std = (color, roughness = 0.85, metalness = 0) => new THREE.MeshStandardMaterial({color, roughness, metalness});
  const rust = std('#6e4a36', 0.7, 0.4);
  const add = (geo, mat, pos, rot, shadow = true) => {
    const m = new THREE.Mesh(geo, mat);
    m.position.set(...pos);
    if (rot) m.rotation.set(...rot);
    m.castShadow = shadow;
    m.receiveShadow = true;
    root.add(m);
    return m;
  };
  // rebar: bent bars at every broken edge (instanced)
  const bars = [];
  const r = rng(41);
  const edge = (x0, z0, x1, z1, y, dir, n) => {
    for (let i = 0; i < n; i++) {
      const u = (i + 0.5) / n;
      const x = x0 + (x1 - x0) * u + (r() - 0.5) * 0.04;
      const z = z0 + (z1 - z0) * u + (r() - 0.5) * 0.04;
      const l1 = 0.08 + 0.1 * r();
      const l2 = 0.05 + 0.12 * r();
      const droop = -0.3 - 0.9 * r();
      bars.push({p: [x, y, z], d: dir, l1, l2, droop});
    }
  };
  for (const o of [SCN.holeA, SCN.holeB]) {
    const yh = 2 * FLOOR.h + FLOOR.clear + 0.05;
    edge(o.x0, o.z0, o.x0, o.z1, yh, [1, 0, 0], 7);
    edge(o.x1, o.z0, o.x1, o.z1, yh, [-1, 0, 0], 7);
    edge(o.x0, o.z0, o.x1, o.z0, yh, [0, 0, 1], 8);
    edge(o.x0, o.z1, o.x1, o.z1, yh, [0, 0, -1], 8);
  }
  edge(SCN.beam.x0 + 0.45, -1.2, SCN.beam.x0 + 0.45, 1.2, SCN.beam.under + 0.05, [-1, 0, 0], 6);
  edge(5.32, -1.3, 5.32, 1.3, 3 * FLOOR.h - 0.12, [0.7, -0.7, 0], 9);
  const barGeo = new THREE.CylinderGeometry(0.006, 0.006, 1, 5);
  const barI = new THREE.InstancedMesh(barGeo, rust, bars.length * 2);
  const o3 = new THREE.Object3D();
  let bi = 0;
  const Y = new THREE.Vector3(0, 1, 0);
  for (const b of bars) {
    const d1 = new THREE.Vector3(...b.d).normalize();
    const d2 = d1.clone().add(new THREE.Vector3(0, b.droop, 0)).normalize();
    const p1 = new THREE.Vector3(...b.p);
    const p2 = p1.clone().addScaledVector(d1, b.l1);
    for (const [a, d, l] of [[p1, d1, b.l1], [p2, d2, b.l2]]) {
      o3.position.copy(a).addScaledVector(d, l / 2);
      o3.quaternion.setFromUnitVectors(Y, d);
      o3.scale.set(1, l, 1);
      o3.updateMatrix();
      barI.setMatrixAt(bi++, o3.matrix);
    }
  }
  barI.castShadow = true;
  root.add(barI);
  // hanging cables (outside the route)
  const cable = std('#1c1d1f', 0.6);
  for (const [x, z, y0, drop] of [[-6.6, -1.05, FLOOR.clear, 1.4], [-3.9, 1.0, FLOOR.clear, 1.1], [-1.75, -0.95, FLOOR.clear, 1.6], [1.6, -1.05, 3 * FLOOR.h - 0.6, 1.2], [-5.0, 1.0, 3 * FLOOR.h + FLOOR.clear, 1.3], [3.6, -1.05, 4 * FLOOR.h - 0.2, 1.3]]) {
    const pts = [0, 0.25, 0.5, 0.75, 1].map((u) => new THREE.Vector3(x + 0.25 * Math.sin(u * 3), y0 - drop * u * u, z + 0.08 * u));
    add(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(pts), 24, 0.006, 6), cable, [0, 0, 0]);
  }
  // furniture, for scale (picture only, away from the route)
  const wood = std('#7b5a3e', 0.75);
  const fabric = std('#6d6a62', 0.95);
  const white = std('#d8d4cc', 0.6);
  add(new THREE.BoxGeometry(0.9, 2.0, 0.04), wood, [-6.7, 0.95, -1.18], [0, 0.2, -0.12]); // door leaning on the wall
  const chair = new THREE.Group();
  for (const [w, h, d, x, y, z] of [[0.42, 0.04, 0.42, 0, 0.45, 0], [0.42, 0.45, 0.04, 0, 0.7, -0.19], [0.04, 0.45, 0.04, 0.18, 0.22, 0.18], [0.04, 0.45, 0.04, -0.18, 0.22, 0.18], [0.04, 0.45, 0.04, 0.18, 0.22, -0.18], [0.04, 0.45, 0.04, -0.18, 0.22, -0.18]]) {
    const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), wood);
    m.position.set(x, y, z);
    m.castShadow = true;
    chair.add(m);
  }
  chair.position.set(-6.0, 0.21, -0.95);
  chair.rotation.set(Math.PI / 2, 0.6, 0);
  root.add(chair);
  add(new THREE.BoxGeometry(1.2, 0.04, 0.7), wood, [-6.9, 0.36, -0.95], [0.0, 0.3, 0.55]); // table top on its side
  add(new THREE.BoxGeometry(1.9, 0.45, 0.85), fabric, [-5.4, 2 * FLOOR.h + 0.22, -0.82], [0, 0.08, 0]); // sofa, floor 2
  add(new THREE.BoxGeometry(0.6, 1.6, 0.6), white, [1.55, 2 * FLOOR.h + 0.3, -1.0], [0, 0.2, 1.3]); // toppled fridge, floor 2
  // neighbouring buildings (hazy silhouettes) with window openings
  const windowMat = std('#2b2e33', 0.9);
  const nb = rng(61);
  for (let i = 0; i < 9; i++) {
    const x = -16 + i * 3.8 + nb() * 0.8;
    const h = 8 + nb() * 9;
    const w = 3.2 + nb() * 0.6;
    const z = -6.5 - nb() * 1.5;
    const sinkN = makeFaceSink();
    sinkN.add({c: [x, h / 2, z], h: [w / 2, h / 2, 1.5], R: Float64Array.from([1, 0, 0, 0, 1, 0, 0, 0, 1])}, () => 'plaster', {plaster: 3}, [0.9 + 0.1 * nb(), 0.88, 0.84], 500 + i);
    for (const m of sinkN.meshes(M)) {
      m.castShadow = false;
      root.add(m);
    }
    for (let fy = 1.5; fy < h - 1; fy += 3) for (const fx of [-0.8, 0.8]) add(new THREE.PlaneGeometry(0.9, 1.3), windowMat, [x + fx, fy, z + 1.51], null, false);
  }

  // ---------------------------------------------------------------- the victims (sitting, one arm moving)
  const skin = std('#b8876a', 0.7);
  const jacket = std('#59677a', 0.9);
  const trousers = std('#45474b', 0.92);
  const dustM = std('#a7a39b', 0.95);
  const limb = (r0, a, b, mat, parent) => {
    const A = new THREE.Vector3(...a);
    const B2 = new THREE.Vector3(...b);
    const m = new THREE.Mesh(new THREE.CapsuleGeometry(r0, A.distanceTo(B2), 6, 12), mat);
    m.position.copy(A).lerp(B2, 0.5);
    m.quaternion.setFromUnitVectors(Y, B2.clone().sub(A).normalize());
    m.castShadow = m.receiveShadow = true;
    parent.add(m);
    return m;
  };
  const victims = VICTIMS.map((v, vi) => {
    const P = new THREE.Group();
    P.position.set(v.x, v.base, v.z);
    root.add(P);
    limb(0.13, [0.04, 0.16, 0], [0.1, 0.42, 0], jacket, P); // torso, leaning back
    const head = new THREE.Mesh(new THREE.SphereGeometry(0.095, 24, 16), skin);
    head.position.set(0.12, 0.66, 0);
    head.castShadow = true;
    P.add(head);
    const hair = new THREE.Mesh(new THREE.SphereGeometry(0.1, 20, 12, 0, Math.PI * 2, 0, Math.PI * 0.55), std(vi === 1 ? '#6a5846' : '#2a2420', 0.9));
    hair.position.set(0.13, 0.67, 0);
    hair.rotation.z = 0.5;
    P.add(hair);
    limb(0.068, [-0.02, 0.09, -0.08], [-0.56, 0.07, -0.1], trousers, P);
    limb(0.068, [-0.02, 0.09, 0.08], [-0.55, 0.07, 0.11], trousers, P);
    limb(0.045, [0.1, 0.48, -0.17], [0.0, 0.2, -0.24], jacket, P);
    const shoulder = new THREE.Group();
    shoulder.position.set(0.1, 0.48, 0.17);
    P.add(shoulder);
    limb(0.045, [0, 0, 0], [-0.26, -0.12, 0.06], jacket, shoulder);
    const hand = new THREE.Mesh(new THREE.SphereGeometry(0.042, 12, 10), skin);
    hand.position.set(-0.3, -0.14, 0.07);
    shoulder.add(hand);
    for (let i = 0; i < 6; i++) add(new THREE.BoxGeometry(0.05, 0.025, 0.05), dustM, [v.x - 0.3 + i * 0.07, v.base + 0.15, v.z - 0.05 + (i % 2) * 0.1], [0, i, 0.2]);
    // found marker: pulsing rings + pin
    const mark = new THREE.Group();
    mark.position.set(v.x, v.base + 0.004, v.z);
    const ringMat = new THREE.MeshBasicMaterial({color: '#e3562a', transparent: true, opacity: 0, depthWrite: false});
    const ring = new THREE.Mesh(new THREE.RingGeometry(0.62, 0.66, 64).rotateX(-Math.PI / 2), ringMat);
    const ring2 = new THREE.Mesh(ring.geometry, ringMat.clone());
    const pin = new THREE.Mesh(new THREE.ConeGeometry(0.05, 0.16, 16).rotateX(Math.PI), new THREE.MeshStandardMaterial({color: '#e3562a', emissive: '#e3562a', emissiveIntensity: 0.4, transparent: true, opacity: 0}));
    mark.add(ring, ring2, pin);
    root.add(mark);
    return {id: v.id, points: victimPts(v), box: new THREE.Box3(new THREE.Vector3(v.x - 0.32, v.base + 0.15, v.z - 0.3), new THREE.Vector3(v.x + 0.22, v.base + 0.77, v.z + 0.3)), shoulder, ring, ring2, pin, phase: vi * 1.3};
  });
  // sample points on the visible upper body (person detector occlusion test): the first victim, kept for older callers
  const victimPoints = victims[0].points;
  const victimBox = victims[0].box;
  const pin = victims[0].pin;

  // ---------------------------------------------------------------- the fire on floor 3: flames, a flickering light, smoke
  const fireY = 3 * FLOOR.h;
  const fireGroup = new THREE.Group();
  const flameTex = (() => {
    const c = document.createElement('canvas');
    c.width = c.height = 64;
    const g = c.getContext('2d');
    const gr = g.createRadialGradient(32, 40, 2, 32, 36, 30);
    gr.addColorStop(0, 'rgba(255,240,170,1)');
    gr.addColorStop(0.35, 'rgba(255,150,40,0.9)');
    gr.addColorStop(1, 'rgba(200,40,0,0)');
    g.fillStyle = gr;
    g.fillRect(0, 0, 64, 64);
    return new THREE.CanvasTexture(c);
  })();
  const flames = [];
  const rfl = rng(77);
  for (let i = 0; i < 26; i++) {
    const sp = new THREE.Sprite(new THREE.SpriteMaterial({map: flameTex, blending: THREE.AdditiveBlending, depthWrite: false, transparent: true, opacity: 0.9}));
    const side = i % 2 ? -1 : 1;
    sp.userData = {x: FIRE.x0 + 0.3 + rfl() * (FIRE.x1 - FIRE.x0 - 0.6), z: side * (0.8 + rfl() * 0.4), ph: rfl() * 6.28, s: 0.5 + rfl() * 0.6};
    sp.position.set(sp.userData.x, fireY + 0.3, sp.userData.z);
    fireGroup.add(sp);
    flames.push(sp);
  }
  const fireLight = new THREE.PointLight('#ff7a2a', 6, 9, 1.6);
  fireLight.position.set(FIRE.sourceX, fireY + 1.2, FIRE.sourceZ);
  fireGroup.add(fireLight);
  root.add(fireGroup);
  // smoke: soft grey sprites under the ceiling of floor 3 (and a thin leak down through hole A)
  const SN = 700;
  const smokePos = new Float32Array(SN * 3);
  const smokeBase = new Float32Array(SN * 4);
  const rsm = rng(131);
  for (let i = 0; i < SN; i++) {
    const leak = rsm() < 0.12;
    smokeBase.set([leak ? SCN.holeA.x0 + rsm() * 1.6 : SCN.door + 0.3 + rsm() * (SCN.end - SCN.door - 0.6), leak ? 6.2 + rsm() * 2.6 : fireY + 0.5 + rsm() * 2.3, (rsm() - 0.5) * 2.4, rsm() * 6.28], i * 4);
  }
  const smokeGeo = new THREE.BufferGeometry();
  smokeGeo.setAttribute('position', new THREE.BufferAttribute(smokePos, 3));
  const smokeTex = (() => {
    const c = document.createElement('canvas');
    c.width = c.height = 64;
    const g = c.getContext('2d');
    const gr = g.createRadialGradient(32, 32, 0, 32, 32, 32);
    gr.addColorStop(0, 'rgba(70,66,62,0.7)');
    gr.addColorStop(1, 'rgba(70,66,62,0)');
    g.fillStyle = gr;
    g.fillRect(0, 0, 64, 64);
    return new THREE.CanvasTexture(c);
  })();
  const smoke = new THREE.Points(smokeGeo, new THREE.PointsMaterial({size: 0.9, map: smokeTex, transparent: true, opacity: 0.32, depthWrite: false, sizeAttenuation: true}));
  smoke.frustumCulled = false;
  root.add(smoke);

  // ---------------------------------------------------------------- air: dust motes + light shafts
  const DN = 1500;
  const dustPos = new Float32Array(DN * 3);
  const dustBase = new Float32Array(DN * 4);
  const rdu = rng(91);
  for (let i = 0; i < DN; i++) {
    const up = rdu() < 0.5;
    dustBase.set([SCN.door + rdu() * (SCN.end - SCN.door), (up ? [2, 3][i % 2] * FLOOR.h : 0) + rdu() * FLOOR.clear, (rdu() - 0.5) * 2.4, rdu() * 6.28], i * 4);
  }
  const dg = new THREE.BufferGeometry();
  dg.setAttribute('position', new THREE.BufferAttribute(dustPos, 3));
  const sprite = (() => {
    const c = document.createElement('canvas');
    c.width = c.height = 32;
    const g = c.getContext('2d');
    const gr = g.createRadialGradient(16, 16, 0, 16, 16, 16);
    gr.addColorStop(0, 'rgba(255,255,255,1)');
    gr.addColorStop(1, 'rgba(255,255,255,0)');
    g.fillStyle = gr;
    g.fillRect(0, 0, 32, 32);
    return new THREE.CanvasTexture(c);
  })();
  const dust = new THREE.Points(dg, new THREE.PointsMaterial({size: 0.018, map: sprite, color: '#efe6d6', transparent: true, opacity: 0.55, depthWrite: false}));
  dust.frustumCulled = false;
  root.add(dust);
  const shaftMat = new THREE.ShaderMaterial({
    transparent: true,
    depthWrite: false,
    blending: THREE.AdditiveBlending,
    side: THREE.DoubleSide,
    uniforms: {uA: {value: 0.07}},
    vertexShader: 'varying vec2 vUv; void main(){ vUv = uv; gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.0); }',
    fragmentShader: 'uniform float uA; varying vec2 vUv; void main(){ float a = uA * smoothstep(0.0, 0.25, vUv.y) * (1.0 - smoothstep(0.35, 1.0, abs(vUv.x - 0.5) * 2.0)); gl_FragColor = vec4(1.0, 0.93, 0.8, a); }',
  });
  const shafts = new THREE.Group();
  for (const [x, y, z, w, h, rz, ry] of [[-1.1, 1.4, 0, 1.3, 3.2, 0.32, 0.3], [-1.1, 7.4, -0.2, 1.4, 2.6, 0.45, 0.2], [-6.0, 7.2, 0.4, 0.9, 2.6, 0.35, 0.5], [-3.0, 1.2, 0.5, 1.0, 2.4, 0.3, 0.6], [4.6, 7.6, 0.2, 1.2, 3.4, 0.3, 0.4]]) {
    const m = new THREE.Mesh(new THREE.PlaneGeometry(w, h), shaftMat);
    m.position.set(x, y, z);
    m.rotation.set(0, ry, rz);
    shafts.add(m);
  }
  root.add(shafts);

  let level = 'HIGH';
  const setQuality = (q) => {
    level = q;
    dg.setDrawRange(0, q === 'HIGH' ? DN : q === 'MED' ? 600 : 200);
    shafts.visible = q !== 'LOW';
  };

  const update = (t, found, smokeT = t) => {
    const fnd = Array.isArray(found) ? found : victims.map(() => found);
    victims.forEach((vv, i) => {
      vv.shoulder.rotation.z = -0.15 - 0.45 * (0.5 + 0.5 * Math.sin(t * 1.6 + vv.phase));
      vv.shoulder.rotation.x = 0.2 * Math.sin(t * 0.8 + vv.phase);
      for (const [k, rg] of [[0, vv.ring], [0.5, vv.ring2]]) {
        const u = (t * 0.6 + k) % 1;
        rg.scale.setScalar(0.4 + 0.9 * u);
        rg.material.opacity = (fnd[i] || 0) * 0.8 * (1 - u);
      }
      vv.pin.material.opacity = fnd[i] || 0;
      vv.pin.position.y = 1.0 + 0.05 * Math.sin(t * 3);
    });
    // fire: flames flicker, the light pulses; smoke thickens with the fire's age
    flames.forEach((f) => {
      const u = f.userData;
      const fl = 0.6 + 0.4 * Math.sin(t * 7 + u.ph) * Math.sin(t * 3.1 + u.ph * 2);
      f.scale.set(u.s * (0.8 + 0.4 * fl), u.s * (1.2 + 0.9 * fl), 1);
      f.position.y = fireY + 0.25 + 0.5 * u.s * fl;
      f.material.opacity = 0.55 + 0.4 * fl;
    });
    fireLight.intensity = 5 + 2.5 * Math.sin(t * 9) * Math.sin(t * 4.3) + 1.5 * Math.sin(t * 17);
    const sn = Math.floor(SN * (level === 'LOW' ? 0.4 : 1) * (0.25 + 0.75 * Math.min(1, smokeT / 120)));
    smokeGeo.setDrawRange(0, sn);
    for (let i = 0; i < sn; i++) {
      const [x, y, z, ph] = [smokeBase[i * 4], smokeBase[i * 4 + 1], smokeBase[i * 4 + 2], smokeBase[i * 4 + 3]];
      smokePos[i * 3] = x + 0.4 * Math.sin(t * 0.17 + ph);
      smokePos[i * 3 + 1] = y + 0.15 * Math.sin(t * 0.23 + ph * 1.3);
      smokePos[i * 3 + 2] = z + 0.25 * Math.cos(t * 0.19 + ph);
    }
    smokeGeo.attributes.position.needsUpdate = true;
    smoke.material.opacity = 0.18 + 0.22 * smokeDensity(FIRE.sourceX, fireY + 2, FIRE.sourceZ, smokeT);
    const n = level === 'HIGH' ? DN : level === 'MED' ? 600 : 200;
    for (let i = 0; i < n; i++) {
      const [x, y, z, ph] = [dustBase[i * 4], dustBase[i * 4 + 1], dustBase[i * 4 + 2], dustBase[i * 4 + 3]];
      dustPos[i * 3] = x + 0.08 * Math.sin(t * 0.13 + ph);
      dustPos[i * 3 + 1] = y + 0.05 * Math.sin(t * 0.21 + ph * 1.7) + ((t * 0.01 + ph) % 0.2);
      dustPos[i * 3 + 2] = z + 0.08 * Math.cos(t * 0.11 + ph * 0.7);
    }
    dg.attributes.position.needsUpdate = true;
  };

  const tags = [
    {p: new THREE.Vector3((SCN.beam.x0 + SCN.beam.x1) / 2, SCN.beam.under + 0.62, -0.5), t: 'FALLEN BEAM', s: `gap ${SCN.beam.under.toFixed(2)} m`},
    {p: new THREE.Vector3((BUILD.stairs.x0 + BUILD.stairs.x1) / 2, 2.6, -1.4), t: 'STAIRWELL', s: 'collapsed · no way up'},
    {p: new THREE.Vector3(VICTIMS[0].x, VICTIMS[0].base + 0.95, VICTIMS[0].z), t: 'VICTIM 1', s: 'not yet detected', victim: 0},
    {p: new THREE.Vector3(-7.6, 2 * FLOOR.h + 1.2, 0), t: 'WINDOW · FLOOR 2', s: '1.5 × 1.5 m · clear'},
    {p: new THREE.Vector3((SCN.blocks.x0 + SCN.blocks.x1) / 2, 2 * FLOOR.h + 0.32, -0.5), t: 'FALLEN BLOCK WALL', s: '≈10 cm · too high for wheels'},
    {p: new THREE.Vector3((SCN.holeA.x0 + SCN.holeA.x1) / 2, 3 * FLOOR.h + 0.15, -0.9), t: 'HOLE A', s: 'smoke above'},
    {p: new THREE.Vector3((SCN.holeB.x0 + SCN.holeB.x1) / 2, 3 * FLOOR.h + 0.15, -0.9), t: 'HOLE B', s: 'beyond the fire'},
    {p: new THREE.Vector3(SCN.wall.x + 0.1, 2 * FLOOR.h + SCN.wall.h + 0.12, -0.6), t: 'FALLEN WALL', s: `${SCN.wall.h.toFixed(2)} m · ceiling ${SCN.sagOver.toFixed(2)} m above`},
    {p: new THREE.Vector3(VICTIMS[1].x, VICTIMS[1].base + 0.95, VICTIMS[1].z), t: 'VICTIM 2', s: 'not yet detected', victim: 1},
    {p: new THREE.Vector3(FIRE.sourceX, 3 * FLOOR.h + 1.9, 0), t: 'GAS FIRE · FLOOR 3', s: 'corridor impassable'},
    {p: new THREE.Vector3(BUILD.closet.doorX, 3 * FLOOR.h + 1.0, 0.9), t: 'CLOSET DOOR', s: `gap ${BUILD.closet.gapW.toFixed(1)} × ${BUILD.closet.gapH.toFixed(2)} m`},
    {p: new THREE.Vector3(VICTIMS[2].x, VICTIMS[2].base + 0.95, VICTIMS[2].z), t: 'VICTIM 3', s: 'needs oxygen', victim: 2},
  ];
  return {root, testbay, update, setQuality, victimPoints, victimBox, victims, tags, pinObj: pin};
}
