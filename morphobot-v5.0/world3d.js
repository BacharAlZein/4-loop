// v4.0 world picture. Every solid in site.js BOXES is drawn face by face with the v3 photo textures (merged per
// material, real scale, per-piece tint, dust on upward faces): the same look the networks were trained on.
import * as THREE from 'three';
import {rng} from "./lib.js";

import {TEX, TEX_SIZE_M} from "./textures.js";
import {CEIL, FIRE, smokeDensity} from "./fire.js";
import {STOREY, storeyOf} from "./site.js";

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


const std = (color, roughness = 0.6, metalness = 0) => new THREE.MeshStandardMaterial({color, roughness, metalness});
const Y = new THREE.Vector3(0, 1, 0);

export function buildSite(renderer, BOXES, SITE, victimsDef) {
  const root = new THREE.Group();
  const aniso = Math.min(8, renderer.capabilities.getMaxAnisotropy());
  const T = {};
  for (const k of Object.keys(TEX)) T[k] = texSet(k, aniso);
  const pbr = (k, color, amt, extra = {}) =>
    dusty(new THREE.MeshStandardMaterial({...T[k], color, roughness: 1, metalness: 0, aoMapIntensity: 0.85, vertexColors: true, ...extra}), amt);
  const M = {
    plaster: pbr('plaster', new THREE.Color(1.12, 1.07, 0.97), 0.16),
    concrete: pbr('concrete', new THREE.Color(1.05, 1.03, 1.0), 0.25),
    blocks: pbr('blocks', new THREE.Color(1.75, 1.72, 1.66), 0.22),
    debris: pbr('debris', new THREE.Color(1.0, 0.98, 0.95), 0.3),
    tiles: pbr('tiles', new THREE.Color(1.0, 0.97, 0.92), 0.45),
    asphalt: pbr('asphalt', new THREE.Color(0.95, 0.95, 0.95), 0.12),
    car: dusty(new THREE.MeshStandardMaterial({color: '#7d2f2a', roughness: 0.55, metalness: 0.4, vertexColors: true}), 0.35),
    wood: dusty(new THREE.MeshStandardMaterial({color: '#6e4d34', roughness: 0.75, vertexColors: true}), 0.12),
    fabric: dusty(new THREE.MeshStandardMaterial({color: '#4b5d6e', roughness: 0.95, vertexColors: true}), 0.2),
    metal: dusty(new THREE.MeshStandardMaterial({color: '#b9bec2', roughness: 0.35, metalness: 0.6, vertexColors: true}), 0.1),
    char: new THREE.MeshStandardMaterial({color: '#1c1917', roughness: 1, vertexColors: true}),
    carTop: dusty(new THREE.MeshStandardMaterial({color: '#2a2f36', roughness: 0.3, metalness: 0.2, vertexColors: true}), 0.3),
  };
  const tile = {...TEX_SIZE_M, blocks: 2.0, plaster: 2.5, car: 2, carTop: 2};
  const faceMatOf = (b) => (n) => {
    const up = n[1] > 0.7;
    if (b.kind === 'wall' && b.mat === 'plaster') return up ? 'blocks' : 'plaster';
    if (b.kind === 'slab') return 'concrete';
    if (b.kind === 'floor') return up ? (b.mat === 'tiles' ? 'tiles' : 'concrete') : 'concrete';
    return b.mat in M ? b.mat : 'debris';
  };
  // one group per storey (+ the roof) so the view can cut away everything above the storey being watched
  const NG = STOREY.n + 1;
  const storeys = Array.from({length: NG}, () => new THREE.Group());
  storeys.forEach((g) => root.add(g));
  const sinks = Array.from({length: NG}, () => makeFaceSink());
  BOXES.forEach((b, i) => {
    const r = rng(1000 + i);
    const k = 0.92 + 0.16 * r();
    sinks[Math.min(NG - 1, b.st ?? 0)].add(b, faceMatOf(b), tile, [k, k * (0.98 + 0.03 * r()), k * (0.96 + 0.04 * r())], 77 + i);
  });
  // floors: yard (asphalt + dust), house (tiles); y <= 0 so the sensors' floor is the y = 0 plane
  const flat = (x0, x1, z0, z1, mat, seed) => ({c: [(x0 + x1) / 2, -0.03, (z0 + z1) / 2], h: [(x1 - x0) / 2, 0.03, (z1 - z0) / 2], R: Float64Array.from([1, 0, 0, 0, 1, 0, 0, 0, 1]), kind: 'deco', mat, seed});
  const floors = SITE.floors.map((f, i) => flat(f.x0, f.x1, f.z0, f.z1, f.mat, 3 + 2 * i)).concat([flat(-40, 40, SITE.z1 + 0.25, 40, 'asphalt', 15), flat(-40, 40, -40, SITE.z0 - 0.25, 'asphalt', 17), flat(-40, SITE.x0 - 0.25, SITE.z0 - 0.25, SITE.z1 + 0.25, 'asphalt', 19), flat(SITE.x1 + 0.25, 40, SITE.z0 - 0.25, SITE.z1 + 0.25, 'asphalt', 21)]);
  for (const f of floors) sinks[0].add(f, () => f.mat, {...tile, asphalt: 3}, [1, 1, 1], f.seed);
  sinks.forEach((sk, k) => {
    for (const m of sk.meshes(M)) storeys[k].add(m);
  });

  // neighbouring buildings outside the fence (hazy silhouettes)
  const nb = rng(61);
  const sinkN = makeFaceSink();
  for (let i = 0; i < 12; i++) {
    const side = i % 4;
    const u = -14 + (Math.floor(i / 4) + nb() * 0.4) * 10;
    const hh = 6 + nb() * 9;
    const c = side === 0 ? [u, hh / 2, SITE.z0 - 6] : side === 1 ? [u, hh / 2, SITE.z1 + 6] : side === 2 ? [SITE.x0 - 6, hh / 2, u * 0.7] : [SITE.x1 + 6, hh / 2, u * 0.7];
    sinkN.add({c, h: [3.2, hh / 2, 3], R: Float64Array.from([1, 0, 0, 0, 1, 0, 0, 0, 1])}, () => 'plaster', {plaster: 3}, [0.9 + 0.1 * nb(), 0.88, 0.84], 500 + i);
  }
  for (const m of sinkN.meshes(M)) {
    m.castShadow = false;
    root.add(m);
  }
  // ---------------------------------------------------------------- the victims (the v3 sitting figure the nets know)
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
  const victims = victimsDef.map((v, vi) => {
    const P = new THREE.Group();
    P.position.set(v.x, v.base, v.z);
    P.rotation.y = v.yaw;
    storeys[v.storey ?? 0].add(P);
    limb(0.13, [0.04, 0.16, 0], [0.1, 0.42, 0], vi === 2 ? std('#6b5a48', 0.9) : jacket, P);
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
    for (let i = 0; i < 6; i++) {
      const d = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.025, 0.05), dustM);
      d.position.set(-0.3 + i * 0.07, 0.15, -0.05 + (i % 2) * 0.1);
      d.rotation.set(0, i, 0.2);
      P.add(d);
    }
    // found marker (hidden from the networks' camera)
    const mark = new THREE.Group();
    mark.position.set(v.x, v.base + 0.006, v.z);
    const ringMat = new THREE.MeshBasicMaterial({color: '#e3562a', transparent: true, opacity: 0, depthWrite: false});
    const ring = new THREE.Mesh(new THREE.RingGeometry(0.62, 0.66, 64).rotateX(-Math.PI / 2), ringMat);
    const ring2 = new THREE.Mesh(ring.geometry, ringMat.clone());
    mark.add(ring, ring2);
    storeys[v.storey ?? 0].add(mark);
    return {v, group: P, shoulder, mark, ring, ring2, phase: vi * 1.7, found: 0};
  });
  // ---------------------------------------------------------------- the fire: flames, a flickering light, smoke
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
  for (let i = 0; i < 30; i++) {
    const sp = new THREE.Sprite(new THREE.SpriteMaterial({map: flameTex, blending: THREE.AdditiveBlending, depthWrite: false, transparent: true, opacity: 0.9}));
    const a = rfl() * Math.PI * 2;
    const rr = Math.sqrt(rfl()) * FIRE.flameR;
    sp.userData = {x: FIRE.x + Math.cos(a) * rr * 0.95, z: FIRE.z + Math.sin(a) * rr * 0.5, ph: rfl() * 6.28, s: 0.5 + rfl() * 0.7};
    sp.position.set(sp.userData.x, FIRE.y + 0.5, sp.userData.z);
    fireGroup.add(sp);
    flames.push(sp);
  }
  const fireLight = new THREE.PointLight('#ff7a2a', 7, 11, 1.5);
  fireLight.position.set(FIRE.x, FIRE.y + 1.1, FIRE.z);
  fireGroup.add(fireLight);
  storeys[FIRE.storey].add(fireGroup);
  // smoke: soft grey sprites, sampled where the model says it is thick (one cloud per storey, for the cut-away)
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
  const rsm = rng(131);
  const clouds = [];
  for (let k = 0; k < STOREY.n; k++) {
    const SN = 900;
    const base = new Float32Array(SN * 4);
    let n = 0;
    for (let i = 0; i < 40000 && n < SN; i++) {
      const x = -9 + rsm() * 18;
      const z = -8 + rsm() * 11;
      const y = k * STOREY.h + 0.4 + rsm() * (CEIL - 0.4);
      if (rsm() > smokeDensity(x, y, z, 400) * 1.4) continue;
      base.set([x, y, z, rsm() * 6.28], n * 4);
      n++;
    }
    if (n < 20) continue;
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(n * 3), 3));
    const pts = new THREE.Points(geo, new THREE.PointsMaterial({size: 1.0, map: smokeTex, transparent: true, opacity: 0.1, depthWrite: false, sizeAttenuation: true}));
    pts.frustumCulled = false;
    storeys[k].add(pts);
    clouds.push({k, n, base, geo, pts});
  }

  const animate = (t, T = 0) => {
    for (const o of victims) {
      o.shoulder.rotation.z = 0.25 + 0.35 * Math.max(0, Math.sin(t * 2.2 + o.phase));
      const k = o.found;
      const u = (t * 0.8 + o.phase) % 1;
      o.ring.material.opacity = k * (1 - u) * 0.9;
      o.ring.scale.setScalar(0.6 + u * 0.8);
      o.ring2.material.opacity = k * 0.8;
    }
    flames.forEach((f) => {
      const u = f.userData;
      const fl = 0.6 + 0.4 * Math.sin(t * 7 + u.ph) * Math.sin(t * 3.1 + u.ph * 2);
      f.scale.set(u.s * (0.8 + 0.4 * fl), u.s * (1.2 + 0.9 * fl), 1);
      f.position.y = FIRE.y + 0.35 + 0.5 * u.s * fl;
      f.material.opacity = 0.55 + 0.4 * fl;
    });
    fireLight.intensity = 6 + 3 * Math.sin(t * 9) * Math.sin(t * 4.3) + 1.5 * Math.sin(t * 17);
    for (const c of clouds) {
      const T0 = c.k === FIRE.storey ? 0 : 40;
      const grow = 0.15 + 0.85 * Math.min(1, Math.max(0, T - T0) / 150);
      c.pts.material.opacity = (c.k === FIRE.storey || c.k === FIRE.storey + 1 ? 0.05 + 0.15 * grow : 0.04 + 0.05 * grow);
      const sp = c.geo.attributes.position;
      const lowering = Math.min(1, Math.max(0, T - T0) / 300) * 1.9;
      for (let i = 0; i < c.n; i++) {
        const b = i * 4;
        const ph = c.base[b + 3];
        const y0 = c.k * STOREY.h;
        const rel = c.base[b + 1] - y0;
        sp.array[i * 3] = c.base[b] + 0.35 * Math.sin(t * 0.3 + ph);
        sp.array[i * 3 + 1] = y0 + Math.max(0.3, rel - lowering * (rel / CEIL)) + 0.12 * Math.sin(t * 0.5 + ph * 2);
        sp.array[i * 3 + 2] = c.base[b + 2] + 0.35 * Math.cos(t * 0.27 + ph);
      }
      sp.needsUpdate = true;
    }
  };
  // cut-away: show storeys 0..k (k = STOREY.n shows the roof too)
  const showUpTo = (k) => storeys.forEach((g, i) => (g.visible = i <= k));
  return {root, victims, animate, storeys, showUpTo, markers: victims.map((o) => o.mark), hideForCam: clouds.map((c) => c.pts)};
}
