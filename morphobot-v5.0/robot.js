// v1.1 geometry: real component sizes (morph.js) and 2-joint legs.
// Frame: x forward, y up, z left; y = 0 is the roll-axis plane. Per leg:
//   mir (x = fx*ax, scale.z = side) > servo A (hip yaw, fixed to the chassis, shaft up)
//   > yaw (rotation.y = j1): servo cover bracket + servo B (roll, shaft along x)
//   > roll (rotation.x = j2) > arm > W (wheel frame at L, wheel axis +y): struts, MAD 5010, prop, ring-gear wheel, N20.
import * as THREE from 'three';
import {RoundedBoxGeometry} from 'three/addons/geometries/RoundedBoxGeometry.js';
import {D2R, LEGS, P} from './morph.js';
import {O2} from './oxygen.js';
const O2_KG = O2.massKg;

const V3 = THREE.Vector3;
const std = (color, roughness = 0.6, metalness = 0) => new THREE.MeshStandardMaterial({color, roughness, metalness});
const ACCENT = new THREE.Color('#e3562a');

export function buildRobot() {
  const M = {
    petg: std('#ecebe6', 0.55),
    petgLid: std('#f4f3ef', 0.5),
    cf: std('#3a3e45', 0.5),
    wheel: std('#454b54', 0.55),
    tread: std('#25282c', 0.9),
    gear: std('#5b626c', 0.45, 0.2),
    servo: std('#24272b', 0.5),
    cover: std('#3a3e45', 0.5),
    bell: std('#1d2024', 0.35, 0.6),
    alu: std('#a9b0b9', 0.35, 0.8),
    red: std('#b8332a', 0.45, 0.3),
    prop: std('#202327', 0.45),
    n20: std('#c8ccd2', 0.35, 0.8),
    brass: std('#c9a24e', 0.35, 0.7),
    board: std('#2f6e4b', 0.6),
    boardBlue: std('#2b4f7a', 0.6),
    boardBlack: std('#1e2124', 0.6),
    sink: std('#8c939c', 0.4, 0.7),
    battery: std('#d9822b', 0.5),
    black: std('#1b1d20', 0.5),
    lens: std('#0e1013', 0.15, 0.3),
    roller: std('#b9bec5', 0.3, 0.8),
  };
  for (const k of ['servo', 'cover', 'gear', 'n20', 'bell', 'prop', 'lens', 'sink']) M[k].emissive = ACCENT.clone();
  const discMat = new THREE.MeshBasicMaterial({color: '#2a2e33', transparent: true, opacity: 0, depthWrite: false, side: THREE.DoubleSide});

  const root = new THREE.Group();
  const lift = new THREE.Group();
  root.add(lift);
  const parts = [];
  const ex = (obj, dir, k = 0) => {
    parts.push({obj, base: obj.position.clone(), dir: new V3(...dir), k});
    return obj;
  };
  const mesh = (geo, mat, parent, pos = [0, 0, 0]) => {
    const m = new THREE.Mesh(geo, mat);
    m.position.set(...pos);
    m.castShadow = true;
    m.receiveShadow = true;
    parent.add(m);
    return m;
  };
  const group = (parent, pos = [0, 0, 0]) => {
    const g = new THREE.Group();
    g.position.set(...pos);
    parent.add(g);
    return g;
  };
  const rbox = (w, h, d, r = 0.004) => new RoundedBoxGeometry(w, h, d, 3, Math.min(r, w / 2.01, h / 2.01, d / 2.01));
  const box = (w, h, d) => new THREE.BoxGeometry(w, h, d);
  const cylY = (r, h, n = 32) => new THREE.CylinderGeometry(r, r, h, n);
  const cylX = (r, h, n = 24) => cylY(r, h, n).rotateZ(Math.PI / 2);
  const cylZ = (r, h, n = 24) => cylY(r, h, n).rotateX(Math.PI / 2);
  const inst = (geo, mat, n, place, parent) => {
    const im = new THREE.InstancedMesh(geo, mat, n);
    const o = new THREE.Object3D();
    for (let i = 0; i < n; i++) {
      place(o, i);
      o.updateMatrix();
      im.setMatrixAt(i, o.matrix);
    }
    im.castShadow = true;
    im.receiveShadow = true;
    parent.add(im);
    return im;
  };
  const anchors = {};

  // ------------------------------------------------------------ chassis 360 x 130 x 110 mm
  const body = group(lift);
  const tray = mesh(rbox(0.36, 0.11, 0.13, 0.01), M.petg.clone(), body, [0, -0.02, 0]);
  const lid = ex(mesh(rbox(0.34, 0.012, 0.124, 0.005), M.petgLid.clone(), body, [0, 0.041, 0]), [0, 0.2, 0]);
  const shellMats = [tray.material, lid.material];
  // 4 short landing feet: the body kneels onto them; they are also the landing gear in flight
  const PAD = {x: 0.12, z: 0.07, depth: 0.22};
  const feet = [];
  for (const x of [-PAD.x, PAD.x])
    for (const z of [-PAD.z, PAD.z]) {
      const f = ex(group(body, [x, 0, z]), [0, -0.06, 0], 0.3);
      mesh(cylY(0.008, PAD.depth - 0.075 - 0.012, 16), M.cf, f, [0, -(0.075 + PAD.depth - 0.012) / 2, 0]);
      mesh(cylY(0.02, 0.012, 24), M.black, f, [0, -PAD.depth + 0.006, 0]);
      feet.push(f);
    }
  // hip outriggers to the yaw servos
  for (const fx of [-1, 1]) mesh(rbox(0.07, 0.012, 0.2, 0.004), M.petg, body, [fx * 0.2, -0.058, 0]);
  // PROPOSED MODULE: oxygen bottle in a latch cradle under the belly (between the landing feet), released by a servo
  const o2 = group(body, [0.0, -0.118, 0]);
  const o2Bottle = group(o2);
  mesh(cylY(0.034, 0.2, 24), M.alu, o2Bottle, [0, 0, 0]).rotation.z = Math.PI / 2;
  mesh(cylY(0.026, 0.02, 24), M.black, o2Bottle, [0.105, 0, 0]).rotation.z = Math.PI / 2; // valve end
  mesh(cylY(0.0355, 0.03, 24), new THREE.MeshStandardMaterial({color: '#2e7d5b', roughness: 0.6}), o2Bottle, [-0.04, 0, 0]).rotation.z = Math.PI / 2; // green band
  for (const x of [-0.07, 0.07]) mesh(rbox(0.018, 0.012, 0.09, 0.003), M.petg, o2, [x, 0.036, 0]); // cradle straps
  mesh(box(0.03, 0.026, 0.024), M.boardBlack, o2, [0, 0.052, 0]); // latch servo
  let o2On = true;
  const setO2 = (on) => {
    o2On = !!on;
    o2Bottle.visible = o2On;
  };
  anchors.chassis = [tray, [0.1, 0.03, 0.065]];
  anchors.o2 = [o2, [0, 0.0, 0.0]];
  anchors.feet = [feet[3], [0, -PAD.depth + 0.01, 0]];

  // electronics (real footprints)
  const battery = ex(mesh(rbox(0.155, 0.05, 0.048, 0.004), M.battery, body, [-0.05, -0.045, 0]), [-0.42, 0, 0], 0.3);
  mesh(box(0.12, 0.001, 0.035), M.black, battery, [0, 0.0255, 0]);
  anchors.battery = [battery, [-0.06, 0.025, 0]];
  const jetson = ex(group(body, [0.09, -0.068, 0]), [0, 0.12, 0], 0.2);
  mesh(box(0.1, 0.0016, 0.08), M.board, jetson);
  mesh(box(0.07, 0.006, 0.045), M.boardBlack, jetson, [0, 0.004, 0]);
  for (let i = 0; i < 12; i++) mesh(box(0.06, 0.02, 0.0018), M.sink, jetson, [0, 0.017, -0.0275 + i * 0.005]);
  anchors.jetson = [jetson, [0.0, 0.027, 0.03]];
  const pi = ex(group(body, [-0.07, -0.016, 0]), [0, 0.15, 0], 0.15);
  mesh(box(0.085, 0.0016, 0.056), M.board, pi);
  mesh(box(0.04, 0.012, 0.04), M.sink, pi, [0.005, 0.007, 0]);
  mesh(box(0.017, 0.013, 0.013), M.alu, pi, [-0.036, 0.007, -0.02]);
  mesh(box(0.017, 0.013, 0.013), M.alu, pi, [-0.036, 0.007, 0.0]);
  anchors.pi = [pi, [-0.03, 0.01, 0.02]];
  const pico = ex(group(body, [0.0, -0.012, -0.033]), [0, 0.17, 0], 0.18);
  mesh(box(0.051, 0.0016, 0.021), M.board, pico);
  mesh(box(0.007, 0.001, 0.007), M.black, pico, [0, 0.0013, 0]);
  anchors.pico = [pico, [0, 0.002, 0]];
  const fc = ex(group(body, [0.08, -0.03, 0]), [0, 0.22, 0], 0.25);
  for (let i = 0; i < 2; i++) mesh(box(0.036, 0.0016, 0.036), i ? M.boardBlack : M.boardBlue, fc, [0, i * 0.009, 0]);
  for (const [x, z] of [[-0.01525, -0.01525], [0.01525, -0.01525], [-0.01525, 0.01525], [0.01525, 0.01525]]) mesh(cylY(0.0015, 0.012, 8), M.brass, fc, [x, 0.005, z]);
  anchors.fc = [fc, [0, 0.01, 0]];
  const escs = [];
  LEGS.forEach(({fx, side}, i) => {
    const e = ex(mesh(box(0.062, 0.01, 0.028), M.boardBlue, body, [fx * 0.13, 0.017, side * 0.035]), [0, 0.12, 0], 0.1);
    escs.push(e);
    if (i === 0) anchors.esc = [e, [0, 0.005, 0]];
  });
  const lidars = [];
  const lidar = (parent) => {
    const l = group(parent);
    mesh(rbox(0.0386, 0.016, 0.0386, 0.003), M.black, l, [0, 0.008, 0]);
    mesh(cylY(0.018, 0.018, 32), M.black, l, [0, 0.025, 0]);
    mesh(cylY(0.0182, 0.006, 32), M.lens, l, [0, 0.026, 0]);
    return l;
  };
  // top LiDAR: flat, scans the horizontal plane
  lidars.push(lidar(ex(group(body, [-0.11, 0.047, 0]), [0, 0.28, 0], 0.4)));
  // front LiDAR: on its side on the nose, spin axis ACROSS the robot, so it scans the vertical plane through the
  // forward axis: floor ahead, obstacle faces, overhangs above, and the ground under/behind the robot
  const nose = ex(group(body, [0.2, 0.0, -0.04]), [0.16, 0, 0], 0.4);
  nose.rotation.x = Math.PI / 2;
  lidars.push(lidar(nose));
  anchors.lidar = [lidars[0], [0, 0.034, 0]];
  anchors.lidarF = [lidars[1], [0, 0.034, 0]];
  const cam = ex(group(body, [0.185, 0.005, 0.035]), [0.14, 0, 0], 0.3);
  mesh(box(0.0115, 0.024, 0.025), M.board, cam);
  mesh(cylX(0.0045, 0.006), M.lens, cam, [0.008, 0.003, 0]);
  anchors.camera = [cam, [0.011, 0.003, 0]];
  const gnss = ex(group(body, [-0.02, 0.047, 0.035]), [0, 0.32, 0], 0.45);
  mesh(cylY(0.003, 0.045, 8), M.cf, gnss, [0, 0.0225, 0]);
  mesh(rbox(0.025, 0.008, 0.025, 0.003), M.black, gnss, [0, 0.049, 0]);
  anchors.gnss = [gnss, [0, 0.053, 0]];

  // ------------------------------------------------------------ legs
  const ringGeo = new THREE.LatheGeometry(
    [[P.wheelIn, 0.02], [P.wheelR - 0.004, 0.02], [P.wheelR, 0.024], [P.wheelR, 0.056], [P.wheelR - 0.004, 0.06], [P.wheelIn, 0.06], [P.wheelIn, 0.02]].map(([r, y]) => new THREE.Vector2(r, y)),
    120,
  );
  const blade = (() => {
    const s = new THREE.Shape();
    s.moveTo(0.016, -0.008);
    s.bezierCurveTo(0.06, -0.019, 0.12, -0.016, P.propR, -0.005);
    s.lineTo(P.propR, 0.004);
    s.bezierCurveTo(0.12, 0.011, 0.06, 0.013, 0.016, 0.008);
    s.lineTo(0.016, -0.008);
    return new THREE.ExtrudeGeometry(s, {depth: 0.002, bevelEnabled: false}).rotateX(-Math.PI / 2);
  })();
  const toothGeo = box(0.007, 0.016, 0.0038);
  const ribGeo = box(0.004, 0.036, 0.0065);
  const servoGeo = rbox(0.04, 0.0405, 0.02, 0.002);
  const earGeo = box(0.054, 0.0025, 0.02);
  const legs = [];
  const PROP_DIR = [1, -1, -1, 1];
  const STRUT = [Math.PI, Math.PI + (2 * Math.PI) / 3, Math.PI - (2 * Math.PI) / 3];
  const servo = (parent, pos, rot) => {
    // 40 x 40.5 x 20 mm body with mounting ears, shaft on the +y face near one end
    const g = group(parent, pos);
    if (rot) g.rotation.set(...rot);
    mesh(servoGeo, M.servo, g);
    mesh(earGeo, M.servo, g, [0, 0.012, 0]);
    mesh(cylY(0.0125, 0.004, 28), M.alu, g, [0.01, 0.0225, 0]);
    mesh(cylY(0.003, 0.003, 12), M.brass, g, [0.01, 0.0255, 0]);
    return g;
  };
  LEGS.forEach(({fx, side}, li) => {
    const mir = group(lift, [fx * P.ax, 0, 0]);
    mir.scale.z = side;
    // servo A: hip yaw, shaft up on the yaw axis (horn centre at local x 0.01 of the servo -> shift by -0.01)
    const sA = ex(servo(mir, [-0.01, 0, P.zy - 0.0265], [Math.PI / 2, 0, 0]), [0, 0, -0.05], 0.15); // hip PITCH: shaft along +z
    // yaw stage
    const yaw = group(mir, [0, 0, P.zy]);
    const yawEx = ex(group(yaw), [0, 0, 0.07], 0.05);
    // servo cover: bracket from A's horn to B's body
    const cover = group(yawEx);
    mesh(rbox(0.05, 0.05, 0.004, 0.0015), M.cover, cover, [0, -0.005, 0.002]);
    mesh(rbox(0.05, 0.03, 0.004, 0.0015), M.cover, cover, [0, -0.01, P.zr - 0.012]);
    mesh(rbox(0.05, 0.03, 0.004, 0.0015), M.cover, cover, [0, -0.01, P.zr + 0.012]);
    // servo B: roll, shaft along +x on the roll axis
    const sB = ex(servo(yawEx, [-0.02, 0.01, P.zr], [0, 0, -Math.PI / 2]), [-0.07, 0, 0], 0.2);
    // roll stage: the arm
    const roll = group(yawEx, [0, 0, P.zr]);
    const arm = ex(group(roll), [0, 0, 0.12], 0.1);
    mesh(rbox(0.006, 0.03, 0.04, 0.002), M.cf, arm, [0.01, 0, 0.008]);
    mesh(rbox(0.016, 0.012, 0.03, 0.002), M.cf, arm, [0.006, 0, 0.03]);
    // arm beam runs BELOW the wheel to a fixed stem on the wheel axis (nothing fixed crosses the spinning parts)
    mesh(rbox(0.016, 0.064, 0.016, 0.003), M.cf, arm, [0, -0.028, 0.022]); // riser 16x16, X 14..30 mm from the roll axis (CAD)
    mesh(rbox(0.024, 0.016, P.L - 0.022, 0.004), M.cf, arm, [0, -0.052, 0.022 + (P.L - 0.022) / 2]); // beam, low enough for the N20 to sit on top
    const W = group(arm, [0, 0, P.L]);
    // ============ FIXED to the arm: end block, axle stem, bearing inner race, motor mount
    mesh(rbox(0.05, 0.016, 0.05, 0.004), M.cf, W, [0, -0.052, 0]);
    mesh(cylY(0.02, 0.056, 32), M.alu, W, [0, -0.016, 0]); // stem, y -0.044..0.012
    const lathe = (pts, n = 64) => new THREE.LatheGeometry(pts.map(([r, y]) => new THREE.Vector2(r, y)), n);
    const rect = (r0, r1, y0, y1) => lathe([[r0, y0], [r1, y0], [r1, y1], [r0, y1], [r0, y0]]);
    const bearing = mesh(rect(0.02, 0.0245, -0.0025, 0.0045), M.alu, W); // 6808 inner race (40 mm bore) - FIXED
    mesh(rect(0.0245, 0.0275, -0.0015, 0.0035), M.black, W); // balls / seal
    // MAD 5010 on top of the stem
    mesh(cylY(P.motorD / 2 - 0.002, 0.0035, 40), M.alu, W, [0, 0.0137, 0]);
    const motor = ex(group(W), [0, 0.2, 0], 0.3);
    const bell = mesh(cylY(P.motorD / 2, 0.0279, 48), M.bell, motor, [0, 0.0294, 0]);
    mesh(cylY(P.motorD / 2 + 0.0004, 0.006, 48), M.red, bell, [0, -0.006, 0]);
    mesh(cylY(0.012, 0.0013, 24), M.alu, bell, [0, 0.0146, 0]);
    // 14-inch tri-blade
    const blade = (() => {
      const s = new THREE.Shape();
      s.moveTo(0.016, -0.008);
      s.bezierCurveTo(0.06, -0.019, 0.12, -0.016, P.propR, -0.005);
      s.lineTo(P.propR, 0.004);
      s.bezierCurveTo(0.12, 0.011, 0.06, 0.013, 0.016, 0.008);
      s.lineTo(0.016, -0.008);
      return new THREE.ExtrudeGeometry(s, {depth: 0.002, bevelEnabled: false}).rotateX(-Math.PI / 2);
    })();
    const prop = ex(group(W, [0, 0.05, 0]), [0, 0.32, 0], 0.4);
    const propSpin = group(prop);
    mesh(cylY(0.015, 0.01, 24), M.prop, propSpin);
    for (let i = 0; i < 3; i++) {
      const b = group(propSpin);
      b.rotation.y = (i * 2 * Math.PI) / 3;
      mesh(blade, M.prop, b).rotation.x = 0.2;
    }
    const blur = new THREE.Mesh(new THREE.CircleGeometry(P.propR, 64).rotateX(-Math.PI / 2), new THREE.MeshBasicMaterial({color: '#2a2e33', transparent: true, opacity: 0, depthWrite: false, side: THREE.DoubleSide}));
    prop.add(blur);
    // ============ SPINNING = the wheel only (fidget spinner): bearing outer race -> hub + 120 T gear -> 3 spokes -> rim
    const wheel = ex(group(W), [0, 0.15, 0], 0.2);
    const wheelSpin = group(wheel);
    mesh(rect(0.0275, 0.031, -0.0035, 0.0055), M.alu, wheelSpin); // 6808 outer race (52 mm)
    mesh(rect(0.031, 0.056, -0.006, 0.002), M.wheel, wheelSpin); // hub disc
    // THE RIM IS THE GEAR: 150 internal teeth on the rim's lower edge (below the spokes); the N20 pinion meshes here
    mesh(rect(0.186, P.wheelR - 0.004, -0.008, 0.002), M.wheel, wheelSpin); // rim skirt carrying the teeth
    const hubGear = inst(box(0.007, 0.007, 0.0038), M.gear, 150, (o, i) => {
      const a = (i / 150) * Math.PI * 2;
      o.position.set(Math.sin(a) * 0.1825, -0.0045, Math.cos(a) * 0.1825);
      o.rotation.set(0, a, 0);
    }, wheelSpin);
    for (let k = 0; k < 3; k++) {
      // curved spokes (fidget-spinner arms) in the layer between the hub gear and the prop
      const a0 = (k * 2 * Math.PI) / 3;
      const pts = [0.045, 0.1, 0.15, 0.19].map((r, j) => {
        const a = a0 + j * 0.16;
        return new THREE.Vector3(Math.sin(a) * r, 0.007, Math.cos(a) * r);
      });
      mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(pts), 24, 0.0055, 10), M.wheel, wheelSpin);
    }
    const ring = mesh(lathe([[0.186, 0.002], [P.wheelR - 0.004, 0.002], [P.wheelR, 0.006], [P.wheelR, 0.056], [P.wheelR - 0.004, 0.06], [0.186, 0.06], [0.186, 0.002]], 120), M.wheel, wheelSpin);
    inst(box(0.004, 0.05, 0.0065), M.tread, 72, (o, i) => {
      const a = (i / 72) * Math.PI * 2;
      o.position.set(Math.sin(a) * (P.wheelR + 0.0015), 0.031, Math.cos(a) * (P.wheelR + 0.0015));
      o.rotation.set(0, a, 0);
    }, wheelSpin);
    // ============ N20 clamped to the arm beam; its 12 T pinion drives the 120 T hub gear (10:1)
    // N20 at the TOP of the arm (where the arm meets the rim, by the servos), on top of the beam;
    // its 15 T pinion meshes the rim's 150 internal teeth directly (10:1) - no belt, nothing to the hub
    const ZN = -(0.186 - 0.0186);
    const enc = ex(group(W, [0, 0.003, ZN]), [0, 0, -0.1], 0.25); // +3 mm for the encoder wires (CAD)
    mesh(rbox(0.012, 0.024, 0.01, 0.0015), M.n20, enc, [0, -0.03, 0]); // motor + gearbox
    mesh(cylY(0.0055, 0.005, 16), M.black, enc, [0, -0.0445, 0]); // encoder
    mesh(box(0.018, 0.005, 0.014), M.cf, enc, [0, -0.037, 0]); // clamp strap
    mesh(box(0.018, 0.005, 0.014), M.cf, enc, [0, -0.023, 0]); // clamp strap
    mesh(cylY(0.0015, 0.014, 8), M.alu, enc, [0, -0.011, 0]); // shaft
    const pinion = group(enc, [0, -0.0045, 0]); // 15 T pinion
    mesh(cylY(0.0158, 0.007, 24), M.gear, pinion);
    inst(box(0.006, 0.007, 0.0038), M.gear, 15, (o, i) => {
      const a = (i / 15) * Math.PI * 2;
      o.position.set(Math.sin(a) * 0.0172, 0, Math.cos(a) * 0.0172);
      o.rotation.set(0, a, 0);
    }, pinion);
    legs.push({mir, yaw, roll, W, wheelSpin, pinion, propSpin, bell, blur, dir: PROP_DIR[li], prop, sA, sB, enc, motor});
    if (li === 0) {
      anchors.servoA = [sA, [0.01, 0.0, -0.01]];
      anchors.servoB = [sB, [0, 0.0, 0.01]];
      anchors.cover = [cover, [0, -0.02, 0.0]];
      anchors.arm = [arm, [0, 0.008, 0.12]];
      anchors.wheel = [ring, [0, 0.031, -P.wheelR]];
      anchors.bearing = [bearing, [0.022, 0.004, 0]];
      anchors.ringgear = [wheelSpin, [0.13, -0.0045, 0.13]];
      anchors.motor = [bell, [0, 0.014, 0]];
      anchors.prop = [prop, [0.11, 0.003, 0.05]];
      anchors.enc = [enc, [0, -0.02, 0]];
    }
  });
  const footPts = feet.map((f) => f.position.clone().setY(-PAD.depth));

  // ------------------------------------------------------------ pose (joints, spins, explode, highlight, x-ray)
  const hl = {servo: [M.servo, M.cover], gear: [M.gear, M.n20], air: [M.bell, M.prop], ai: [M.lens, M.sink]};
  const pose = (S, o = {}) => {
    const e = o.explode ?? 0;
    lift.position.y = e * 0.38;
    S.legs.forEach((l, i) => {
      const g = legs[i];
      g.yaw.rotation.z = l.j1 * D2R; // J1 = hip pitch (fore/aft swing)
      g.roll.rotation.x = l.j2 * D2R;
      g.wheelSpin.rotation.y = -l.wheel;
      g.pinion.rotation.y = -l.wheel * P.gear; // internal gear: same direction as the rim
      g.propSpin.rotation.y = g.dir * l.spin;
      g.bell.rotation.y = g.dir * l.spin;
      g.blur.material.opacity = Math.min(0.32, l.thr * 0.6);
    });
    for (const p of parts) {
      const k = Math.min(1, Math.max(0, (e - p.k * 0.5) / 0.5));
      p.obj.position.copy(p.base).addScaledVector(p.dir, k * k * (3 - 2 * k));
    }
    for (const [key, mats] of Object.entries(hl)) for (const m of mats) m.emissiveIntensity = (o.hl?.[key] ?? 0) * 0.55;
    const xr = o.xray ?? 0;
    for (const m of shellMats) {
      if (m.transparent !== xr > 0.01) m.needsUpdate = true;
      m.transparent = xr > 0.01;
      m.opacity = 1 - 0.85 * xr;
      m.depthWrite = xr < 0.5;
    }
  };

  // ------------------------------------------------------------ geometry queries (world space, after updateMatrixWorld)
  const c = new V3();
  const a = new V3();
  const wheelLow = (i) => {
    const W = legs[i].W;
    c.set(0, P.wheelMid, 0);
    W.localToWorld(c);
    a.set(0, 1, 0).transformDirection(W.matrixWorld);
    const s = Math.sqrt(Math.max(0, 1 - a.y * a.y));
    // lowest point of the tyre: centre, R along the in-plane down direction, half the width along the axis
    const d = new V3(0, -1, 0).addScaledVector(a, a.y);
    if (d.lengthSq() > 1e-9) d.normalize();
    const p = c.clone().addScaledVector(d, P.wheelR);
    p.y = c.y - P.wheelR * s - (P.wheelW / 2) * Math.abs(a.y);
    return {y: p.y, point: p, centre: c.clone(), axis: a.clone()};
  };
  const footLow = (k) => body.localToWorld(footPts[k].clone());
  const skidLow = () => Math.min(...[0, 1, 2, 3].map((k) => footLow(k).y));
  // every support point (4 tyres + 4 feet), each tagged front/rear
  const supports = () => [
    ...[0, 1, 2, 3].map((i) => ({...wheelLow(i), front: LEGS[i].fx > 0, wheel: i})),
    ...[0, 1, 2, 3].map((k) => {
      const p = footLow(k);
      return {y: p.y, point: p, front: footPts[k].x > 0, wheel: -1};
    }),
  ];
  const rollAxis = (i) => {
    const r = legs[i].roll;
    return {o: r.localToWorld(new V3()), a: new V3(1, 0, 0).transformDirection(r.matrixWorld)};
  };
  const propCentre = (i) => legs[i].prop.localToWorld(new V3());

  // points on the tyre's lower half, both tread edges (world): the terrain contact samples
  const tyreArc = (i, n = 13) => {
    const W = legs[i].W;
    const c = W.localToWorld(new V3(0, P.wheelMid, 0));
    const ax = new V3(0, 1, 0).transformDirection(W.matrixWorld);
    const pts = [];
    if (Math.abs(ax.y) > 0.9) {
      // wheel lying flat (thruster pose): its lowest tread edge all round
      const lo = c.clone().addScaledVector(ax, -Math.sign(ax.y) * (P.wheelW / 2));
      const u = new V3(1, 0, 0).addScaledVector(ax, -ax.x).normalize();
      const v = new V3().crossVectors(ax, u);
      for (let k = 0; k < 12; k++) {
        const th = (k / 12) * Math.PI * 2;
        pts.push(lo.clone().addScaledVector(u, P.wheelR * Math.cos(th)).addScaledVector(v, P.wheelR * Math.sin(th)));
      }
      return pts;
    }
    const d = new V3(0, -1, 0).addScaledVector(ax, ax.y).normalize();
    const t = new V3().crossVectors(ax, d).normalize();
    for (let k = 0; k < n; k++) {
      const th = ((-80 + (160 * k) / (n - 1)) * Math.PI) / 180;
      const p = c.clone().addScaledVector(d, P.wheelR * Math.cos(th)).addScaledVector(t, P.wheelR * Math.sin(th));
      pts.push(p.clone().addScaledVector(ax, P.wheelW / 2), p.addScaledVector(ax, -P.wheelW / 2));
    }
    return pts;
  };
  const footPoints = () => [0, 1, 2, 3].map((k) => footLow(k));
  const pitchAxis = (i) => ({o: legs[i].yaw.localToWorld(new V3()), a: new V3(0, 0, 1).transformDirection(legs[i].yaw.matrixWorld)});
  // mass parts for the centre of gravity: body + electronics at the tray, each arm at 0.8 of roll axis → wheel
  const cgParts = () => [
    {p: tray.localToWorld(new V3()), m: P.mass - 4 * P.armMass},
    ...(o2On ? [{p: o2.localToWorld(new V3()), m: O2_KG}] : []),
    ...legs.map((_, i) => ({p: rollAxis(i).o.lerp(wheelLow(i).centre, 0.8), m: P.armMass})),
  ];
  // per-component highlight: each component's meshes get their own material the first time it glows
  const glowObjs = {
    o2: [o2], lidar: [lidars[0]], lidarF: [lidars[1]], camera: [cam], jetson: [jetson], pi: [pi], pico: [pico], fc: [fc], gnss: [gnss], battery: [battery], esc: escs,
    enc: legs.map((g) => g.enc), servoA: legs.map((g) => g.sA), servoB: legs.map((g) => g.sB), motor: legs.map((g) => g.motor), prop: legs.map((g) => g.prop),
  };
  const glowMats = new Map();
  const glow = (key, a) => {
    let mats = glowMats.get(key);
    if (!mats) {
      mats = [];
      for (const o of glowObjs[key] ?? [])
        o.traverse((m) => {
          if (!m.isMesh || !m.material.isMeshStandardMaterial) return;
          m.material = m.material.clone();
          m.material.emissive = ACCENT.clone();
          mats.push(m.material);
        });
      glowMats.set(key, mats);
    }
    for (const m of mats) m.emissiveIntensity = a * 0.6;
  };

  return {setO2, payloadKg: () => (o2On ? O2_KG : 0), root, lift, pose, anchors, wheelLow, skidLow, supports, rollAxis, propCentre, legs, tyreArc, footPoints, pitchAxis, cgParts, glow, glowKeys: Object.keys(glowObjs)};
}
