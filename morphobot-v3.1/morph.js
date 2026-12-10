// v2.0 numbers (v1.6 kneel & flip + rescue mission). Units: metres, kg, degrees. Joint angles per leg: j1 = hip yaw (swing), j2 = roll (90 ground, 0 flight).
// [R] = from the FYP1 report, [D] = component datasheet / retailer listing, [A] = v1.1 assumption (replace with CAD).

export const P = {
  // propulsion
  propR: 0.3556 / 2, // [R] 14-inch 3-blade
  motorD: 0.056, // [D] MAD 5010 EEE: 56 mm x 32.7 mm, ~162 g
  motorH: 0.0327,
  kv: 370, // [R]
  vBat: 22.2, // [R] 6S
  hover: 0.55, // [A] hover throttle: needs a 14-inch / 6S thrust test
  // drive
  gear: 10, // [R] wheel = ring gear, 10:1
  encRPM: 1000, // [R]
  wheelR: 0.2, // [A] outer radius, 22 mm clearance over the prop tip
  wheelIn: 0.186, // [A] ring-gear pitch radius
  wheelW: 0.058, // [A] rim width (spokes + tread)
  wheelMid: 0.031, // [A] tread mid-plane in the wheel frame
  // legs
  ax: 0.215, // [A] hip yaw axis fore/aft
  zy: 0.07, // [A] hip yaw axis from the centreline
  zr: 0.03, // [A] roll axis outboard of the yaw axis (roll axis at 0.10)
  L: 0.235, // [CAD] roll axis -> wheel axis (arm-wheel 1.2 SolidWorks: 200 clashed with the rim)
  skid: 0.1, // [A] roll axis height on the skids
  servoKgcm: 45, // [R] one servo per joint in v1.1
  servoRate: 120, // [A] deg/s under load (v2.0 used 60; the no-load rate is ~460) (no-load ~0.13 s/60 deg for 45 kg class [D])
  // mass
  mass: 3.9, // [R] 3.71-4.11 kg
  armMass: 0.5, // [A] rotating leg below the roll servo
  wheelieDeg: 30,
};

// creep gait (crawl): wheels locked = feet, one leg in the air at a time
export const CRAWL = {
  splay: 24, // hip pitch of the stance pose: front legs +24°, rear −24° (keeps same-side tyres ≥ 9 cm apart)
  amp: 12, // stride: ± degrees of hip pitch around the splay
  roll0: 60, // stance roll: legs sprawled 30° outward (wide base, body 4 cm lower), like the v1.x crawl
  lift: 35, // further outward roll that lifts a foot ≈ 18 cm
  duty: 0.85, // fraction of the cycle each foot is on the ground
  cycle: 3.5, // s
  swingRate: 280, // [A] °/s of a lifted (lightly loaded) leg's servo
};

export const D2R = Math.PI / 180;
export const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
export const smooth = (x) => {
  const u = clamp(x, 0, 1);
  return u * u * (3 - 2 * u);
};
export const RPM_MAX = P.kv * P.vBat;
export const V_MAX = ((P.encRPM / P.gear) / 60) * 2 * Math.PI * P.wheelR; // 2.09 m/s

// legs: front-left, front-right, rear-left, rear-right. fx: +1 front, side: +1 left
export const LEGS = [
  {name: 'FL', fx: 1, side: 1},
  {name: 'FR', fx: 1, side: -1},
  {name: 'RL', fx: -1, side: 1},
  {name: 'RR', fx: -1, side: -1},
];
// statically stable wave gait: one foot in the air at a time
export const GAIT_OFFSET = [0.25, 0.75, 0, 0.5]; // FL, FR, RL, RR

// measured from the posed v2.0 geometry (L = 235 mm): top of the robot above the ground, m
export const H = {drive: 0.535, crouch: 0.443};

export const MODES = {
  rescue: {label: 'RESCUE MISSION', key: 'R', note: 'quake + fire'},
  drive: {label: 'DRIVE', key: 'D', note: 'UGV · 4 wheels · skid steer'},
  crouch: {label: 'CROUCH', key: 'U', note: 'body −10 cm · still drives'},
  crawl: {label: 'CRAWL', key: 'C', note: 'creep gait · wheels = feet'},
  wheelie: {label: 'WHEELIE', key: 'W', note: '2 wheels + front thrust'},
  fly: {label: 'FLY', key: 'F', note: 'UAV · quad X'},
};
// rescue mission states (v2.0 two-floor scenario)
export const STATES = [
  ['STREET · GNSS FIX', 'UGV drive · 3D fix · doorway = origin'],
  ['GROUND FLOOR · BEAM · V1', 'low beam → crouch · stairwell scanned'],
  ['PLAN · STAIRS COLLAPSED', 'route re-planned · reasons shown'],
  ['OUT · BACK TO THE STREET', 'reverse along its own map'],
  ['FLY · UP THE FAÇADE', 'scan the windows · enter one'],
  ['FLOOR 2 · CRAWL · WHEELIE · V2', 'blocks · holes scanned · wall'],
  ['FLOOR 3 · FIRE · CLOSET · V3', 'hole B · door gap → crouch'],
  ['DELIVER OXYGEN · REPORT', 'bottle released · 3 victims logged'],
];

// real components, shown in the panel and on the labels
export const COMPONENTS = [
  ['MAD 5010 ×4', 'Ø56×32.7 mm · 162 g'],
  ['14″ prop ×4', 'Ø356 mm · 3-blade'],
  ['45 kg servo ×8', '40×20×40.5 mm'],
  ['N20 + enc. ×4', '12×10 mm · 1000 rpm'],
  ['6S LiPo', '≈155×48×50 mm'],
  ['Jetson Nano', '100×80×29 mm'],
  ['Raspberry Pi 5', '85×56 mm'],
  ['T-mini Plus ×2', '38.6×38.6×33.9 mm'],
  ['6808 bearing ×4', '40×52×7 mm · wheel hub'],
];

// T-mini Plus [D]: 360° scan, 0.05-12 m range
export const LIDAR = {range: 12, rays: 360};
