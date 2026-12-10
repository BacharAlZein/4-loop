// v3.1 realism layer (N key). Pure functions, no three.js.
// With realism OFF the sim is the ideal v3.0 world: no noise, no wind, no false alarm.
// With realism ON every random term comes from a seeded stream, so the same seed gives the same run.
// The physics models (ground effect, battery OCV curve, radio path loss, GNSS availability, EKF covariance) run in
// both modes: they are models of the world, not noise. Only the random draws and the disturbances are switched.
//
// Every new number lives in REAL below with a tag: [A] assumption to confirm, [S] taken from a published source.
// The page lists REAL in its info panel (I key) and PROJECT_KNOWLEDGE.md repeats it.

// mulberry32: small, fast, good enough for simulation noise
export const mulberry = (seed) => () => {
  seed |= 0;
  seed = (seed + 0x6d2b79f5) | 0;
  let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
  t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
  return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
};
// independent sub-seed per stream (so a change in one subsystem never shifts the draws of another)
const mix = (seed, k) => {
  let h = (seed ^ Math.imul(k + 1, 0x9e3779b1)) | 0;
  h = Math.imul(h ^ (h >>> 16), 0x85ebca6b);
  h = Math.imul(h ^ (h >>> 13), 0xc2b2ae35);
  return (h ^ (h >>> 16)) >>> 0;
};
// standard normal from a uniform stream (Box-Muller)
export const gauss = (r) => {
  const u = Math.max(1e-12, r());
  return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * r());
};

export const STREAMS = ['lidar', 'gnss', 'odo', 'wind', 'event', 'comms', 'batt', 'evid'];

// realism = {on, seed}; returns the per-run random streams (null streams when off: callers must check .on)
export function createRealism({on, seed}) {
  const R = {on: !!on, seed: seed >>> 0};
  STREAMS.forEach((name, k) => {
    R[name] = mulberry(mix(seed >>> 0, k));
  });
  return R;
}

export const newSeed = () => (Math.random() * 1e6) | 0; // a fresh seed for the G key (the run itself is seeded)

// every new number in v3.1. tag: 'A' assumption, 'S' from the source in src. Grouped for the info panel.
export const REAL = {
  // ---- item 2: LiDAR
  lidarSigma: {v: 0.02, u: 'm', tag: 'A', what: 'LiDAR range noise σ (Gaussian)', src: 'sim-to-real LiDAR study, arXiv 2303.01899 (σ = 2 cm); to be replaced by the YDLIDAR T-mini Plus datasheet accuracy'},
  lidarDrop0: {v: 0.01, u: '', tag: 'A', what: 'LiDAR beam dropout in clear air', src: 'assumed'},
  lidarDropK: {v: 0.6, u: '', tag: 'A', what: 'extra dropout per unit smoke density (p = p0 + k·smoke)', src: 'shape from ALDUS / LiDAR-in-smoke work, arXiv 2105.04193; value assumed'},
  lidarMedian: {v: 5, u: 'beams', tag: 'S', what: 'median filter on the front scan before the rules', src: 'ROS laser_filters LaserScanMedianFilter (standard scan pre-filter)'},
  slowScan: {v: 0.8, u: '', tag: 'A', what: 'valid-return fraction below which the robot slows to 0.5 m/s', src: 'assumed'},
  // ---- item 3: GNSS + EKF
  gnssCep: {v: 1.5, u: 'm', tag: 'A', what: 'GNSS horizontal σ per unit HDOP (M10-class receiver in the open)', src: 'u-blox M10 class CEP ≈ 1.5 m; HGLRC M100-5883 datasheet to confirm'},
  windowReach: {v: 1.2, u: 'm', tag: 'A', what: 'indoor distance from a window / doorway where a degraded fix survives', src: 'assumed'},
  odoWalk: {v: 0.1, u: 'm/√m', tag: 'A', what: 'wheel-odometry random walk, σ = k·√distance (slip on dust and rubble)', src: 'assumed'},
  gyroWalk: {v: 0.5, u: '°/√s', tag: 'A', what: 'heading random walk without a compass fix (steel and rebar indoors)', src: 'assumed'},
  frameFix: {v: 0.05, u: 'm', tag: 'A', what: 'position σ after the LiDAR passes the doorway / window frame (the report origin)', src: 'assumed'},
  wallFix: {v: 0.05, u: 'm', tag: 'A', what: 'cross-track σ when the top LiDAR sees both corridor walls', src: 'assumed'},
  flightDrift: {v: 0.04, u: 'm/s', tag: 'A', what: 'along-track σ growth in flight (IMU + LiDAR, no wheel odometry)', src: 'assumed'},
  // ---- item 4: battery
  capMah: {v: 5000, u: 'mAh', tag: 'A', what: '6S pack capacity', src: 'assumed (pack size ≈155×48×50 mm from the report fits a 6S 5000 mAh); confirm with the pack label'},
  rInt: {v: 0.02, u: 'Ω', tag: 'A', what: 'pack internal resistance (6 cells × ≈3 mΩ + leads)', src: 'assumed until the thrust/battery test (elec-1)'},
  reserve: {v: 0.2, u: 'SoC', tag: 'A', what: 'land-now reserve', src: 'assumed (common LiPo practice: land with 20 % or more)'},
  socStart: {v: [0.9, 1.0], u: 'SoC', tag: 'A', what: 'charge at dispatch (random per trial)', src: 'assumed'},
  health: {v: [0.9, 1.0], u: '', tag: 'A', what: 'pack state of health: capacity factor (random per trial)', src: 'assumed'},
  ocv: {v: 'table', u: 'V/cell', tag: 'A', what: 'OCV(SoC): generic LiPo resting-voltage table, 3.27 V (0 %) … 4.20 V (100 %)', src: 'generic hobby LiPo table; Thevenin model V = OCV − I·R: arXiv 2109.04741'},
  // ---- item 5: wind
  windMean: {v: 3.0, u: 'm/s', tag: 'A', what: 'steady wind across the façade', src: 'assumed (light breeze)'},
  windSigma: {v: 1.5, u: 'm/s', tag: 'A', what: 'gust σ (first-order low-pass filtered white noise)', src: 'Dryden-style shaping filter (MathWorks / Wikipedia); for hover only "filtered gust noise"'},
  windTau: {v: 2.0, u: 's', tag: 'A', what: 'gust filter time constant', src: 'assumed'},
  cdA: {v: 0.12, u: 'm²', tag: 'A', what: 'side drag area × Cd (body + 4 wheel rings edge-on)', src: 'assumed from the CAD envelope'},
  kpLat: {v: 2.0, u: '1/s²', tag: 'A', what: 'lateral position loop gain (P), with D = 2.8 1/s and I = 0.6 1/s³', src: 'assumed'},
  tiltMax: {v: 25, u: '°', tag: 'A', what: 'max tilt the position loop may command', src: 'assumed (typical multirotor limit)'},
  sillMargin: {v: 0.05, u: 'm', tag: 'A', what: 'clearance needed to the window frame and the sill when crossing it', src: 'assumed'},
  // ---- item 6: ground effect
  geClamp: {v: 1.33, u: '', tag: 'A', what: 'cap on T_IGE/T_OGE (the formula is not valid below z ≈ R/2)', src: 'Cheeseman–Bennett T_IGE/T_OGE = 1/(1 − (R/4z)²) [S]; cap assumed'},
  // ---- item 7: false positive
  fpConf: {v: 0.82, u: '', tag: 'A', what: 'person-detector score on the decoy (coat on rubble)', src: 'scenario value (one false positive per run)'},
  // ---- item 8: radio
  txDbm: {v: 19, u: 'dBm', tag: 'A', what: 'Pi 5 Wi-Fi transmit power (2.4 GHz)', src: 'assumed, CYW43455 class'},
  antDbi: {v: 7, u: 'dBi', tag: 'A', what: 'antenna gains, robot + base together', src: 'assumed'},
  rxMin: {v: -85, u: 'dBm', tag: 'A', what: 'link threshold (lowest usable rate)', src: 'assumed'},
  wallDb: {v: 6.9, u: 'dB', tag: 'S', what: 'loss per heavy wall / rubble crossed', src: 'COST 231 multi-wall model (heavy wall 6.9 dB, fitted at 1.8 GHz; used here at 2.4 GHz)'},
  floorDb: {v: 18.3, u: 'dB', tag: 'S', what: 'loss for the first floor crossed, then ×n^((n+2)/(n+1) − 0.46) for n floors', src: 'COST 231 multi-wall model (Lf = 18.3 dB, b = 0.46)'},
  basePos: {v: [-15.5, 2.0, -3.0], u: 'm', tag: 'A', what: 'base station (operator) on a 2 m mast in the street, 8 m out from the door, 3 m to the side', src: 'assumed'},
  shadowDb: {v: 4, u: 'dB', tag: 'A', what: 'slow fading σ (realism ON)', src: 'assumed (indoor log-normal shadowing is 3–8 dB)'},
  // ---- item 9: victim evidence (thermal, CO2, mic = PROPOSED hardware)
  co2Gate: {v: 2000, u: 'ppm', tag: 'S', what: 'CO2 level that counts as a breathing person nearby', src: 'RoboCup Rescue threshold (Warwick Mobile Robotics); CO2 + thermal + mic under rubble: PMC5877370'},
  bodyDT: {v: 8, u: 'K', tag: 'A', what: 'skin-to-ambient contrast a thermal camera sees (less near the fire)', src: 'assumed'},
  thermSigma: {v: 1.0, u: 'K', tag: 'A', what: 'thermal reading noise on the body-to-background contrast', src: 'assumed (small LWIR module, e.g. 80×60 class)'},
  co2Rise: {v: {V1: 1900, V2: 2400, V3: 3300, FP: 0}, u: 'ppm', tag: 'A', what: 'CO2 above 420 ppm background next to each victim (more in a closed pocket)', src: 'assumed from the scene: V1 in a rubble pocket, V2 behind a wall, V3 in a closed closet'},
  co2Fire: {v: 1500, u: 'ppm', tag: 'A', what: 'extra CO2 from the fire, × local smoke density (a confounder)', src: 'assumed'},
  co2Acc: {v: [40, 0.05], u: 'ppm, of reading', tag: 'S', what: 'CO2 sensor accuracy ±(40 ppm + 5 %), used as 1 σ', src: 'Sensirion SCD41 datasheet (proposed part)'},
  voiceDb: {v: 60, u: 'dB SPL @1 m', tag: 'A', what: 'a conscious victim calling / tapping', src: 'assumed (normal speech ≈ 60 dB at 1 m)'},
  noiseDb: {v: [35, 55], u: 'dB SPL', tag: 'A', what: 'background noise at the robot: quiet rubble … next to the fire', src: 'assumed'},
  evWeights: {v: {cam: 0.4, therm: 0.25, co2: 0.2, mic: 0.15}, u: '', tag: 'A', what: 'weights of camera / thermal / CO2 / mic in the evidence score', src: 'assumed'},
  evGate: {v: 0.6, u: '', tag: 'A', what: 'evidence score that confirms a person', src: 'assumed'},
  // ---- item 10: report
  dispatchClock: {v: 14 * 60, u: 'min', tag: 'A', what: 'local time the robot is dispatched (14:00)', src: 'scenario value'},
  dispatchDate: {v: '15/12', u: '', tag: 'A', what: 'date shown on the INSARAG-style report', src: 'scenario value (defence day)'},
  // ---- item 11: batch
  trials: {v: 100, u: '', tag: 'A', what: 'trials per batch (seed, seed+1, …)', src: 'Wilson score interval, 95 %: standard reliability reporting'},
  timeLimit: {v: 900, u: 's', tag: 'A', what: 'mission time limit per trial', src: 'assumed'},
};
