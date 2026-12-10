// v3.1 item 9: victim evidence = camera + thermal + CO2 + microphone.
// THERMAL CAMERA, CO2 SENSOR AND MICROPHONE ARE PROPOSED HARDWARE (not in the FYP1 build or budget).
// Each sensor gives a 0..1 score; the evidence score is their weighted sum (REAL.evWeights) and a person is
// confirmed at REAL.evGate. CO2 narrows the area, thermal confirms the spot (Sensors 2018 pilot study, PMC5877370).
// The fire is a confounder: it raises CO2 and the background temperature, and drowns the microphone.
import {REAL} from './realism.js';
import {heatAt, smokeDensity} from './fire.js';
import {gauss} from './realism.js';

const sm = (x) => (x <= 0 ? 0 : x >= 1 ? 1 : x * x * (3 - 2 * x));

// spot: {id, x, y, z} where the robot is looking (y = floor height); cam = camera person score; d = range (m)
export function evidence(spot, cam, d, T, r) {
  const n = (s) => (r ? s * gauss(r) : 0);
  const heat = heatAt(spot.x, spot.y + 0.5, spot.z, T);
  const smoke = smokeDensity(spot.x, spot.y + 0.5, spot.z, T);
  const person = spot.id !== 'FP';
  // thermal: skin is ~8 K over the background; near the fire the background is hot, so the contrast shrinks
  const dT = (person ? REAL.bodyDT.v * (1 - 0.8 * heat) : 0.3) + n(REAL.thermSigma.v);
  const therm = sm((dT - 1.5) / 4);
  // CO2: background 420 ppm + breathing build-up + fire
  const ppm0 = 420 + (REAL.co2Rise.v[spot.id] ?? 0) + REAL.co2Fire.v * smoke;
  const [a, b] = REAL.co2Acc.v;
  const ppm = ppm0 + n(a + b * ppm0);
  const co2 = ppm >= REAL.co2Gate.v ? 1 : sm((ppm - 800) / (REAL.co2Gate.v - 800)) * 0.6;
  // microphone: voice SNR at the robot
  const [nq, nf] = REAL.noiseDb.v;
  const noise = nq + (nf - nq) * Math.min(1, heat * 3 + smoke * 0.3);
  const snr = (person ? REAL.voiceDb.v - 20 * Math.log10(Math.max(d, 1)) : -20) - noise + n(3);
  const mic = sm((snr - 3) / 12);
  const w = REAL.evWeights.v;
  const score = w.cam * cam + w.therm * therm + w.co2 * co2 + w.mic * mic;
  return {cam, therm, co2, mic, dT, ppm, snr, score, ok: score >= REAL.evGate.v};
}
