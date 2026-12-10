// The oxygen delivery module: a PROPOSED addition to the robot (not in the current hardware): a bottle in a latch
// cradle under the body, released by a servo. It weighs MASS_KG [A]: the hover throttle, the battery draw and the
// balance all feel it until it is released at the victim.
import {RULES, VICTIMS} from './building.js';
import {P} from './morph.js';

export const O2 = {massKg: 0.8 /* [A] 0.35 L composite cylinder + regulator + cradle */, minReach: 1.0, maxReach: 1.6};

export const createOxygen = () => ({state: 'carried'});

// extra thrust the legs must make while carrying it: throttle scales with the square root of the thrust
export const hoverScale = (O) => (O.state === 'carried' ? Math.sqrt((P.mass + O2.massKg) / P.mass) : 1);
export const payloadKg = (O) => (O.state === 'carried' ? O2.massKg : 0);

// release is refused anywhere but next to victim V3 (never dropped in a corridor): carried, the right victim on the
// right floor, the camera sure it is a person, and the robot within reach: it stops with its front tyres 0.15 m short of
// the victim's legs (they start 0.62 m in front of the torso) and the cradle's release arm slides the bottle forward
export function canRelease(O, {x, floor, personConf, victimId}) {
  if (O.state !== 'carried') return false;
  const v = VICTIMS[2];
  if (victimId !== v.id || floor !== v.floor || personConf < RULES.personGate) return false;
  const d = v.x - x;
  return d >= O2.minReach && d <= O2.maxReach;
}
export function release(O, s) {
  if (!canRelease(O, s)) return false;
  O.state = 'delivered';
  return true;
}
