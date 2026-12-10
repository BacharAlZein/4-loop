// v3.1 item 10: the final report in INSARAG marking style (INSARAG Guidelines, Vol. III, victim and structure
// marking [S]): live victims L-1, L-2 … and deceased D-1 … numbered in the order found, the floor as G (ground) /
// 1 / 2 / 3, the location from the entry door, the hazards met, and the time. The robot only reports; the
// rescue team writes the marks on the building.
import {REAL} from './realism.js';

const fl = (f) => (f === 0 ? 'G' : String(f));
const hhmm = (sec) => {
  const t = REAL.dispatchClock.v + sec / 60; // minutes since 00:00
  const h = Math.floor(t / 60) % 24;
  const m = Math.floor(t % 60);
  return `${String(h).padStart(2, '0')}${String(m).padStart(2, '0')}`;
};

export function insarag(S) {
  const lines = [];
  const R = S.report || {};
  const vic = S.victims || [];
  const live = vic.filter((v) => v.moving !== false);
  const dead = vic.filter((v) => v.moving === false);
  lines.push(`WORKSITE A · 4 STOREYS · ROBOT MORPHOBOT-1 · ${REAL.dispatchDate.v} ${hhmm(0)}–${hhmm(S.mT)}h · ${R.fail ? 'SEARCH INCOMPLETE' : 'SEARCH COMPLETE'}`);
  lines.push(`VICTIMS L-${live.length} D-${dead.length}`);
  live.forEach((v, i) => {
    const ev = v.ev ? ` · EVID ${v.ev.score.toFixed(2)}${v.ev.ok ? '' : ' (WEAK)'}` : '';
    const o2 = v.id === 'V3' && S.o2?.state === 'delivered' ? ' · O2 LEFT' : '';
    lines.push(`L-${i + 1} FL ${fl(v.floor)} · ${v.distDoor.toFixed(1)} ± ${v.err.toFixed(1)} m IN FROM DOOR · CONSCIOUS · ${hhmm(v.t)}h${ev}${o2}`);
  });
  const hz = [];
  if (S.learned?.fire) hz.push('FIRE FL 3');
  if (S.learned?.fire || (S.sensors?.baro && S.heat > 0.1)) hz.push('SMOKE FL 2–3');
  if (S.learned?.stairs) hz.push('STAIRS COLLAPSED');
  if (S.crouchSpan) hz.push('LOW BEAM FL G');
  if ((S.log || []).some((l) => /HOLE [AB] in the ceiling/.test(l.text))) hz.push('SLAB HOLES FL 2');
  hz.push('PARTIAL COLLAPSE');
  lines.push(`HAZARDS: ${hz.join(' · ')}`);
  const fp = S.fpLog?.length || 0;
  const c = S.comms;
  const link = c && c.rssi !== null ? ` · LINK LOST ×${c.downs}${c.queue.length ? ` · ${c.queue.length} REPORT${c.queue.length > 1 ? 'S' : ''} QUEUED` : ''}` : '';
  lines.push(`FALSE ALARMS REJECTED ${fp}${link}${R.fail ? ` · STOP: ${R.fail}` : ''}`);
  return lines;
}
