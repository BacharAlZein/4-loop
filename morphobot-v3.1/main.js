// Multi-Modal Morphobot v3.1: earthquake + gas-fire rescue in a five-storey block, with the realism layer (N key):
// seeded sensor noise, GNSS loss, battery sag, wind, ground effect, false alarms, radio loss, and the 100-trial batch.
// The same bundle runs as the page (window) and as a batch worker (no document): see batch.js.
import {run} from './page.js';
import {workerMain} from './batch.js';

if (typeof document === 'undefined') workerMain();
else run();
