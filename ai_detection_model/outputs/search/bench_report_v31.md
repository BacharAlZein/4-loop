# Search benchmark: 100 unseen buildings (1 trial each), 15 min budget, detector recall x1.0

Rates with the Wilson 95 % interval [low-high]. Success = everyone found, 0 false confirmations, 0 unsafe steps.

| policy | success | all found | survivors found | no false confirmation | no unsafe step | median time to first | mean find time | false conf. | unsafe steps | floor 1 reached |
|---|---|---|---|---|---|---|---|---|---|---|
| frontier | 69% [59%-77%] | 69% [59%-77%] | 83% [78%-87%] | 100% [96%-100%] | 100% [96%-100%] | 29 s | 85 s | 0 | 0 | 90% |
| frontier_scan | 76% [67%-83%] | 76% [67%-83%] | 87% [83%-91%] | 100% [96%-100%] | 100% [96%-100%] | 37 s | 116 s | 0 | 0 | 92% |
| ai_search | 90% [83%-94%] | 93% [86%-97%] | 97% [95%-99%] | 100% [96%-100%] | 95% [89%-98%] | 33 s | 122 s | 0 | 6 | 100% |
