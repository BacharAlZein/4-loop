# Search benchmark: 100 unseen buildings (1 trial each), 15 min budget, detector recall x0.4

Rates with the Wilson 95 % interval [low-high]. Success = everyone found, 0 false confirmations, 0 unsafe steps.

| policy | success | all found | survivors found | no false confirmation | no unsafe step | median time to first | mean find time | false conf. | unsafe steps | floor 1 reached |
|---|---|---|---|---|---|---|---|---|---|---|
| frontier | 25% [18%-34%] | 25% [18%-34%] | 57% [51%-62%] | 100% [96%-100%] | 99% [95%-100%] | 49 s | 94 s | 0 | 1 | 92% |
| frontier_scan | 46% [37%-56%] | 46% [37%-56%] | 72% [67%-77%] | 100% [96%-100%] | 100% [96%-100%] | 56 s | 128 s | 0 | 0 | 92% |
| ai_search | 86% [78%-91%] | 93% [86%-97%] | 97% [95%-99%] | 100% [96%-100%] | 93% [86%-97%] | 56 s | 169 s | 0 | 7 | 100% |
