# Search benchmark: 100 unseen buildings (1 trial each), 15 min budget, detector recall x1.0

Rates with the Wilson 95 % interval [low-high]. Success = everyone found, 0 false confirmations, 0 unsafe steps.

| policy | success | all found | survivors found | no false confirmation | no unsafe step | median time to first | mean find time | false conf. | unsafe steps | floor 1 reached |
|---|---|---|---|---|---|---|---|---|---|---|
| ai_search | 90% [83%-94%] | 90% [83%-94%] | 96% [93%-98%] | 100% [96%-100%] | 100% [96%-100%] | 35 s | 98 s | 0 | 0 | 100% |

Return to base (where it was put down, within 0.6 m, inside the 15 min budget):

| policy | back at base | success and back | mean way back | longest way back | returns forced by the time reserve |
|---|---|---|---|---|---|
| ai_search | 100% [96%-100%] | 90% | 48 s | 126 s | 4 |
