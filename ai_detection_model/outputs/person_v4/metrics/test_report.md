# Survivor detector, held-out test buildings (1200 frames)

| model | AP@0.5 | gate (from val) | box recall | box precision | frame TPR | frame FPR | CPU ms |
|---|---|---|---|---|---|---|---|
| v4 | 0.868 | 0.50 | 0.603 | 0.971 | 0.643 | 0.004 | 46 |
| v3 | 0.202 | 0.73 | 0.154 | 0.602 | 0.253 | 0.008 | 46 |
| coco | 0.264 | 0.50 | 0.157 | 0.844 | 0.187 | 0.002 | 46 |

## Box recall by condition (at each model's gate)

| condition | v4 | v3 | coco | n |
|---|---|---|---|---|
| box height 24-48 px | 0.24 | 0.00 | 0.01 | 228 |
| box height 48-96 px | 0.83 | 0.04 | 0.15 | 223 |
| box height <24 px | 0.00 | 0.00 | 0.00 | 72 |
| box height >=96 px | 0.98 | 0.50 | 0.38 | 202 |
| buried | 0.60 | 0.04 | 0.04 | 168 |
| distance 2-4 m | 0.81 | 0.23 | 0.21 | 288 |
| distance 4-6 m | 0.32 | 0.02 | 0.01 | 203 |
| distance <2 m | 0.98 | 0.26 | 0.36 | 133 |
| distance >=6 m | 0.09 | 0.05 | 0.03 | 99 |
| floor 0 | 0.60 | 0.16 | 0.16 | 667 |
| floor 1 | 0.59 | 0.09 | 0.09 | 58 |
| model: FemaleVisitor | 0.67 | 0.07 | 0.04 | 136 |
| model: Nurse | 0.47 | 0.02 | 0.10 | 252 |
| model: Rescue Randy | 0.70 | 0.32 | 0.30 | 274 |
| model: Survivor Female | 0.59 | 0.13 | 0.02 | 61 |
| not buried | 0.60 | 0.19 | 0.19 | 555 |
| posture: lying face down | 0.82 | 0.60 | 0.32 | 62 |
| posture: lying on back | 0.64 | 0.19 | 0.12 | 322 |
| posture: lying on side | 0.53 | 0.04 | 0.16 | 339 |
