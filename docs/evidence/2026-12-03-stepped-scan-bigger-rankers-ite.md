# Stepped scan and bigger text models in describe mode: ITE hallway, 2026-11-30 to 2026-12-03

Follow-up to the [describe-then-rank ablation](2026-11-29-describe-then-rank-ite.md). That one found turns often ended early, so the vision model saw about half the directions. Two questions here:

1. If the scan turns in smaller pieces so it finishes, and the text model ranks only once all 8 directions are described, does describe mode help?
2. Does a bigger text model, served with vLLM, rank better?

Four new arms of 100 start spots each, compared spot by spot with the earlier fork-master arm.

## State

- **No measurable improvement.** Every difference is within the noise, between -2.5 and +0.8 points.
- **The stepped scan works as a mechanism.**
  - 90 % of stepped scans made a full circle.
  - Describe mode got a description for 7.3 of 8 directions, up from 4.3-4.7 with a single turn.
  - The ranking was ready by the time the turn ended and was used at 78 % of goal choices.
  - Mapping still did not change.
- **Bigger text models ranked no better, mostly because they answered late.**
  - With six simulators sharing one vLLM server, a 72B or 32B ranking was ready a median 8 s after the turn ended.
  - So rankings were used at only about 40 % of goal choices, against 78 % with the 30B model on Ollama.
- **Getting stuck still caps coverage** (#144). The bigger-model arms ended stuck 37 times each, against 51 for fork-master. Matched by spot, that is p = 0.15: a hint, not a result.
- **Simulator only.** Nothing here ran on Oak.

## Setup

Same as the [earlier ablation](2026-11-29-describe-then-rank-ite.md#setup) unless listed here:

- **Common to all four arms:**
  - Oak-matched simulator, Noah's ITE hallway world.
  - Seed 28, spots 0-99, 300 s cap, stopped after 180 s without moving 0.25 m.
  - Camera at 2 pictures/s.
- **Common to the three describe arms:**
  - Weight 5000.
  - A ranking counts within 2 m and 120 s.
  - Qwen3-VL 8B Instruct (Ollama) describes.
- **Code:** this pull request: `scan_steps`, ranking at 8 of 8, `llm_no_think`.
- **Text models:**
  - `qwen3:30b-a3b-instruct-2507-q4_K_M` on Ollama, two GPUs.
  - `Qwen/Qwen2.5-72B-Instruct-AWQ` on vLLM 0.8.5, two GPUs, 2048-token context.
  - `Qwen/Qwen3-32B-AWQ` on vLLM 0.8.5, one GPU, 2048-token context, `llm_no_think:=true`.
- **Ranking time, one request alone:**
  - 72B: 3.6 s.
  - 32B: 2.0 s on two GPUs.
  - The 32B arm ran on one GPU, because a two-GPU start froze (see [Not tested](#not-tested)).
- **When:**
  - stepped-scan and stepped-describe from 2026-11-30.
  - 72B on 2026-12-02.
  - 32B on 2026-12-02 to 03.
  - For the vLLM arms the simulators rendered on another GPU of the same machine, to make room for the text model.

| Arm | Scan | Text model ranks |
|---|---|---|
| fork-master (earlier) | one 360 degree turn | - (VLM off) |
| stepped-scan | 4 pieces | - (VLM off) |
| stepped-describe | 4 pieces | Qwen3 30B-A3B (Ollama) |
| stepped-describe-72b | 4 pieces | Qwen2.5 72B (vLLM) |
| stepped-describe-32b | 4 pieces | Qwen3 32B (vLLM) |

## Results

Runs that never sent a goal (Nav2 never became active when the simulator started) are left out, in both arms of a pair.

| Arm | Failed starts | Mean mapped | Median | Ended stuck | Collisions |
|---|---:|---:|---:|---:|---:|
| fork-master | 1 | 28.8 % | 26.8 % | 51 | 0 |
| stepped-scan | 10 | 27.1 % | 25.9 % | 43 | 0 |
| stepped-describe | 11 | 26.7 % | 23.1 % | 44 | 0 |
| stepped-describe-72b | 7 | 26.9 % | 25.8 % | 37 | 0 |
| stepped-describe-32b | 12 | 25.8 % | 24.0 % | 37 | 0 |

No run in any arm finished the map inside 300 s.

**Matched start spots** (difference in map coverage; 95 % range by bootstrap; sign test over spots that differ):

| Comparison | What it isolates | Pairs | Difference | 95 % range | Sign test |
|---|---|---:|---:|---|---|
| stepped-scan vs fork-master | the stepped scan | 89 | -1.4 pts | -4.5 to +1.6 | p = 0.09 |
| stepped-describe vs stepped-scan | the models, with full turns | 81 | -0.3 pts | -3.5 to +2.8 | p = 0.51 |
| stepped-describe vs fork-master | the whole thing | 89 | -2.5 pts | -5.6 to +0.7 | p = 0.05 |
| stepped-describe-72b vs stepped-describe | 72B instead of 30B | 85 | +0.8 pts | -2.7 to +4.3 | p = 0.33 |
| stepped-describe-72b vs fork-master | the whole thing, 72B | 92 | -1.8 pts | -4.9 to +1.2 | p = 0.76 |
| stepped-describe-32b vs stepped-describe | 32B instead of 30B | 81 | -1.3 pts | -4.2 to +1.5 | p = 0.58 |
| stepped-describe-32b vs fork-master | the whole thing, 32B | 87 | -2.5 pts | -5.7 to +0.5 | p = 0.28 |
| stepped-describe-32b vs stepped-describe-72b | 32B instead of 72B | 84 | -1.1 pts | -4.1 to +1.9 | p = 0.27 |

**Runs that ended stuck, matched by spot** (only the first arm / only the second / both):

| First arm | Second arm | Only first | Only second | Both | p |
|---|---|---:|---:|---:|---:|
| fork-master | stepped-describe-72b | 30 | 19 | 18 | 0.15 |
| fork-master | stepped-describe-32b | 25 | 15 | 21 | 0.15 |
| stepped-scan | stepped-describe | 20 | 23 | 18 | 0.76 |

This table was not corrected for the number of comparisons.

**How the stepped scan and the ranking behaved:**

| | stepped-scan | stepped-describe | 72B | 32B |
|---|---:|---:|---:|---:|
| Stepped scans (full circle) | 221 (200) | 208 (190) | 213 (190) | 197 (177) |
| Pieces Nav2 refused | 89 | 84 | 100 | 92 |
| Rankings ready (failed) | - | 175 (0) | 147 (0) | 139 (0) |
| Goal choices with a usable ranking | - | 78 % | 39 % | 42 % |
| Goals the ranking changed | - | 131 | 52 | 52 |
| Ready after the turn ended, median (quartiles) | - | 0.0 s (-1.1 / 0.9) | 8.0 s (5.2 / 15.9) | 7.7 s (5.3 / 15.0) |
| Views described per ranking | - | 7.3 of 8 | 6.9 of 8 | 7.0 of 8 |
| No ranking because: none yet / too far / too old | - | 25 / 26 / 5 | 102 / 66 / 9 | 93 / 54 / 10 |

## What it means

- **Finishing the turn fixes what it was meant to fix.** The vision model now sees nearly every direction, and the ranking lands as the turn ends. Even so, ranking directions from all 8 descriptions does not change how much Oak maps in this simulator.
- **A bigger model is no help while it answers late.** The 72B and 32B arms really tested an 8-second delay more than better reasoning. Fewer of their rankings were used, and coverage stayed the same.
- **A fair test of a bigger model needs it to answer within about a second of the turn ending under load.** That means one server per simulator, or fewer simulators per server.
- **Getting stuck still dominates.** Nearly 40-50 % of runs in every arm end stuck near 25-30 % mapped (#144). Goal choice has little room to show an effect until that is solved.

## Not tested

- Oak itself, and worlds other than the ITE hallways.
- The bigger models without the delay: one simulator per server, or a faster GPU.
- The 32B model on two GPUs during a run. Right after the 72B server stopped, a two-GPU vLLM start froze while the two GPUs were setting up communication (twice, also with peer-to-peer copies off). The 32B arm therefore ran on one GPU. Why it froze is unknown.

Analysis script and raw results are on the university GPU server under `~/oak_sim/bench/1126_1728_describe100` (not in the repository).
