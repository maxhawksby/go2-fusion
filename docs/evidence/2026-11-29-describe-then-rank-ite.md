# Describe-then-rank in the auto mapper: ITE hallway ablation, 2026-11-26 to 2026-11-30

Can a vision model describing the camera views, plus a text model ranking directions from those descriptions, help Oak map more? Six arms of 100 start spots each, compared spot by spot.

## State

- **No measurable improvement.** No arm mapped clearly more or less than the auto mapper with the VLM off; every difference is between -1.7 and +1.4 points, within the noise.
- **The pictures add nothing measurable.** The text model ranking from map and lidar numbers alone did as well as with the vision model's descriptions (-0.3 points).
- **Letting the ranking act more often did not help.** Used at 59 % of goal choices instead of 37 %, changing 92 goals instead of 60, the arm mapped 1.7 points less than with the VLM off (not clear of noise).
- **Fewer stuck runs did not hold up.** One arm ended stuck 38 times, but the other five arms ended stuck 51-61 times, the strong-ranking arm with reuse included (55).
- **It costs almost nothing**, unlike the earlier VLM setup, which waited for the model at each goal choice and cost 7.1 points (old simulator; evidence page in draft pull request #153).
- **Coverage is capped by getting stuck.** In every arm about half the runs end stuck near 25-30 % mapped (#144). A goal ranking cannot fix that.
- **Simulator only.** Nothing here ran on Oak.

## Setup

- **Code:** `vlm_mode:=describe` (this pull request), first on Luis's fork. All arms ran builds with the same explorer; only the settings below differ.
- **Simulator:** the Oak-matched simulator (1.0 s command lag, floor boxes, 20 m lidar, zero speed on `/odom`).
- **World:** Noah's ITE hallway world (`ite_hallways.sdf` from `jeth/feat/automap-rework` at `bf8993a`; it is not on this repository's master).
- **Runs:** start spots 0-99 of seed 28, 300 s cap, stopped after 180 s without moving 0.25 m, headless, on the university GPU server. Each spot ran every arm.
- **Models:** `qwen3-vl:8b-instruct` describes, `qwen3:30b-a3b-instruct-2507-q4_K_M` ranks, both on Ollama 0.40.16 with a 4096-token context, both fully on the GPUs.
- **When:** fork-master and describe (400) on 2026-11-26, describe-w5000 on 2026-11-27, the other three on 2026-11-29, on the same machine.

| Arm | Camera | Vision model describes | Text model ranks | Weight | Ranking counts within |
|---|---|---|---|---:|---|
| fork-master | off | - | - | - | - |
| camera-2hz | 2 pictures/s | - | - | - | - |
| describe (400) | 2 pictures/s | yes | yes | 400 | 0.5 m, 60 s |
| describe-w5000 | 2 pictures/s | yes | yes | 5000 | 0.5 m, 60 s |
| describe-w5000-reuse | 2 pictures/s | yes | yes | 5000 | 2 m, 120 s |
| llm-map-only | 2 pictures/s | no | yes, from map and lidar numbers | 5000 | 2 m, 120 s |

## Results

Runs that never sent a goal (the simulator failed to start) are left out, in both arms of a pair.

| Arm | Failed starts | Mean mapped | Median | Ended stuck | Collisions |
|---|---:|---:|---:|---:|---:|
| fork-master | 1 | 28.8 % | 26.8 % | 51 | 0 |
| camera-2hz | 0 | 27.8 % | 26.1 % | 60 | 0 |
| describe (400) | 4 | 27.9 % | 24.0 % | 61 | 0 |
| describe-w5000 | 7 | 29.4 % | 27.3 % | 38 | 0 |
| describe-w5000-reuse | 3 | 26.8 % | 23.6 % | 55 | 0 |
| llm-map-only | 4 | 27.0 % | 25.2 % | 53 | 0 |

No run in any arm finished the map inside 300 s.

**Matched start spots** (difference in map coverage; 95 % range by bootstrap; sign test over spots that differ):

| Comparison | What it isolates | Pairs | Difference | 95 % range | Sign test |
|---|---|---:|---:|---|---|
| camera-2hz vs fork-master | the camera alone | 99 | -1.0 pts | -3.9 to +1.8 | p = 0.27 |
| describe (400) vs fork-master | the whole pipeline, weak | 95 | -1.1 pts | -4.2 to +2.0 | p = 0.68 |
| describe-w5000 vs fork-master | the whole pipeline, strong | 92 | +1.4 pts | -1.5 to +4.2 | p = 0.83 |
| describe-w5000 vs describe (400) | weight | 90 | +1.3 pts | -1.9 to +4.4 | p = 0.17 |
| describe-w5000-reuse vs describe-w5000 | acting more often | 90 | -2.5 pts | -5.6 to +0.4 | p = 1.0 |
| describe-w5000-reuse vs fork-master | the whole pipeline, strong, more often | 96 | -1.7 pts | -4.3 to +0.9 | p = 1.0 |
| describe-w5000-reuse vs camera-2hz | the models, on top of the camera | 97 | -0.6 pts | -3.3 to +1.9 | p = 0.10 |
| describe-w5000-reuse vs llm-map-only | the pictures | 93 | -0.3 pts | -3.5 to +2.8 | p = 0.60 |
| llm-map-only vs fork-master | text model without pictures | 95 | -1.2 pts | -4.4 to +1.9 | p = 0.22 |

**Runs that ended stuck, matched by spot** (only the first arm / only the second / both): describe (400) vs describe-w5000: 31 / 10 / 27, p = 0.001; fork-master vs describe-w5000: 27 / 16 / 22, p = 0.13. With the other arms at 51-61 stuck runs, describe-w5000's 38 is most likely chance; this table was not corrected for the number of comparisons.

**How the ranking behaved:**

| | describe (400) | describe-w5000 | describe-w5000-reuse | llm-map-only |
|---|---:|---:|---:|---:|
| Rankings ready (failed) | 161 (1) | 164 (0) | 166 (0) | 219 (0) |
| Goal choices with a usable ranking | 47 % | 37 % | 59 % | 85 % |
| Goals the ranking changed | 27 | 60 | 92 | 148 |
| Ready after the turn ended, median | 2.0 s | 2.2 s | 2.0 s | 0.8 s |
| Views described per ranking | 4.7 of 8 | 4.6 of 8 | 4.3 of 8 | 0 (none sent) |
| No ranking because: none yet / too far / too old | not logged | not logged | 81 / 36 / 5 | 6 / 32 / 4 |

## What it means

- The pipeline works and costs little: rankings arrive about 2 s after a turn and the explorer never waits.
- The text model's direction choices, with or without pictures, do not change how much Oak maps in this simulator. Without pictures the ranking is ready sooner and changes more goals, and still makes no difference.
- Turns often end early (about 4.5 of 8 views described), so the vision model rarely sees all directions.
- Getting stuck dominates every arm. Until the obstacle-watch problem (#144) is solved, goal choice has little room to show an effect.

## Not tested

- Oak itself, and other worlds than the ITE hallways.
- Other text or vision models and other prompts.
- A setup where turns finish, so all 8 directions are described.

Analysis script and raw results are on the university GPU server under `~/oak_sim/bench/1126_1728_describe100` (not in the repository).
