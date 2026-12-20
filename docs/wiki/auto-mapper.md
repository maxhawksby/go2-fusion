---
title: Auto mapper
parent: maps-nav
code: [src/go2_auto_mapper/**]
verified: 9ecf1b93a1d0
---

# Auto mapper

The auto mapper lets Oak map a room by itself: it keeps finding the edges of what it has already mapped and walks there to see more, until nothing is left to explore. **It moves the robot on its own, so only run it with a person watching Oak in a cleared area.**

Part of: [Maps and navigation](maps-nav.md)

## Recovery changes

Jeth's recovery change (original commit fd78cac) was merged through PR #65
separately from the Header repair. It adds backward diagonal moves and a bounded Nav2
turn toward open scan space, and reduces false cancellation during turns.
Some close-wall moves use a non-worsening clearance test rather than the old
conservative envelope. Five matched hallway starts averaged 52.6% coverage
versus 39.9% without this change, with zero collisions but no completed maps.
This is simulation evidence, not physical Oak validation. Keep the callback
ownership and scoring repairs separate when comparing behavior.

## How it works

**Frontiers.** On the [SLAM](slam.md) map, every 5 cm square is free, wall, or unknown. A frontier is a free square right next to an unknown one: the border between "explored" and "not yet seen". Imagine exploring a dark building with a flashlight: the frontier is every doorway and corner you have glimpsed but not walked through. Go stand at a frontier, look around, and the map grows. Repeat until there are no frontiers left.

**One exploration loop** (node `explorer`, every 2 seconds):

1. **Look around first.** At start and after each goal, Oak turns a full circle using Nav2's Spin behavior, so the lidar sees everything around it and SLAM can place it on the map.
2. **Find frontiers.** It scans `/map` for frontier squares and groups neighbours into regions; regions under 5 squares are treated as noise. Since 2026-10-17 this is one fast numpy pass: about 4.4 ms instead of 0.5 s on a 40 x 40 m map.
3. **Pick a goal.** For each region it picks spots 0.8 m back into known space and at least 0.5 m from walls. It skips directions it was just blocked in, spots closer than 1.5 m, and spots without a clear straight line. Of the rest, it picks the one that would reveal the most: it casts 48 imaginary rays from each spot out to 4 m and counts unknown squares they would uncover, minus a cost per meter of walking.
   **Optionally, ask a vision-language model (VLM).** With `vlm_mode` on, the best 4 spots are also shown to a VLM (Qwen2.5-VL) running on a cloud GPU: one camera picture toward each, taken during the last 360 degree turn. It is also told what the map says about each spot (how far, how many unknown squares). It scores each from 0 to 1 for "will walking this way show a lot of new space" (a doorway or hallway scores high, a wall or dead end low), and that score is added to the reveal score. The VLM only reorders spots the map already found safe; lidar and Nav2 still decide where Oak can walk. See [Using the VLM](#using-the-vlm). In `active` mode with the panel's VLM view on, the VLM's suggested move also counts (it is told the lidar's distance each way when it suggests one): goals within 45 degrees of that direction are worth 300 more unknown squares (`vlm_suggest_weight`), unless the lidar sees something closer than 0.8 m that way or the suggestion is over 15 s old. A suggestion only picks among goals the map already found safe, and Nav2 still drives. "Stop" is not obeyed: it changes nothing.
4. **Go.** It sends the goal to [Nav2](nav2.md) on `/navigate_to_pose`, exactly like clicking "Nav2 Goal" in RViz, so Nav2's obstacle avoidance still applies.
5. **Learn from it.** If a visit did not shrink the frontier (the opening can't be seen into), that frontier is skipped for 2 minutes. Failed goals are also skipped for 2 minutes.
6. **Get unstuck.** If something is within 0.3 m of the nose, it cancels the goal and checks short moves backward, left and right against the live `/scan` and Nav2's local costmap, then slides 0.05 to 0.5 m at 0.1 m/s along the safest one. These moves go out on `/cmd_vel_mapper`, a [twist_mux](twist-mux.md) input at priority 6 (above Nav2, below keyboard and gamepad). If nothing is safe, it stays stopped and logs why.
7. **Head for open space.** After 3 failed goals in a row (or similar signs of being stuck), it drives to the nearest spot with 0.8 m of room on every side, scans, and carries on.
8. **Let people pass.** While walking to a goal, if a person, where they are about to step, or a group is within 1.5 m straight ahead, Oak stands still (zero speed on `/cmd_vel_mapper`) for up to 6 s, then carries on and lets Nav2 steer around them. It waits again only after the way has been clear once, so someone standing in a hallway can't stop exploring.
9. **Finish.** With no frontiers left it logs "Exploration complete" and waits, in case a door opens.

**People.** When [object detection](object-detection.md) runs, it publishes `/people`: where each person is, a straight-line guess of where they will walk, and who stands together in a group (ideas from [SocialNav](https://github.com/ram95d/SocialNav)). The explorer keeps goals out of a 1 m circle around each person, out of a 0.6 m band along their next 2.4 s of walking, and out of the inside of a group (a robot should go around two people talking, not between them). A goal whose straight path crosses one of these only loses ties. This is a ranking step like the others, so a room full of people never stops exploring. Without `/people`, nothing changes.

At the same state transitions it publishes structured, reliable
`/auto_mapper/events` messages for the [Scoreboard](scoreboard.md): exploration
start/stop/completion, goal sent/accepted/outcome, recovery start/finish and
stale sensing. These messages observe existing choices; they do not choose a
frontier, change a threshold or send motion.

**Buttons.** The RViz AutoMapper panel has **Start/Stop**, **Scan** (pause the goal, forget recent failures, turn 360 degrees; the same as calling `/frontier_explorer/scan`) and **Reset maps** (restart SLAM with an empty 2D map and clear the 3D point cloud).

### The finer details

- **Replies belong to their own goal.** Each navigation submission and result
  callback keeps the sequence number of the goal that created it. A late reply
  from a timed-out or replaced goal cannot clear the new handle, blacklist the
  new destination or count as its failure. A late accepted old submission goes
  through the existing orphan-action cancellation/stop path until its end is
  confirmed. This corrects action bookkeeping; it does not make unknown space
  traversable or establish a complete map. See the
  [callback investigation](navigation-goal-callback-investigation.md).

- **Before SLAM is ready.** Until SLAM publishes the `map` frame, the explorer logs "Waiting for robot position" and does nothing else.
- **Goal spots.** Each region offers its middle plus one spot about every meter along long regions. The "clear straight line" check uses Nav2's local costmap (`/local_costmap/costmap`). The reveal score subtracts `info_gain_cells_per_meter` (100) unknown squares per meter of travel; the logic lives in `frontier_scoring.py`.
- **Unstuck moves, exactly.** It checks the whole padded body (0.36 m forward, 0.45 m back, 0.40 m wide, plus a 5 cm margin) everywhere it could be during the move: anywhere along the way, up to 0.05 m off the line and turned up to 0.10 rad (about 6 degrees), which are the limits that abort the move. They were 0.10 m and 0.15 rad; at those, the bigger envelope touched walls 0.17 m away and Oak never made a recovery move in the simulator. Only walls themselves (lethal costmap cells) block it, not their inflation. The one exception is the obstacle that stopped Oak: while backing straight away from it, anything past the nose is ignored. Unknown cells, a scan older than 0.75 s, and missing or infinite rays toward the space the move enters all count as unsafe. It picks the safe corridor with the most extra clearance, moves for at most 8 seconds, and rechecks 4 times a second. `/scan` must be in the `base_link` frame. If no direction is safe, the robot drifts, or clearance disappears, it stays stopped (a "latch"). A later fresh scan clears the latch when the way ahead is open, or starts another short move when a rear or side corridor has opened; **Scan** clears it at once.
- **After a move** it stays stopped until a newer `/scan`, live `/point_cloud2`, local costmap and map/odom transforms arrive. A new SLAM `/map` is needed only when the move was at least 0.2 m (slam_toolbox's minimum travel). Obstacles that moved away are cleared by Nav2's costmap voxel layer tracing `/scan` (`clearing: true` in `nav2_params.yaml`); unknown local costmap cells stay unknown, so recovery never treats them as free. The scan's height filter also limits which obstacles recovery can see.
- **Stuck** means 3 failed goals in a row (`stuck_failure_count`), an obstacle-ahead abort, or "No usable goal" twice running. The open-space search goes through free space up to 4 m away (so never through walls). A failed escape does not trigger another one, escapes are at least 30 s apart, and escape goals always trigger a scan, even with `scan_after_goal` off. A failed scan also leaves exploration stopped.
- **Stopping.** Ctrl+C (or `docker stop`, which sends SIGTERM) first stops the explorer's own timers, so nothing new starts moving Oak, and refuses new Scan requests. It sends a zero speed on `/cmd_vel_mapper` and cancels the goal Oak is walking to first, then any Spin or back-up still running, waiting up to 2 s for each cancel to reach Nav2, so Oak does not keep walking toward a goal nobody tracks. A goal Nav2 has not answered yet has nothing to cancel, so it waits up to 2 s for the answer; if Nav2 never answers, it cancels every goal on that action, other programs' too, because stopping the robot is the safe side. Publishing an empty Twist on `/cmd_vel_joy` works as an emergency stop because twist_mux gives it the highest priority (10), overriding Nav2.

### Settings

| Parameter | Default | Meaning |
| --- | --- | --- |
| `map_topic` | `/map` | Occupancy grid topic to read |
| `robot_frame` | `base_link` | TF frame for the robot's position |
| `map_frame` | `map` | TF frame the map is published in |
| `min_frontier_size` | `5` | Minimum cluster size (in cells) to count as a real frontier |
| `goal_distance` | `0.8` | How far inside known space, toward the robot, to place the goal |
| `min_goal_distance` | `1.5` | Skip goals closer than this (meters) while any farther frontier is left |
| `wall_clearance` | `0.5` | Skip goal spots closer than this (meters) to a wall in the SLAM map |
| `info_gain_range` | `4.0` | How far (meters) the lidar is assumed to see when estimating what a goal would reveal |
| `info_gain_rays` | `48` | Rays cast per candidate for that estimate |
| `info_gain_cells_per_meter` | `100.0` | Unknown cells a meter of travel must be worth (400 cells = 1 square meter at 5 cm) |
| `obstacle_stop_distance` | `0.3` | Gap (meters) in front of the nose that counts as blocked |
| `blocked_timeout` | `0.0` | Seconds an obstacle must stay ahead before a goal is given up (0 = at once) |
| `backup_distance` | `0.3` | How far (meters) the unstuck move goes, clamped to 0.05-0.5 m |
| `open_space_clearance` | `0.8` | Room (meters) on every side that counts as open space when stuck |
| `stuck_failure_count` | `3` | Failed goals in a row that count as stuck |
| `scan_on_start` | `true` | Turn a full circle before exploring |
| `scan_after_goal` | `true` | Turn a full circle after each goal it reaches |
| `scan_yaw` | `6.283` (2 pi) | How far to turn per scan, in radians |
| `scan_time_allowance` | `30.0` | Seconds Nav2 has to finish the turn before giving up |
| `scan_steps` | `1` | Turn each scan in this many pieces; a refused piece sends the rest the other way round (see [Stepped scan](#stepped-scan)). The benchmarks below used `4` |
| `vlm_mode` | `off` | `off`; `shadow` (ask the VLM and log its pick, but use the map score); `active` (add the VLM's score); `describe` (the VLM describes the views and a text model ranks directions; see [Describe mode](#describe-mode)) |
| `llm_url` | `http://localhost:11434/v1/chat/completions` | Describe mode: the text model's OpenAI-style chat address; `LLM_URL` overrides it |
| `llm_model` | `qwen3:30b-a3b-instruct-2507-q4_K_M` | Describe mode: the text model that ranks the directions; `LLM_MODEL` overrides it |
| `describe_views` | `true` | Describe mode: `false` sends no pictures to the VLM, so the text model ranks from the map and lidar numbers alone (for comparing) |
| `rank_wait_s` | `0` | Describe mode: how long (s, from the scan's end) the first goal choice after a scan may wait for that scan's ranking; Oak stands still meanwhile. `0` never waits |
| `llm_no_think` | `false` | Describe mode: `true` tells a Qwen3 text model served by vLLM not to reason out loud first (otherwise it uses up the answer thinking and sends no scores) |
| `vlm_url` | `http://localhost:8000/v1/chat/completions` | The VLM server's OpenAI-style chat address (vLLM or Ollama), usually through an SSH tunnel |
| `vlm_model` | `Qwen/Qwen2.5-VL-7B-Instruct` | Model name the server knows it by |
| `vlm_weight` | `400.0` | How much the VLM counts: from a sure "no" to a sure "yes" is worth this many unknown cells (400 = 1 square meter) |
| `vlm_timeout` | `8.0` | Seconds to wait for the VLM before going with the map score alone |
| `nav_log_dir` | empty | Folder for the navigation log; empty is off |
| `vlm_candidates` | `4` | How many of the best spots to show the VLM |

### The navigation log

Set `NAV_LOG_DIR` in the container's environment (or the `nav_log_dir` parameter) and the explorer keeps a diary in that folder: `goals.jsonl` has one line per goal, with where Oak was, the goal, how it ended (`reached`, `failed` or `paused`), how many new map squares it led to (`revealed_cells`), and any recovery moves or stuck moments. With the VLM on, it also saves the camera picture toward the goal. Off by default. It is there for reading a run afterwards, and as training data if the VLM is ever fine-tuned: a picture labeled by what walking that way really showed. Each goal is written when the next one is sent, and the last one when the explorer stops.

### SocialNav paths (watch only)

`ros2 run go2_auto_mapper socialnav_view` asks the [SocialNav](https://github.com/AMAP-EAI/SocialNav) model (CVPR 2026, Apache-2.0), served by `host_tools/socialnav/server.py` on a GPU server, which way to walk. Every 3 s it sends the last 5 camera pictures (1 s apart), where Oak was for each, and the goal: the explorer's current goal (`/frontier_explorer/goal`), or a point 3 m ahead (`goal_ahead_m`, `goal_left_m`) if the explorer is off. It publishes the 5 waypoints it gets back as `/socialnav/path` (add a Path display in RViz) and a line on `/socialnav/status` saying how many have room by the lidar. **It never drives Oak.** It needs `SOCIALNAV_URL` (default `http://localhost:8100/waypoints`). How well it works on Oak is unknown: the model's training prompt is private, `step_scale` is a guess (at least 0.3 m), and in a first test on fake pictures the goal barely changed its path.

### Using the VLM

The model needs an NVIDIA GPU, so it runs on a GPU server, not the laptop. **Camera pictures leave the robot:** with `vlm_mode` on or the VLM view running, Oak's camera pictures are sent to that server (the team uses a university GPU server), and with `NAV_LOG_DIR` set they are also saved where the explorer runs. Both are off by default. The laptop reaches it through an SSH tunnel; the explorer never waits on the network for more than `vlm_timeout`.

1. **On the GPU server** (over SSH), start an OpenAI-style server. With vLLM: `vllm serve Qwen/Qwen2.5-VL-7B-Instruct --port 8000`. With Ollama: `ollama pull qwen2.5vl:7b`, then use port 11434 and `vlm_model:=qwen2.5vl:7b`. vLLM's own recipe says the 7B model needs one GPU with 24 GB or more ([vLLM recipe](https://recipes.vllm.ai/Qwen/Qwen2.5-VL-7B-Instruct)). TODO(Luis): how much GPU memory does the university server have?
2. **On the laptop**, open the tunnel and leave it running: `ssh -N -L 8000:localhost:8000 <user>@<gpu-server>`. Now `localhost:8000` on the laptop is the server.
3. **Start the explorer in shadow mode first**, so Oak behaves exactly as before while you read what the VLM would have done:
   ```shell
   docker compose exec unitree_ros bash -ic 'ros2 run go2_auto_mapper explorer --ros-args -p vlm_mode:=shadow'
   ```
   On Windows (Docker Desktop), the container reaches the laptop as `host.docker.internal`, so add `-p vlm_url:=http://host.docker.internal:8000/v1/chat/completions`. TODO(Luis): confirm this reaches a tunnel bound to the laptop's localhost.
4. Read the log: each goal prints `VLM agrees` or `VLM differs`, both picks, the scores and the model's one-line reason. When it looks sensible, try `vlm_mode:=active` and compare exploration time and map completeness on the [scorecard](roadmap.md).

### Describe mode

`vlm_mode:=describe` splits the job between two models, and by default the explorer **never waits** for either:

1. **While Oak turns its 360 degree scan**, each new 45 degree slice of the camera view goes to the VLM (`vlm_url`, `vlm_model`), which describes it in one sentence ("an open doorway into a dark room").
2. **Once all 8 slices are described** (or the turn ends, if sooner), a text model (`llm_url`, `llm_model`) gets the descriptions plus, for each direction, the unknown map cells within 4 m and how far the lidar sees. It answers with a whole number from 0 to 9 per direction, scores only, which keeps the answer short (40 tokens at most); Oak reads 9 as 1.0. Older answers with decimals between 0 and 1 still work.
3. **At a goal choice**, if a ranking made within 2 m and 120 s of where Oak stands is ready, goals in each direction earn `vlm_weight` times that direction's score. Otherwise the map score decides alone and the log says why (`none yet`, `made N m away`, `N s old`). Lidar and Nav2 still decide what is safe; a ranking only reorders goals the map offered.

The log shows `Direction ranking ready N s after the scan (K of 8 views described)`, then `Direction ranking used: it keeps/changes the goal`.

`rank_wait_s` (default `0`, off) lets the goal choice right after a scan wait up to that many seconds, counted from the scan's end, for that scan's ranking. Oak stands still while it waits. The log says `Waited N s for the direction ranking: it arrived` or `not ready, map score alone`. If the wait runs out, the map score decides as before.

**Fast models (simulator only).** With both models on vLLM (Qwen3-VL 8B describing each view and also ranking from text), one view took 0.40 s instead of 1.59 s on Ollama. On 100 ITE spots with the stepped scan, the camera on and `rank_wait_s:=1.5`, 322 of 345 rankings were ready before the scan ended (median 3.7 s early), so the wait never ran. Rankings changed the goal at 92 of 386 choices, but mapping did not change: -0.5 points against the same setup without describe mode (95 % range -2.9 to +2.0, 94 paired spots).

**What it does to mapping (simulator only): nothing measurable.** In Noah's ITE hallway world with the Oak-matched simulator, 100 start spots per arm, with Qwen3-VL 8B describing and Qwen3 30B-A3B ranking, no setting mapped clearly more or less than with the VLM off: weight 400 -1.1 points, weight 5000 +1.4, weight 5000 with rankings reused within 2 m and 120 s -1.7, all within the noise. Ranking from map and lidar numbers alone, with no pictures, did as well as with them (-0.3). In every arm about half the runs end stuck near 25-30 % mapped, which a goal ranking cannot fix. Details in the [evidence page](../evidence/2026-11-29-describe-then-rank-ite.md). Nothing has run on Oak.

### Stepped scan

Next to a wall, Nav2's Spin often refuses a full 360 degree turn about 1.5 s in ("Collision Ahead"), because Oak's turning body would touch something on the costmap. Then the scan ends early, and in describe mode only a few directions get a picture. With `scan_steps:=4` the turn goes in four 90 degree pieces. When a piece is refused, the next pieces go the other way round toward the headings not yet seen; once both ways are refused, the scan ends with what it covered. A scan counts as done if it covered at least half a turn. Each piece gets its share of `scan_time_allowance` times 1.5, and a stepped scan left unfinished for more than 60 s starts over.

In the simulator benchmark, 90 % of stepped scans made a full circle, and describe mode got a description for 7.3 of 8 directions (4.3 to 4.7 with a single turn). Mapping did not change measurably: stepped scan alone was -1.4 points against a single turn, within the noise.

### Bigger text models

Two bigger text models, served with vLLM instead of Ollama, ranked no better (simulator only, 100 ITE spots each, stepped scan, weight 5000): Qwen2.5-72B-Instruct (AWQ) +0.8 points against the 30B model and Qwen3-32B (AWQ, `llm_no_think:=true`) -1.3, both within the noise. Both answered too slowly for the ranking to matter much: with six simulators sharing one server, a ranking was ready a median 8 s after the scan ended, so it was used at about 40 % of goal choices instead of 78 % with the 30B model. Details in the [stepped scan and bigger models evidence page](../evidence/2026-12-03-stepped-scan-bigger-rankers-ite.md).

**Running it.** Both models must stay loaded with a short context: with Ollama's default context the 30B model's working memory (22 GB) pushed most of it onto the CPU and one ranking took 26 s; with `OLLAMA_CONTEXT_LENGTH=4096` it fit on two 23 GB GPUs and took about 4 s. Load each model once before a run: the first answer after loading is slow.
With vLLM on the university server's Turing GPUs (no bfloat16, no FlashAttention), serve AWQ models with `--dtype half --quantization awq`; the 72B model fits on two 23 GB GPUs only with `--max-model-len 2048 --gpu-memory-utilization 0.98 --enforce-eager`, and the 32B model fits on one GPU with the same short context. Once, a two-GPU vLLM server froze while starting right after another one stopped; serving on one GPU avoided it. TODO(Luis): find out why the two-GPU start froze.

## Connects to

- [SLAM](slam.md) - reads `/map` and the `map` frame.
- [Nav2](nav2.md) - sends goals to `/navigate_to_pose`, uses `/spin` and `/backup`, reads `/local_costmap/costmap`.
- [Lidar](lidar.md) - reads `/scan` and `/point_cloud2` to check it is safe to move.
- [twist_mux](twist-mux.md) - recovery moves and waits for people on `/cmd_vel_mapper` (priority 6).
- [Object detection](object-detection.md) - reads `/people` (people, their walking forecast and groups, `odom` frame).
- [RViz panels](rviz-panels.md) - the AutoMapper panel starts and stops it.
- [Simulator](simulator.md) - try it with no robot, or score it over 10 runs.
- [Scoreboard](scoreboard.md) - counts goals and recoveries from structured events.
- [RViz panels](rviz-panels.md) - the VLM view button runs `vlm_view`, which publishes `/vlm/view` (picture) and `/vlm/description` (text).
- [Camera](camera.md) - with `vlm_mode` on, keeps one `/camera/image_raw` picture per direction for the VLM.

## How it breaks

From the package README and Luis's commits (Oct 14-19):

- **Stopping for no reason.** Drifted floor points in the 3D cloud were marked as obstacles, and a 0.5 m lidar cut-off hid walls beside the robot. Fixed by giving Nav2 only the filtered 2D scan and lowering the minimum range to 0.1 m.
- **"No usable goal".** Press Scan: it re-looks and retries recently failed spots.
- **Nibbling the nearest edge.** Ranking goals by distance made it creep along the closest frontier; replaced by "most revealed per meter" on 2026-10-16.
- **Two motions at once.** Codex reviews on 2026-10-17 found cases where a late Nav2 reply or a recovery move could override a stop; each maneuver is now tracked until Nav2 confirms it ended, and a latched stop always wins.
- **Latched stopped next to the first close wall.** The unstuck check used to look at Oak's whole padded body, including the nose. Once something was within about 0.25 m of the nose, its inflated cost already covered the body, so backing away and both side moves all looked blocked, and Oak waited forever ("no safe direction: rear and both sides lack clearance"). It also refused moves through Nav2's inscribed band (cells where the robot's *centre* would touch) on top of the padded body, which doubled the body's width, so backing out along a wall 0.2 m away looked blocked too. And it never accepted backing up at all: straight behind Oak is the scan's last-plus-one ray, which it read as "no measurement". Found in the [Simulator](simulator.md). Now the whole body is checked through the allowed drift against walls themselves (lethal cells), only the obstacle Oak backs away from is ignored, and the scan wraps around. A first version checked only the half of the body facing the move, which a review caught: a wall beside the front half could be hit if Oak turned while backing up. These fixes reached master in pull request #41 (2026-11-05). In the simulator Oak can still latch stopped beside a 1.2 m doorway: a 10-run batch on master `714de91` (2026-11-06) finished 0 of 10, mean 71.0 %, and 8 of the 10 ended on "no safe direction" ([Experiments](experiments.md), [1648e94](https://github.com/maxhawksby/go2-fusion/commit/1648e943ec5ae0d3a839ee45fb0e6b4330896408)). Not yet confirmed on Oak.
- **Backing up is new on the real Oak.** Before pull request #41 these moves were always refused, so Oak has never actually backed up or slid sideways on its own. Now it will. The first tries on the real floor need a spotter ready to stop it (an empty Twist on `/cmd_vel_joy`, or the gamepad).
- **Ctrl+C did not stop cleanly.** ROS shut itself down before the auto mapper's stop step ran, so the final zero speed and the Nav2 goal cancel never went out. Fixed in pull request #41: ROS now stays up until that step is done.
- **Waits for fresh data.** After every scan or move it waits up to 12 s for newer `/scan`, `/point_cloud2`, `/map`, costmap and TF. If they don't come, exploration stays stopped until Scan is pressed.
- **The 3D cloud never forgets** moved objects; neither SLAM nor the 3D map is cleared during recovery.
- **People positions are rough.** They come from the camera's box-height guess (see [Object detection](object-detection.md)), so Oak can wait for a person who is farther away than they look, or steer around one who is not quite where they seem. The camera only looks forward, so people behind or beside Oak are not seen. TODO(Luis): test with people in the lab.
- **Waiting too long gets the goal dropped.** Nav2 gives up a goal after 10 s without movement (`movement_time_allowance`); the 6 s wait stays under that, so don't raise one without the other.
- **Big maps** make each step slower, because the whole map is rescanned every cycle.
- **VLM server down or slow** (tunnel closed, server off, wrong address): it logs "VLM gave no ranking" with the reason, uses the map score alone, and tries again after 30 s. Exploring never stops for it. In `active` mode each goal can wait up to `vlm_timeout` seconds first.
- **VLM has nothing to look at.** The camera only sees ahead, so a spot gets a neutral score when no picture faces it (for example right after a move, before the next 360 degree turn). The VLM is new and untested on Oak (added 2026-10-28).

## Who's on it and what's next

**Luis** owns the auto mapper. In the week of 2026-10-18 he made exploration reliable (fixes above, Scan and Reset maps buttons, faster frontiers, Nav2 and SLAM tuning) and merged it to master. Max fixed the unstuck move after the [Simulator](simulator.md) found it latching (pull request #41), and Noah fixed the Ctrl+C cleanup in the same pull request. Next: full exploration tests on Oak, with a spotter for the first back-up moves.

## The code

https://github.com/maxhawksby/go2-fusion/tree/master/src/go2_auto_mapper (`explorer.py` runs the loop; `frontier_scoring.py`, `vlm_ranking.py`, `recovery.py`, `obstacle_sensing.py` and `open_space.py` hold the logic that has unit tests).

With the robot stack running (SLAM and Nav2 on) and a person watching Oak:

```shell
cd docker
docker compose exec unitree_ros bash -ic 'ros2 run go2_auto_mapper explorer'
```

Change a setting at start, for example `ros2 run go2_auto_mapper explorer --ros-args -p min_frontier_size:=10`. Scan on demand: `ros2 service call /frontier_explorer/scan std_srvs/srv/Trigger`.

Ctrl+C stops it and cancels the Nav2 goal. If it runs in the background, stop it with `pkill -f 'go2_auto_mapper/lib/go2_auto_mapper/explorer'`. Emergency stop from another terminal:

```shell
docker compose exec unitree_ros bash -ic 'ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"'
docker compose exec unitree_ros bash -ic 'ros2 topic pub /cmd_vel_joy geometry_msgs/msg/Twist "{}" --once'
```

Tests, no robot needed:

```shell
docker compose run --rm unitree_ros bash -c 'python3 -m pytest /ros2_ws/src/go2_auto_mapper/test'
```

The robot build check on GitHub also runs these tests on every pull request (style checks are skipped there for now).

<!-- sources: src/go2_auto_mapper/README.md, go2_auto_mapper/explorer.py (subscriptions, action clients, /cmd_vel_mapper), obstacle_sensing.py, frontier_scoring.py, src/go2_robot_sdk/config/twist_mux.yaml, src/go2_rviz_plugins/src/auto_mapper_panel.cpp, docs/USEFUL_COMMANDS.md, AGENTS.md, docs/FUSION.md, git log Oct 14-19 (commits 7ebad74, 6bf385f, 1973d50, 7b3a8e7, 9b9e25b, 264939b, a51627d), contract team updates (Luis) -->
