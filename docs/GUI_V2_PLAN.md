# GUI v2 plan — STATUS: Phase 6 done (results: PDF story + calc sheets, stats strip, scenarios, record, session replay). Phase 7 open.

SIMULATION ONLY. Nothing here is built yet. Mark each item OK / change / drop.

## 0. Layout: one screen, no tabs, no scroll
At 1920x1080 (and down to 1366x768), everything on one screen. The PyBullet 3D window docks itself beside it.

```
+------------------------------------------------------------------------------------------+
| STATUS: "Catching red cube from belt -> zone 2   step 3/6  [=====>    ]"   [ STOP NOW ]   |
| chips: Calibrated  |  Voice ready (GPU)  |  Brain: Ollama  |  Belt 3.0 cm/s ON            |
+-----------------------------+-----------------------------------+------------------------+
| TALK (chat)                 | SCENE MAP (top view, live)        | CUBES                  |
|  you: move green over there |  pick zone, 3 place zones, belt   |  [red]  zone 2  (...)  |
|  robot: Did you mean:       |  cubes drawn where they really    |  [green] pick zone     |
|   1 place green in zone 2   |  are; click a cube -> menu        |  [blue] on belt        |
|   [x] remove task           |  (place zone N / stack on / feed  |  [Reset all cubes]     |
|   [Yes, do it] [No]         |   to belt / back to start)        +------------------------+
|  robot: done, 1.2 mm error  |  ghost arm shows planned path     | CONVEYOR               |
|                             |  before you press Yes             |  ON/OFF   speed slider |
| chips: Red->zone1 | Stack   +-----------------------------------+  feed: cube v  [Feed]  |
|   all | Catch from belt |   | CAMERA (C270 sim) - also clickable|  auto-feed every N s   |
|   Home | Reset              |                                   |  catch -> zone N / on  |
| [ type here ...      ][Run] |                                   |   cube X  [x] auto     |
| [ Hold to talk / SPACE ]    |                                   |  live: pos, v true/est |
+-----------------------------+-----------------------------------+------------------------+
| [v Details]  kinematics, calibration, log, last-run numbers  (closed by default)        |
| [Make PDF report]  [Help / tour]  [A- A+]                                                |
+------------------------------------------------------------------------------------------+
```

Why this layout: the left side holds the conversation, the middle shows what is where, and the right side holds direct buttons. Expert data stays hidden until you open Details. It is stable and should not need a redesign later.

## 1. Conveyor: full control, voice too
- Settings in the panel (each one also works by voice):
  - belt on/off and speed 0-6 cm/s
  - which cube to feed, and where on the belt it starts
  - auto-feed every N s
  - catch target: a zone OR on top of a cube
  - auto-catch on/off
- New commands:
  - `pick the cube on the conveyor and place it on the blue cube` (new: belt pick -> stack)
  - `catch everything from the belt into zone 3` (continuous mode)
  - `feed a cube every 10 seconds`
  - `slow the belt down`
  - `stop catching`
- Live readout: where the cube is on the belt, the speed the camera measured against the true speed, the time left before the end stop, and the planned catch point (also drawn in 3D).
- 3D hints: flow arrows on the belt, a label on the catch window, and a marker at the predicted grab point.
- **Reset**: `Reset all cubes` button + voice `reset the cubes` -> every cube goes back to its start spot (default layout or your saved one). There is also a per-cube "back to start" in the cube menu.

## 2. Talk (commands + voice)
- Chat history (you / robot), with the confirm card inline.
- Before you press Yes you can remove single tasks from the plan, and the ghost arm previews the motion.
- Example chips fill the text box with one click.
- STOP NOW button (ESC) halts motion right away. Today the only option finishes the current task first.
- Voice stays hold-to-talk. A beep marks start and end of listening.

## 3. PDF report: "what happened" + calculations
New pages before the kinematics pages:
- **Session story**: timeline of each command. It shows what was said or typed, how it was understood (rules / AI), the confirmation, the tasks and the outcome.
- **Per task calc sheet**:
  - cube pose from the camera (tags seen, PnP reprojection error)
  - transform to the robot base (T_base_cam, numbers)
  - grasp choice (candidates, scores, winner)
  - place error
- **Conveyor calc sheet**:
  - the frames with times and positions
  - the least-squares fit `s(t) = s0 + v (t - t_mean)` with numbers, v_est +- sigma against the true speed, and the rejected frames
  - intercept time t* = join + hover + descent
  - tracking equation with p0, v, weights, and the contact error
- Button `Make PDF report` in the app -> builds it and opens it.

## 4. Click to act
Click a cube in the scene map or the camera view to open a menu:
- place in zone 1/2/3
- stack on another cube
- feed to belt
- back to start

The menu choice goes through the same confirm flow.

## 5. Extra features (pick)
- A **Ghost preview**: transparent arm plays the plan before Yes. (Strongly recommended; real-arm safety habit.)
- B **Realism sliders**: camera noise, light, blur, tag partly hidden -> test robustness before the real camera.
- C **Backend switch prep**: one setting `camera: sim | webcam` and `robot: sim | xArm (dry-run)`. Today only the interfaces and a dry-run that logs the commands it would send; no real motion.
- D **Safety box**: workspace limits drawn, speed cap; any task outside them is refused with a reason.
- E **Session save / replay**: save a session (commands + results), replay it later for the demo.
- F **First-run tour** + `?` help on every panel.
- G **Remember settings**: window size, belt settings, voice options kept between runs.

**Decided (2026-11-14):** B yes, C yes (user). A, D, E, F, G yes (Claude's call, user allowed: A/D are safety habits for the real arm, F becomes the walkthrough below, E helps demos, G is cheap).

## 7. More features (proposed, waiting for OK)
Walkthrough + help
- W1 **Start walkthrough every launch**: dim screen, spotlight one panel at a time (status, talk, map, cubes, conveyor, details), Next / Back / Skip. Box "show at start" (default on). `?` reopens it.
- W2 **Hands-on tutorial**: after the tour, optional 3 tiny missions that wait for YOU to do them (say "put red in zone 1" -> confirm -> watch; start belt + catch; reset). Green tick per mission.
- W3 **Smart hints** in the status bar based on state ("Belt is off - say 'start the belt'", "Blue is already in zone 2").
- W4 **Startup health check**: mic, GPU, Ollama, calibration, voice model -> green ticks, fix button for each (e.g. "Start Ollama").

Talk smarter (no motion, just answers)
- T1 **Questions**: "where is the red cube?", "what is on the belt?", "what can you do?", "help" -> spoken + chat answer.
- T2 **Explain failure**: "why did it fail?" -> plain words from the last error (e.g. tag not seen, out of reach).
- T3 **Undo**: "undo" -> robot moves the last cube back where it was (with confirm).

Robustness
- R1 **Failure card**: on a miss -> Retry (re-look + re-plan) / Skip / Reset cube. Optional auto-retry once.
- R2 **Calibration wizard**: plain steps + what the numbers mean + when to recalibrate.

Demo + results
- D1 **Missions / scenarios**: sort by colour, build tower, catch 3 from belt, mixed. Score + time -> nice for review demo.
- D2 **Live stats strip**: success %, mean place error, mean cycle time this session.
- D3 **Record button**: save 3D + camera as MP4/GIF clip, and screenshot button, for slides.

Comfort
- C1 **Keyboard map** (`?` key): SPACE talk, ESC stop, Enter run, Y/N confirm, R reset.
- C2 **Text size A-/A+ + high-contrast theme**.

## 6. Work rules / skills (needs discussion)
- Plugins found that can help with UI work: **Design** (critique, UX writing, accessibility) and **UX Agent Skills** (usability audit, user-journey specs). Install is optional.
- Proposed project rule: every new feature first gets a short plan file (goal, layout sketch, acceptance tests), then user OK, then build. After the build, run a usability check with screenshots at 1080p and 768p.

**Decided (2026-11-14): all of section 7 = yes** (W1-W4, T1-T3, R1-R2, D1-D3, C1-C2).

## Build order (after final OK) - 7 phases, each = tests + 1080p/768p screenshots + commit
1. **Core screen**: layout v2, status banner, STOP NOW (ESC), reset cubes, keys + text size (C1/C2), remember settings (G), health check (W4)
2. **Conveyor**: full panel, belt -> stack, auto-feed, continuous catch, live readout, 3D hints, voice for all of it
3. **Talk**: chat view, example chips, editable plan, ghost preview (A), questions/help (T1), why-failed + undo (T2/T3), failure card (R1)
4. **Click to act** (map + camera), safety box (D)
5. **Learn**: walkthrough every start (W1), hands-on missions (W2), smart hints (W3), calibration wizard (R2)
6. **Results**: PDF story + calc pages + button, live stats (D2), missions/score (D1), record clip/screenshot (D3), session save/replay (E)
7. **Hardware prep**: realism sliders (B), backend switch sim/webcam + robot dry-run (C)
