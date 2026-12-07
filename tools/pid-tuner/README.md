# PID tuner

Shows exactly what the robot did on the Override field during auton (from odometry + IMU),
how much each motion overshot / undershot / oscillated, and recommends new
`linearController` / `angularController` values based on the ones you had.

## Use it
1. In `autonomous()` the robot already calls `chassis.startPidLog(20);` (src/main.cpp).
   Use 20 ms over a USB cable to the brain, 50 ms over the wireless controller.
2. Plug the computer into the brain (or controller) and run:
   `python tools/pid-tuner/server.py`   then open http://localhost:8000
3. Click **Connect live**, run your auton. The page fills in as the robot moves.
   Every session is saved in `tools/pid-tuner/logs/` (re-open it from **Saved sessions**).
4. Open **Settings** and enter where the robot started on the field (skip it if your
   auton uses `chassis.setPose()` with field coordinates).
5. Read the recommendations, **Copy code**, paste over the two controllers in
   src/main.cpp, rebuild, run the same auton again, repeat.

No robot handy? Click **Demo data** (a simulated robot using the gains in Settings).
You can also record with `pros terminal --output run.log` and open the file with **Open log…**.

Keys: ↑/↓ pick a motion, Z zoom to it, F whole field, Space play. Scroll to zoom, drag to pan.

## Auton viewer (Plan tab, or press P)
Shows and animates `autonomous()` from src/main.cpp. It is read-only: edit main.cpp in VS Code and the
view updates within a couple of seconds of saving. Nothing on the page can change your code.
- Without `chassis.setPose(...)` in the auton, (0,0) is the start spot you set with **Set start**.
  With setPose, the auton's own start position is used.
- **Play / Pause**, scrub bar, speed (0.5x-4x). Click a step or a waypoint to jump to where it ends;
  up/down arrows step through; Space plays.
- Lines it can't draw (follow, prints, if-blocks...) are listed as code steps. Times are rough
  estimates (~48 in/s, 360 deg/s, scaled by maxSpeed), not a physics simulation.
- Keep "show run" ticked to draw the last logged run on top, to compare planned vs. real.

## Layout
Drag the bar between the map and the right-hand panels to give the field more room (double-click resets).
Every right-hand box has a grip on its bottom edge: drag it to resize the box (double-click = fit content).
