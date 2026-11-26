# Videos

Short videos of tests and demos running on the real hardware. A video shows
what a log cannot: the LED blinking, the motor turning, the robot reaching
the line. List **every** video in the table at the bottom of this page.

## What to record

- **Short:** 15–60 seconds. One test or one feature per video.
- **Say what it is.** Show or say the test ID (e.g. `S2-U03`, `INT-01`) or
  the demo name at the start.
- **Show the commit.** Before recording, run `git rev-parse --short HEAD` and
  keep the terminal in shot for a moment, or put it in the table below.
- **Show the result.** Keep both the hardware and, if it matters, the
  console output in view.
- **Landscape**, steady, good light. No music needed.

## How to share it: unlisted YouTube only

1. Upload the video to YouTube with visibility set to **Unlisted**: anyone
   with the link can watch it, but it does not show up in search. Not
   *Private* (only invited accounts can watch, so the link won't work for
   your team or instructor), and not *Public*.
2. Copy the video's link (e.g. `https://youtu.be/...`).

**Do not commit video files to this repo or attach them on GitHub.** A video
in the repo stays in the git history for good, even if deleted later, and
slows every clone for the whole team. Video files are ignored by
`.gitignore` for this reason.

Then add a row to the table below. If the video is evidence for a test, also
put its link in the *Log / evidence* column of that test's row in
`testing/.../TEST_LOG.md`.

## Video index

Newest at the bottom. Never delete a row.

| Date | Subsystem | Test ID / demo | Commit | Student ID | Link | Notes |
|---|---|---|---|---|---|---|
| YYYY-MM-DD | S1 | S1-U03 | `abc1234` | | <https://youtu.be/...> | LED blinks at 2 Hz |
| 2026-11-11 | S2 | S2-M07 (left wheel) | n/a (Temp_Test copy) | 2501989 | <https://youtu.be/_b09BWzdRTc> | left wheel held while driving: stall FAULT, both wheels stop |
| 2026-11-11 | S2 | S2-M07 (right wheel) | n/a (Temp_Test copy) | 2501989 | <https://youtu.be/ZJQ5TYx_lHk> | same with the right wheel |
| 2026-11-25 | S1 | S1-I05 | n/a (Temp_Test copy) | 2502287 | <https://youtube.com/shorts/XpFfpW-NnXc> | hotspot off ~8 s, robot reconnects by itself |
| 2026-11-25 | S5 | S5-M07 (run 1, FAIL) | n/a (Temp_Test copy) | 2401151 | <https://youtube.com/shorts/EbZTJiIuOdQ> | before the fixes: turns back in beside the box and pushes it |
| 2026-11-25 | S5 | S5-M07 (PASS, left) | n/a (Temp_Test copy) | 2401151 | <https://www.youtube.com/shorts/3qpFHz1OqmM> | after the fixes: clears the box and rejoins the line |
| 2026-11-26 | S5 / S3 | S5-M04, S3-M01 (partial) | `d5ac000` | 2501989 | <https://youtu.be/u2grDmzRvJM> | track run: stop before the box, scan, bypass, line re-acquired |
