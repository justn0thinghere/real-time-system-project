# Demo version: one button for each test

This is a separate version of the sketch for showing the system (for example in the video).
**The measured results for the report still come from the main sketch** (`../sketch.ino`).
This folder does not change the main sketch.

## What it does

- After boot the door cycles as normal, but nothing is measured.
- Press the button of the test you want:

| Button | Test | GPIO |
|---|---|---|
| **1 Normal** (green) | Part 2 normal test, TripPlanner work 30 ms | 2 |
| **2 Stress** (yellow) | Part 2 stress test, TripPlanner work 90 ms | 8 |
| **3 FIFO** (white) | Part 3, FIFO link | 18 |
| **4 Urgent** (black) | Part 3, urgent-first link | 19 |

- Nothing in the code has to be changed to switch tests. The header prints first and the door goes back to fully open. Time zero is the next TripPlanner release after that.
- The test runs until the door has completed **3 full cycles**: open, closing, fully closed, opening, open again.
- In each cycle the first **2 closings** get one obstruction each, about 0.3 s in. Each obstruction lands 15 ms after a TripPlanner release, as in the Part 1 case. In modes 3 and 4 it is a message burst instead: routine at +0 ms, routine at +2 ms and urgent at +4 ms. The third closing is left alone, so the door closes fully and the cycle can finish.
- The times are worked out when a button is pressed by `planDemoTest()`, which runs the same door rules ahead of time. The header prints them:
  - Modes 1 and 2: obstructions at 1315, 2815, 7615, 9115, 14015 and 15515 ms.
  - Modes 3 and 4: bursts at 1320, 2820, … ms.
  - Test length in every mode: 19100 ms, plus 1000 ms for the last jobs to finish.
- The summary has one extra line, for example:
  `Door during the test: 3 full cycles (planned 3), closed fully 3 times, stopped and reopened 6 times`
- After the summary, the line "Test finished. Press a test button…" appears. Press any test button to run the next test; there is no need to restart.
- A test button pressed while a test is running is ignored.

The settings are at the top of `sketch.ino`:

| Setting | Default | Meaning |
|---|---|---|
| `DEMO_DOOR_CYCLES` | 3 | Full door cycles in the test |
| `DEMO_OBSTRUCTIONS_PER_CYCLE` | 2 | Obstructions per cycle: 0, 1 or 2. A `static_assert` stops more than 2. |
| `DEMO_OBSTRUCTION_INTO_CLOSING_MS` | 300 | Roughly how far into a closing each obstruction lands |
| `TEST_MODES` | table | What each button runs: TripPlanner work, link rule, and obstructions or message bursts |

Other differences from the main sketch:
- The serial speed is 921600 instead of 115200. The demo prints about 3300 log lines in 19 s, and at 115200 the printout fell behind the door.
- Buttons 1 and 2 are on GPIO 2 and 8. Like GPIO 9, these are boot pins, so don't hold those buttons while the board resets.

## In Wokwi

This version is now in the group's main Wokwi project (since 25 Dec 2026). The version used for the measured results is kept as a snapshot of that project, and as `../sketch.ino`.

1. Open the main project and press **Start**.
2. Wait for "Press a test button to run that test:", then press one of the four buttons.

To put it into another project, replace `sketch.ino` and `diagram.json` there with the files from this folder. `libraries.txt` is the same as before.

## Checked in Wokwi (25 Dec 2026)

The four tests were run one after another (2, 3, 4, 1) without restarting. The log of test 4 was also checked with `tools/parse_log.py` and agrees with the board's summary.

| Button | Full cycles | Closed fully | Reopened | Urgent longest end-to-end | Urgent deadline misses | TripPlanner deadline misses | Log records dropped |
|---|---|---|---|---|---|---|---|
| 1 Normal | 3 | 3 | 6 | 10.727 ms | 0 | 0 of 191 | 0 |
| 2 Stress | 3 | 3 | 6 | 10.727 ms | 0 | 191 of 191 | 3405 |
| 3 FIFO | 3 | 3 | 6 | 27.341 ms | 0 | not measured | 0 |
| 4 Urgent | 3 | 3 | 6 | 16.975 ms | 0 | not measured | 0 |

In test 2 the header prints at once, but the log lines and the summary only come after the test, and many log records are dropped. This is expected: the overloaded CPU leaves LoggerTask, the lowest-priority task, almost no time to print. The summary is still correct because it uses counters, not the log. Use tests 1, 3 and 4 to show the live log.

`tools/parse_log.py` reads a demo log like any other. It skips everything printed before the button was pressed. Save each test to its own file, from its "Test … button pressed" line to the end of its summary.
