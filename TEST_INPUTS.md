# Test inputs

All four runs use `sketch.ino` in the main folder, `diagram.json` and the `ESP32Servo` library, with the default Wokwi settings. Only `TEST_MODE` on line 14 changes between runs. No buttons were pressed.

## Runs

| `TEST_MODE` | Test | TripPlanner work | Link policy | Raw log |
|---|---|---|---|---|
| 1 | Part 2 normal | 30 ms per job | Urgent-first | `logs/mode1_normal.txt` |
| 2 | Part 2 stress | 90 ms per job | Urgent-first | `logs/mode2_stress.txt` |
| 3 | Part 3 FIFO | 30 ms per job | FIFO | `logs/mode3_fifo.txt` |
| 4 | Part 3 urgent-first | 30 ms per job | Urgent-first | `logs/mode4_urgent_first.txt` |

## Workload

| Input | Modes 1 and 2 | Modes 3 and 4 |
|---|---|---|
| Test length | 10 s, plus 1 s for the last jobs to finish | 1 s, plus 1 s to finish |
| Obstructions | Every 500 ms, first at 15 ms (20 in total) | One per burst, at +4 ms (10 in total) |
| Routine messages | One from each DoorStatus job, every 50 ms (200 in total) | Two per burst, at +0 ms and +2 ms (20 in total) |
| Bursts | None | 10, first at 20 ms, then every 100 ms |

## Fixed settings

| Setting | Value |
|---|---|
| Urgent deadline | 30 ms from detection to door motor action |
| Link transmission | 10 ms per message, never interrupted |
| Time zero | 500 ms after boot |
| Tick rate | 1000 Hz (1 tick = 1 ms) |
| CPU and calibration | 160 MHz, 3091 loop passes per ms |

## Expected summary

| Mode | Urgent handled | Longest urgent (ms) | Urgent misses | TripPlanner misses | Log records dropped |
|---|---|---|---|---|---|
| 1 | 20 | 10.722 | 0 | 0 of 100 | 0 |
| 2 | 20 | 10.722 | 0 | 100 of 100 | 1396 |
| 3 | 10 | 27.276 | 0 | not compared | 0 |
| 4 | 10 | 16.878 | 0 | not compared | 0 |

In mode 2 the busy CPU leaves the logger no time to print, so dropped records are expected. Use the board's own SUMMARY for that run.

The board calibrates its busy loop each time it starts, so another run can differ slightly from these times. The message order, job counts and deadline misses should stay the same.
