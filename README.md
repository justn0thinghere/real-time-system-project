# Elevator Door Control: FreeRTOS on ESP32-C3 (Wokwi)

WIF3008 Real-Time Systems group project.

**Critical event:** a door obstruction is detected while the door is closing.
**Completion:** the door motor is commanded to stop and reopen.
**Deadline:** 30 ms end to end, set before testing (justified in the report).

## Files

| File | Purpose |
|---|---|
| `sketch.ino` | All tasks, the message path, timing instrumentation and the summary. This is the version used for the measured results, the same code as the snapshot of our Wokwi project (929 lines) |
| `diagram.json` | Wokwi circuit: ESP32-C3, obstruction button, floor call button, servo (door), 4 LEDs, logic analyser |
| `libraries.txt` | Wokwi library list (`ESP32Servo`) |
| `TEST_INPUTS.md` | Inputs and settings for the four measured runs |
| `logs/` | Raw Serial Monitor logs, one file per run |
| `tools/parse_log.py` | Turns the logs into result tables |
| `demo/` | Separate demo version: one button for each test (modes 1 to 4), each running 3 full door cycles with at most 2 obstructions each (see `demo/README.md`). This is the version now in our main Wokwi project. Not used for the measured results. |

## Running it in Wokwi

1. Go to wokwi.com, create a new **ESP32-C3** Arduino project (the template), and save it.
2. Replace `sketch.ino` and `diagram.json` with the files from this folder.
3. Add the `ESP32Servo` library. Use the Library Manager, or click **+ → New file**, name it `libraries.txt`, and paste in the contents of this repo's `libraries.txt`.
4. Set `TEST_MODE` near the top of `sketch.ino`, then press **Start**.
5. Wait for the `SUMMARY` block. Copy the full Serial Monitor output into a text file in `logs/` (file names are in `TEST_INPUTS.md`).

You can also press the red **Obstruction** button at any time to trigger an obstruction by hand. The blue **Floor call** button records a passenger's call; the next TripPlanner job logs `picked up N floor call(s)` with how long the oldest call waited (at most about one 100 ms period). Don't hold the Floor call button while the board resets: it is wired to GPIO 9, the boot pin.

**After the test.** When the summary has printed, the board keeps running: the door keeps cycling, floor calls are still picked up (and logged), and the Obstruction button still stops a closing door. None of this is measured, so the summary does not change. `tools/parse_log.py` stops reading at the end of the summary, so lines from button presses after it are ignored.

## Test modes (only `TEST_MODE` changes between runs)

| Mode | Purpose | What differs |
|---|---|---|
| 1 | Part 2 normal | `TRIP_PLANNER_WORK_MS = 30` |
| 2 | Part 2 stress | `TRIP_PLANNER_WORK_MS = 90` (the one changed workload parameter) |
| 3 | Part 3 FIFO | Scripted bursts: routine at +0 ms, routine at +2 ms, urgent at +4 ms, every 100 ms |
| 4 | Part 3 urgent-first | Identical bursts; only the link policy changes |

Settings that stay fixed in every mode:

| Setting | Value |
|---|---|
| Ticks | 1000 Hz (printed at boot) |
| Link transmission time | 10 ms |
| Urgent deadline | 30 ms |
| DoorStatus | 50 ms period, 4 ms computation |
| TripPlanner period | 100 ms |
| Injected obstructions | every 500 ms, at offset 15 ms |
| Run length | 10 s (Part 2) or 1 s (Part 3), plus a 1 s drain |

## Task set

| Task | Type | Period / trigger | Computation | Priority | Deadline |
|---|---|---|---|---|---|
| ObstructionTask | Event (GPIO ISR → task notification) | Obstruction edge | ~µs (queue a message) | 5 | 30 ms end to end |
| DoorMotorTask (receiver) | Event (deliveryQueue) | Message delivered | ~µs (servo write) | 5 | 30 ms end to end for urgent messages |
| LinkTask | Event (counting semaphore) | Message waiting | 10 ms transmission (blocked) | 4 | – |
| DoorStatusTask | Periodic | 50 ms | 4 ms busy loop + door step | 3 | 50 ms |
| TripPlannerTask | Periodic | 100 ms | 30 ms (normal) / 90 ms (stress) | 2 | 100 ms |
| LoggerTask | Periodic | 200 ms | printing | 1 | – |
| TestRoutineTask | Test only | Scripted times | ~20 µs | 6 | – |

**Computation estimates:** the busy loop runs a fixed number of iterations, calibrated at boot (`calibration: … loop passes per ms`). Because the count is fixed, preemption makes a job take *longer* in wall-clock time, which is the effect you want to observe.

**FreeRTOS mechanisms used:**

| Mechanism | Role |
|---|---|
| Task notification | ISR → ObstructionTask; also carries the event timestamp |
| Queues `urgentQueue`, `routineQueue` | Sender → link |
| Queue `deliveryQueue` | Link → receiver |
| Queue `logQueue` | Every task → logger |
| Counting semaphore `messagesWaiting` | Wakes the link when any message is waiting |
| Mutex `doorLock` | Protects door state and servo, shared by DoorStatus (priority 3) and DoorMotor (priority 5); uses priority inheritance |
| `esp_timer` one-shot (`transmissionTimer`) | Ends each 10 ms transmission precisely |

## How timing is measured

- **Common clock:** `esp_timer_get_time()` (µs). Every printed time is in ms since T0.
- **T0** is aligned to a tick boundary, so the tick-based periodic releases from `vTaskDelayUntil` convert exactly: 1 tick = 1000 µs.
- **Release:** the scheduled release for periodic jobs, or the ISR timestamp for obstructions.
- **start delay** = start − release.
- **response** = finish − release.
- **end-to-end** = DoorMotorTask done − event time (the obstruction, or the status update).
- **Misses:** unfinished jobs and undelivered urgent messages are counted as misses in the summary.

Every log line has the same columns: the time in ms since T0, the task, `job N` (the Nth job of that task) or `msg N` (message number N, the same number from CREATED to HANDLED), and what happened. Example lines from a mode 1 run:

```
         time  task         job/msg   what happened
     4.558 ms  TripPlanner  job 1     STARTED    released at 0.000 ms, start delay 4.558 ms
    15.127 ms  Obstruction  job 1     STARTED    detected at 15.032 ms, start delay 0.095 ms
    15.163 ms  Obstruction  msg 2     CREATED    URGENT stop-door alert, obstruction detected at 15.032 ms
    15.205 ms  Obstruction  job 1     FINISHED   alert queued 0.173 ms after detection (the 30 ms deadline is checked when the door motor acts)
    15.299 ms  Link         msg 2     SENDING    URGENT, chosen when waiting: 1 urgent, 0 routine
    15.373 ms  TripPlanner  job 1     WORKING    part 1 of 3 done (10 ms each), job still running
    25.430 ms  Link         msg 2     SENT       10.000 ms transmission finished
    25.516 ms  DoorMotor    msg 2     HANDLED    URGENT, end-to-end 10.484 ms, deadline 30 ms: MET, door action: none (door was not closing)
    35.796 ms  TripPlanner  job 1     FINISHED   response 35.796 ms, deadline 100 ms: MET
```

**Preemption evidence:** look for Obstruction, Link or DoorMotor lines between a TripPlanner `STARTED` and its `FINISHED`, with TripPlanner `WORKING` lines on either side. The blue LED and logic analyser channel D0 show when a TripPlanner job is running.

**Logging overhead:** each log call copies a 56-byte record into a queue, taking a few µs. This is a small measurement overhead.

## Part 3: what to look for

At +10 ms, R2 and U are both waiting (`SENDING … chosen when waiting: 1 urgent, 1 routine`).

| Policy | Link picks next |
|---|---|
| FIFO | R2 |
| Urgent-first | U |

Compare the order the messages were handled in and the URGENT `longest end-to-end` and `deadline misses` in the two summaries.

## Turning a log into result tables (Part 2.4 and Part 3)

1. In Wokwi, wait for the `SUMMARY` block, click inside the Serial Monitor, select all (Ctrl+A), copy it, and save it as a text file in `logs/`, for example `logs/mode1_normal.txt`.
2. Run the parser (Python 3.8 or later; nothing to install):

   ```
   python tools/parse_log.py logs/mode1_normal.txt logs/mode2_stress.txt
   ```

3. Open `results/`. For each log there is a folder with:

   | File | What it holds |
   |---|---|
   | `summary.md` | Run settings (including tick rate and the tick-to-ms conversion), a per-task table (jobs, start delay, response time, deadline misses, jobs preempted), the urgent and routine message results, a preemption example cut from the log, and a check against the board's own SUMMARY |
   | `jobs.csv` | One row per job: release, start, finish, start delay, response time, deadline, met or missed, which tasks preempted it |
   | `messages.csv` | One row per message: event time, link pick-up (with how many urgent and routine messages were waiting), transmission end, receiver done, end-to-end time, met or missed |

   With two or more logs, `results/comparison.md` puts the runs side by side: normal vs stress for Part 2, or FIFO vs urgent-first for Part 3.

A job counts as a miss if it finishes after release + deadline, or never finishes. An urgent message that is never delivered also counts as a miss. If `summary.md` reports that the board dropped log records, the log is incomplete. In mode 2 this is expected and a rerun gives the same result: the overloaded CPU leaves LoggerTask no time to print, so 1396 records are dropped after about 4.2 s. The board's own SUMMARY is still complete, so take the mode 2 results from there. In any other mode, rerun before using the numbers.

## Submitted version

The measured results come from `sketch.ino` in the main folder (929 lines). To repeat them, follow `TEST_INPUTS.md`. The code in `demo/` is a separate version for demonstrations.

## AI use

Generative AI (Claude, Anthropic) assisted in writing this code and generating this README.md file. Details are in the AI Use Log submitted with the report.
