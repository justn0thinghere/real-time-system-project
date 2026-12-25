# Elevator Door Control: FreeRTOS on ESP32-C3 (Wokwi)

WIF3008 Real-Time Systems group project.

An elevator door controller that must react quickly when something blocks a closing door, even while the processor is busy planning trips. It runs seven FreeRTOS tasks on a simulated ESP32-C3 and records the timing of every job and message.

- **Critical event:** an obstruction is detected while the door is closing.
- **Required response:** the door motor is commanded to stop and reopen.
- **Deadline:** 30 ms from detection to motor command, set before testing (justified in the report).

**▶ Run it in Wokwi: <https://wokwi.com/projects/484372338256522241>**

## Submission contents

| Required item | Where it is |
|---|---|
| Runnable link | The Wokwi link above |
| Source files | [`sketch.ino`](sketch.ino) (all the code), [`diagram.json`](diagram.json) (circuit), [`libraries.txt`](libraries.txt) (Wokwi libraries) |
| Raw logs | [`logs/`](logs): Serial Monitor output, one file per test mode |
| Test inputs | [`TEST_INPUTS.md`](TEST_INPUTS.md): workload, fixed settings and expected results for each run |
| Reproducibility README | This file; start at [Reproducing the results](#reproducing-the-results) |
| Submitted version | Commit `63c7064`; see [Submitted version](#submitted-version) |
| Log analysis tool | [`tools/parse_log.py`](tools/parse_log.py): turns the raw logs into result tables |

## Reproducing the results

### 1. Open the project

Open the Wokwi link above. To build the project from this repository instead:

1. On [wokwi.com](https://wokwi.com), create a new **ESP32-C3** Arduino project.
2. Replace its `sketch.ino` and `diagram.json` with the files from this repository.
3. Add a file named `libraries.txt` with the contents of this repository's copy. It installs `ESP32Servo`.

### 2. Choose a test and run it

1. Set `TEST_MODE` on line 14 of `sketch.ino` to 1, 2, 3 or 4. Check it even for the first run, because the Wokwi project may have been saved in a different mode. Change nothing else.
2. Press **Start** and leave the buttons alone. The test generates its own obstructions.
3. Wait for the `SUMMARY` block in the Serial Monitor. This takes about 12 s of simulated time in modes 1 and 2, and about 3 s in modes 3 and 4.

| Mode | Test | TripPlanner work per job | Link policy | Raw log |
|---|---|---|---|---|
| 1 | Part 2, normal | 30 ms | Urgent-first | [`mode1_normal.txt`](logs/mode1_normal.txt) |
| 2 | Part 2, stress | **90 ms** | Urgent-first | [`mode2_stress.txt`](logs/mode2_stress.txt) |
| 3 | Part 3, FIFO | 30 ms | **FIFO** | [`mode3_fifo.txt`](logs/mode3_fifo.txt) |
| 4 | Part 3, urgent-first | 30 ms | **Urgent-first** | [`mode4_urgent_first.txt`](logs/mode4_urgent_first.txt) |

Modes 1 and 2 differ only in the TripPlanner workload. Modes 3 and 4 differ only in the link policy.

### 3. Compare with the expected results

These figures come from the `SUMMARY` blocks in the submitted logs.

**Part 2: normal and stress**

| Measurement | Mode 1 (normal) | Mode 2 (stress) |
|---|---|---|
| Urgent alerts handled | 20 of 20 | 20 of 20 |
| Longest urgent end-to-end time | 10.722 ms | 10.722 ms |
| Urgent deadline misses (30 ms) | 0 | 0 |
| DoorStatus longest response | 4.722 ms | 4.488 ms |
| DoorStatus deadline misses (50 ms) | 0 of 200 | 0 of 200 |
| TripPlanner longest response | 36.805 ms | 136.203 ms |
| TripPlanner deadline misses (100 ms) | 0 of 100 | **100 of 100** |
| Log records dropped | 0 | 1396 (see below) |

Under overload only the low-priority TripPlanner misses its deadlines. The obstruction response is unaffected.

**Part 3: FIFO and urgent-first**

| Measurement | Mode 3 (FIFO) | Mode 4 (urgent-first) |
|---|---|---|
| Urgent alerts handled | 10 of 10 | 10 of 10 |
| Longest urgent end-to-end time | 27.276 ms | **16.878 ms** |
| Urgent deadline misses (30 ms) | 0 | 0 |
| Longest routine end-to-end time | 18.917 ms | 29.279 ms |
| Order handled in the first burst | R1, R2, U3 | R1, U3, R2 |

Both policies meet the deadline. Urgent-first cuts the longest alert time by about 10 ms, one transmission, by making a routine message wait instead.

**What may vary:** the board calibrates its busy loop at every start (3091 loop passes per ms in our runs), so times can differ slightly. Job counts, message order and deadline misses should stay the same. `libraries.txt` does not pin a version of `ESP32Servo`.

**Dropped records in mode 2 are expected.** The overloaded processor leaves the lowest-priority LoggerTask no time to print, so the detailed log stops at about 4.2 s. The board counts its statistics separately, so its `SUMMARY` still covers the full 10 s. Use that for mode 2. In any other mode, a non-zero dropped count means the run should be repeated.

### 4. Turn the logs into tables (optional)

Needs Python 3.8 or later, with nothing to install. From the repository root:

```
python tools/parse_log.py logs/mode1_normal.txt logs/mode2_stress.txt logs/mode3_fifo.txt logs/mode4_urgent_first.txt
```

To analyse a new run, copy the full Serial Monitor output into a text file and pass that file instead. The output goes to `results/`, which is not stored in the repository:

| File | Contents |
|---|---|
| `results/<log name>/summary.md` | Settings, per-task and per-message results, a preemption example, and a check against the board's `SUMMARY` |
| `results/<log name>/jobs.csv` | One row per job: release, start, finish, start delay, response, deadline result, and which tasks preempted it |
| `results/<log name>/messages.csv` | One row per message, from the event to the door motor |
| `results/comparison.md` | All the runs side by side |

For mode 2 the parser reports mismatches with the board's `SUMMARY`, because it can only count the jobs that were logged before 4.2 s.

## How it works

```
obstruction ─► ISR ─► ObstructionTask ─► urgentQueue ──┐
                                                       ├─► LinkTask ─► deliveryQueue ─► DoorMotorTask ─► servo
DoorStatusTask (Part 2) ───────────────► routineQueue ─┘    (10 ms per message,
TestRoutineTask (Part 3)                                     never interrupted)
```

### Tasks

A higher number means a higher priority.

| Task | Priority | Released by | Work | Deadline |
|---|---|---|---|---|
| TestRoutineTask (test only) | 6 | Scripted times | Generates test events | – |
| ObstructionTask | 5 | Obstruction interrupt | Queues an urgent alert | 30 ms end to end |
| DoorMotorTask | 5 | Message delivered | Stops and reopens the door, or updates the status light | 30 ms end to end (urgent) |
| LinkTask | 4 | Message waiting | 10 ms transmission, blocked rather than using the CPU | – |
| DoorStatusTask | 3 | Every 50 ms | 4 ms of work, moves the door one step | 50 ms |
| TripPlannerTask | 2 | Every 100 ms | 30 ms or 90 ms of work, picks up floor calls | 100 ms |
| LoggerTask | 1 | Every 200 ms | Prints queued log records | – |

Routine messages have a 100 ms reference time that is reported but not enforced.

### FreeRTOS mechanisms

| Mechanism | Use |
|---|---|
| Task notifications | Interrupt to ObstructionTask, carrying the detection time; end of transmission to LinkTask |
| Queues | `urgentQueue`, `routineQueue`, `deliveryQueue`, and `logQueue` for the logger |
| Counting semaphore `messagesWaiting` | Wakes LinkTask when either message queue has something to send |
| Mutex `doorLock` | Protects the door state and servo shared by DoorStatusTask and DoorMotorTask, with priority inheritance |
| `esp_timer` one-shot (ESP-IDF) | Times each 10 ms transmission |

### Circuit

| Part | GPIO | Purpose |
|---|---|---|
| Red button | 4 | Obstruction sensor |
| Test pulse | 5 → 6 | Jumper that lets the test trigger the same interrupt handler as the button |
| Servo | 7 | Door: 90° open, 0° closed |
| Green LED | 0 | Door open |
| Red LED | 1 | Door closing (logic analyser D3) |
| Yellow LED | 3 | Obstruction, door reopening (D2) |
| Blue LED | 10 | TripPlanner job in progress (D0) |
| Blue button | 9 | Floor call |

The test pulse on GPIO 6 is also on logic analyser channel D1. GPIO 9 is a boot pin, so don't hold the floor call button while the board resets.

### Trying it by hand

After the `SUMMARY` appears, the door keeps cycling and both buttons still work. Press the red button while the red LED is lit to see the door stop and reopen. Press the blue button to log a floor call, which the next TripPlanner job picks up. Neither changes the finished summary, and the parser ignores anything after it.

## Reading the logs

All times are in milliseconds since time zero, set 500 ms after the startup calibration. They come from the microsecond clock `esp_timer_get_time()`. Time zero is aligned to a FreeRTOS tick (1000 Hz, so 1 tick = 1 ms).

| Term | Meaning |
|---|---|
| Release | The scheduled time of a periodic job, or the interrupt time of an obstruction |
| Start delay | Start − release |
| Response | Finish − release |
| End-to-end | Door motor action done − original event |
| Deadline miss | Finished late or never finished; for urgent messages, handled late or never handled |

`job N` is a task's Nth job. `msg N` follows one message from `CREATED` to `HANDLED`. This extract from mode 1 shows an obstruction that stops a closing door:

```
  1004.558 ms  TripPlanner  job 11    STARTED    released at 1000.000 ms, start delay 4.558 ms
  1014.540 ms  Link         msg 23    SENT       10.000 ms transmission finished
  1014.632 ms  DoorMotor    msg 23    HANDLED    ROUTINE, end-to-end 10.333 ms, deadline 100 ms: MET, door action: status light updated
  1015.126 ms  Obstruction  job 3     STARTED    detected at 1015.032 ms, start delay 0.094 ms
  1015.163 ms  Obstruction  msg 24    CREATED    URGENT stop-door alert, obstruction detected at 1015.032 ms
  1015.205 ms  Obstruction  job 3     FINISHED   alert queued 0.173 ms after detection (the 30 ms deadline is checked when the door motor acts)
  1015.298 ms  Link         msg 24    SENDING    URGENT, chosen when waiting: 1 urgent, 0 routine
  1015.608 ms  TripPlanner  job 11    WORKING    part 1 of 3 done (10 ms each), job still running
  1025.429 ms  Link         msg 24    SENT       10.000 ms transmission finished
  1025.754 ms  DoorMotor    msg 24    HANDLED    URGENT, end-to-end 10.722 ms, deadline 30 ms: MET, door action: door stopped and reopened
  1026.524 ms  TripPlanner  job 11    WORKING    part 2 of 3 done (10 ms each), job still running
  1036.753 ms  TripPlanner  job 11    WORKING    part 3 of 3 done (10 ms each), job still running
  1036.777 ms  TripPlanner  job 11    FINISHED   response 36.777 ms, deadline 100 ms: MET
```

- **Preemption (Part 2):** look for Obstruction, Link or DoorMotor lines between a TripPlanner job's `STARTED` and `FINISHED` lines. The busy loop does a fixed amount of work, so a preempted job finishes later.
- **Link policy (Part 3):** find the `SENDING` line that says `chosen when waiting: 1 urgent, 1 routine`. FIFO picks the older routine message; urgent-first picks the alert.

In modes 3 and 4 the alerts arrive while the door is open, so their door action reads `none (door was not closing)`. Those runs measure message timing. The stop-and-reopen action appears in the mode 1 and 2 logs.

## Submitted version

The submitted code, circuit, test inputs and logs are those in commit [`63c7064`](https://github.com/justn0thinghere/real-time-system-project/tree/63c7064d00dd484cb32043a78bfd423cd78c51d3). Later commits should change only this README. To check, run this in a clone of the repository; no output means nothing else changed:

```
git diff 63c7064 HEAD -- . ":(exclude)README.md"
```

## AI use

Generative AI (Claude, Anthropic) assisted in writing this code and generating this README.md file. Details are in the AI Use Log submitted with the report.
