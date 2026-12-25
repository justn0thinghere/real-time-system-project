#!/usr/bin/env python3
"""
WIF3008 elevator project: turn a Wokwi Serial Monitor log into result tables.

Usage (Python 3.8 or later, nothing to install):
    python tools/parse_log.py logs/mode1_normal.txt
    python tools/parse_log.py logs/mode1_normal.txt logs/mode2_stress.txt    # also writes a comparison
    python tools/parse_log.py logs/*.txt --out results

For each log it writes, in <out>/<log name>/:
    jobs.csv       one row per job: release, start, finish, start delay, response time, deadline, met or missed, preempted by
    messages.csv   one row per message: event time, link pick-up, transmission end, receiver done, end-to-end time
    summary.md     run settings, results per task and per message type, a preemption example, a check against the board's SUMMARY
With two or more logs it also writes <out>/comparison.md, one row per run.

Definitions, as in the brief:
    start delay   = start time - release time
    response time = finish time - release time
    end-to-end    = time the receiver finished - time of the sender's event
    A job meets its deadline if it finishes at or before release time + deadline. A job with no FINISH line counts as a miss.
All times in the log are milliseconds since the test's time zero, from the board's microsecond clock (esp_timer).
"""
import argparse
import csv
import re
import statistics
import sys
from pathlib import Path

NUMBER = r"(-?\d+(?:\.\d+)?)"
TIME = rf"^\s*{NUMBER} ms\s+"   # every log line starts with "<time> ms"

# One pattern per kind of log line printed by sketch.ino (printLogRecord).
# The groups come out in the same order as in OLD_LINE_PATTERNS below, so both formats are read the same way.
LINE_PATTERNS = {
    "job_start":       re.compile(rf"{TIME}(\w+)\s+job (\d+)\s+STARTED\s+(?:released|detected) at {NUMBER} ms, start delay {NUMBER} ms"),
    "work_chunk":      re.compile(rf"{TIME}(\w+)\s+job (\d+)\s+WORKING\s+part (\d+) of (\d+) done"),
    "job_finish":      re.compile(rf"{TIME}(\w+)\s+job (\d+)\s+FINISHED\s+(?:response|alert queued) {NUMBER} ms"
                                  rf"(?:, deadline (\d+) ms: (MET|MISSED))?"),
    "floor_calls":     re.compile(rf"{TIME}(\w+)\s+job (\d+)\s+FLOOR CALL\s+picked up (\d+) floor call\(s\); "
                                  rf"oldest pressed at {NUMBER} ms, waited {NUMBER} ms"),
    "message_created": re.compile(rf"{TIME}(\w+)\s+msg (\d+)\s+CREATED\s+(URGENT|ROUTINE)\b.*?(?:event|detected) at {NUMBER} ms"
                                  rf"()"),
    "link_picked":     re.compile(rf"{TIME}Link\s+msg (\d+)\s+SENDING\s+(URGENT|ROUTINE), chosen when waiting: "
                                  rf"(\d+) urgent, (\d+) routine"),
    "link_sent":       re.compile(rf"{TIME}Link\s+msg (\d+)\s+SENT\b"),
    "delivered":       re.compile(rf"{TIME}DoorMotor\s+msg (\d+)\s+HANDLED\s+(URGENT|ROUTINE), end-to-end {NUMBER} ms, "
                                  rf"deadline (\d+) ms: (MET|MISSED), door action: (.*)$"),
}

# Task names in the new log format -> the short labels used inside this script (and in the old format).
TASK_LABELS = {"DoorStatus": "DOOR", "TripPlanner": "TRIP", "Obstruction": "OBS", "Link": "LINK",
               "DoorMotor": "RCV", "TestRoutine": "HARN"}
READABLE_TASK_NAMES = {label: name for name, label in TASK_LABELS.items()}

# The older, shorter log format (sketch.ino before the readable output), still accepted.
OLD_LINE_PATTERNS = {
    "job_start":       re.compile(rf"^\s*{NUMBER}\s+(\w+)\s+#(\d+)\s+START\s+rel={NUMBER}\s+delay={NUMBER}"),
    "work_chunk":      re.compile(rf"^\s*{NUMBER}\s+(\w+)\s+#(\d+)\s+chunk\s+(\d+)/(\d+)"),
    "job_finish":      re.compile(rf"^\s*{NUMBER}\s+(\w+)\s+#(\d+)\s+FINISH\s+resp={NUMBER}(?:\s+D=(\d+)\s+(MET|MISS))?"),
    "floor_calls":     re.compile(rf"^\s*{NUMBER}\s+(\w+)\s+#(\d+)\s+picked up (\d+) floor call\(s\), oldest made at {NUMBER} \(waited {NUMBER}\)"),
    "message_created": re.compile(rf"^\s*{NUMBER}\s+(\w+)\s+MSG#(\d+)\s+GEN\s+(URGENT|ROUTINE)\s+event={NUMBER}(\s+\(obstruction\))?"),
    "link_picked":     re.compile(rf"^\s*{NUMBER}\s+LINK\s+MSG#(\d+)\s+SELECT\s+(URGENT|ROUTINE)\s+waiting:\s+U=(\d+)\s+R=(\d+)"),
    "link_sent":       re.compile(rf"^\s*{NUMBER}\s+LINK\s+MSG#(\d+)\s+TX_DONE"),
    "delivered":       re.compile(rf"^\s*{NUMBER}\s+RCV\s+MSG#(\d+)\s+DONE\s+(URGENT|ROUTINE)\s+e2e={NUMBER}\s+D=(\d+)\s+(MET|MISS)\s+action=(.*)$"),
}

# Settings printed at the start of the log, in the new readable format or the old one.
HEADER_PATTERNS = {
    "test_mode":           re.compile(r"(?:Test mode |TEST_MODE=)(\d+)"),
    "link_policy":         re.compile(r"(?:Link rule: |policy=)(\S+)"),
    "trip_planner_work_ms": re.compile(r"(?:TripPlanner work: |TRIP_PLANNER_WORK_MS=|TRIP_COMPUTE_MS=)(\d+)"),
    "door_status_work_ms": re.compile(r"(?:DoorStatus work: |DOOR_STATUS_WORK_MS=|DOOR_COMPUTE_MS=)(\d+)"),
    "tick_rate_hz":        re.compile(r"(?:tick rate: |configTICK_RATE_HZ=)(\d+)"),
    "microseconds_per_tick": re.compile(r"1 tick = (\d+) us"),
    "cpu_mhz":             re.compile(r"CPU(?:: |=)(\d+) MHz"),
    "busy_loop_calibration": re.compile(r"calibration(?:: |=)(\d+) (?:loop passes per ms|iterations/ms)"),
    "link_transmission_ms": re.compile(r"Link transmission: ([\d.]+) ms"),
    "link_transmission_us": re.compile(r"Link tx=(\d+) us"),
    "urgent_deadline_ms":  re.compile(r"urgent deadline(?:: |=)(\d+) ms"),
    "test_run_ms":         re.compile(r"(?:test length: |run=)(\d+) ms"),
}

TASK_NAMES = {"DOOR": "DoorStatusTask", "TRIP": "TripPlannerTask", "OBS": "ObstructionTask"}
DEADLINE_IF_NOT_LOGGED_MS = {"DOOR": 50.0, "TRIP": 100.0}


def read_log(log_path):
    """Read one log file and collect its settings, jobs, messages and the board's own summary."""
    lines = Path(log_path).read_text(encoding="utf-8", errors="replace").splitlines()
    settings = {"file": str(log_path)}
    jobs = {}               # (task label, job number) -> details
    messages = {}           # message number -> details
    delivery_order = []     # "U12", "R13", ... in the order the receiver handled them
    floor_call_pickups = []
    board_summary_lines = []
    inside_summary = False
    header_finished = False
    unrecognised_lines = 0

    for line_number, raw_line in enumerate(lines, start=1):
        line = raw_line.rstrip()

        if "SUMMARY" in line and "=====" in line:
            inside_summary = True
            continue
        if inside_summary:
            if line.startswith("====="):
                # The test ends with the summary. Anything printed after it comes from
                # button presses while the board keeps running, so it is not part of the test.
                break
            board_summary_lines.append(line)
            continue

        if not header_finished:
            for setting_name, pattern in HEADER_PATTERNS.items():
                match = pattern.search(line)
                if match and setting_name not in settings:
                    settings[setting_name] = match.group(1)
            if ("time_ms" in line and "event" in line) or "what happened" in line:
                header_finished = True
            # The demo sketch prints its header when the start button is pressed, so
            # anything before the header (button presses while waiting) is not part of the test.
            continue

        line_kind, match = match_log_line(line)
        if match is None:
            if re.match(rf"^\s*{NUMBER}(?: ms)?\s+\w+", line):
                unrecognised_lines += 1
            continue
        groups = list(match.groups())
        # the task or sender name is always the second group when it is there; use the short label for it
        if line_kind in ("job_start", "work_chunk", "job_finish", "floor_calls", "message_created"):
            groups[1] = TASK_LABELS.get(groups[1], groups[1])
        # the new format writes MISSED, the old one MISS
        groups = ["MISS" if group == "MISSED" else group for group in groups]

        if line_kind == "job_start":
            start_ms, task, job_number, release_ms, _delay = groups
            job = jobs.setdefault((task, int(job_number)), {"task": task, "number": int(job_number)})
            job.update(release=float(release_ms), start=float(start_ms), start_line=line_number)
            continue

        if line_kind == "work_chunk":
            time_ms, task, job_number, chunk, chunk_count = groups
            job = jobs.setdefault((task, int(job_number)), {"task": task, "number": int(job_number)})
            job.setdefault("chunks", []).append((float(time_ms), int(chunk), int(chunk_count), line_number))
            continue

        if line_kind == "job_finish":
            finish_ms, task, job_number, logged_response_ms, deadline_ms, verdict = groups
            job = jobs.setdefault((task, int(job_number)), {"task": task, "number": int(job_number)})
            job.update(finish=float(finish_ms), logged_response=float(logged_response_ms), finish_line=line_number)
            if deadline_ms:
                job["deadline"] = float(deadline_ms)
                job["logged_verdict"] = verdict
            continue

        if line_kind == "floor_calls":
            time_ms, _task, job_number, call_count, oldest_call_ms, waited_ms = groups
            floor_call_pickups.append({"time": float(time_ms), "job": int(job_number), "calls": int(call_count),
                                       "oldest_call": float(oldest_call_ms), "waited": float(waited_ms)})
            continue

        if line_kind == "message_created":
            time_ms, sender, message_number, message_type, event_ms, _obstruction = groups
            message = messages.setdefault(int(message_number), {"number": int(message_number)})
            message.update(type=message_type, sender=sender, event=float(event_ms), queued=float(time_ms))
            continue

        if line_kind == "link_picked":
            time_ms, message_number, message_type, urgent_waiting, routine_waiting = groups
            message = messages.setdefault(int(message_number), {"number": int(message_number)})
            message.update(type=message_type, picked=float(time_ms), urgent_waiting=int(urgent_waiting),
                           routine_waiting=int(routine_waiting), picked_line=line_number)
            continue

        if line_kind == "link_sent":
            time_ms, message_number = groups
            messages.setdefault(int(message_number), {"number": int(message_number)})["sent"] = float(time_ms)
            continue

        if line_kind == "delivered":
            time_ms, message_number, message_type, logged_end_to_end_ms, deadline_ms, verdict, action = groups
            message = messages.setdefault(int(message_number), {"number": int(message_number)})
            message.update(type=message_type, done=float(time_ms), logged_end_to_end=float(logged_end_to_end_ms),
                           deadline=float(deadline_ms), logged_verdict=verdict, action=action.strip())
            delivery_order.append(("U" if message_type == "URGENT" else "R") + message_number)
            continue

    settings["unrecognised_lines"] = unrecognised_lines
    return settings, lines, jobs, messages, delivery_order, floor_call_pickups, board_summary_lines


def match_log_line(line):
    """Return (kind of line, match) for a log line in either format, or (None, None)."""
    for patterns in (LINE_PATTERNS, OLD_LINE_PATTERNS):
        for line_kind, pattern in patterns.items():
            match = pattern.match(line)
            if match:
                return line_kind, match
    return None, None


def timestamped_task(line):
    """For any timestamped log line, return (time in ms, short task label), else None."""
    match = re.match(rf"^\s*{NUMBER}(?: ms)?\s+(\w+)", line)
    if not match or line.strip().startswith(("TEST_MODE", "configTICK")):
        return None
    return float(match.group(1)), TASK_LABELS.get(match.group(2), match.group(2))


def build_tables(lines, jobs, messages):
    """Work out timings, deadline results and preemption for every job and message."""
    # Every timestamped line, so we can see which other tasks ran while a job was unfinished.
    timestamped_lines = []
    for line_number, raw_line in enumerate(lines, start=1):
        found = timestamped_task(raw_line)
        if found:
            timestamped_lines.append((found[0], found[1], line_number))

    job_rows = []
    for (task, job_number), job in sorted(jobs.items(), key=lambda item: (item[0][0], item[0][1])):
        if "release" not in job:
            continue
        deadline_ms = job.get("deadline", DEADLINE_IF_NOT_LOGGED_MS.get(task))
        row = {
            "task": TASK_NAMES.get(task, task),
            "job": job_number,
            "release_ms": job["release"],
            "start_ms": job.get("start"),
            "finish_ms": job.get("finish"),
            "start_delay_ms": round(job["start"] - job["release"], 3) if "start" in job else None,
            "response_ms": round(job["finish"] - job["release"], 3) if "finish" in job else None,
            "deadline_ms": deadline_ms,
        }
        if deadline_ms is None:
            row["met"] = "n/a"
        elif row["response_ms"] is None:
            row["met"] = "MISS (unfinished)"
        else:
            row["met"] = "MET" if row["response_ms"] <= deadline_ms + 1e-9 else "MISS"

        # On one processor, another task logging a line while this job was unfinished means it preempted the job.
        tasks_that_ran_meanwhile = set()
        if "start" in job and "finish" in job:
            tasks_that_ran_meanwhile = {other_task for time_ms, other_task, _ in timestamped_lines
                                        if job["start"] < time_ms < job["finish"] and other_task not in (task, "LOG")}
        row["preempted_by"] = " ".join(sorted(READABLE_TASK_NAMES.get(label, label) for label in tasks_that_ran_meanwhile))
        row["_line_range"] = (job.get("start_line"), job.get("finish_line"))
        job_rows.append(row)

    message_rows = []
    for message_number, message in sorted(messages.items()):
        if "event" not in message:
            continue
        row = {
            "msg": message_number,
            "class": message.get("type"),
            "source": READABLE_TASK_NAMES.get(message.get("sender"), message.get("sender")),
            "event_ms": message["event"],
            "queued_ms": message.get("queued"),
            "picked_ms": message.get("picked"),
            "waiting_U": message.get("urgent_waiting"),
            "waiting_R": message.get("routine_waiting"),
            "tx_done_ms": message.get("sent"),
            "done_ms": message.get("done"),
            "e2e_ms": round(message["done"] - message["event"], 3) if "done" in message else None,
            "deadline_ms": message.get("deadline"),
            "action": message.get("action", ""),
        }
        if row["e2e_ms"] is None:
            row["met"] = "MISS (not delivered)" if message.get("type") == "URGENT" else "not delivered"
        else:
            within_deadline = row["deadline_ms"] is None or row["e2e_ms"] <= row["deadline_ms"] + 1e-9
            row["met"] = "MET" if within_deadline else "MISS"
        message_rows.append(row)
    return job_rows, message_rows


def show(value, decimals=3):
    if value is None:
        return "-"
    return f"{value:.{decimals}f}" if isinstance(value, float) else str(value)


def min_max_mean(values):
    values = [value for value in values if value is not None]
    if not values:
        return None, None, None
    return min(values), max(values), statistics.mean(values)


def is_miss(row):
    return str(row["met"]).startswith("MISS")


def write_results(settings, lines, job_rows, message_rows, delivery_order, floor_call_pickups, board_summary_lines, output_folder):
    output_folder.mkdir(parents=True, exist_ok=True)

    job_columns = ["task", "job", "release_ms", "start_ms", "finish_ms", "start_delay_ms", "response_ms",
                   "deadline_ms", "met", "preempted_by"]
    with open(output_folder / "jobs.csv", "w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=job_columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(job_rows)

    message_columns = ["msg", "class", "source", "event_ms", "queued_ms", "picked_ms", "waiting_U", "waiting_R",
                       "tx_done_ms", "done_ms", "e2e_ms", "deadline_ms", "met", "action"]
    with open(output_folder / "messages.csv", "w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=message_columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(message_rows)

    microseconds_per_tick = settings.get("microseconds_per_tick")
    tick_in_ms = int(microseconds_per_tick) / 1000 if microseconds_per_tick else "?"
    if settings.get("link_transmission_ms"):
        link_ms = float(settings["link_transmission_ms"])
    elif settings.get("link_transmission_us"):
        link_ms = int(settings["link_transmission_us"]) / 1000
    else:
        link_ms = "?"
    report = [f"# Results: {Path(settings['file']).name}", ""]
    report += [
        "## Run settings", "",
        "| Setting | Value |", "| --- | --- |",
        f"| TEST_MODE | {settings.get('test_mode', '?')} |",
        f"| Link policy | {settings.get('link_policy', '?')} |",
        f"| TripPlanner work per job | {settings.get('trip_planner_work_ms', '?')} ms |",
        f"| DoorStatus work per job | {settings.get('door_status_work_ms', '?')} ms |",
        f"| Tick rate | {settings.get('tick_rate_hz', '?')} Hz (1 tick = {microseconds_per_tick or '?'} us = {tick_in_ms} ms) |",
        f"| CPU clock | {settings.get('cpu_mhz', '?')} MHz |",
        f"| Busy-loop calibration | {settings.get('busy_loop_calibration', '?')} iterations/ms |",
        f"| Link transmission time | {link_ms} ms |",
        f"| Urgent deadline | {settings.get('urgent_deadline_ms', '?')} ms |",
        f"| Release window | {settings.get('test_run_ms', '?')} ms |", "",
        "Times come from the board's microsecond clock (esp_timer) and are printed in ms since time zero. "
        "Periodic releases come from FreeRTOS ticks; time zero sits on a tick boundary, so a release at tick k is "
        f"k x {microseconds_per_tick or '?'} us after time zero.", "",
    ]

    report += [
        "## Jobs per task", "",
        "| Task | Jobs released | Jobs finished | Min / max / mean start delay (ms) | Min / max / mean response (ms) | Deadline (ms) | Misses | Jobs preempted |",
        "| --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for task_name in ("DoorStatusTask", "TripPlannerTask", "ObstructionTask"):
        rows = [row for row in job_rows if row["task"] == task_name]
        if not rows:
            continue
        finished_rows = [row for row in rows if row["finish_ms"] is not None]
        delay = min_max_mean([row["start_delay_ms"] for row in rows])
        response = min_max_mean([row["response_ms"] for row in finished_rows])
        misses = sum(1 for row in rows if is_miss(row))
        preempted = sum(1 for row in rows if row["preempted_by"])
        deadline = rows[0]["deadline_ms"]
        report.append(
            f"| {task_name} | {len(rows)} | {len(finished_rows)} | {show(delay[0])} / {show(delay[1])} / {show(delay[2])} | "
            f"{show(response[0])} / {show(response[1])} / {show(response[2])} | "
            f"{show(deadline, 0) if deadline else 'n/a (see end-to-end)'} | {misses if deadline else 'n/a'} | {preempted} |")
    report += ["", "ObstructionTask's response here is only from the event to the alert being queued; "
               "its deadline is end to end, in the next table.", ""]

    report += [
        "## Messages (end to end: sender event to receiver done)", "",
        "| Class | Generated | Delivered | Min / max / mean end-to-end (ms) | Deadline (ms) | Misses |",
        "| --- | --- | --- | --- | --- | --- |",
    ]
    for message_type in ("URGENT", "ROUTINE"):
        rows = [row for row in message_rows if row["class"] == message_type]
        if not rows:
            continue
        delivered_rows = [row for row in rows if row["e2e_ms"] is not None]
        end_to_end = min_max_mean([row["e2e_ms"] for row in delivered_rows])
        misses = sum(1 for row in rows if is_miss(row))
        deadline = next((row["deadline_ms"] for row in rows if row["deadline_ms"]), None)
        deadline_text = show(deadline, 0) + ("" if message_type == "URGENT" else " (reported only)")
        report.append(f"| {message_type} | {len(rows)} | {len(delivered_rows)} | "
                      f"{show(end_to_end[0])} / {show(end_to_end[1])} / {show(end_to_end[2])} | "
                      f"{deadline_text} | {misses if message_type == 'URGENT' else '-'} |")
    more = " ..." if len(delivery_order) > 80 else ""
    report += ["", f"Delivery order: {' '.join(delivery_order[:80])}{more}", ""]

    both_waiting = [row for row in message_rows if (row["waiting_U"] or 0) >= 1 and (row["waiting_R"] or 0) >= 1]
    if both_waiting:
        report += ["Link pick-ups where an urgent and a routine message were both waiting (Part 3):", "",
                   "| Message | Class picked | Picked at (ms) | Waiting U | Waiting R |", "| --- | --- | --- | --- | --- |"]
        report += [f"| msg {row['msg']} | {row['class']} | {show(row['picked_ms'])} | {row['waiting_U']} | {row['waiting_R']} |"
                   for row in both_waiting[:10]]
        report.append("")

    preempted_trip_jobs = [row for row in job_rows if row["task"] == "TripPlannerTask" and row["preempted_by"]]
    report += ["## Preemption evidence (Part 2.2)", ""]
    if preempted_trip_jobs:
        example = preempted_trip_jobs[0]
        first_line, last_line = example["_line_range"]
        report.append(f"{len(preempted_trip_jobs)} TripPlanner jobs had other tasks' lines logged between their START "
                      "and FINISH. First example:")
        report += ["", "```"] + [lines[i - 1].rstrip() for i in range(first_line, min(last_line, first_line + 40) + 1)] + ["```", ""]
    else:
        report += ["No TripPlanner job had another task's line between its START and FINISH.", ""]

    if floor_call_pickups:
        waited = min_max_mean([pickup["waited"] for pickup in floor_call_pickups])
        total_calls = sum(pickup["calls"] for pickup in floor_call_pickups)
        report += ["## Floor calls", "",
                   f"{total_calls} calls picked up in {len(floor_call_pickups)} TripPlanner jobs; the oldest call waited "
                   f"min / max / mean {show(waited[0])} / {show(waited[1])} / {show(waited[2])} ms.", ""]

    report += ["## Check against the board's SUMMARY block", ""]
    if board_summary_lines:
        report += ["```"] + board_summary_lines + ["```", ""]
        problems = []
        for task_name, summary_label in (("DoorStatusTask", "DoorStatus"), ("TripPlannerTask", "TripPlanner")):
            summary_line = next((line for line in board_summary_lines if line.strip().startswith(summary_label)), None)
            rows = [row for row in job_rows if row["task"] == task_name]
            if not (summary_line and rows):
                continue
            # new format: "released: 200 ... longest response: 4.512 ms ... deadline misses: 0", old: "released=200 ... maxResp= 4.512 ... misses=0"
            match = re.search(r"released(?:=|:)\s*(\d+).*?(?:maxResp=|longest response:)\s*([\d.]+).*?misses(?:=|:)\s*(\d+)",
                              summary_line)
            if not match:
                continue
            board_released, board_longest, board_misses = int(match.group(1)), float(match.group(2)), int(match.group(3))
            our_longest = max((row["response_ms"] for row in rows if row["response_ms"] is not None), default=0)
            our_misses = sum(1 for row in rows if is_miss(row))
            if board_released != len(rows) or abs(board_longest - our_longest) > 0.002 or board_misses != our_misses:
                problems.append(f"{summary_label}: board says released={board_released}, maxResp={board_longest}, "
                                f"misses={board_misses}; log gives {len(rows)}, {our_longest:.3f}, {our_misses}")
        dropped_line = next((line for line in board_summary_lines if "dropped" in line), "")
        dropped = re.search(r"dropped.*:\s*(\d+)\s*$", dropped_line)
        if dropped and int(dropped.group(1)) > 0:
            problems.append(f"The board dropped {dropped.group(1)} log records, so the log is incomplete: rerun with less logging.")
        report += (["Mismatches:", ""] + [f"- {problem}" for problem in problems]) if problems \
            else ["The log agrees with the board's SUMMARY."]
    else:
        report.append("No SUMMARY block found: the run may have stopped before the end, so some jobs may be missing.")
    if settings.get("unrecognised_lines"):
        report += ["", f"Note: {settings['unrecognised_lines']} timestamped lines were not recognised."]
    (output_folder / "summary.md").write_text("\n".join(report) + "\n", encoding="utf-8")


def comparison_row(settings, job_rows, message_rows):
    def longest(rows, column):
        values = [row[column] for row in rows if row[column] is not None]
        return max(values) if values else None

    def misses(rows):
        return sum(1 for row in rows if is_miss(row))

    door_jobs = [row for row in job_rows if row["task"] == "DoorStatusTask"]
    trip_jobs = [row for row in job_rows if row["task"] == "TripPlannerTask"]
    urgent = [row for row in message_rows if row["class"] == "URGENT"]
    routine = [row for row in message_rows if row["class"] == "ROUTINE"]
    return (f"| {Path(settings['file']).name} | {settings.get('test_mode', '?')} | {settings.get('link_policy', '?')} | "
            f"{settings.get('trip_planner_work_ms', '?')} | "
            f"{len(door_jobs)} / {show(longest(door_jobs, 'response_ms'))} / {misses(door_jobs)} | "
            f"{len(trip_jobs)} / {show(longest(trip_jobs, 'response_ms'))} / {misses(trip_jobs)} | "
            f"{len(urgent)} / {show(longest(urgent, 'e2e_ms'))} / {misses(urgent)} | "
            f"{len(routine)} / {show(longest(routine, 'e2e_ms'))} |")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("logs", nargs="+", help="Serial Monitor logs saved as text files")
    parser.add_argument("--out", default="results", help="output folder (default: results)")
    arguments = parser.parse_args()
    results_folder = Path(arguments.out)

    comparison_rows = []
    for log_path in arguments.logs:
        settings, lines, jobs, messages, delivery_order, floor_call_pickups, board_summary_lines = read_log(log_path)
        if not jobs and not messages:
            print(f"{log_path}: no log lines recognised; is this a Serial Monitor log from sketch.ino?", file=sys.stderr)
            continue
        job_rows, message_rows = build_tables(lines, jobs, messages)
        log_folder = results_folder / Path(log_path).stem
        write_results(settings, lines, job_rows, message_rows, delivery_order, floor_call_pickups, board_summary_lines, log_folder)
        comparison_rows.append(comparison_row(settings, job_rows, message_rows))
        print(f"{log_path}: {len(job_rows)} jobs, {len(message_rows)} messages -> {log_folder}")

    if len(comparison_rows) > 1:
        comparison = [
            "# Comparison of runs", "",
            "Each cell: jobs or messages / longest response or end-to-end time (ms) / deadline misses.", "",
            "| Log | Mode | Policy | TripPlanner work (ms) | DoorStatus | TripPlanner | Urgent messages | Routine messages |",
            "| --- | --- | --- | --- | --- | --- | --- | --- |",
        ] + comparison_rows
        results_folder.mkdir(parents=True, exist_ok=True)
        (results_folder / "comparison.md").write_text("\n".join(comparison) + "\n", encoding="utf-8")
        print(f"comparison -> {results_folder / 'comparison.md'}")


if __name__ == "__main__":
    main()
