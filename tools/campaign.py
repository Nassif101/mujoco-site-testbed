#!/usr/bin/env python3
"""Batches of runs on the test bed, for any controller's tool (standard library only).

  campaign.py run --command TEMPLATE --scenarios A,B --seeds 1-5 --out DIR [--jobs N]
      Runs TEMPLATE once per scenario and seed, with {scenario}, {seed} and {out} filled in; {out} is
      DIR/<scenario>/seed_<n>, where the tool is to write the runner's summary.json and run.mmlog. TEMPLATE is split
      into arguments as a shell would (quote what has spaces), and no shell runs it. DIR must be new or empty.
      DIR/runs.json records every run's exit status and the end of its stderr; its stdout is dropped. A run that
      fails does not stop the batch. Exit status: 0 when every run exited with 0, else 1 (130 when interrupted).

  campaign.py table DIR [--format markdown|csv]
      One row per scenario from the summaries under DIR: the runs and how they ended, the runs that reached every
      goal with the Wilson 95 % interval, the median and 90th percentile of the time to the last goal, the smallest
      clearance to the world and of the robot or its panel to a worker, and the contact steps.

  campaign.py diverge RUN_A RUN_B [--tolerance-m 0.001]
      Where two runs part: the first State frame of their logs whose true base positions differ by more than the
      tolerance (or whose times differ), and the first goal whose result differs. Exit status: 0 when they do not
      part, else 1.

A usage error and a batch or a log that cannot be read end with exit status 2. So does output that cannot be written
(a full disk) where the status would have been 0. A reader that leaves early (campaign.py table DIR | head) is no
error.
"""
import argparse
import concurrent.futures
import csv
import io
import json
import math
import os
import re
import shlex
import struct
import subprocess
import sys
import zlib
from pathlib import Path

Z95 = 1.959963984540054
SCHEMA = 3  # of the frames this reads (include/site_testbed/frames.hpp)
HELLO, STATE = 1, 10  # FrameType::Hello, FrameType::State
STDERR_TAIL = 2000
FIELDS = ("{scenario}", "{seed}", "{out}")
NAME = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.-]*")  # a scenario names a directory of the batch


class UsageError(Exception):
    pass


def wilson(k, n):
    """The Wilson 95 % interval of k successes in n runs."""
    if n <= 0 or not 0 <= k <= n:
        raise ValueError(f"{k} of {n}: no proportion")
    p, z2 = k / n, Z95 * Z95
    centre = (p + z2 / (2 * n)) / (1 + z2 / n)
    half = Z95 * math.sqrt(p * (1 - p) / n + z2 / (4 * n * n)) / (1 + z2 / n)
    return (0.0 if k == 0 else max(0.0, centre - half), 1.0 if k == n else min(1.0, centre + half))


def percentile(values, q):
    """The q-quantile (0..1) with linear interpolation between the sorted values."""
    ordered = sorted(values)
    at = q * (len(ordered) - 1)
    low = math.floor(at)
    high = min(low + 1, len(ordered) - 1)
    return ordered[low] + (at - low) * (ordered[high] - ordered[low])


unwritten = []  # the failures to write a line, other than to a reader that left


def say(text, to="stdout", end="\n"):
    """Every line this tool writes. One that cannot be written never stops the work: a reader that left (a closed
    pipe) is no error, and any other failure is kept for close_output."""
    stream = getattr(sys, to)
    if stream is None:  # closed before the start
        return
    try:
        print(text, end=end, file=stream, flush=True)
    except BrokenPipeError:
        pass
    except OSError as error:
        unwritten.append(error)


def parse_seeds(text):
    """'1-5', '1,3,7' or '1-3,7': the seeds in the order given."""
    seeds = []
    for part in text.split(","):
        first, dash, last = part.partition("-")
        try:
            lo = int(first)
            hi = int(last) if dash else lo
        except ValueError:
            raise UsageError(f"--seeds {text}: whole numbers and ranges, as in 1-5 or 1,3,7") from None
        if lo < 0 or hi < lo:
            raise UsageError(f"--seeds {text}: {part} is no range")
        seeds.extend(range(lo, hi + 1))
    return seeds


def run_one(tokens, scenario, seed, out):
    values = dict(zip(FIELDS, (scenario, str(seed), str(out))))
    command = [re.sub("|".join(map(re.escape, FIELDS)), lambda field: values[field.group()], token) for token in tokens]
    record = {"scenario": scenario, "seed": seed, "out": str(out)}
    try:
        out.mkdir(parents=True, exist_ok=True)
        done = subprocess.run(command, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, check=False)
        record["status"] = done.returncode
        record["stderr"] = done.stderr.decode(errors="replace")[-STDERR_TAIL:]
    except (OSError, ValueError) as error:  # its directory could not be made, or the command not started
        record["status"] = None
        record["stderr"] = str(error)
    say(f"{scenario} seed {seed}: " + ("not started" if record["status"] is None else f"exit {record['status']}"))
    return record


def command_run(args):
    try:
        tokens = shlex.split(args.command)
    except ValueError as error:
        raise UsageError(f"--command: {error}") from None
    for field in FIELDS:
        if not any(field in token for token in tokens):
            raise UsageError(f"--command needs {field}")
    scenarios = list(dict.fromkeys(s for s in args.scenarios.split(",") if s))
    if not scenarios:
        raise UsageError("--scenarios names none")
    for scenario in scenarios:
        if not NAME.fullmatch(scenario):
            raise UsageError(f"--scenarios {scenario}: a name of letters, digits, _, - and .")
    seeds = list(dict.fromkeys(parse_seeds(args.seeds)))
    if args.jobs < 1:
        raise UsageError("--jobs is 1 or more")
    out = Path(args.out)
    if out.exists() and (not out.is_dir() or any(out.iterdir())):
        # an older batch's summaries would stand in for the runs of this one that write none
        raise UsageError(f"--out {out}: not empty (a batch starts in a new directory)")
    out.mkdir(parents=True, exist_ok=True)
    jobs = [(scenario, seed, out / scenario / f"seed_{seed}") for scenario in scenarios for seed in seeds]
    pool = concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs)
    futures = [pool.submit(run_one, tokens, *job) for job in jobs]
    interrupted = False
    try:
        for future in futures:
            future.result()
    except KeyboardInterrupt:  # the runs that have not started are dropped; the record keeps those that ended
        interrupted = True
        for future in futures:
            future.cancel()
    pool.shutdown()
    runs = [f.result() for f in futures if not f.cancelled() and f.exception() is None]  # in the order of `jobs`
    record = {"command": args.command, "runs": runs}
    if interrupted:
        record["interrupted"] = True
    (out / "runs.json").write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    if interrupted:
        say("campaign.py: interrupted", "stderr")
        return 130
    return 0 if all(run["status"] == 0 for run in runs) else 1


def read_summary(file):
    """What the table and the comparison need of a run's summary.json. ValueError, naming the file, for one that
    cannot be read."""
    try:
        summary = json.loads(Path(file).read_text(encoding="utf-8"))
        goals = [(True, float(goal["time_s"])) if goal["reached"] else (False, None) for goal in summary["goals"]]
        clearance = summary.get("min_clearance_m")
        to_workers = [float(worker[key]) for worker in summary.get("workers", [])
                      for key in ("min_robot_m", "min_panel_m") if worker.get(key) is not None]
        return {"end": " ".join(str(summary["end"]).split()), "goals": goals,
                "clearance": None if clearance is None else float(clearance),
                "worker": min(to_workers, default=None), "contact_steps": int(summary.get("contact_steps", 0))}
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
        raise ValueError(f"{file}: no readable summary ({type(error).__name__}: {error})") from None


def scenario_row(name, run_dirs):
    """One scenario's numbers from its runs' summaries (a run without a readable one counts as a run that reached
    nothing)."""
    ends, times, clearances, worker_distances = {}, [], [], []
    reached = contact_steps = 0
    for run_dir in run_dirs:
        file, run, end = run_dir / "summary.json", None, "no summary"
        if file.exists():
            try:
                run = read_summary(file)
                end = run["end"]
            except ValueError:
                end = "unreadable summary"
        ends[end] = ends.get(end, 0) + 1
        if run is None:
            continue
        if run["goals"] and all(done for done, _ in run["goals"]):
            reached += 1
            times.append(run["goals"][-1][1])
        clearances += [] if run["clearance"] is None else [run["clearance"]]
        worker_distances += [] if run["worker"] is None else [run["worker"]]
        contact_steps += run["contact_steps"]
    runs = len(run_dirs)
    return {"scenario": name, "runs": runs,
            "ends": "; ".join(f"{end} {count}" for end, count in sorted(ends.items(), key=lambda e: (-e[1], e[0]))),
            "reached": reached, "wilson": wilson(reached, runs),
            "time_median_s": percentile(times, 0.5) if times else None,
            "time_p90_s": percentile(times, 0.9) if times else None,
            "min_clearance_m": min(clearances, default=None), "min_worker_m": min(worker_distances, default=None),
            "contact_steps": contact_steps}


def number(value, digits):
    return "" if value is None else f"{value:.{digits}f}"


def command_table(args):
    root = Path(args.dir)
    rows = []
    for scenario in sorted(p for p in root.iterdir() if p.is_dir()) if root.is_dir() else []:
        run_dirs = sorted(scenario.glob("seed_*"), key=lambda p: (len(p.name), p.name))
        if run_dirs:
            rows.append(scenario_row(scenario.name, run_dirs))
    if not rows:
        raise UsageError(f"{root}: no runs (expected <scenario>/seed_<n>/summary.json)")
    if args.format == "csv":
        text = io.StringIO()
        table = csv.writer(text, lineterminator="\n")
        table.writerow(["scenario", "runs", "ends", "reached", "wilson_lo", "wilson_hi", "time_median_s", "time_p90_s",
                        "min_clearance_m", "min_worker_m", "contact_steps"])
        for r in rows:
            table.writerow([r["scenario"], r["runs"], r["ends"], r["reached"], number(r["wilson"][0], 3),
                            number(r["wilson"][1], 3), number(r["time_median_s"], 2), number(r["time_p90_s"], 2),
                            number(r["min_clearance_m"], 3), number(r["min_worker_m"], 3), r["contact_steps"]])
        say(text.getvalue(), end="")
        return 0
    say("| scenario | runs | ends | reached (95 % interval) | time median (s) | time p90 (s) | clearance (m) | "
          "to workers (m) | contact steps |")
    say("|---|---|---|---|---|---|---|---|---|")
    for r in rows:
        interval = f"{r['reached']}/{r['runs']} [{r['wilson'][0]:.3f}, {r['wilson'][1]:.3f}]"
        ends = r["ends"].replace("|", "\\|")
        say(f"| {r['scenario']} | {r['runs']} | {ends} | {interval} | {number(r['time_median_s'], 2)} | "
              f"{number(r['time_p90_s'], 2)} | {number(r['min_clearance_m'], 3)} | {number(r['min_worker_m'], 3)} | "
              f"{r['contact_steps']} |")
    return 0


def read_log(path):
    """A run log's header and its State frames, each its JSON header with "true" and "measured" (x, y, yaw and the six
    joints). ValueError for a file that is no run log of this schema."""
    data = Path(path).read_bytes()
    if data[:8] != b"MMRUNLG1":
        raise ValueError(f"{path}: not a run log")
    chunks, at = [], 8
    try:
        while at < len(data):  # chunks: [u32 raw length][u32 packed length][zlib]
            raw_length, packed_length = struct.unpack_from("<II", data, at)
            chunks.append(zlib.decompress(data[at + 8:at + 8 + packed_length]))
            if len(chunks[-1]) != raw_length or at + 8 + packed_length > len(data):
                raise ValueError(f"{path}: a corrupt chunk")
            at += 8 + packed_length
    except (struct.error, zlib.error):
        raise ValueError(f"{path}: a truncated or corrupt chunk") from None
    raw = b"".join(chunks)
    header, states, at = None, [], 0
    while at < len(raw):  # frames: [u32 length][u16 type][u32 json length][json][u32 blocks]{[u32 n][float32...]}
        try:
            length, kind, json_length = struct.unpack_from("<IHI", raw, at)
            end = at + 4 + length
            fields = json.loads(raw[at + 10:at + 10 + json_length])
            block_at = at + 10 + json_length
            (count,) = struct.unpack_from("<I", raw, block_at)
            block_at += 4
            blocks = []
            for _ in range(count):
                (n,) = struct.unpack_from("<I", raw, block_at)
                blocks.append(struct.unpack_from(f"<{n}f", raw, block_at + 4))
                block_at += 4 + 4 * n
            state = {**fields, "true": list(blocks[0]), "measured": list(blocks[1])} if kind == STATE else None
        except (struct.error, ValueError, IndexError, TypeError):
            raise ValueError(f"{path}: a malformed frame") from None
        if block_at != end:
            raise ValueError(f"{path}: a frame's lengths do not add up")
        if header is None:
            if kind != HELLO or not isinstance(fields, dict):
                raise ValueError(f"{path}: no header")
            if fields.get("schema") != SCHEMA:
                raise ValueError(f"{path}: schema {fields.get('schema')}, this tool reads schema {SCHEMA}")
            header = fields
        elif state:
            states.append(state)
        at = end
    if header is None:
        raise ValueError(f"{path}: no header")
    return header, states


def goal_text(goal):
    return f"reached at {goal[1]:.3f} s" if goal[0] else "not reached"


def command_diverge(args):
    a, b = Path(args.run_a), Path(args.run_b)
    states_a, states_b = read_log(a / "run.mmlog")[1], read_log(b / "run.mmlog")[1]
    for run, states in ((a, states_a), (b, states_b)):
        if not states:
            raise ValueError(f"{run / 'run.mmlog'}: no State frames")
    parted = False
    for k, (sa, sb) in enumerate(zip(states_a, states_b)):
        if abs(sa["t"] - sb["t"]) > 1e-9:  # the runs step differently: their frames are not at the same times
            say(f"frame {k} is at t = {sa['t']:.3f} s in A and at t = {sb['t']:.3f} s in B")
            parted = True
            break
        apart = math.hypot(sa["true"][0] - sb["true"][0], sa["true"][1] - sb["true"][1])
        if apart > args.tolerance_m:
            say(f"first parting frame: {k} at t = {sa['t']:.3f} s ({apart:.4f} m apart)")
            parted = True
            break
    if not parted:
        say(f"no parting frame in {min(len(states_a), len(states_b))} frames (tolerance {args.tolerance_m} m)")
    if len(states_a) != len(states_b):
        (short, n), (long, m) = sorted((("A", len(states_a)), ("B", len(states_b))), key=lambda e: e[1])
        say(f"{short} ends after {n} frames, {long} has {m}")
        parted = True
    goals_a = read_summary(a / "summary.json")["goals"] if (a / "summary.json").exists() else None
    goals_b = read_summary(b / "summary.json")["goals"] if (b / "summary.json").exists() else None
    if goals_a is None or goals_b is None:
        say("no summary.json in " + " and ".join(n for n, g in (("A", goals_a), ("B", goals_b)) if g is None))
        return 1 if parted else 0
    if len(goals_a) != len(goals_b):
        say(f"A has {len(goals_a)} goals, B has {len(goals_b)}")
        return 1
    for i, (ga, gb) in enumerate(zip(goals_a, goals_b)):
        if ga != gb:
            say(f"goal {i}: {goal_text(ga)} in A, {goal_text(gb)} in B")
            return 1
    say("the goal results are the same")
    return 1 if parted else 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    commands = parser.add_subparsers(dest="command_name", required=True)
    run = commands.add_parser("run", help="run a tool once per scenario and seed")
    run.add_argument("--command", required=True, help="the tool's command line with {scenario}, {seed} and {out}")
    run.add_argument("--scenarios", required=True, help="names, separated by commas")
    run.add_argument("--seeds", required=True, help="as in 1-5 or 1,3,7")
    run.add_argument("--out", required=True)
    run.add_argument("--jobs", type=int, default=1, help="runs at the same time (default 1)")
    run.set_defaults(function=command_run)
    table = commands.add_parser("table", help="a table of a batch's summaries")
    table.add_argument("dir")
    table.add_argument("--format", choices=("markdown", "csv"), default="markdown")
    table.set_defaults(function=command_table)
    diverge = commands.add_parser("diverge", help="where two runs part")
    diverge.add_argument("run_a")
    diverge.add_argument("run_b")
    diverge.add_argument("--tolerance-m", type=float, default=0.001)
    diverge.set_defaults(function=command_diverge)
    args = parser.parse_args(argv)
    try:
        return args.function(args)
    except (UsageError, ValueError, OSError) as error:
        say(f"campaign.py: {error}", "stderr")
        return 2


def settle(stream):
    """Sends what `stream` still holds. What it cannot send is dropped: Python would fail on it again at exit and
    put its own exit status in place of the tool's."""
    if stream is None:
        return
    try:
        stream.flush()
    except OSError as error:
        if not isinstance(error, BrokenPipeError):
            unwritten.append(error)
        null = os.open(os.devnull, os.O_WRONLY)
        os.dup2(null, stream.fileno())
        os.close(null)


def close_output(status):
    """Sends what is still to be written and returns the exit status: output that could not be written is an error
    (2, unless the status already tells of another); a reader that left is not."""
    settle(sys.stdout)
    if unwritten:
        say(f"campaign.py: {unwritten[0]}", "stderr")
        status = status or 2
    settle(sys.stderr)  # last: the message itself may have nowhere to go
    return status


if __name__ == "__main__":
    try:
        ended = main()
    except SystemExit as leave:  # the argument parser's own end: its help, or a usage error
        ended = leave.code
    sys.exit(close_output(ended))
