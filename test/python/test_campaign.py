"""tools/campaign.py: batches of runs, a table of their summaries, and where two runs part. The summaries and logs
are written here; one log is a run the test bed's runner wrote (test/data/run_open_yard)."""
import csv
import json
import os
import shlex
import struct
import subprocess
import sys
import zlib
from pathlib import Path

import pytest

import campaign

FIXTURE = Path(__file__).resolve().parents[1] / "data" / "run_open_yard"


def frame(kind, header, blocks=()):
    """One frame as include/site_testbed/frames.hpp lays it out."""
    text = json.dumps(header).encode()
    body = struct.pack("<HI", kind, len(text)) + text + struct.pack("<I", len(blocks))
    for block in blocks:
        body += struct.pack("<I", len(block)) + struct.pack(f"<{len(block)}f", *block)
    return struct.pack("<I", len(body)) + body


def write_log(path, poses, chunk=3, dt=0.02, measured=None, schema=3, hello=True):
    """A run log with one State frame per true (x, y, yaw), `dt` apart, in chunks of `chunk` frames; `measured`: the
    measured poses where they are not the true ones."""
    frames = [frame(1, {"schema": schema, "scenario": "s"})] if hello else []
    for k, (x, y, yaw) in enumerate(poses):
        true = [x, y, yaw] + [0.0] * 6
        seen = list(measured[k]) + [0.0] * 6 if measured else true
        frames.append(frame(10, {"t": dt * (k + 1), "goal": 0, "contacts": 0, "schema": schema},
                            [true, seen, [0.0] * 8]))
    out = b"MMRUNLG1"
    for i in range(0, len(frames), chunk):
        raw = b"".join(frames[i:i + chunk])
        packed = zlib.compress(raw)
        out += struct.pack("<II", len(raw), len(packed)) + packed
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_bytes(out)


def write_summary(run_dir, reached, time_s=None, end="finished", clearance=0.5, contacts=0, workers=()):
    run_dir = Path(run_dir)
    run_dir.mkdir(parents=True, exist_ok=True)
    goals = [{"reached": r, "time_s": t, "min_clearance_m": clearance, "contact_steps": 0}
             for r, t in zip(reached, time_s or [None] * len(reached))]
    summary = {"scenario": run_dir.parent.name, "end": end, "goals": goals, "min_clearance_m": clearance,
               "contact_steps": contacts,
               "workers": [{"name": f"w{i}", "min_robot_m": d[0], "min_panel_m": d[1], "contact_steps": 0}
                           for i, d in enumerate(w if isinstance(w, tuple) else (w, w) for w in workers)]}
    (run_dir / "summary.json").write_text(json.dumps(summary))


# A stand-in for a controller's tool: writes a summary into its --out, or fails for seed 2 of scenario "b"; it takes
# its time for scenario "slow".
TOOL = """
import json, pathlib, sys, time
scenario, seed, out = sys.argv[1], int(sys.argv[2]), pathlib.Path(sys.argv[3])
if scenario == "slow":
    time.sleep(0.2)
if scenario == "b" and seed == 2:
    sys.stderr.write("x" * 5000 + " the planner gave up\\n")
    sys.exit(3)
out.mkdir(parents=True, exist_ok=True)
(out / "summary.json").write_text(json.dumps({"scenario": scenario, "end": "finished", "contact_steps": 0,
    "min_clearance_m": 0.4, "workers": [], "goals": [{"reached": True, "time_s": 10.0 + seed}]}))
"""


def tool_command(tmp_path, more=""):
    tool = tmp_path / "tool.py"
    tool.write_text(TOOL)
    return f"{shlex.quote(sys.executable)} {shlex.quote(str(tool))} {{scenario}} {{seed}} {{out}}{more}"


def run_batch(tmp_path, scenarios, seeds, jobs=1, more=""):
    out = tmp_path / "batch"
    status = campaign.main(["run", "--command", tool_command(tmp_path, more), "--scenarios", scenarios,
                            "--seeds", seeds, "--out", str(out), "--jobs", str(jobs)])
    return status, out


def test_run_covers_each_scenario_and_seed(tmp_path):
    status, out = run_batch(tmp_path, "a,c", "1-3,7", jobs=2)
    assert status == 0
    for scenario in ("a", "c"):
        for seed in (1, 2, 3, 7):
            summary = json.loads((out / scenario / f"seed_{seed}" / "summary.json").read_text())
            assert summary["scenario"] == scenario and summary["goals"][0]["time_s"] == 10.0 + seed
    runs = json.loads((out / "runs.json").read_text())["runs"]
    expected = [(s, n, 0) for s in ("a", "c") for n in (1, 2, 3, 7)]
    assert [(r["scenario"], r["seed"], r["status"]) for r in runs] == expected


def test_run_goes_on_after_a_failed_run(tmp_path):
    status, out = run_batch(tmp_path, "b", "1-3")
    assert status == 1  # one run failed
    runs = json.loads((out / "runs.json").read_text())["runs"]
    assert [r["status"] for r in runs] == [0, 3, 0]
    assert runs[1]["stderr"].endswith("the planner gave up\n") and len(runs[1]["stderr"]) <= 2000
    assert (out / "b" / "seed_3" / "summary.json").exists()


def test_run_records_a_command_that_cannot_start(tmp_path):
    out = tmp_path / "batch"
    status = campaign.main(["run", "--command", "no_such_tool_here {scenario} {seed} {out}", "--scenarios", "a",
                            "--seeds", "1,2", "--out", str(out)])
    assert status == 1
    runs = json.loads((out / "runs.json").read_text())["runs"]
    assert [r["status"] for r in runs] == [None, None] and "no_such_tool_here" in runs[0]["stderr"]


def test_run_keeps_a_path_with_spaces_whole(tmp_path):
    spaced = tmp_path / "my dir"
    spaced.mkdir()
    status, out = run_batch(spaced, "a", "1")
    assert status == 0 and (out / "a" / "seed_1" / "summary.json").exists()


def test_run_fills_only_its_three_fields(tmp_path, capsys):
    # other braces in the command are the tool's own
    status, out = run_batch(tmp_path, "a", "1", more=""" --config '{"k": 1}' --tag x_{seed}_y""")
    assert status == 0 and (out / "a" / "seed_1" / "summary.json").exists()
    assert campaign.main(["run", "--command", "tool {scenario} {seed:03d} {out}", "--scenarios", "a", "--seeds", "1",
                          "--out", str(tmp_path / "x")]) == 2
    assert "{seed}" in capsys.readouterr().err
    assert campaign.main(["run", "--command", "tool '{scenario} {seed} {out}", "--scenarios", "a", "--seeds", "1",
                          "--out", str(tmp_path / "x")]) == 2  # a quote that does not close


def test_run_starts_in_an_empty_directory(tmp_path, capsys):
    # a second batch into the first one's directory would leave the first one's summaries where its own runs failed
    status, out = run_batch(tmp_path, "a", "1-2")
    assert status == 0
    before = (out / "runs.json").read_text()
    assert run_batch(tmp_path, "a", "1-2")[0] == 2
    assert "not empty" in capsys.readouterr().err
    assert (out / "runs.json").read_text() == before


def test_run_takes_each_scenario_and_seed_once_and_only_names(tmp_path, capsys):
    status, out = run_batch(tmp_path, "a,a", "1,1-2,2")
    assert status == 0
    runs = json.loads((out / "runs.json").read_text())["runs"]
    assert [(r["scenario"], r["seed"]) for r in runs] == [("a", 1), ("a", 2)]
    for name in ("../esc", "a/b", ".hidden", "a b"):
        assert campaign.main(["run", "--command", tool_command(tmp_path), "--scenarios", name, "--seeds", "1",
                              "--out", str(tmp_path / "other")]) == 2
        assert "--scenarios" in capsys.readouterr().err
    assert not (tmp_path / "esc").exists() and not (tmp_path / "other").exists()


def test_run_interrupted_keeps_the_finished_runs(tmp_path, monkeypatch):
    run_one = campaign.run_one

    def interrupted_at_seed_2(tokens, scenario, seed, out):
        if seed == 2:
            raise KeyboardInterrupt
        return run_one(tokens, scenario, seed, out)

    def closed(*args, **kwargs):  # and nobody reads what it says about it (| head, gone by now)
        raise BrokenPipeError(32, "Broken pipe")

    monkeypatch.setattr(campaign, "run_one", interrupted_at_seed_2)
    monkeypatch.setattr(campaign, "print", closed, raising=False)
    status, out = run_batch(tmp_path, "a", "1-4")
    assert status == 130
    record = json.loads((out / "runs.json").read_text())
    assert record["interrupted"] is True
    seeds = [r["seed"] for r in record["runs"]]  # a run that started before the interrupt was seen may have ended too
    assert seeds[0] == 1 and 2 not in seeds and all(r["status"] == 0 for r in record["runs"])


def test_run_records_a_run_whose_directory_cannot_be_made(tmp_path, monkeypatch):
    # that run is recorded as not started, and the batch goes on
    mkdir = campaign.Path.mkdir

    def blocked(self, *args, **kwargs):
        if self.name == "seed_2" and self.parent.name == "a":
            raise PermissionError(13, "Permission denied", str(self))
        return mkdir(self, *args, **kwargs)

    monkeypatch.setattr(campaign.Path, "mkdir", blocked)
    status, out = run_batch(tmp_path, "a", "1-3")
    assert status == 1
    runs = json.loads((out / "runs.json").read_text())["runs"]
    assert [(r["seed"], r["status"]) for r in runs] == [(1, 0), (2, None), (3, 0)]
    assert "Permission denied" in runs[1]["stderr"]


def test_run_keeps_its_record_and_status_when_its_reader_leaves(tmp_path):
    # campaign.py run ... | head -c 1: the progress lines go to a closed pipe; the runs, their record and the exit
    # status stay (the runs are slow, so three of them end after the reader left)
    out = tmp_path / "batch"
    process = subprocess.Popen([sys.executable, campaign.__file__, "run", "--command", tool_command(tmp_path),
                                "--scenarios", "slow", "--seeds", "1-4", "--out", str(out)],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    process.stdout.read(1)
    process.stdout.close()
    assert process.wait(timeout=60) == 0
    assert process.stderr.read() == b""
    runs = json.loads((out / "runs.json").read_text())["runs"]
    assert [(r["seed"], r["status"]) for r in runs] == [(1, 0), (2, 0), (3, 0), (4, 0)]


def long_batch(root, scenarios):
    """A batch whose table is far longer than a pipe holds (about 250 bytes a row)."""
    for i in range(scenarios):
        write_summary(root / f"s{i:04d}{'x' * 195}" / "seed_1", [True], [10.0])
    return root


def test_a_long_table_whose_reader_leaves_is_not_an_error(tmp_path):
    # campaign.py table ... | head -c 1: the reader has what it wanted
    process = subprocess.Popen([sys.executable, campaign.__file__, "table", str(long_batch(tmp_path / "batch", 800))],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    process.stdout.read(1)
    process.stdout.close()
    assert process.wait(timeout=60) == 0
    assert process.stderr.read() == b""


@pytest.mark.skipif(not os.path.exists("/dev/full"), reason="no /dev/full here")
@pytest.mark.parametrize("scenarios", [1, 800])  # written when the tool ends; written while the table is printed
def test_a_table_that_cannot_be_written_is_an_error(tmp_path, scenarios):
    with open("/dev/full", "w") as full:
        done = subprocess.run([sys.executable, campaign.__file__, "table", str(long_batch(tmp_path / "b", scenarios))],
                              stdout=full, stderr=subprocess.PIPE, timeout=60)
    assert done.returncode == 2
    assert done.stderr.decode().count("campaign.py: ") == 1 and "No space left" in done.stderr.decode()
    assert "Exception ignored" not in done.stderr.decode()


UNBUFFERED = pytest.mark.parametrize("python", [[], ["-u"]])  # python -u writes every line at once


@pytest.mark.skipif(not os.path.exists("/dev/full"), reason="no /dev/full here")
@UNBUFFERED
def test_run_whose_progress_cannot_be_written_keeps_its_record_and_says_so(tmp_path, python):
    out = tmp_path / "batch"
    with open("/dev/full", "w") as full:
        done = subprocess.run([sys.executable] + python + [campaign.__file__, "run", "--command",
                               tool_command(tmp_path), "--scenarios", "a", "--seeds", "1-2", "--out", str(out)],
                              stdout=full, stderr=subprocess.PIPE, timeout=60)
    assert done.returncode == 2
    assert done.stderr.decode().count("campaign.py: ") == 1 and "No space left" in done.stderr.decode()
    assert [r["status"] for r in json.loads((out / "runs.json").read_text())["runs"]] == [0, 0]


@pytest.mark.skipif(not os.path.exists("/dev/full"), reason="no /dev/full here")
def test_help_that_cannot_be_written_is_an_error():
    with open("/dev/full", "w") as full:
        done = subprocess.run([sys.executable, campaign.__file__, "--help"], stdout=full, stderr=subprocess.PIPE,
                              timeout=60)
    assert done.returncode == 2
    assert "No space left" in done.stderr.decode() and "Exception ignored" not in done.stderr.decode()


@pytest.mark.parametrize("more", [[], ["--format", "csv"]])
def test_a_table_with_its_output_closed_from_the_start(tmp_path, more):
    # campaign.py table DIR >&-
    done = subprocess.run(["sh", "-c", 'exec "$0" "$@" >&-', sys.executable, campaign.__file__, "table",
                           str(long_batch(tmp_path / "batch", 1))] + more, stderr=subprocess.PIPE, timeout=60)
    assert (done.returncode, done.stderr) == (0, b"")


def test_an_error_with_nowhere_to_say_it_keeps_its_status(tmp_path):
    # campaign.py table NOTHING 2>&-: the message does not go to the table's reader instead
    done = subprocess.run(["sh", "-c", 'exec "$0" "$@" 2>&-', sys.executable, campaign.__file__, "table",
                           str(tmp_path / "nothing")], stdout=subprocess.PIPE, timeout=60)
    assert (done.returncode, done.stdout) == (2, b"")


def parting_runs(root):
    """Two runs that part, as diverge's arguments."""
    poses = [(0.1 * k, 0.0, 0.0) for k in range(10)]
    write_log(root / "a" / "run.mmlog", poses)
    write_log(root / "b" / "run.mmlog", [(x, y + 0.5, yaw) for x, y, yaw in poses])
    return ["diverge", str(root / "a"), str(root / "b")]


@UNBUFFERED
def test_diverge_keeps_its_status_when_nobody_reads_it(tmp_path, python):
    reader, writer = os.pipe()
    os.close(reader)  # a pipe whose reader has left
    try:
        done = subprocess.run([sys.executable] + python + [campaign.__file__] + parting_runs(tmp_path),
                              stdout=writer, stderr=subprocess.PIPE, timeout=60)
    finally:
        os.close(writer)
    assert (done.returncode, done.stderr) == (1, b"")


@pytest.mark.skipif(not os.path.exists("/dev/full"), reason="no /dev/full here")
@UNBUFFERED
def test_the_status_is_kept_when_nothing_at_all_can_be_written(tmp_path, python):
    # campaign.py ... > batch.log 2>&1 on a full disk
    for arguments, status in ((parting_runs(tmp_path), 1), (["table", str(long_batch(tmp_path / "batch", 1))], 2)):
        with open("/dev/full", "w") as full:
            done = subprocess.run([sys.executable] + python + [campaign.__file__] + arguments, stdout=full,
                                  stderr=subprocess.STDOUT, timeout=60)
        assert done.returncode == status


def test_run_refuses_a_template_without_its_fields(tmp_path, capsys):
    assert campaign.main(["run", "--command", "tool {scenario} {out}", "--scenarios", "a", "--seeds", "1",
                          "--out", str(tmp_path / "x")]) == 2
    assert "{seed}" in capsys.readouterr().err
    assert campaign.main(["run", "--command", "tool {scenario} {seed} {out}", "--scenarios", "a", "--seeds", "3-1",
                          "--out", str(tmp_path / "x")]) == 2


def test_table_wilson_interval():
    lo, hi = campaign.wilson(8, 10)
    assert round(lo, 3) == 0.490 and round(hi, 3) == 0.943
    assert campaign.wilson(0, 5)[0] == 0.0 and campaign.wilson(5, 5)[1] == 1.0
    with pytest.raises(ValueError):
        campaign.wilson(1, 0)


def test_table_counts_ends_and_contacts(tmp_path, capsys):
    for seed in range(1, 9):  # 8 of 10 reached, at 11..18 s
        write_summary(tmp_path / "yard" / f"seed_{seed}", [True], [10.0 + seed], clearance=0.3 + 0.01 * seed,
                      contacts=2 if seed == 4 else 0, workers=[1.0 + seed, 0.8 + seed])
    write_summary(tmp_path / "yard" / "seed_9", [False], end="time limit", clearance=None)
    (tmp_path / "yard" / "seed_10").mkdir()  # a run that wrote no summary
    write_summary(tmp_path / "two_goals" / "seed_1", [True, False], [5.0, None], end="time limit")
    (tmp_path / "runs.json").write_text("{}")  # beside the scenarios: not one of them

    assert campaign.main(["table", str(tmp_path), "--format", "csv"]) == 0
    lines = capsys.readouterr().out.strip().splitlines()
    assert lines[0] == ("scenario,runs,ends,reached,wilson_lo,wilson_hi,time_median_s,time_p90_s,min_clearance_m,"
                        "min_worker_m,contact_steps")
    rows = {line.split(",")[0]: line.split(",") for line in lines[1:]}
    assert list(rows) == ["two_goals", "yard"]
    yard = rows["yard"]
    assert yard[1] == "10" and yard[2] == "finished 8; no summary 1; time limit 1" and yard[3] == "8"
    assert (yard[4], yard[5]) == ("0.490", "0.943")
    assert (yard[6], yard[7]) == ("14.50", "17.30")  # the median and the 90th percentile of 11..18
    assert (yard[8], yard[9], yard[10]) == ("0.310", "1.800", "2")
    two = rows["two_goals"]  # a run counts as reached when every goal was
    assert two[1] == "1" and two[3] == "0" and (two[6], two[7], two[9]) == ("", "", "")

    assert campaign.main(["table", str(tmp_path)]) == 0
    markdown = capsys.readouterr().out
    assert "| yard | 10 | finished 8; no summary 1; time limit 1 | 8/10 [0.490, 0.943] | 14.50 | 17.30 |" in markdown


def test_table_takes_the_last_goal_and_the_nearest_of_robot_and_panel(tmp_path, capsys):
    # every goal reached: the time is the last goal's; a worker out of range has no distance
    write_summary(tmp_path / "s" / "seed_1", [True, True], [5.0, 12.0], workers=[(2.0, 0.7), (None, None)])
    write_summary(tmp_path / "s" / "seed_2", [True, True], [6.0, 14.0], workers=[(0.9, 1.5)])
    assert campaign.main(["table", str(tmp_path), "--format", "csv"]) == 0
    row = next(csv.reader(capsys.readouterr().out.splitlines()[1:]))
    assert row[3] == "2" and row[6] == "13.00" and row[9] == "0.700"


def test_table_counts_a_summary_it_cannot_read(tmp_path, capsys):
    write_summary(tmp_path / "s" / "seed_1", [True], [5.0])
    whole = (tmp_path / "s" / "seed_1" / "summary.json").read_text()
    for seed, text in ((2, whole[:len(whole) // 2]), (3, "[]"), (4, '{"goals": []}'),
                       (5, '{"end": "finished", "goals": [{"time_s": 1.0}]}')):
        (tmp_path / "s" / f"seed_{seed}").mkdir()
        (tmp_path / "s" / f"seed_{seed}" / "summary.json").write_text(text)
    assert campaign.main(["table", str(tmp_path), "--format", "csv"]) == 0
    row = next(csv.reader(capsys.readouterr().out.splitlines()[1:]))
    assert row[1] == "5" and row[2] == "unreadable summary 4; finished 1" and row[3] == "1"


def test_table_keeps_its_columns_whatever_an_end_says(tmp_path, capsys):
    write_summary(tmp_path / "s" / "seed_1", [False], end='error: bad value "q", at 3 | 4\nline two')
    assert campaign.main(["table", str(tmp_path), "--format", "csv"]) == 0
    rows = list(csv.reader(capsys.readouterr().out.splitlines()))
    assert [len(row) for row in rows] == [11, 11]
    assert rows[1][2] == 'error: bad value "q", at 3 | 4 line two 1'
    assert campaign.main(["table", str(tmp_path)]) == 0
    lines = capsys.readouterr().out.splitlines()
    assert len(lines) == 3 and lines[2].replace("\\|", "").count("|") == lines[0].count("|")


def test_table_of_no_runs_fails(tmp_path, capsys):
    assert campaign.main(["table", str(tmp_path)]) == 2
    assert "no runs" in capsys.readouterr().err


def test_diverge_finds_the_first_parting_frame(tmp_path, capsys):
    a = [(0.01 * k, 0.0, 0.0) for k in range(10)]
    b = [(0.01 * k, 0.0005 if k < 6 else 0.002 * (k - 5), 0.0) for k in range(10)]  # parts at frame 6
    write_log(tmp_path / "a" / "run.mmlog", a)
    write_log(tmp_path / "b" / "run.mmlog", b)
    write_summary(tmp_path / "a", [True, True], [3.0, 9.0])
    write_summary(tmp_path / "b", [True, False], [3.0, None], end="time limit")
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "b")]) == 1
    out = capsys.readouterr().out
    assert "first parting frame: 6 at t = 0.140 s (0.0020 m apart)" in out
    assert "goal 1: reached at 9.000 s in A, not reached in B" in out
    # a wider tolerance moves the parting on
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "b"), "--tolerance-m", "0.005"]) == 1
    assert "first parting frame: 8 at t = 0.180 s" in capsys.readouterr().out


def test_diverge_reports_none_for_equal_runs(tmp_path, capsys):
    poses = [(0.01 * k, 0.02 * k, 0.1) for k in range(7)]
    for name in ("a", "b"):
        write_log(tmp_path / name / "run.mmlog", poses)
        write_summary(tmp_path / name, [True], [4.0])
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "b")]) == 0
    out = capsys.readouterr().out
    assert "no parting frame in 7 frames" in out and "the goal results are the same" in out


def test_diverge_reports_a_run_that_ends_sooner(tmp_path, capsys):
    poses = [(0.01 * k, 0.0, 0.0) for k in range(9)]
    write_log(tmp_path / "a" / "run.mmlog", poses)
    write_log(tmp_path / "b" / "run.mmlog", poses[:5])
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "b")]) == 1
    assert "B ends after 5 frames, A has 9" in capsys.readouterr().out


def test_diverge_compares_the_true_poses_at_the_same_times(tmp_path, capsys):
    poses = [(0.01 * k, 0.0, 0.0) for k in range(8)]
    off = [(x, 0.01, 0.0) for x, _, _ in poses]
    write_log(tmp_path / "a" / "run.mmlog", poses)
    write_log(tmp_path / "seen" / "run.mmlog", poses, measured=off)  # the same run, measured differently
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "seen")]) == 0
    write_log(tmp_path / "true" / "run.mmlog", off, measured=poses)
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "true")]) == 1  # the paths decide
    capsys.readouterr()
    # frames at other times are not the same frames, also with the robot in the same places
    write_log(tmp_path / "fine" / "run.mmlog", poses, dt=0.002)
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "fine")]) == 1
    assert "frame 0 is at t = 0.020 s in A and at t = 0.002 s in B" in capsys.readouterr().out


def test_diverge_exit_status_covers_paths_and_goals(tmp_path, capsys):
    poses = [(0.01 * k, 0.0, 0.0) for k in range(6)]
    for name, shift, times in (("a", 0.0, [4.0, 9.0]), ("path", 0.01, [4.0, 9.0]), ("time", 0.0, [4.0, 9.02])):
        write_log(tmp_path / name / "run.mmlog", [(x, y + shift, yaw) for x, y, yaw in poses])
        write_summary(tmp_path / name, [True, True], times)
    # the paths part and the goals agree
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "path")]) == 1
    assert "the goal results are the same" in capsys.readouterr().out
    # the paths agree and a goal's time differs
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "time")]) == 1
    assert "goal 1: reached at 9.000 s in A, reached at 9.020 s in B" in capsys.readouterr().out
    write_summary(tmp_path / "time", [True], [4.0])
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "time")]) == 1
    assert "A has 2 goals, B has 1" in capsys.readouterr().out
    # exactly at the tolerance is not past it (0.25 is exact in the log's 32-bit floats)
    write_log(tmp_path / "quarter" / "run.mmlog", [(x, 0.25, yaw) for x, _, yaw in poses])
    write_summary(tmp_path / "quarter", [True, True], [4.0, 9.0])
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "quarter"), "--tolerance-m", "0.25"]) == 0
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "quarter"), "--tolerance-m", "0.2"]) == 1


def test_diverge_names_what_it_cannot_read(tmp_path, capsys):
    write_log(tmp_path / "a" / "run.mmlog", [(0.0, 0.0, 0.0)])
    write_log(tmp_path / "empty" / "run.mmlog", [])
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "empty")]) == 2
    assert "no State frames" in capsys.readouterr().err
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "none")]) == 2
    (tmp_path / "dir" / "run.mmlog").mkdir(parents=True)
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "dir")]) == 2
    write_log(tmp_path / "b" / "run.mmlog", [(0.0, 0.0, 0.0)])
    (tmp_path / "b" / "summary.json").write_text('{"end": "finished"}')
    write_summary(tmp_path / "a", [True], [1.0])
    capsys.readouterr()
    assert campaign.main(["diverge", str(tmp_path / "a"), str(tmp_path / "b")]) == 2
    assert "summary.json" in capsys.readouterr().err


def test_reads_a_log_the_runner_wrote():
    header, states = campaign.read_log(FIXTURE / "run.mmlog")
    assert header["scenario"] == "v2_open_yard_nav" and header["schema"] == 3
    assert len(states) == 10  # 0.2 s in 20 ms cycles
    assert [round(s["t"], 6) for s in states] == [round(0.02 * (k + 1), 6) for k in range(10)]
    assert all(len(s["true"]) == 9 and len(s["measured"]) == 9 for s in states)
    # one cycle after the start the base is within a cycle's travel of the header's start
    assert states[0]["true"][:2] == pytest.approx(header["start"][:2], abs=0.02)
    assert campaign.main(["diverge", str(FIXTURE), str(FIXTURE)]) == 0


def test_refuses_a_file_that_is_no_run_log(tmp_path):
    (tmp_path / "run.mmlog").write_bytes(b"not a log at all")
    with pytest.raises(ValueError):
        campaign.read_log(tmp_path / "run.mmlog")
    write_log(tmp_path / "old" / "run.mmlog", [(0.0, 0.0, 0.0)])
    raw = (tmp_path / "old" / "run.mmlog").read_bytes()
    (tmp_path / "cut.mmlog").write_bytes(raw[:-5])
    with pytest.raises(ValueError):
        campaign.read_log(tmp_path / "cut.mmlog")
    write_log(tmp_path / "schema.mmlog", [(0.0, 0.0, 0.0)], schema=2)
    with pytest.raises(ValueError, match="schema 2"):
        campaign.read_log(tmp_path / "schema.mmlog")
    write_log(tmp_path / "headless.mmlog", [(0.0, 0.0, 0.0)], hello=False)  # starts with a State frame
    with pytest.raises(ValueError, match="no header"):
        campaign.read_log(tmp_path / "headless.mmlog")
