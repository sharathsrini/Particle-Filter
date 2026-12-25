"""Where it breaks, measured. Every number in the README's "Where it breaks" section comes from here.

  python3 examples/limits.py            run everything, save limits.json, rewrite that README section
  python3 examples/limits.py --check    run everything again and fail if the README no longer agrees
  python3 examples/limits.py --text     only compare the README with the saved numbers (takes a second)

Needs only a C++17 compiler and Python 3.9. A full run takes a few minutes on four cores.
"""
import csv
import io
import json
import math
import os
import pathlib
import statistics
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
SAVED = ROOT / "examples" / "limits.json"
README = ROOT / "README.md"
START, END = "<!-- limits:start -->", "<!-- limits:end -->"
RUNS = 200
SIZES = [20, 50, 100, 200, 500, 1000, 2000]


# ------------------------------------------------------------------ running

def build():
    ready = os.environ.get("BENCH")
    if ready:
        return ready
    out = pathlib.Path(tempfile.mkdtemp()) / "bench"
    sources = [str(ROOT / "examples" / "bench.cpp"), *map(str, sorted((ROOT / "locate" / "src").glob("*.cpp")))]
    subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-O3", "-I", str(ROOT / "locate" / "include"),
                    *sources, "-pthread", "-o", str(out)], check=True)
    return str(out)


class Bench:
    def __init__(self):
        self.program = build()

    def __call__(self, **options):
        options.setdefault("runs", RUNS)
        options["threads"] = os.cpu_count() or 1
        words = [f"{key}={value}" for key, value in options.items()]
        text = subprocess.run([self.program, *words], check=True, capture_output=True, text=True).stdout
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(io.StringIO(text))]


# ------------------------------------------------------------------ summarising

def share(hits, runs):
    """A count, and the range the true rate probably lies in (95% Wilson interval), in percent."""
    z, p = 1.959964, hits / runs
    middle = (p + z * z / (2 * runs)) / (1 + z * z / runs)
    half = z * math.sqrt(p * (1 - p) / runs + z * z / (4 * runs * runs)) / (1 + z * z / runs)
    return {"hits": hits, "runs": runs, "low": round(100 * max(0, middle - half), 1), "high": round(100 * min(1, middle + half), 1)}


def spread(values, digits=3):
    """Median and the range that holds the middle 80% of runs."""
    if len(values) < 2:
        return None
    tenths = statistics.quantiles(values, n=10, method="inclusive")
    return {"median": round(statistics.median(values), digits), "low": round(tenths[0], digits), "high": round(tenths[-1], digits)}


def found(rows, who, seconds):
    """Within a metre, and still there three seconds later, by the end of the run."""
    return [r for r in rows if r[who + "_lost_at"] <= seconds - 3]


def recovery(rows, who, seconds):
    good = found(rows, who, seconds)
    return {"found": share(len(good), len(rows)), "seconds": spread([max(r[who + "_lost_at"], 0) for r in good], 1),
            "error": spread([r[who + "_error"] for r in rows]), "claim": spread([r[who + "_claim"] for r in rows])}


def twins(rows, moment):
    here, there = [r[f"c_here{moment}"] for r in rows], [r[f"c_there{moment}"] for r in rows]
    both = sum(a > 0.1 and b > 0.1 for a, b in zip(here, there))
    right = sum(a > 0.8 and b <= 0.1 for a, b in zip(here, there))
    wrong = sum(b > 0.8 and a <= 0.1 for a, b in zip(here, there))
    return {"both": share(both, len(rows)), "right": share(right, len(rows)), "wrong": share(wrong, len(rows))}


# ------------------------------------------------------------------ the experiments

def measure(bench=None):
    bench = bench or Bench()
    out = {"runs": RUNS, "seeds": [1, RUNS]}

    drop = dict(event="drop", metres=8, seconds=30)
    rows = bench(**drop, size=1)
    out["kalman"] = {"restart": recovery(rows, "k", 30), "plain": recovery(bench(**drop, size=1, restart=0), "k", 30),
                     "restarts": spread([r["k_restarts"] for r in rows], 0)}
    out["cloud"] = {fresh: {str(n): recovery(bench(**drop, size=n, fresh=fresh), "c", 30) for n in SIZES}
                    for fresh in ("readings", "anywhere")}
    out["cloud"]["none"] = {"1000": recovery(bench(**drop, size=1000, fresh="none"), "c", 30)}
    out["alarm"] = {str(a): share(len(found(bench(**drop, size=1, alarm=a), "k", 30)), RUNS) for a in (0.05, 0.1, 0.2, 0.3, 0.5)}

    mirror = dict(yard="mirrored", event="drop", metres=8, seconds=60, mark=10)
    out["mirror"] = {}
    for n in (20, 100, 300, 1000, 2000):
        rows = bench(**mirror, size=n)
        out["mirror"][str(n)] = {"early": twins(rows, 1), "late": twins(rows, 2)}
    out["mirror_kalman"] = {when: {"right": share(int(sum(r[f"k_here{i}"] for r in rows)), RUNS),
                                   "wrong": share(int(sum(r[f"k_there{i}"] for r in rows)), RUNS)}
                            for when, i in (("early", 1), ("late", 2))}
    out["mirror_kalman"]["claim_when_wrong"] = spread([r["k_claim"] for r in rows if r["k_there2"]])
    out["mirror_kalman"]["error_when_wrong"] = spread([r["k_error"] for r in rows if r["k_there2"]], 1)
    out["one_mirror"] = recovery(bench(yard="one_mirror", **drop, size=1000), "c", 30)

    # Nobody moves the truck here. The filters are only told that their readings are better than they are.
    quiet = dict(seconds=60, warm=0, size=300)
    out["overconfident"] = {}
    for told in (1, 0.7, 0.5, 0.25, 0.1, 0.05):
        cell = {}
        for fresh in ("readings", "none") if told >= 0.5 else ("none",):
            rows = bench(**quiet, told_reading=told, fresh=fresh, restart=int(fresh != "none"))
            cell[fresh] = {"cloud": recovery(rows, "c", 60), "kalman": recovery(rows, "k", 60), "worth": spread([r["c_worth"] for r in rows], 0)}
        out["overconfident"][str(told)] = cell
    out["still"] = {}
    for told in (1, 0):
        rows = bench(**quiet, told_motion=told, fresh="none", restart=0)
        out["still"][str(told)] = {"cloud": recovery(rows, "c", 60), "kalman": recovery(rows, "k", 60)}

    # Plain tracking, where nothing goes wrong.
    out["tracking"] = {}
    for n in (20, 100, 1000):
        rows = bench(seconds=60, warm=0, size=n)
        out["tracking"][str(n)] = recovery(rows, "c", 60)
        out["tracking"]["kalman"] = recovery(rows, "k", 60)
    out["shove"] = {str(m): recovery(bench(event="shove", metres=m, seconds=30, size=1, restart=0), "k", 30) for m in (1, 2, 3, 4)}
    out["time"] = timing(bench)
    return out


def timing(bench, runs=RUNS):
    out = {}
    for n in SIZES:
        rows = bench(job="times", runs=runs, size=n, seconds=2)
        out[str(n)] = spread([r["cloud_us"] for r in rows], 1)
        out["kalman"] = spread([r["kalman_us"] for r in rows], 1)
    return out


# ------------------------------------------------------------------ writing the README section

def count(cell):
    return f"{cell['hits']} ({cell['low']:.0f} to {cell['high']:.0f}%)"


def in_runs(cell):
    return f"{cell['hits']} runs ({cell['low']:.0f} to {cell['high']:.0f}%)"


def between(cell, digits=1, unit=""):
    return "never" if cell is None else f"{cell['median']:.{digits}f}{unit} ({cell['low']:.{digits}f} to {cell['high']:.{digits}f})"


def table(head, rows):
    return "\n".join(["| " + " | ".join(row) + " |" for row in (head, ["---"] * len(head), *rows)])


def true_sentences(d):
    """The words around the numbers claim things too. This stops the script when the numbers no longer back them."""
    hits = lambda cell: cell["found"]["hits"]
    smart, blind, runs = d["cloud"]["readings"], d["cloud"]["anywhere"], d["runs"]
    over, late = d["overconfident"], {n: m["late"]["both"]["hits"] for n, m in d["mirror"].items()}
    claims = {
        "blind guesses need numbers": hits(blind["20"]) < 0.2 * runs and hits(blind["20"]) < hits(blind["200"]) < hits(blind["2000"]),
        "fitted guesses do not": min(hits(c) for c in smart.values()) >= 0.95 * runs,
        "nothing comes back without help": hits(d["cloud"]["none"]["1000"]) == 0 == hits(d["kalman"]["plain"]),
        "the Kalman restart helps, but not always": 0.4 * runs < hits(d["kalman"]["restart"]) < 0.9 * runs,
        "no other alarm level is better": d["alarm"]["0.1"]["hits"] >= max(c["hits"] for c in d["alarm"].values()),
        "small clouds forget": late["20"] <= 2 and late["20"] < late["300"] < late["1000"] < late["2000"] < runs,
        "even 1,000 guesses forget": d["mirror"]["1000"]["early"]["both"]["hits"] > late["1000"],
        "the Kalman filter picks either aisle": 0.35 * runs < d["mirror_kalman"]["late"]["wrong"]["hits"] < 0.65 * runs,
        "one mirror is harmless": hits(d["one_mirror"]) >= 0.98 * runs,
        "no wheel noise breaks both": max(hits(d["still"]["0"][w]) for w in ("cloud", "kalman")) < 0.5 * runs,
        "a collapsed cloud is sure and wrong": d["still"]["0"]["cloud"]["claim"]["high"] < 0.01 < 0.5 < d["still"]["0"]["cloud"]["error"]["low"],
        "recovery ruins good tracking": hits(over["0.5"]["readings"]["cloud"]) < 0.05 * runs and hits(over["0.5"]["none"]["cloud"]) >= 0.98 * runs,
        "the Kalman restart does so too": hits(over["0.5"]["readings"]["kalman"]) < 0.5 * runs and hits(over["0.5"]["none"]["kalman"]) >= 0.98 * runs,
        "equal accuracy": abs(d["tracking"]["kalman"]["error"]["median"] - d["tracking"]["1000"]["error"]["median"]) < 0.005,
        "small shoves are harmless": hits(d["shove"]["1"]) >= 0.98 * runs and hits(d["shove"]["4"]) < hits(d["shove"]["2"]),
        "time grows with the number of guesses": 5 < d["time"]["2000"]["median"] / d["time"]["200"]["median"] < 20,
        "the Kalman filter is far cheaper": d["time"]["1000"]["median"] > 30 * d["time"]["kalman"]["median"],
    }
    return [name for name, holds in claims.items() if not holds]


def render(d):
    runs, kal, still, over, shove, time = d["runs"], d["kalman"], d["still"], d["overconfident"], d["shove"], d["time"]
    smart, blind, mk = d["cloud"]["readings"], d["cloud"]["anywhere"], d["mirror_kalman"]
    lost = table(["Particles", "Fresh guesses fit the readings", "Seconds needed", "Fresh guesses are blind", "Seconds needed"],
                 [[f"{int(n):,}", count(smart[n]["found"]), between(smart[n]["seconds"]), count(blind[n]["found"]), between(blind[n]["seconds"])]
                  for n in map(str, SIZES)])
    mirror = table(["Particles", "Both aisles, after 10 s", "Both aisles, after 60 s", "Only the right one, after 60 s", "Only the wrong one, after 60 s"],
                   [[f"{int(n):,}", count(m["early"]["both"]), *(count(m["late"][k]) for k in ("both", "right", "wrong"))] for n, m in d["mirror"].items()])
    noise = table(["Told about the wheels", "Filter", "Found", "Off by, metres", "Thinks it is off by"],
                  [[says, name, count(still[t][w]["found"]), between(still[t][w]["error"], 2), between(still[t][w]["claim"], 2)]
                   for t, says in (("1", "the truth"), ("0", "they are perfect")) for w, name in (("cloud", "300 particles"), ("kalman", "Kalman"))])
    trust = table(["Told about the scanner", "Particles, recovery on", "Particles, recovery off", "Kalman, restart on", "Kalman, restart off"],
                  [[says, *(count(over[t][f][w]["found"]) for w in ("cloud", "kalman") for f in ("readings", "none"))]
                   for t, says in (("1", "the truth"), ("0.7", "30% less noise than it has"), ("0.5", "half the noise it has"))])
    cost = table(["Filter", "Microseconds per step"], [["Kalman", between(time["kalman"])], *([f"{int(n):,} particles", between(time[n])] for n in map(str, SIZES))])
    return f"""## Where it breaks

Every line below is {runs} runs, seeds {d['seeds'][0]} to {d['seeds'][1]}, in the simulated yard of the page. "Found" means less than a metre off for the last three seconds of the run. A count comes with the 95% range for the true rate. Other numbers are a median, with the range of the middle 80% of runs. `python3 examples/limits.py` prints all of it.

### Picked up and set down at least 8 m away

The truck then drives for 30 seconds. How often is it found?

{lost}

Without any fresh guesses, 1,000 particles found it in {d['cloud']['none']['1000']['found']['hits']} of {runs} runs. Resampling only copies guesses that already exist, and none of them is near the truck.

A blind guess must land close to the truck and point the right way, so it takes many of them. A guess worked out from two readings needs far less luck. **The way fresh guesses are made mattered more than how many particles there are.**

The Kalman filter found the truck in {in_runs(kal['restart']['found'])} with its restart, after {between(kal['restart']['seconds'])} seconds, and in {kal['plain']['found']['hits']} without it. Its formulas are straight lines drawn at its one guess. When the ellipse is as big as the yard, that guess is far from the truth and the lines point the wrong way. The restart goes off when the filter refuses too many readings. We tried {len(d['alarm'])} alarm levels, which gave {', '.join(str(c['hits']) for c in d['alarm'].values())} runs found, and none beats the one we use.

### A yard that looks the same from both ends

The yard is mirrored both ways and the truck is dropped again. Both aisles explain every reading equally well, so the right answer is "one of these two".

{mirror}

With endless particles both aisles would stay. With a real number, one gets lost in the end. Resampling is a lottery, and with no reading to tell the aisles apart, one of them slowly wins by luck.

The Kalman filter cannot say "one of these two". After 60 seconds it was in the right aisle in {in_runs(mk['late']['right'])} and in the wrong one in {in_runs(mk['late']['wrong'])}. When it was wrong it was {between(mk['error_when_wrong'], 0)} metres off, and thought it was off by {between(mk['claim_when_wrong'], 2)}.

A yard with one mirror did not fool the cloud: 1,000 particles found the truck in {in_runs(d['one_mirror']['found'])}, because the scanner can tell left from right.

### Too little noise

Nobody touches the truck here. For 60 seconds the filters are told that wheels and gyro never err, and recovery is off.

{noise}

With no noise to spread them, copies of a guess stay copies. After some resampling, all 300 particles are the same one. It cannot move closer to the truth, and a cloud with no width reports no doubt.

### A surprise: recovery can lose a truck that was never lost

Nobody touches the truck here either. For 60 seconds the filters, one with 300 particles, are told the scanner is better than it is.

{trust}

Ordinary readings now look too bad to be true. The alarm goes off, and good guesses are thrown out for random ones, again and again. With recovery off, both filters shrug off the same mistake. If you add recovery to a filter, be generous with the sensor noise.

### Computing time

{cost}

Every guess checks every reading against the posts, so time grows with the number of guesses. This was measured on one thread of the machine that made this table; yours will differ.

### Where the Kalman filter is the better choice

If the truck starts at a known place and nobody carries it, use the Kalman filter. Over 60 seconds of plain driving it was off by {between(d['tracking']['kalman']['error'], 3)} metres, and 1,000 particles were off by {between(d['tracking']['1000']['error'], 3)}. It needed about {time['1000']['median'] / time['kalman']['median']:.0f} times less computing.

Small surprises do not hurt it either. Shoved by 1 m, with its restart switched off, it recovered in {in_runs(shove['1']['found'])}. At 2 m it was {count(shove['2']['found'])}, at 3 m {count(shove['3']['found'])}, and at 4 m {count(shove['4']['found'])}.
"""


def in_readme():
    text = README.read_text()
    return text[text.index(START) + len(START):text.index(END)].strip()


def disagreements(saved):
    """What is wrong between the README, the saved numbers and the sentences."""
    problems = [f"no longer true: {name}" for name in true_sentences(saved)]
    if in_readme() != render(saved).strip():
        problems.append("README.md and examples/limits.json disagree. Run examples/limits.py")
    return problems


def moved(saved, fresh, path=""):
    """Results that changed between two full runs.

    The same seeds give the same runs on the same machine. Another processor may round the last digit
    differently, and a run near a tipping point can then end otherwise, so counts may move by 10 runs
    in 200. Medians must stay inside the range they were published with. Times are not compared.
    """
    if path == "/time" or not isinstance(saved, dict):
        return []
    if "hits" in saved:
        return [f"{path}: {saved['hits']} became {fresh['hits']}"] if abs(saved["hits"] - fresh["hits"]) > saved["runs"] / 20 else []
    if "median" in saved:
        good = fresh is not None and saved["low"] <= fresh["median"] <= saved["high"]
        return [] if good or path.endswith("seconds") else [f"{path}: {saved['median']} became {fresh and fresh['median']}"]
    return [line for key in saved for line in moved(saved[key], fresh[key], f"{path}/{key}")]


def main(words):
    if words and words[0] not in ("--check", "--text"):
        sys.exit(__doc__)
    if not words:
        saved = measure()
        SAVED.write_text(json.dumps(saved, indent=1) + "\n")
        text = README.read_text()
        README.write_text(text[:text.index(START) + len(START)] + "\n" + render(saved) + text[text.index(END):])
        print(render(saved))
    saved = json.loads(SAVED.read_text())
    problems = disagreements(saved)
    if words == ["--check"]:
        fresh = measure()
        problems += moved(saved, fresh) + [f"not true in the new run: {name}" for name in true_sentences(fresh)]
    for line in problems:
        print("PROBLEM", line)
    print("The README and the numbers disagree." if problems else "The README and the numbers agree.")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
