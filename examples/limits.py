"""Where the controller breaks. Builds the experiments, runs them and writes the README tables.

    python examples/limits.py            run, save examples/limits.json, update the README
    python examples/limits.py --check    run, and fail if anything has changed
"""
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SAVED, README = ROOT / "examples" / "limits.json", ROOT / "README.md"
MARKS = "<!-- limits:begin -->", "<!-- limits:end -->"
TUNINGS = {
    "P only": "0.25, 0, 0", "P and D": "0.25, 0, 0.17", "P, I and D": "0.25, 0.10, 0.17",
    "Soft": "0.08, 0.02, 0.10", "Sharp": "0.90, 0.30, 0.33",
}


def run():
    subprocess.run(["cmake", "-S", ROOT, "-B", ROOT / "build"], check=True, stdout=subprocess.DEVNULL)
    subprocess.run(["cmake", "--build", ROOT / "build"], check=True, stdout=subprocess.DEVNULL)
    text = subprocess.run([ROOT / "build" / "experiments"], check=True, capture_output=True, text=True).stdout
    out = {}
    for line in text.splitlines():
        group, case, _, *numbers = line.split("\t")
        out.setdefault(group, {}).setdefault(case, []).append([float(x) for x in numbers])
    return out


def at(values, share):
    """The value a given share of the way through the sorted list."""
    values = sorted(values)
    where = share * (len(values) - 1)
    low = int(where)
    high = min(low + 1, len(values) - 1)
    return values[low] + (values[high] - values[low]) * (where - low)


def spread(values):
    return f"{at(values, .5):.2f} ({at(values, .1):.2f}–{at(values, .9):.2f})"


def cell(runs):
    """The typical error of the drives that stayed on the road, and how many did not."""
    stayed = [r[0] for r in runs if r[2]]
    lost = len(runs) - len(stayed)
    if not stayed:
        return f"left the road in all {lost}"
    return spread(stayed) + (f", **left the road in {lost}**" if lost else "")


def render(data):
    lines = [
        "The car drives at 8 m/s, about 30 km/h, unless a table says otherwise. Each cell is 200 drives of 40 s, seeds 0 to 199, "
        "starting up to 1 m off. Numbers are the typical distance from the middle in metres: the median, then the 10th to 90th percentile. "
        "The first 5 s are left out. A car more than 4 m off has left the road.",
        "",
        "**What each part does**, on a winding country road:",
        "",
        "| Tuning (P, I, D) | Straight wheels | Wheels crooked by 2° | Side wind of 0.5 m/s |",
        "|---|---|---|---|",
    ]
    for name, gains in TUNINGS.items():
        lines.append(f"| {name} ({gains}) | " + " | ".join(cell(data["terms"][f"{name}|{c}"]) for c in ("calm", "crooked", "windy")) + " |")
    lines += [
        "",
        "*Why the sharp one fails:* the wheels turn at 40° per second at most. A sharp tuning asks for more, the wheels lag behind, and each correction comes too late for the last one.",
        "",
        "**What I did not expect.** The side wind changes nothing, even without the I part. The car settles at a slight angle to the road, "
        "and that angle cancels the wind. Steering already adds up over time by itself. Crooked wheels are different: they bend the path without end, and only the I part removes that.",
        "",
        "**The latest steering each tuning survives.** The longest delay at which all 200 drives stay within 1 m, on a motorway:",
        "",
        "| Tuning | 4 m/s | 8 m/s | 16 m/s |",
        "|---|--:|--:|--:|",
    ]
    for name in TUNINGS:
        waits = [data["delay"][f"{name}|{speed}"][0][0] for speed in (4, 8, 16)]
        lines.append(f"| {name} | " + " | ".join("none" if w < 0 else f"{w:.0f} ms" for w in waits) + " |")
    lines += [
        "",
        "*Why it fails:* the correction answers a question the car asked a moment ago. “None” means that it fails even without a delay.",
        "",
        "**Faster, same tuning** (P, I and D, on a motorway):",
        "",
        "| Speed | Typical error |", "|--:|---|",
        *(f"| {s} m/s | {cell(runs)} |" for s, runs in data["speeds"].items()),
        "",
        "*Why it fails so suddenly:* the same turn of the wheel moves the car sideways four times as fast at double the speed. Real cars change the tuning with speed.",
        "",
        "**One tuning, five roads** (P, I and D):",
        "",
        "| Road | Typical error |", "|---|---|",
        *(f"| {name.capitalize()} | {cell(runs)} |" for name, runs in data["roads"].items()),
        "",
        "*Why bends cost so much:* PID only reacts to an error, so on a bend it must first be wrong. A controller that sees the bend coming does not.",
        "",
    ]
    held, free = data["windup"]["held"], data["windup"]["free"]
    lost = sum(r[0] >= 4 for r in free)
    lines += [
        "**The sum that never stops.** The car sits in a rut for 15 s, 1 m off, with its steering at the limit of 6°. Then the rut ends. "
        f"If the I part stops adding while the steering is at its limit, the car swings {spread([r[0] for r in held])} m past the middle. "
        f"If it keeps adding, {lost} of {len(free)} cars leave the road on the other side.",
    ]
    return "\n".join(lines)


def block(page):
    return page.split(MARKS[0])[1].split(MARKS[1])[0].strip()


if __name__ == "__main__":
    data = run()
    if "--check" in sys.argv:
        saved = json.loads(SAVED.read_text())
        assert render(data) == render(saved) == block(README.read_text(encoding="utf-8")), "the README is out of date"
        print("The README matches.")
    else:
        SAVED.write_text(json.dumps(data) + "\n")
        page = README.read_text(encoding="utf-8")
        if MARKS[0] in page:
            page = page.replace(page.split(MARKS[0])[1].split(MARKS[1])[0], "\n" + render(data) + "\n")
            README.write_text(page, encoding="utf-8")
        print(render(data))
