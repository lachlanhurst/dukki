"""Make the page on which the owner reviews what Dukki says.

A sample of the written lines (microduck `think/lines/*.txt`), spread over every section so that
each kind of situation is seen, the replies the tuned model gave in runs on the robot (from
`thinkd`'s log), and every opener; with the questions about the voice that only the owner can
answer. The page is `review_page.html` beside this script with the sample put into it.

    python3 scripts/llm/review_page.py --lines ../microduck/think/lines \
        --replies RUN.thinkd.log [RUN2.thinkd.log ...] --out DIR/index.html

The sample is the same for the same --seed, and a line keeps its id (a hash of its text) from one
making of the page to the next, so marks already made stay on their lines.
"""
import argparse, hashlib, json, pathlib, random, re

ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
ap.add_argument("--lines", required=True, help="the directory of lines files")
ap.add_argument("--replies", nargs="*", default=[], help="thinkd logs of runs on the robot")
ap.add_argument("--out", required=True)
ap.add_argument("--seed", type=int, default=7)
ap.add_argument("--per-file", default="musing=36,walking=32,things=30,friends=28,body=14,extras=16",
                help="how many lines to show from each file")
ap.add_argument("--max-replies", type=int, default=56)
args = ap.parse_args()
rng = random.Random(args.seed)

FILES = [
    ("musing", "Nothing going on", "What fills a silence: pottering and standing about. Most of what it says in a quiet house."),
    ("walking", "Out walking", "Waking up, setting off, looking around, being blocked, edges, lost and found, tired."),
    ("things", "Things it sees", "What the camera names about the house."),
    ("friends", "People, cats and dogs", "Spotting them, walking up, saying hello, finding them gone."),
    ("body", "Falls, pats and voices", "Getting up after a fall, needing help, being petted, hearing someone."),
    ("extras", "Asides", "One sentence added after a line when a reading is out of the ordinary."),
]
OCCASION = {
    "musing": "Pottering about", "idle": "Standing about", "hello": "Just woke up",
    "explore": "Setting off on a walk", "survey": "Having a look around", "saw": "Just spotted",
    "saw_again": "Spotted again", "saw_moved": "Found moved", "approach": "Walking up to",
    "greet": "Saying hello to", "missed": "Went to say hello and they had gone",
    "blocked": "Blocked by something", "boxed_in": "Boxed in", "edge": "Stopped at a drop",
    "lost": "Lost", "found": "Found its way again", "got_up": "Just got up after a fall",
    "petted": "Being petted", "voice": "Heard a voice", "tired": "Running out of energy",
    "help": "Stuck and needs help", "extra": "Aside",
}
EVERYDAY = {"potted plant": "plant", "dining table": "table", "tv": "telly", "sports ball": "ball",
            "teddy bear": "teddy"}
ANY_THING = ["chair", "couch", "potted plant", "cup", "book", "bottle", "backpack", "tv"]


def ident(kind, text):
    return kind + "-" + hashlib.sha1(text.encode()).hexdigest()[:10]


def a(thing):
    return ("an " if thing[0] in "aeiou" else "a ") + thing


def fill(line, thing):
    """The line as it would be said: one of each choice, and the thing's everyday name."""
    line = re.sub(r"\[([^\]]*)\]", lambda m: rng.choice(m.group(1).split("|")), line)
    name = EVERYDAY.get(thing, thing)
    for mark, word in (("{thing}", name), ("{a thing}", a(name)), ("{Thing}", name.capitalize()),
                       ("{A thing}", a(name).capitalize())):
        line = line.replace(mark, word)
    return line.lstrip("= ").strip()


WITH_THING = {
    "saw": "Just spotted {a}", "saw_again": "Spotted {the} again", "saw_moved": "Found {the} somewhere new",
    "approach": "Walking up to {a}", "greet": "Saying hello to {a}",
    "missed": "Went to say hello to {a}, and found nobody there",
}


def either(words):
    return words[0] if len(words) == 1 else ", ".join(words[:-1]) + " or " + words[-1]


def heading(header):
    """A section's header in plain words: what is going on, the conditions as tags, and a thing
    to put in its lines."""
    words = header.split()
    occasions = words[0].split(",")
    conditions = dict(w.split("=", 1) for w in words[1:] if "=" in w)
    conditions.pop("open", None)
    things = [t.replace("_", " ") for t in conditions.pop("thing", "").split(",") if t]
    named = [EVERYDAY.get(t, t) for t in things if not t.startswith("!")]
    # The thing a line names is the one spotted, or else the one in sight.
    in_sight = [t.replace("_", " ") for t in conditions.get("sees", "").split(",") if t and t != "*"]
    thing = rng.choice(named or in_sight or ANY_THING)
    if occasions == ["musing", "idle"]:
        label = "Pottering or standing about"
    elif occasions[0] in WITH_THING:
        if named:
            one, the = either([a(t) for t in named]), either(["the " + t for t in named])
        else:
            one = the = "a thing"
        label = WITH_THING[occasions[0]].format(a=one, the=the)
    else:
        label = " or ".join(OCCASION.get(o, o) for o in occasions)
    tags = []
    if things and not named:
        tags.append("not " + either([a(EVERYDAY.get(t[1:], t[1:])) for t in things]))
    for key, value in conditions.items():
        if key == "sees":
            seen = [a(EVERYDAY.get(t, t)) for t in value.replace("_", " ").split(",")]
            tags.append("with " + ("something" if value == "*" else either(seen)) + " in sight")
            continue
        value = either(value.replace("_", " ").split(","))
        if key == "dist":
            tags.append("and it is " + value)
        elif key == "side":
            tags.append("off to one side")
        elif key == "alone":
            tags.append("alone for " + value)
        elif key == "place":
            tags.append("somewhere " + value)
        elif key == "falls":
            tags.append("after " + value.replace("several", "several falls"))
        elif key == "time":
            tags.append(value)
        else:
            tags.append(f"{key}: {value}")
    return label, tags, thing


def sections(path):
    out, header, lines = [], None, []
    for raw in path.read_text().splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("@"):
            if header and lines:
                out.append((header, lines))
            header, lines = line[1:].strip(), []
        elif header:
            lines.append(line)
    if header and lines:
        out.append((header, lines))
    return out


budget = dict((k, int(v)) for k, v in (p.split("=") for p in args.per_file.split(",")))
groups, written = [], 0
for stem, title, blurb in FILES:
    secs = sections(pathlib.Path(args.lines) / f"{stem}.txt")
    total = sum(len(l) for _, l in secs)
    written += total
    want = budget.get(stem, 20)
    # One from every section, then the rest in proportion to what each holds.
    take = [1] * len(secs)
    while sum(take) < want:
        i = max(range(len(secs)), key=lambda i: len(secs[i][1]) / take[i] if take[i] < len(secs[i][1]) else 0)
        if take[i] >= len(secs[i][1]):
            break
        take[i] += 1
    shown = []
    for (header, lines), n in zip(secs, take):
        label, tags, thing = heading(header)
        picked = rng.sample(lines, min(n, len(lines)))
        items = [{"id": ident("l", line), "text": fill(line, thing)} for line in picked]
        shown.append({"label": label, "tags": tags, "items": items})
    groups.append({"id": stem, "title": title, "blurb": blurb, "of": total, "sections": shown})

replies, seen = [], set()
for log in args.replies:
    for line in pathlib.Path(log).read_text(errors="replace").splitlines():
        m = re.search(r'a remark prompt="((?:[^"\\]|\\.)*)" reply="((?:[^"\\]|\\.)*)"', line)
        if not m:
            continue
        prompt, reply = (s.replace('\\"', '"').replace("\\n", " | ") for s in m.groups())
        if reply in seen or not reply.strip():
            continue
        seen.add(reply)
        fields = dict(p.split(": ", 1) for p in prompt.split(" | ") if ": " in p)
        tags = [f"{k}: {v}" for k, v in fields.items() if k in ("sees", "mood", "battery", "motors", "head", "time", "alone")]
        replies.append({"id": ident("r", reply), "text": reply, "label": fields.get("doing", "").capitalize(), "tags": tags})
if len(replies) > args.max_replies:
    keep = sorted(rng.sample(range(len(replies)), args.max_replies))
    replies = [replies[i] for i in keep]

openers, group = [], None
for raw in (pathlib.Path(args.lines) / "openers.txt").read_text().splitlines():
    line = raw.strip()
    if not line or line.startswith("#") or line.startswith("mood "):
        continue
    if line.startswith("["):
        group = {"group": line.strip("[]"), "items": []}
        openers.append(group)
    elif group is not None:
        group["items"].append({"id": ident("o", line), "text": line})
# An opener may be in more than one group: shown once, under the first.
shown = set()
for g in openers:
    g["items"] = [i for i in g["items"] if not (i["id"] in shown or shown.add(i["id"]))]

data = {"groups": groups, "replies": replies, "openers": openers, "written": written}
template = (pathlib.Path(__file__).parent / "review_page.html").read_text()
assert template.count("/*DATA*/null") == 1
page = template.replace("/*DATA*/null", json.dumps(data, ensure_ascii=False).replace("<", "\\u003c"))
out = pathlib.Path(args.out)
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(page)
n = sum(len(s["items"]) for g in groups for s in g["sections"])
print(f"{n} of {written} written lines, {len(replies)} replies from runs, "
      f"{sum(len(g['items']) for g in openers)} openers -> {out} ({len(page) // 1024} KB)")
