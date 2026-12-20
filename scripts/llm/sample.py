#!/usr/bin/env python3
"""Read what a tuned model says, and count how much of it is its own.

    train-venv/bin/python scripts/sample.py --model runs/v1/best --data data/v1 --out runs/v1/samples-best

For each situation of the data folder's situations.jsonl (made by think-data, no replies) the
model writes a reply, sampled the way the robot samples (think-bench's defaults). Written to
--out: `samples.txt` to read, `samples.jsonl` for anything else, and `summary.json`.

What the summary counts, and why:

- **opener**: replies that start with one of the openers (openers.txt). Those are the ones the
  robot can start speaking at once.
- **word for word**: replies that are in the training set whole. A model that only does this
  is a slow way of picking a line from a file.
- **all known sentences**: replies whose every sentence is in the training set, though not
  together: the model has put known parts together for the situation.
- **new sentences**: replies with a sentence that is in no training reply. These are the model
  writing, for better or worse, and they are listed first in samples.txt because they are the
  ones to read.
- **names the thing**: of the replies about a thing just spotted, the ones that say what it is.
- **remarks**: for each reading that can be out of the ordinary, how often a reply talks about
  it when the prompt has the line, and when it does not. The first should be well above the
  second.
- **repeats**: replies that say again what the prompt's `said:` line says it has just said.
"""

import argparse
import json
import re
from collections import Counter
from pathlib import Path

import torch
from transformers import AutoModelForCausalLM, AutoTokenizer

from finetune import chatml, read

# What a remark on each reading sounds like. Rough: for telling "mentions it" from "does not".
REMARKS = {
    "battery": r"batter|charg|plug|flat\b|power|juice|tank|running low|running on|bit low|getting low",
    "motors": r"motor|legs? (are|is) (warm|hot|cook|getting|on fire)|knees|ankles|toasty|overheat|roast|cooked|warm legs|hot legs|joints",
    "head": r"\bhead|brain|\bfan\b|upstairs|up top|between the",
    "time": r"\blate\b|night|bed\b|bedtime|asleep|early|morning|dawn|breakfast|hour",
    "alone": r"nobody|no one|anyone|everyone|everybody|on my own|alone|lonely|audience|a soul|humans",
    "place": r"\bnew\b|never been|first time|unchart|territory|haven't mapped|don't know this|explorer|pioneer",
    "falls": r"fall|fell|fallen|wobbl|clumsy|unsteady|floor and i|tumbl|balance",
}

SPOKEN = {
    "potted plant": "plant",
    "dining table": "table",
    "tv": "telly",
    "sports ball": "ball",
    "teddy bear": "tedd",
    "backpack": "bag|backpack",
    "handbag": "bag",
    "suitcase": "case|bag",
    "bicycle": "bike|bicycle",
    "person": "you|human|person|someone|legs|shoes",
    "cat": "cat|puss|kitty|meow",
    "dog": "dog|woof|fella",
    "laptop": "laptop|computer",
    "bird": "bird|cousin|family",
}


def sentences(text: str):
    return [s.strip() for s in re.split(r"(?<=[.!?…])\s+", text.strip()) if s.strip()]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", required=True)
    ap.add_argument("--data", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--temperature", type=float, default=0.8)
    ap.add_argument("--top-k", type=int, default=40)
    ap.add_argument("--top-p", type=float, default=0.9)
    ap.add_argument("--repeat-penalty", type=float, default=1.1)
    ap.add_argument("--max-new", type=int, default=64)
    ap.add_argument("--rounds", type=int, default=1, help="replies a situation")
    ap.add_argument("--batch", type=int, default=50)
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()

    torch.manual_seed(args.seed)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    data = Path(args.data)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    tokenizer = AutoTokenizer.from_pretrained(args.model)
    tokenizer.padding_side = "left"
    model = AutoModelForCausalLM.from_pretrained(args.model, torch_dtype=torch.float32).to(device).eval()
    pad = tokenizer.pad_token_id if tokenizer.pad_token_id is not None else tokenizer.eos_token_id
    end = tokenizer.convert_tokens_to_ids("<|im_end|>")

    trained = read(data / "train.jsonl")
    whole = {row["reply"] for row in trained}
    known = {s for row in trained for s in sentences(row["reply"])}
    openers = [o for o in (data / "openers.txt").read_text().splitlines() if o]
    situations = read(data / "situations.jsonl") * args.rounds

    rows = []
    for start in range(0, len(situations), args.batch):
        chunk = situations[start : start + args.batch]
        texts = [chatml(s["system"], s["prompt"]) for s in chunk]
        inputs = tokenizer(texts, return_tensors="pt", padding=True, add_special_tokens=False).to(device)
        with torch.no_grad():
            made = model.generate(
                **inputs,
                do_sample=True,
                temperature=args.temperature,
                top_k=args.top_k,
                top_p=args.top_p,
                repetition_penalty=args.repeat_penalty,
                max_new_tokens=args.max_new,
                eos_token_id=end,
                pad_token_id=pad,
            )
        for situation, ids in zip(chunk, made[:, inputs["input_ids"].shape[1] :]):
            ids = ids.tolist()
            ended = end in ids
            if ended:
                ids = ids[: ids.index(end)]
            reply = tokenizer.decode(ids, skip_special_tokens=True).strip()
            rows.append({**situation, "reply": reply, "tokens": len(ids), "ended": ended})

    counts = Counter()
    remarks = {name: Counter() for name in REMARKS}
    for row in rows:
        reply, prompt = row["reply"], row["prompt"]
        low = reply.lower()
        parts = sentences(reply)
        row["opener"] = next((o for o in openers if reply.startswith(o + " ") or reply == o), None)
        row["new"] = [s for s in parts if s not in known]
        counts["replies"] += 1
        counts["opener"] += row["opener"] is not None
        counts["word_for_word"] += reply in whole
        counts["all_known_sentences"] += reply not in whole and not row["new"]
        counts["new_sentences"] += bool(row["new"])
        counts["cut_short"] += not row["ended"]
        counts["dukki"] += "Dukki" in reply
        counts["words"] += len(reply.split())
        counts["tokens"] += row["tokens"]
        lines = dict(line.split(": ", 1) for line in prompt.split("\n"))
        said = [s.strip() for s in lines.get("said", "").split(" / ") if s.strip()]
        counts["with_said"] += bool(said)
        counts["repeats"] += any(s[:30] in reply for s in said)
        spotted = re.match(r"just spotted an? (.+)", lines.get("doing", ""))
        if spotted:
            label = spotted.group(1)
            counts["spotted"] += 1
            counts["names_the_thing"] += bool(re.search(SPOKEN.get(label, re.escape(label)), low))
        for name, pattern in REMARKS.items():
            has = name in lines
            remarks[name]["with" if has else "without"] += 1
            if re.search(pattern, low):
                remarks[name]["said_with" if has else "said_without"] += 1

    n = max(counts["replies"], 1)
    share = lambda a, b: round(100 * a / max(b, 1), 1)
    summary = {
        "model": args.model,
        "replies": counts["replies"],
        "temperature": args.temperature,
        "opener_pct": share(counts["opener"], n),
        "word_for_word_pct": share(counts["word_for_word"], n),
        "all_known_sentences_pct": share(counts["all_known_sentences"], n),
        "new_sentences_pct": share(counts["new_sentences"], n),
        "cut_short_pct": share(counts["cut_short"], n),
        "says_dukki_pct": share(counts["dukki"], n),
        "words_mean": round(counts["words"] / n, 1),
        "tokens_mean": round(counts["tokens"] / n, 1),
        "names_the_thing_pct": share(counts["names_the_thing"], counts["spotted"]),
        "repeats_pct_of_those_with_said": share(counts["repeats"], counts["with_said"]),
        "remarks_pct": {
            name: {
                "when_the_line_is_there": share(c["said_with"], c["with"]),
                "when_it_is_not": share(c["said_without"], c["without"]),
                "situations_with_the_line": c["with"],
            }
            for name, c in remarks.items()
        },
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    with open(out / "samples.jsonl", "w") as f:
        for row in rows:
            f.write(json.dumps(row) + "\n")

    with open(out / "samples.txt", "w") as f:
        f.write(json.dumps(summary, indent=2) + "\n")
        for title, keep in [
            ("Replies with a sentence the model made up (marked with >)", lambda r: r["new"]),
            ("Replies put together from known sentences", lambda r: not r["new"] and r["reply"] not in whole),
            ("Replies that are a training reply word for word", lambda r: r["reply"] in whole),
        ]:
            chosen = [r for r in rows if keep(r)]
            f.write(f"\n\n══ {title}: {len(chosen)} ══\n")
            for r in chosen:
                f.write("\n" + r["prompt"].replace("\n", " | ") + "\n")
                f.write("    " + r["reply"] + ("" if r["ended"] else "  [cut short]") + "\n")
                for s in r["new"]:
                    f.write("    > " + s + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
