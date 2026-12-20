#!/usr/bin/env python3
"""Tune a small language model to talk like Dukki.

    train-venv/bin/python scripts/finetune.py --data data/v1 --out runs/v1

The data is what think-data makes (microduck, think/src/bin/think-data.rs): train.jsonl and
eval.jsonl, a line each with `system`, `prompt` and `reply`. The whole model is tuned, not an
adapter: at half a billion parameters it fits the card many times over, and the converter for
the robot's chip takes a whole model most simply.

The text the model sees is ChatML, written out here exactly as the robot writes it
(think/src/rkllm.rs, `chatml`):

    <|im_start|>system\\n{system}<|im_end|>\\n<|im_start|>user\\n{prompt}<|im_end|>\\n<|im_start|>assistant\\n{reply}<|im_end|>

Only the reply and the mark that ends it are learnt from; the rest is given.

`--keep` names steps to keep a checkpoint at on the way, for reading what the model says at
each (sample.py): early it writes its own sentences and many make no sense, late it says the
training lines back, and the one to use is somewhere between.

eval.jsonl is made from lines kept out of training, so its loss says how well the model writes
lines of the kind it has not seen. When that stops falling the model has started learning the
training lines by heart: the checkpoint kept as `best` is the one where it was lowest. `last`
is where training ended.

Plain PyTorch, no Trainer: this is a few hundred steps, and it keeps the loop readable.
"""

import argparse
import json
import math
import random
import time
from pathlib import Path

import torch
from transformers import AutoModelForCausalLM, AutoTokenizer


def chatml(system: str, prompt: str) -> str:
    return (
        f"<|im_start|>system\n{system}<|im_end|>\n"
        f"<|im_start|>user\n{prompt}<|im_end|>\n"
        f"<|im_start|>assistant\n"
    )


END = "<|im_end|>"


def read(path: Path):
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


def encode(tokenizer, rows, max_len):
    """Each row as (ids, labels): labels are -100 over what is given."""
    out = []
    dropped = 0
    for row in rows:
        given = tokenizer(chatml(row["system"], row["prompt"]), add_special_tokens=False)["input_ids"]
        reply = tokenizer(row["reply"] + END, add_special_tokens=False)["input_ids"]
        if len(given) + len(reply) > max_len:
            dropped += 1
            continue
        out.append((given + reply, [-100] * len(given) + reply))
    return out, dropped


def batches(examples, size, pad, shuffle, rng):
    order = list(range(len(examples)))
    if shuffle:
        rng.shuffle(order)
    for start in range(0, len(order), size):
        chunk = [examples[i] for i in order[start : start + size]]
        longest = max(len(ids) for ids, _ in chunk)
        ids = torch.full((len(chunk), longest), pad, dtype=torch.long)
        labels = torch.full((len(chunk), longest), -100, dtype=torch.long)
        mask = torch.zeros((len(chunk), longest), dtype=torch.long)
        for row, (i, l) in enumerate(chunk):
            ids[row, : len(i)] = torch.tensor(i)
            labels[row, : len(l)] = torch.tensor(l)
            mask[row, : len(i)] = 1
        yield ids, labels, mask


def reply_loss(model, ids, labels, mask, device, reduction):
    """The loss over the reply's tokens only. The scores for every word of the vocabulary are
    worked out just at those places: over a whole batch they are gigabytes, and most of a
    batch is the prompt and the padding."""
    wanted = labels[:, 1:] != -100
    with torch.autocast("cuda", dtype=torch.bfloat16, enabled=device == "cuda"):
        hidden = model.base_model(input_ids=ids, attention_mask=mask).last_hidden_state
        logits = model.get_output_embeddings()(hidden[:, :-1][wanted])
    loss = torch.nn.functional.cross_entropy(logits.float(), labels[:, 1:][wanted], reduction=reduction)
    return loss, int(wanted.sum().item())


@torch.no_grad()
def evaluate(model, examples, size, pad, device):
    """Mean loss a reply token, over the examples."""
    model.eval()
    total, tokens = 0.0, 0
    for ids, labels, mask in batches(examples, size, pad, False, None):
        ids, labels, mask = ids.to(device), labels.to(device), mask.to(device)
        loss, count = reply_loss(model, ids, labels, mask, device, "sum")
        total += loss.item()
        tokens += count
    model.train()
    return total / max(tokens, 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--base", default="models/Qwen2.5-0.5B-Instruct", help="the model to start from")
    ap.add_argument("--data", required=True, help="folder with train.jsonl and eval.jsonl")
    ap.add_argument("--out", required=True, help="where the checkpoints and the log go")
    ap.add_argument("--epochs", type=float, default=3.0)
    ap.add_argument("--lr", type=float, default=2e-5)
    ap.add_argument("--batch", type=int, default=32)
    ap.add_argument("--warmup", type=int, default=100, help="steps of rising learning rate")
    ap.add_argument("--weight-decay", type=float, default=0.01)
    ap.add_argument("--eval-every", type=int, default=100, help="steps between looks at eval.jsonl")
    ap.add_argument("--keep", default="", help="steps to keep a checkpoint at, as step-N: 300,400,600")
    ap.add_argument("--max-len", type=int, default=256, help="tokens; longer examples are left out")
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()

    random.seed(args.seed)
    torch.manual_seed(args.seed)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    tokenizer = AutoTokenizer.from_pretrained(args.base)
    model = AutoModelForCausalLM.from_pretrained(args.base, torch_dtype=torch.float32).to(device)
    pad = tokenizer.pad_token_id if tokenizer.pad_token_id is not None else tokenizer.eos_token_id

    train, dropped = encode(tokenizer, read(Path(args.data) / "train.jsonl"), args.max_len)
    held, _ = encode(tokenizer, read(Path(args.data) / "eval.jsonl"), args.max_len)
    lengths = sorted(len(ids) for ids, _ in train)
    given = sorted(sum(1 for l in labels if l == -100) for _, labels in train)
    print(
        f"{len(train)} to train on ({dropped} too long), {len(held)} held out; "
        f"tokens an example: middle {lengths[len(lengths) // 2]}, longest {lengths[-1]}; "
        f"of which given: middle {given[len(given) // 2]}, longest {given[-1]}",
        flush=True,
    )

    steps = math.ceil(len(train) / args.batch * args.epochs)
    decay = [p for n, p in model.named_parameters() if p.ndim >= 2]
    plain = [p for n, p in model.named_parameters() if p.ndim < 2]
    optimiser = torch.optim.AdamW(
        [{"params": decay, "weight_decay": args.weight_decay}, {"params": plain, "weight_decay": 0.0}],
        lr=args.lr,
        betas=(0.9, 0.95),
    )

    def rate(step):
        if step < args.warmup:
            return (step + 1) / args.warmup
        along = (step - args.warmup) / max(steps - args.warmup, 1)
        return 0.05 + 0.95 * 0.5 * (1 + math.cos(math.pi * min(along, 1.0)))

    schedule = torch.optim.lr_scheduler.LambdaLR(optimiser, rate)
    log = open(out / "log.jsonl", "w")
    (out / "args.json").write_text(json.dumps(vars(args), indent=2))

    def note(**fields):
        log.write(json.dumps(fields) + "\n")
        log.flush()
        print("  ".join(f"{k} {v:.4f}" if isinstance(v, float) else f"{k} {v}" for k, v in fields.items()), flush=True)

    def save(name):
        model.save_pretrained(out / name)
        tokenizer.save_pretrained(out / name)

    keep = {int(n) for n in args.keep.split(",") if n.strip()}
    best = evaluate(model, held, args.batch * 2, pad, device)
    note(step=0, eval_loss=best, note="before any tuning")
    best = float("inf")
    rng = random.Random(args.seed)
    model.train()
    step, began, running, seen = 0, time.time(), 0.0, 0
    while step < steps:
        for ids, labels, mask in batches(train, args.batch, pad, True, rng):
            ids, labels, mask = ids.to(device), labels.to(device), mask.to(device)
            loss, _ = reply_loss(model, ids, labels, mask, device, "mean")
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0)
            optimiser.step()
            schedule.step()
            optimiser.zero_grad(set_to_none=True)
            running += loss.item()
            seen += 1
            step += 1
            if step in keep:
                save(f"step-{step}")
            if step % args.eval_every == 0 or step == steps:
                eval_loss = evaluate(model, held, args.batch * 2, pad, device)
                kept = eval_loss < best
                if kept:
                    best = eval_loss
                    save("best")
                note(
                    step=step,
                    epoch=step * args.batch / len(train),
                    train_loss=running / seen,
                    eval_loss=eval_loss,
                    lr=schedule.get_last_lr()[0],
                    minutes=(time.time() - began) / 60,
                    kept="best" if kept else "",
                )
                running, seen = 0.0, 0
            if step >= steps:
                break
    save("last")
    note(step=step, best_eval_loss=best, note="done")


if __name__ == "__main__":
    main()
