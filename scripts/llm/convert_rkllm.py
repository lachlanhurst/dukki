#!/usr/bin/env python3
"""Convert a tuned model for the robot's NPU: a `.rkllm` file for the RK3576.

    convert-venv/bin/python scripts/convert_rkllm.py --model runs/v1/best --data data/v1 \\
        --out runs/v1/dukki-v1.rkllm

Rockchip's rkllm-toolkit (1.3.1, x86 Linux only) reads the model as Hugging Face saves it,
makes its weights four bits each and its activations sixteen (w4a16, what the stock models on
the robot are), and writes the one file the runtime on the robot loads. This runs on the
processor, not the card: the toolkit pins a PyTorch too old for the RTX 5070 Ti. A model of
half a billion parameters takes about eleven minutes with the `grq` algorithm, Rockchip's
recommendation for four bits, and two and a half with `normal`.

Going to four bits is not free, and it is the four-bit model the robot runs, so that is the one
to judge. The converter can run what it has built on this machine: `--check N` works out the
converted model's loss on N held-out replies beside the tuned model's own, and has it write
replies to a few situations to read. On the first model of ours (16/12/2026) `grq` kept the
tuned model's loss (2.75 against 2.75, the same first choice of token 88 % of the time) where
`normal` lost a little (2.83, 80 %). A loss that has gone up by much, or replies that have
turned to mush, say to try `--dtype w8a8` (twice the size, and slower on the robot).

The calibration set (what the converter runs through the model to see what its numbers look
like) is made here from the training set: prompts with the chat template on, as the robot
sends them, and the replies.
"""

import argparse
import json
import math
import random
import sys
import time
from pathlib import Path


def chatml(system: str, prompt: str) -> str:
    return (
        f"<|im_start|>system\n{system}<|im_end|>\n"
        f"<|im_start|>user\n{prompt}<|im_end|>\n"
        f"<|im_start|>assistant\n"
    )


def read(path: Path):
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", required=True, help="the tuned model, a folder as Hugging Face saves it")
    ap.add_argument("--data", required=True, help="think-data's folder, for calibration and checking")
    ap.add_argument("--out", required=True, help="the .rkllm file to write")
    ap.add_argument("--dtype", default="w4a16", help="w4a16, w4a16_g128, w8a8 ...")
    ap.add_argument("--algorithm", default="grq", help="grq (Rockchip's for four bits; 11 min) or normal (2.5 min)")
    ap.add_argument("--optimization", type=int, default=1, help="1 for accuracy first, 0 for speed and memory")
    ap.add_argument("--max-context", type=int, default=1024, help="tokens; a multiple of 32. Ours are under 200, and 1024 is what think-bench asks the runtime for")
    ap.add_argument("--calibrate", type=int, default=64, help="how many training replies to calibrate on")
    ap.add_argument("--check", type=int, default=0, help="held-out replies to work out the loss on, 0 for none")
    ap.add_argument("--write", type=int, default=12, help="with --check: situations to write replies to")
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()

    from rkllm.api import RKLLM

    rng = random.Random(args.seed)
    data = Path(args.data)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)

    rows = read(data / "train.jsonl")
    chosen = rng.sample(rows, min(args.calibrate, len(rows)))
    quant = out.with_suffix(".quant.json")
    quant.write_text(
        json.dumps([{"input": chatml(r["system"], r["prompt"]), "target": r["reply"]} for r in chosen])
    )

    llm = RKLLM()
    began = time.time()
    if llm.load_huggingface(model=args.model, model_lora=None, device="cpu", dtype="float32") != 0:
        sys.exit("the converter could not load the model")
    if (
        llm.build(
            do_quantization=True,
            optimization_level=args.optimization,
            quantized_dtype=args.dtype,
            quantized_algorithm=args.algorithm,
            target_platform="rk3576",
            num_npu_core=2,
            extra_qparams=None,
            dataset=str(quant),
            hybrid_rate=0,
            max_context=args.max_context,
        )
        != 0
    ):
        sys.exit("the converter could not build the model")
    print(f"built in {(time.time() - began) / 60:.1f} min", flush=True)

    if args.check:
        check(llm, args, data, out, rng)

    if llm.export_rkllm(str(out)) != 0:
        sys.exit("the converter could not write the file")
    print(f"{out}: {out.stat().st_size / 1e6:.0f} MB", flush=True)


def check(llm, args, data, out, rng):
    """The converted model against the tuned one, on this machine."""
    import torch
    from transformers import AutoModelForCausalLM, AutoTokenizer

    tokenizer = AutoTokenizer.from_pretrained(args.model)
    tuned = AutoModelForCausalLM.from_pretrained(args.model, torch_dtype=torch.float32).eval()
    end = tokenizer.convert_tokens_to_ids("<|im_end|>")

    def converted_logits(ids):
        logits = llm.get_logits({"input_ids": torch.tensor([ids])})
        logits = torch.as_tensor(logits).float()
        return logits[0] if logits.ndim == 3 else logits

    def tuned_logits(ids):
        with torch.no_grad():
            return tuned(input_ids=torch.tensor([ids])).logits[0].float()

    held = rng.sample(read(data / "eval.jsonl"), args.check)
    totals = {"tuned": 0.0, "converted": 0.0}
    tokens = 0
    agree = 0
    for row in held:
        given = tokenizer(chatml(row["system"], row["prompt"]), add_special_tokens=False)["input_ids"]
        reply = tokenizer(row["reply"] + "<|im_end|>", add_special_tokens=False)["input_ids"]
        ids = given + reply
        want = torch.tensor(reply)
        picks = {}
        for name, logits_of in [("tuned", tuned_logits), ("converted", converted_logits)]:
            logits = logits_of(ids)[len(given) - 1 : len(ids) - 1]
            totals[name] += torch.nn.functional.cross_entropy(logits, want, reduction="sum").item()
            picks[name] = logits.argmax(-1)
        agree += (picks["tuned"] == picks["converted"]).sum().item()
        tokens += len(reply)
    report = {
        "held_out_replies": len(held),
        "tuned_loss": round(totals["tuned"] / tokens, 4),
        "converted_loss": round(totals["converted"] / tokens, 4),
        "same_first_choice_pct": round(100 * agree / tokens, 1),
    }
    print(json.dumps(report), flush=True)

    # Replies, written a token at a time from the converted model's scores, sampled as the
    # robot samples. Slow (the whole text goes through again for every token) but few.
    def write(logits_of, prompt_ids, generator):
        ids = list(prompt_ids)
        for _ in range(64):
            logits = logits_of(ids)[-1] / 0.8
            top = torch.topk(logits, 40)
            probs = torch.softmax(top.values, -1)
            order = torch.argsort(probs, descending=True)
            keep = torch.cumsum(probs[order], -1) - probs[order] < 0.9
            probs = torch.zeros_like(probs).scatter(0, order[keep], probs[order][keep])
            token = top.indices[torch.multinomial(probs / probs.sum(), 1, generator=generator)].item()
            if token == end:
                break
            ids.append(token)
        return tokenizer.decode(ids[len(prompt_ids) :], skip_special_tokens=True).strip()

    situations = rng.sample(read(data / "situations.jsonl"), args.write)
    lines = [json.dumps(report)]
    for s in situations:
        prompt_ids = tokenizer(chatml(s["system"], s["prompt"]), add_special_tokens=False)["input_ids"]
        lines.append("")
        lines.append(s["prompt"].replace("\n", " | "))
        for name, logits_of in [("tuned", tuned_logits), ("converted", converted_logits)]:
            generator = torch.Generator().manual_seed(args.seed)
            lines.append(f"    {name:<10} {write(logits_of, prompt_ids, generator)}")
        print("\n".join(lines[-3:]), flush=True)
    out.with_suffix(".check.txt").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
