#!/usr/bin/env python3
"""What each kept checkpoint of a tune says, side by side.

    python3 scripts/sample_table.py runs/v2 400 500 600

Reads `samples-N/summary.json` (sample.py's) for each step named. The columns are shares of
replies, per cent: starting with an opener, a training reply word for word, put together from
known sentences, with a sentence of the model's own; then how often a reply remarks on a
reading when the prompt has its line and when it has not.
"""

import json
import sys


def main():
    run, steps = sys.argv[1], sys.argv[2:]
    names = ["battery", "motors", "head", "time", "alone", "place", "falls"]
    print(f"{'step':>6} {'opener':>7} {'word for word':>14} {'known parts':>12} {'own sentence':>13} "
          f"{'words':>6} {'names thing':>12}  " + "  ".join(f"{n:>7}" for n in names))
    for step in steps:
        s = json.load(open(f"{run}/samples-{step}/summary.json"))
        r = s["remarks_pct"]
        remarks = "  ".join(
            f"{r[n]['when_the_line_is_there']:>4.0f}/{r[n]['when_it_is_not']:<2.0f}" for n in names
        )
        print(f"{step:>6} {s['opener_pct']:>7} {s['word_for_word_pct']:>14} {s['all_known_sentences_pct']:>12} "
              f"{s['new_sentences_pct']:>13} {s['words_mean']:>6} {s['names_the_thing_pct']:>12}  {remarks}")


if __name__ == "__main__":
    main()
