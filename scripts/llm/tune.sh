#!/usr/bin/env bash
# Tune a model on a set of Dukki's lines, read what it says, and convert it for the robot.
#
# Runs on blackbox, from ~/not_work/dukki/llm (setup-blackbox.sh makes that folder and its two
# Python environments), in tmux since it takes twenty-five minutes, most of it the conversion:
#
#   tmux new-session -d -s tune "scripts/tune.sh v2 > runs/v2.log 2>&1"
#
# The one argument names both the data folder (data/v2, as think-data wrote it and rsync
# brought it) and the run (runs/v2). What it does:
#
#   1. finetune.py once through the set, keeping a checkpoint at each of STEPS.
#   2. sample.py on each checkpoint: two replies to each of the set's 300 situations.
#   3. sample_table.py: the checkpoints side by side.
#   4. convert_rkllm.py on the last of STEPS, with a check of the converted model against the
#      tuned one: runs/<name>/dukki-<name>-w4a16.rkllm.
#
# Which checkpoint to use is a matter of reading: early ones write their own sentences and
# many make no sense, late ones say the training lines back. STEPS and EPOCHS below are what
# suited 9,600 replies from about 1,200 written lines (each line seen about eight times); a
# bigger set of lines can stand more.
set -euo pipefail

NAME="${1:?usage: tune.sh NAME   (data/NAME -> runs/NAME)}"
STEPS="${STEPS:-400 500 600}"
EPOCHS="${EPOCHS:-1}"
BATCH="${BATCH:-16}"

cd "$HOME/not_work/dukki/llm"
export PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True
PY=train-venv/bin/python
DATA="data/$NAME"
RUN="runs/$NAME"
LAST="${STEPS##* }"

$PY scripts/finetune.py --data "$DATA" --out "$RUN" --epochs "$EPOCHS" --batch "$BATCH" \
    --eval-every 100 --warmup 100 --keep "${STEPS// /,}" 2>&1 | grep --line-buffered -v Warning

for step in $STEPS; do
  $PY scripts/sample.py --model "$RUN/step-$step" --data "$DATA" --out "$RUN/samples-$step" --rounds 2 \
      > /dev/null 2>&1
  echo "sampled $step"
done
python3 scripts/sample_table.py "$RUN" $STEPS

convert-venv/bin/python scripts/convert_rkllm.py --model "$RUN/step-$LAST" --data "$DATA" \
    --out "$RUN/dukki-$NAME-w4a16.rkllm" --check 60 --write 12 > "$RUN/convert.log" 2>&1
grep -a "held_out_replies\|rkllm: " "$RUN/convert.log"
echo ">> done"
