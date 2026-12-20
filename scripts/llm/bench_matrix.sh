#!/usr/bin/env bash
# Runs ON the robot, as root. Times a language model on the NPU beside the things detector and
# the voice, in the arrangements of processors worth comparing, and logs what the board and the
# control loop made of it. Needs scripts/compute/setup-llm.sh done, microduck's think-bench in
# /root, and things_watch.py and load_log.py there too. See docs/llm-setup.md.
#
#   bash bench_matrix.sh MODEL [OUT_DIR]        # MODEL: a name in /opt/robot/llm/models
#
# Every reply is the model's likeliest (--top-k 1), so each arrangement says the same words and
# the timings can be compared. Nothing is played.
set -uo pipefail

NAME="${1:?a model name, as in /opt/robot/llm/models/NAME.rkllm}"
OUT="${2:-/root/llm-bench-$(date +%Y%m%d-%H%M%S)}"
MODEL="/opt/robot/llm/models/${NAME}.rkllm"
BENCH=/root/think-bench
EXTRA="${EXTRA:-}"            # more think-bench arguments, e.g. --empty-think for Qwen3
ROUNDS="${ROUNDS:-2}"
export ORT_DYLIB_PATH=libonnxruntime.so.1

mkdir -p "$OUT"
loop() { robotctl health 2>/dev/null | sed -n 2p | sed 's/^ *//'; }
note() { printf '%s  %s\n' "$(date +%H:%M:%S)" "$*" | tee -a "$OUT/notes.txt"; }

python3 /root/load_log.py --seconds 0 --every 2 --out "$OUT/load.jsonl" >/dev/null 2>&1 &
LOAD=$!
trap 'kill $LOAD $WATCH 2>/dev/null' EXIT
WATCH=

note "start: $(loop)"

# 1. The model alone on the NPU, then sharing it with the detector at four looks a second.
note "llm alone"
$BENCH llm --model "$MODEL" --cpus 4,5 --top-k 1 --rounds "$ROUNDS" $EXTRA >"$OUT/llm-alone.jsonl" 2>"$OUT/llm-alone.err"
python3 /root/things_watch.py --hz 4 --seconds 20 --quiet --jsonl "$OUT/looks-alone.jsonl" >"$OUT/looks-alone.txt" 2>&1
note "detector alone: $(tail -1 "$OUT/looks-alone.txt")"

python3 /root/things_watch.py --hz 4 --quiet --jsonl "$OUT/looks.jsonl" >"$OUT/looks.txt" 2>&1 &
WATCH=$!
sleep 2
note "llm with the detector"
$BENCH llm --model "$MODEL" --cpus 4,5 --top-k 1 --rounds "$ROUNDS" $EXTRA >"$OUT/llm-detector.jsonl" 2>"$OUT/llm-detector.err"
note "after llm: $(loop)"

# 2. The voice beside both. name|llm cpus|split|voice cpus|voice threads
while IFS='|' read -r name llm split vcpus vthreads; do
  [[ -z "$name" ]] && continue
  note "talk $name: llm $llm, split $split, voice $vcpus x$vthreads"
  $BENCH talk --model "$MODEL" --cpus "$llm" --top-k 1 --rounds "$ROUNDS" $EXTRA \
    --split "$split" --tts-cpus "$vcpus" --tts-threads "$vthreads" \
    >"$OUT/talk-$name.jsonl" 2>"$OUT/talk-$name.err"
  note "  $(loop)"
done <<'ROWS'
whole-2|4,5|whole|6,7|2
sentence-2|4,5|sentence|6,7|2
clause-2|4,5|clause|6,7|2
clause-3|4,5|clause|5-7|3
clause-4|4,5|clause|4-7|4
clause-4-small|2,3|clause|4-7|4
whole-4-small|2,3|whole|4-7|4
ROWS

kill "$WATCH" 2>/dev/null; wait "$WATCH" 2>/dev/null
kill "$LOAD" 2>/dev/null; wait "$LOAD" 2>/dev/null
trap - EXIT
note "end: $(loop)"
python3 /root/load_log.py --summary "$OUT/load.jsonl" >"$OUT/load.txt" 2>&1
grep -h '"summary"' "$OUT"/llm-*.jsonl "$OUT"/talk-*.jsonl >"$OUT/summaries.jsonl"
note "done: $OUT"
