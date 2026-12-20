"""The voice network cut in two, to see whether the duck can start talking sooner.

`sayd` gives KittenTTS a sentence and gets the whole waveform back, and on the robot that takes
0.55 s plus 0.4 s for each second of speech (runs of 17/12/2026). This script shows where the
0.55 s is and tries two ways round it, on any machine with the three model files
(`scripts/compute/setup-speech.sh` names them and their checksums) and `espeak-ng`:

    python3 -m venv venv && venv/bin/pip install onnxruntime onnx numpy
    venv/bin/python scripts/speech/voice_split.py --model DIR --out DIR/listen "Cup spotted." ...

What it does for each sentence:

1. Runs the network as `sayd` does and says how much of what it made is silence (it makes
   about 0.45 s in front of the words and 0.3 s behind, every time, and `sayd` trims them off).
2. Runs it as two halves. `front` is everything up to the decoder: the text to frames of 25 ms,
   a pitch and a loudness curve at two values a frame, and how many frames each phoneme got.
   `decoder` turns frames into sound and is nine tenths of the time.
3. Gives the decoder only the frames with words in them ("words only"). The front says which
   they are: the words start a few frames before the frames it gave the pad in front run out
   (2 to 5 of them, over 107 first sentences of the duck's), and what is heard before that is a
   faint breath at a fiftieth of the level. So it starts `--lead` frames before the pad's end
   and stops where the end mark's frames begin.
4. Gives it those frames a part at a time ("in parts"): the first `--first-s`, then parts each
   `--grow` times the one before, joined with a short fade. The first part could be playing
   while the second is made, and so on: on the robot a part is made in about 0.4 of the time it
   plays for, so a part half as long again as the last is ready before it is wanted.

The decoder evens out its levels over whatever stretch it is given (instance normalisation), so
3 and 4 do not sound exactly as the whole does. How far apart they are is printed (the spectra
of two runs of the whole differ too, since the last stage draws a random phase), and each way is
written as a wav to listen to: that is the test that counts.

`sayd` has both since (`--words-only`, and `--first-part-s` for the parts, which it sizes by
how fast the decoder is going where this script grows them by a fixed share): what is here is
the study, and the cut itself, which `push-voice-halves.sh` beside it runs for a robot
(`--cut-only`).

The halves are written beside the model as `front.onnx` and `decoder.onnx`. The front is cut
here by hand (the whole graph, less every node its outputs do not need): the tool that cuts a
graph out loses what a loop inside this one refers to, and the runtime runs every node it is
given, needed or not.
"""
import argparse, os, re, subprocess, time, wave
import numpy as np
import onnx, onnxruntime as ort
from onnx import helper, TensorProto

ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
ap.add_argument("sentences", nargs="*", default=["Cup spotted.", "I've got two legs and no spare.",
                                                  "Not bad for a brain you could lose in a pocket."])
ap.add_argument("--model", required=True, help="the folder with the .onnx, voices.npz and config.json")
ap.add_argument("--voice", default="expr-voice-4-m", help="Hugo")
ap.add_argument("--speed", type=float, default=0.9, help="the speed asked for times the voice's prior")
ap.add_argument("--threads", type=int, default=4)
ap.add_argument("--first-s", type=float, default=0.6, help="how much of the words the first part has")
ap.add_argument("--grow", type=float, default=1.5, help="each part is this many times the one before")
ap.add_argument("--lead", type=int, default=6, help="frames kept before the pad in front runs out")
ap.add_argument("--out", help="a folder for the wavs")
ap.add_argument("--cut-only", action="store_true",
                help="write front.onnx and decoder.onnx beside the model and stop (no espeak-ng needed)")
args = ap.parse_args()

# The network's symbols, as in microduck say/src/text.rs.
PUNCT = ";:,.!?¡¿—…\"«»“” "
LETTERS = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz"
IPA = "ɑɐɒæɓʙβɔɕçɗɖðʤəɘɚɛɜɝɞɟʄɡɠɢʛɦɧħɥʜɨɪʝɭɬɫɮʟɱɯɰŋɳɲɴøɵɸθœɶʘɹɺɾɻʀʁɽʂʃʈʧʉʊʋⱱʌɣɤʍχʎʏʑʐʒʔʡʕʢǀǁǂǃˈˌːˑʼʴʰʱʲʷˠˤ˞↓↑→↗↘'̩'ᵻ"
TABLE = {c: i for i, c in enumerate("$" + PUNCT + LETTERS + IPA)}
END, RATE, HOP, MARKS = 10, 24000, 600, ";:,.!?—…"
MID = ["/MatMul_1_output_0", "/If_1_output_0", "/If_output_0", "/Unsqueeze_12_output_0"]
WHOLE = os.path.join(args.model, "kitten_tts_nano_v0_8.onnx")


def phonemes(words):
    out = subprocess.run(["espeak-ng", "-q", "--ipa", "-v", "en-us", "--stdin"], input=words + "\n",
                         capture_output=True, text=True, check=True).stdout
    return " ".join(re.sub(r"\([^)]*\)", "", out).split())


def ids_of(sentence):
    parts, run = [], ""
    for c in sentence:
        if c in MARKS:
            if run.strip():
                parts.append(phonemes(run.strip()))
            parts.append(c)
            run = ""
        else:
            run += c
    if run.strip():
        parts.append(phonemes(run.strip()))
    line = " ".join(re.findall(r"\w+|[^\w\s]", " ".join(parts)))
    return [0] + [TABLE[c] for c in line if c in TABLE] + [END, 0]


def halves():
    front, decoder = os.path.join(args.model, "front.onnx"), os.path.join(args.model, "decoder.onnx")
    if not (os.path.exists(front) and os.path.exists(decoder)):
        m = onnx.load(WHOLE)
        named = os.path.join(args.model, "named.onnx")
        for name in MID:
            m.graph.value_info.append(helper.make_tensor_value_info(name, TensorProto.FLOAT, None))
        onnx.save(m, named)
        onnx.utils.extract_model(named, decoder, MID, ["waveform"], check_model=False)
        os.remove(named)
        duration = [o for o in m.graph.output if o.name == "duration"]
        del m.graph.output[:]
        m.graph.output.extend([helper.make_tensor_value_info(n, TensorProto.FLOAT, None) for n in MID] + duration)
        del m.graph.value_info[-len(MID):]
        needed, kept = {o.name for o in m.graph.output}, []
        for node in reversed(m.graph.node):
            if needed & set(node.output):
                kept.append(node)
                needed |= reads(node)
        del m.graph.node[:]
        m.graph.node.extend(reversed(kept))
        unused = [i for i in m.graph.initializer if i.name not in needed]
        for i in unused:
            m.graph.initializer.remove(i)
        onnx.save(m, front)
    return front, decoder


def reads(node):
    """Every name a node reads: its inputs, and what the graphs inside it take from outside."""
    names = set(node.input)
    for attribute in node.attribute:
        for g in ([attribute.g] if attribute.type == onnx.AttributeProto.GRAPH else list(attribute.graphs)):
            made = {i.name for i in g.input} | {i.name for i in g.initializer}
            for inner in g.node:
                names |= reads(inner) - made
                made |= set(inner.output)
    return names


def session(path):
    o = ort.SessionOptions()
    o.intra_op_num_threads = args.threads
    return ort.InferenceSession(path, o, providers=["CPUExecutionProvider"])


def timed(f, n=5):
    best, out = 1e9, None
    for _ in range(n):
        t = time.perf_counter()
        out = f()
        best = min(best, time.perf_counter() - t)
    return out, best


def apart(a, b):
    """How far two sounds' spectra are from each other, and how alike frame by frame."""
    n = min(len(a), len(b))
    k = (n - 1024) // 256
    if k < 2:
        return "too short to compare"
    spec = lambda w: np.log(np.abs(np.fft.rfft(np.stack([w[i * 256:i * 256 + 1024] * np.hanning(1024) for i in range(k)]))) + 1e-2)
    A, B = spec(a), spec(b)
    alike = np.mean([np.corrcoef(A[i], B[i])[0, 1] for i in range(k)])
    return f"spectra {np.mean(np.abs(A - B)):.2f} apart, frames alike {alike:.3f}"


def save(name, w):
    if not args.out:
        return
    os.makedirs(args.out, exist_ok=True)
    w = w / max(1e-9, np.abs(w).max()) * 0.8
    with wave.open(os.path.join(args.out, name + ".wav"), "wb") as f:
        f.setnchannels(1); f.setsampwidth(2); f.setframerate(RATE)
        f.writeframes((w * 32767).astype(np.int16).tobytes())


front_path, decoder_path = halves()
if args.cut_only:
    print(f"{front_path}\n{decoder_path}")
    raise SystemExit
whole, front, decoder = session(WHOLE), session(front_path), session(decoder_path)
styles = np.load(os.path.join(args.model, "voices.npz"))[args.voice]
first_frames = round(args.first_s * RATE / HOP)

for k, text in enumerate(args.sentences):
    feed = {"input_ids": np.array([ids_of(text)], dtype=np.int64),
            "style": styles[min(len(text), len(styles) - 1)].reshape(1, -1).astype(np.float32),
            "speed": np.array([args.speed], dtype=np.float32)}
    out, t_whole = timed(lambda: whole.run(None, feed))
    w = out[0].reshape(-1)
    (asr, curve1, curve2, style, duration), t_front = timed(lambda: front.run(None, feed))
    frames = asr.shape[-1]
    per = curve1.shape[-1] // frames

    def decode(a, b):
        return decoder.run(None, {MID[0]: asr[..., a:b], MID[1]: curve1[..., a * per:b * per],
                                  MID[2]: curve2[..., a * per:b * per], MID[3]: style})[0].reshape(-1)

    again, t_decoder = timed(lambda: decode(0, frames))
    heard = np.nonzero(np.abs(w) > 0.05 * np.abs(w).max())[0]
    given = duration.reshape(-1).astype(int)
    a, b = max(0, given[0] - args.lead), frames - int(given[-2:].sum())
    words = w[a * HOP:b * HOP]
    only, t_only = timed(lambda: decode(a, b))
    lap, n = 2, 4 * HOP
    edges, size = [a], float(first_frames)
    while edges[-1] < b:
        edges.append(min(b, edges[-1] + round(size)))
        size *= args.grow
    if len(edges) > 2 and edges[-1] - edges[-2] < 8:
        del edges[-2]
    parts, joined, fade = [], None, np.linspace(0, 1, n)
    for start, end in zip(edges, edges[1:]):
        first, last = start == a, end == b
        part, t = timed(lambda: decode(start if first else start - lap, end if last else end + lap))
        parts.append((len(part) / RATE, t))
        joined = part if first else np.concatenate([joined[:-n], joined[-n:] * (1 - fade) + part[:n] * fade, part[n:]])
    ms = lambda t: f"{t * 1000:.0f} ms"
    print(f"\n{text!r}: {frames * HOP / RATE:.2f} s made; words heard from {heard[0] / RATE:.2f} s to "
          f"{heard[-1] / RATE:.2f} s; the pad in front was given {given[0] * HOP / RATE:.2f} s, "
          f"so decode {a * HOP / RATE:.2f} to {b * HOP / RATE:.2f} s")
    print(f"  as now       {ms(t_whole)}; in halves, front {ms(t_front)}, decoder {ms(t_decoder)}")
    print(f"  two runs of the whole, for scale: {apart(again[a * HOP:b * HOP], words)}")
    print(f"  words only   decoder {ms(t_only)}; {apart(only, words)}")
    print(f"  in parts     {', '.join(f'{length:.2f} s in {ms(t)}' for length, t in parts)}; {apart(joined, words)}")
    save(f"{k}-as-now", words); save(f"{k}-words-only", only); save(f"{k}-in-parts-{args.first_s:g}s", joined)
