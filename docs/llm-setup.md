# Microduck Unitree: a language model on the board (bench)

Whether Dukki can make up what it says: a small language model on the board's NPU, told what the camera names and how the robot is, writing a line that the voice then speaks. This is the bench stage. There is no daemon yet, nothing here is wired to `autod` or `sayd`, and the models are stock ones, which write poor lines; a model tuned for the job is the next stage. Follows on from `vision-setup.md` (the detector on the same NPU) and `speech-setup.md` (the voice).

Date: 16/12/2026. Written against vendor kernel 6.1.115-vendor-rk35xx, NPU driver 0.9.8, RKLLM runtime 1.3.1, ONNX Runtime 1.28.0. Measured the same day with the robot on bench power, seated and holding its pose with the joints powered, the control loop at 50 Hz, and every daemon up. **No policy was driving** (`driving=false`, policy `held`, in robotd's log all evening), so the loop was doing its bus exchange and its checks without a policy network to run:

- Three half-billion-parameter models run on the NPU at 16 to 25 tokens a second. A one-line reply is written in about half a second, the first token in a little over a tenth.
- The things detector, looking four times a second on the same NPU, is not slowed by the model, nor the model by it.
- With the voice on four big-core threads and the reply cut for it as it is written, sound can start a median 1.6 to 1.7 s after the model is asked, against 2.2 s with two threads and the voice waiting for the whole reply. Most of that is the voice, not the model. (`sayd` as installed makes sentences on the small cores at 0.7 times real time, which for these lines would be about 3.5 s: worked out, not measured.)
- The control loop missed no tick in any of it (about 85,000 ticks).
- It did raise the bridge link's dropped bus reads, from about 2 a minute to 15 to 40. The cause is not the model as such but the processor that serves the link's interrupt going into deep idle, and it has a one-line fix that also removes the drops the robot had before (section 5). **The fix is in `setup-bridge-link.sh` and on the robot from 19:59 the same evening.**

## 1. The short version

```
# On the board, as root: the runtime and three converted models (1.8 GB) into /opt/robot/llm
scp scripts/compute/setup-llm.sh root@microduck.local:
ssh root@microduck.local bash setup-llm.sh
ssh root@microduck.local bash setup-llm.sh --check

# On the Mac: the bench program
cd ../microduck && cargo zigbuild --release --target aarch64-unknown-linux-gnu.2.31 -p think --bins
scp target/aarch64-unknown-linux-gnu/release/think-bench root@microduck.local:/root/

# On the board
M=/opt/robot/llm/models/minicpm4-0.5b.rkllm
./think-bench llm --model $M --cpus 4,5                  # the model alone
export ORT_DYLIB_PATH=libonnxruntime.so.1
./think-bench talk --model $M --cpus 4,5 --split clause --tts-cpus 4-7 --tts-threads 4          # with the voice, timed
./think-bench talk --model $M --cpus 4,5 --split clause --tts-cpus 4-7 --tts-threads 4 --play   # and heard

# The whole comparison of section 4, about seven minutes, then its tables on the Mac
scp scripts/llm/bench_matrix.sh root@microduck.local:/root/
ssh root@microduck.local bash bench_matrix.sh minicpm4-0.5b /root/llm-bench
rsync -a root@microduck.local:/root/llm-bench . && python3 scripts/llm/bench_summary.py llm-bench
```

Qwen3 needs `--empty-think`, or it spends its reply thinking aloud.

## 2. What is on the board

`setup-llm.sh` puts everything under `/opt/robot/llm`, nothing in `/usr/lib`, and touches no daemon.

- **The runtime**, `lib/librkllmrt.so`: Rockchip's RKLLM 1.3.1 from `airockchip/rknn-llm`, pinned by commit and SHA-256. It is a vendor blob like the vision runtime. It runs the model's layers on the NPU and the rest on processors it is told to use.
- **Three models**, `models/*.rkllm`, each already converted for the RK3576 by somebody else and pinned by Hub revision and SHA-256. All have 4-bit weights and 16-bit activations and use both NPU cores.

| Name | From | Converted with | File | Context |
|---|---|---|---|---|
| `minicpm4-0.5b` | `HanzoHuang/MiniCPM4-0.5B-RKLLM` | toolkit 1.3.0, w4a16_g128 | 505 MB | 4096 |
| `qwen2.5-0.5b-instruct` | `wuweidong0107/Qwen2.5-0.5B-Instruct-rk3576-1.2.3` | toolkit 1.2.3, w4a16 | 633 MB | 4096 |
| `qwen3-0.6b` | `RKNNAI/RK3576-LLM-Qwen3-0.6B` | toolkit 1.2.4, w4a16 | 716 MB | 1024 |

These are for timing. A model of ours is converted with Rockchip's `rkllm-toolkit`, which runs on x86 Linux only: the training box, which was off on the day.

The code is the crate `think` in `../microduck` (branch `dukki-llm`): `rkllm.rs` reaches the runtime with `dlopen` as `duck-detect` reaches the vision runtime, `pieces.rs` cuts a reply into pieces to speak as it arrives, and `think-bench` times both. It is a workspace member but not a default one, so a release does not carry it.

## 3. The model alone

`think-bench llm`: ten situations in the form a daemon would send (`sees: dog, near, left`, `doing: wandering`, `mood: cheerful`), a system prompt asking for one line of at most twelve words, the model's threads on processors 4 and 5.

| Model | First token | Tokens a second | Reply complete, median / worst | Processor time | Peak memory |
|---|---|---|---|---|---|
| MiniCPM4 0.5B | 0.11 s | 21 to 25 | 0.5 to 0.6 s / 1.4 s | 0.9 of a core | 437 MB |
| Qwen2.5 0.5B Instruct | 0.12 s | 20 | 0.46 s / 1.1 s | 1.0 | 516 MB |
| Qwen3 0.6B | 0.14 to 0.18 s | 16 to 20 | 0.7 to 0.8 s / 1.8 s | 1.0 | 653 MB |

The system prompt is read once: the runtime keeps it, so each later situation costs about twenty tokens of reading. Loading a model takes 1 to 3 s.

**Which processors.** The runtime wants at least as many processors as NPU cores, so two. Left to itself it takes all four big cores and keeps two and a half of them busy waiting. Two big cores give the same speed for one core's worth of work, and that is the setting to use:

| Qwen3's threads on | Tokens a second | Processors kept busy |
|---|---|---|
| 4-7 (the runtime's choice) | 20.2 | 2.45 |
| 4,5 | 19.0 | 0.98 |
| 0-3 (small cores) | 14.7 | 2.67 |
| 0,1 | 13.2 | 1.25 |

**Beside the detector** (`things_watch.py` at four looks a second through the whole run): the model wrote at 24.6 tokens a second against 22.8 alone, which is to say no slower. The detector's looks took a median 11.4 ms beside the model and the voice (longest 22 ms, 1,352 looks) against 11.3 ms alone (longest 32 ms), and none came late.

**What the stock models write** is not usable: "Battleship! Keep on sea!" for a low battery, emoji and stage directions from Qwen3, single words from Qwen2.5. That is the tuning stage's job and was expected. The driver's habit of leaving a thread at nice -19 (`vision-setup.md`) was not seen here: the model's threads stayed at 0.

## 4. The voice beside it

`think-bench talk` runs the model and `sayd`'s voice (KittenTTS nano, kept loaded) together and reports when sound could have started, laying the pieces end to end as a player would. `--split` says where a reply may be cut for the voice: `whole` waits for the complete reply, `sentence` cuts after each sentence, `clause` also at a comma once three words have gone by.

MiniCPM4, the same twenty replies in every row (the model's likeliest, a median six words and 2.1 s of speech), the detector looking four times a second:

| Model's threads | Voice on | Cut | First sound, median | Worst | Replies with a pause | Voice, times real time |
|---|---|---|---|---|---|---|
| 4,5 | 6,7, 2 threads | whole | 2.21 s | 4.16 s | 0 | 1.29 |
| 4,5 | 6,7, 2 threads | sentence | 2.05 s | 3.02 s | 2 | 1.28 |
| 4,5 | 6,7, 2 threads | clause | 1.98 s | 2.45 s | 4 | 1.28 |
| 4,5 | 5-7, 3 threads | clause | 1.70 s | 2.14 s | 2 | 1.56 |
| 4,5 | 4-7, 4 threads | clause | 1.64 s | 2.10 s | 2 | 1.64 |
| 2,3 | 4-7, 4 threads | clause | 1.73 s | 2.21 s | 2 | 1.65 |
| 2,3 | 4-7, 4 threads | whole | 1.86 s | 3.51 s | 0 | 1.66 |

- **The voice is the wait, not the model.** The reply is complete after about half a second; the voice then needs 1.2 to 1.7 s for a two-second line. More threads for the voice buys more than anything done to the model.
- **Cutting helps the long replies most.** A one-sentence reply has nowhere to be cut, so the median moves by 0.2 s, but the worst case nearly halves, because a long reply no longer has to be made whole before any of it is heard.
- **Cutting can leave a pause.** When a short opening piece has been said before the long piece after it is made, the duck stops mid-reply: 0.2 to 1.6 s, in two to four replies of twenty. Holding back the opening until the rest is nearly ready would trade those for a later start. Not done.
- The model's threads can share two of the voice's four processors (row five): it is done before the voice has much to do.

**Two minutes flat out** with those settings (row five), replies now drawn at random as they would be in use: 50 replies one after another, the detector at four looks a second, the robot holding its pose. Sound at a median 1.67 s (43 of 50 inside 2 s, worst 3.24 s), four replies with a pause. The control loop missed none of 5,279 ticks, the board was 44 % busy, the processor reached 77 °C without throttling, and 1,051 MB of memory stayed free with the model and the voice both loaded. The fifty replies as they would have sounded are in `~/not_work/microduck/data/llm-20261216/llm-final/stress/wav/`.

Sound was not played through the speaker in any of the timed runs. `--play` plays it, and one round of ten replies was played that way afterwards at the user's word (sound at a median 1.52 s, no pauses, speaker at 90 %). The beak does not move: that is `sayd`'s doing, and this does not go through `sayd`.

## 5. Dropped bus reads, and the processor that sleeps

The control loop missed no tick, but `load_log.py` showed the bridge link losing replies while the model ran. Each loss is a receive overrun on UART7 (`oe:` in `/proc/tty/driver/serial`) and one bus read robotd goes without.

| What ran | Bus reads dropped a minute | Overruns a minute |
|---|---|---|
| nothing (75 s) | 1.6 | 1.6 |
| the model alone | 23 | 28 |
| model, detector and voice (seven arrangements) | 15 to 27 | 23 to 48 |

What it was not, each tried on the robot: processor frequency changes (the same with both governors at `performance`), memory or NPU frequency changes (none happen), the NPU's interrupts on CPU 0 (moved to another core: no better), a busy CPU 3 (the overruns followed the link's interrupt to CPU 7 and CPU 1), a cost per reply (two long replies overran as often per second as forty short ones).

What it is: **CPU 3 in its deep idle state.** The link's interrupt is pinned to CPU 3, the 16-byte FIFO gives the interrupt tens of microseconds, and a core in `cpu-sleep` takes 370 µs to answer. With that state switched off for CPU 3 alone:

| CPU 3's `cpu-sleep` | Overruns in 28 s of the model writing | In 30 s of nothing |
|---|---|---|
| on (as found) | 40, 65 | 2 |
| off | 0, 1 | 0 |

And the two-minute run of section 4, which had the state off: 1 bus read dropped in 1.8 minutes. Why the model's work makes CPU 3 sleep at the wrong moments more often was not looked into; the quiet robot's one or two drops a minute are the same thing.

`setup-bridge-link.sh` now has the boot service switch the state off beside moving the interrupt (`echo 1 > /sys/devices/system/cpu/cpu3/cpuidle/state1/disable`). For the tests the state was switched off by hand and put back.

Installed on the robot at 19:59 on 16/12/2026, at the user's word, with robotd holding the robot's pose: the new `/usr/local/sbin/microduck-bridge-link-tune` put in place by hand (the old one is `/root/microduck-bridge-link-tune.before-idle-20261216`) and the state switched off by hand, not by running the script, because the script restarts the service and the service runs `stty` on the port robotd is talking through. The file is the one the script writes, so a later run of the script changes nothing. Right after: 1 overrun in 28 s of the model writing. The service itself has not yet run at a boot with the new line.

## 6. Open items

- **The idle fix over a walk** (section 5). It held over a boot: after the boot of 16/12/2026 at 23:45 CPU 3's deep idle state was off without anybody touching it. The drops over an autonomy run are still to watch.
- **A model of ours, and the daemon.** Done and written up in `llm-voice.md`: the prompt, 1,300 written lines, a tuned and converted Qwen2.5 0.5B, openers the robot keeps as sound for a quicker first word, and `thinkd`, which holds the model and hands its replies to `sayd` a piece at a time (section 6 there, with its timings on the robot).
- **Under a policy, and walking.** Everything here was with the robot held, no policy driving. A policy adds its inference to each tick (0.15 ms on a big core, `compute-setup.md` 5.9), which is little, but it was not measured beside the model and the voice. Repeat the two-minute run standing under the walk policy and then during an autonomy run, with `robotd` perhaps pinned to a big core the voice does not use.
- **By ear.** Whether a reply cut at a comma sounds right in the voice, and whether the pauses matter, with `--play` or the saved wavs.
- **Heat.** Talking without a break took the processor to 77 °C in two minutes. Real use talks far less often; not measured.
