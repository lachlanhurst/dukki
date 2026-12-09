# Microduck Unitree: speech (`sayd`)

How Dukki speaks: a small text-to-speech network that runs on the board, the `sayd` daemon that makes sentences, keeps them and plays them with the beak moving, and the words `autod` asks for while the duck is on its own. This is Dukki's addition; Pollen's robot quacks and does not talk. Follows on from `audio-setup.md` (the speaker) and `compute-setup.md` (the daemons).

Date: 09/12/2026. Written against vendor kernel 6.1.115-vendor-rk35xx, ONNX Runtime 1.28.0, espeak-ng 1.52.0. Verified the same day, with the robot seated on the bench and its policy held:
- `sayd` is installed and running on the robot. It made all 33 of its fixed phrases in about three minutes after it was first started and plays them through the head speaker at once when asked.
- Making sentences did not cost the control loop a tick: `robotctl health` counted 0 missed over a seven-minute benchmark that included four threads on the big cores (section 5).
- The beak following the words, and `autod` asking for remarks, were checked on the Mac against `robotd --fake`. **Neither has been confirmed on the robot yet** (section 6). The beak needs the joints powered: it cannot move on a limp robot.

## 1. The short version

```
# On the board, as root: espeak-ng and the model (58 MB, fetched from the Hugging Face Hub)
scp scripts/compute/setup-speech.sh root@microduck.local:
ssh root@microduck.local bash setup-speech.sh
ssh root@microduck.local bash setup-speech.sh --check

# On the Mac: the daemon, and the brain that asks it for words
scripts/compute/push-daemons.sh sayd
scripts/compute/push-daemons.sh autod        # AUTOD_ARGS now ends --speak

# On the board
sayd status                                  # what is cached, what is being made
sayd say --wait "Hello! I'm Dukki."          # any sentence
sayd remark edge                             # one of an occasion's phrases
sayd remark saw thing=cat                    # a phrase with something to fill in
```

The order of the first two steps does not matter. `sayd` without its model starts, answers, and says nothing.

What is said is in `/etc/robot/phrases.txt`, one `occasion: what to say` a line. Edit it on the robot and `systemctl restart sayd`; a release does not overwrite a file edited there.

## 2. The voice

The network is KittenTTS 0.8 nano, the 32-bit float build (`KittenML/kitten-tts-nano-0.8-fp32`, Apache-2.0, 15 million parameters, 57 MB), with the voice Hugo. It makes 24 kHz sound. `setup-speech.sh` fetches three files at a pinned revision and checks each against its SHA-256: `config.json`, the `.onnx` and `voices.npz`.

`sayd` runs the network itself through ONNX Runtime, which the board already has for the walk policy. There is no Python on the path. What the Python package does around the network is small and is redone in the `say` crate:

1. The text is cut into sentences, and each sentence into runs of words between punctuation marks.
2. `espeak-ng` turns each run into phonemes (`en-us`, IPA, with stress). It is the one outside program; it is run once per run of words and takes a few milliseconds.
3. The phonemes become numbers by a table of 178 symbols.
4. A voice is 400 rows of 256 numbers. The row used is the one numbered by the sentence's length in characters.
5. The network gives the waveform. The quiet before and after the words is trimmed by level, since the network leaves about 0.45 s of it in front. The result is brought to one peak level and saved as a 16-bit wav.

The tests pin the symbol table and a sentence's numbers against the Python package's. The network's output cannot be compared sample by sample, because its last stage draws a random phase on each run. The loudness envelope of `sayd`'s output against the package's, for the same sentence, correlates at 0.98.

### Which network

Measured on the robot with `sayd make --times 3` on a 3.4 s sentence. The figures are times real time: above 1 the sentence is made faster than it is spoken.

| Network | Cores | 1 thread | 2 threads | 4 threads | Peak memory |
|---|---|---|---|---|---|
| nano fp32 (57 MB) | A72 | 0.82 | 1.35 | 1.72 | 138 MB |
| nano fp32 | A53 | 0.41 | 0.69 | 0.98 | |
| nano int8 (25 MB) | A72 | 0.51 | 0.66 | 0.76 | 135 MB |
| nano int8 | A53 | 0.27 | 0.37 | 0.45 | |
| micro (41 MB) | A72 | 0.48 | 0.62 | 0.71 | 154 MB |
| micro | A53 | 0.26 | 0.35 | 0.43 | |

The 8-bit build is the smaller file and the slower network on this board, so the float build it is. Loading the network takes 1.5 s on the big cores and 3.0 s on the small ones.

None of these is fast enough to speak a new sentence as it is made without taking the big cores from the walk. So `sayd` does not try to: it makes each sentence once, on the small cores, and plays it from the cache from then on (section 3).

Underdog Woof, the other network looked at, is 41 MB and needs only numpy, but its licence is non-commercial and its published speed is for a laptop. It was not measured on the board.

## 3. How a sentence is said

`sayd` has three threads, so that none of the work waits on another.

**The maker** owns the network. It is pinned to the small cores (`--make-cpus 0-3`), runs at nice 19 with two threads, and lets go of the network when it has had nothing to make for 20 s. A made sentence is a wav in `/var/cache/sayd`, named by the words and a hash of the network, voice, speed and text, so a change to any of them makes new files and the old ones are simply not used. At start it makes every phrase in the phrases file that has nothing to fill in.

**The speaker** plays one wav at a time through `aplay` on the ALSA `default` device, which is the dmix from `audio-setup.md`, so a quack can sound over it. While the wav plays it sends robotd the beak's opening fifty times a second (`robot.mouth`, the notification the pad's trigger sends). The opening is the wav's loudness in 20 ms frames against its loud frames, shut below a floor, opened fast and closed more slowly, and scaled by `--mouth-max` (0.8). The speaker is `sayd`'s one connection to robotd; if robotd is not there the words are said with a still beak.

With the beak goes a small sway of the head: a roll of up to 10 degrees either way and a yaw of about 4.5, each one slow sine eased in over the first words and out over the last. Which way it tips first and how slowly are drawn for each sentence. `sayd` sends it to robotd as `dukki.headSway`, a notification of Dukki's own that the shared protocol does not have: `{"yaw": rad, "roll": rad}`, added to wherever the head is looking, clamped to 0.2 rad, and eased back to nothing when it stops arriving. `--head-roll` and `--head-yaw` set the two sizes in radians; 0 for a still head.

robotd moves the beak and the head for this whenever the joints are powered: while a policy drives, as for the pad's trigger, and also while the robot only holds a pose, in its seat after the first Start or at home after a stop. The second is a change to robotd on the `dukki` branch, made for speech: upstream moves the beak for a client only while driving, which left a seated duck talking with its beak still. A held robot's beak rests shut, not at the hold pose's angle: the poses have the mouth at 0, which on Dukki is the beak 8 degrees ajar, and it read as a beak that did not close after the last word. It is eased shut at 20 degrees a second on reaching a hold, so nothing snaps. A limp robot (no Start yet, or after a relax) talks with a still beak; nothing short of powering the joints can change that.

**The server** answers on `/run/sayd/say.sock`, one JSON-RPC request a line.

| Method | Parameters | What it does |
|---|---|---|
| `say.text` | `text`, `within_s` (optional) | Says the text. |
| `say.remark` | `occasion`, `with` (names and values, optional), `within_s` (optional) | Picks one of the occasion's phrases, not the one said last, fills it in and says it. |
| `say.status` | | What is loaded, cached, being made and being said. |

The answer carries `state`: `speaking` when the sentence was in the cache and has started, `making` when it was not, `busy` when something else is being said. Every connected client is told `say.started` (with the text and its length in seconds) and `say.done`.

Two rules keep speech from being a nuisance:

- **A sentence is never waited for.** One that is not in the cache is made, and said only if that took less than `within_s` (3 s by default). A new sentence takes about 6.5 s the first time, with the network to load, so in practice it is not said the first time and is said at once every time after. "Whoa, that is a long way down" five seconds after the edge is worse than silence.
- **Nothing queues.** While something is being said, anything else asked for is refused as `busy`.

The methods are `sayd`'s own and are not in `duck-ipc-proto`, for the reason `expressd`'s are not: the shared protocol stays as upstream has it. The daemon is the crate `say` on the `dukki` branch of `../microduck`, and runs as user `sayd` with the `robot` and `audio` groups, a CPU weight of 20 and a 512 MB memory ceiling.

Its arguments, all with the defaults the robot uses:

| Argument | Default | |
|---|---|---|
| `--model-dir` | `/opt/robot/speech/kitten` | where `setup-speech.sh` puts the network |
| `--voice` | `Hugo` | any name in the model's `config.json` |
| `--speed` | `1.0` | over the voice's own |
| `--threads`, `--make-cpus` | `2`, `0-3` | what the maker may use |
| `--within-s` | `3.0` | how late a new sentence may be and still be said |
| `--unload-after-s` | `20` | idle time before the network is let go |
| `--phrases` | `/etc/robot/phrases.txt` | |
| `--cache` | `/var/cache/sayd` | |
| `--mouth-max`, `--mouth-lead-ms`, `--no-mouth` | `0.8`, `0`, off | the beak: how wide, how far ahead of the sound, or not at all |
| `--head-roll`, `--head-yaw` | `0.18`, `0.08` | the head's sway while talking, radians either way; 0 for none |

## 4. What the duck says on its own

`autod --speak` has the brain raise a remark where it has a word for what is happening. `autod` asks `sayd` for a phrase of that occasion and carries on; it never waits for the answer. With `sayd` absent the duck quacks as before. `push-daemons.sh` puts `--speak` in Dukki's `AUTOD_ARGS`.

| Occasion | Raised when | How often |
|---|---|---|
| `hello` | autonomy is switched on | once |
| `edge` | a stop marks a new drop in the floor ahead | every time, at most once in 30 s |
| `boxed_in` | stopped three times running | every time |
| `blocked` | something in the way ended a walk | about one stop in seven |
| `lost`, `found` | the map loses where it is, and finds it again | every time |
| `voice`, `petted` | it answers a voice, or a hand on its head | half the time |
| `explore` | it sets off on a wander | about one in eight |
| `tired` | energy falls below a quarter | once, until rested above a half |
| `idle` | standing about | every 50 to 160 s |
| `got_up`, `help` | after a fall: up again, or given up | every time |

No two remarks come within 12 s of each other, apart from `edge`. The remarks draw from their own dice, so a duck that speaks walks the same course as a silent one from the same seed; a test holds that.

While `sayd` is speaking, `autod` leaves the beak to it, drops its own chirps, and counts the sound as the duck's own so that the microphone does not answer it.

The phrases file also has occasions nothing raises yet, for the camera: `saw`, `going_to` and `like`, each with a `{thing}` to fill in.

## 5. The control loop

The requirement was that none of this may interrupt the walk policy's 50 Hz loop. `sayd` is a client of robotd like the pad, so the only thing it can take from the loop is processor time.

Measured on the robot, policy held, sampling `robot.state` for 15 s in each case:

| What the board was doing | Longest gap between states (delivered at 25 Hz, so 40 ms is on time) | Longest loop computation |
|---|---|---|
| nothing | 40.89 ms | about 0.3 ms |
| `sayd` making sentences as installed (2 threads, small cores, nice 19) | 41.02 ms | about 0.3 ms |
| the benchmark with 4 threads on the big cores | 40.80 ms | about 0.3 ms |

`robotctl health` counted 0 missed ticks across the whole benchmark.

This was with the policy held. A walking policy's inference adds to the loop's own work but not to what `sayd` takes, so the result is expected to carry over; it is to be checked once the robot walks with speech on.

## 6. Open items

- **The beak on the robot.** Seen moving with the words only against `robotd --fake`, held and driving (a swing of about 20 degrees at the robot's `mouth_alpha` of 0.2). On the robot, press Start once so the joints are powered, then check it against the sound and set `--mouth-lead-ms` if the beak trails (the speaker's pipeline has some delay) and `--mouth-max` if it opens too wide or too little.
- **The head's sway while walking.** Seen on the fake robot only while it holds a pose. While a policy drives, the sway is added to the head command the policy follows, as the chorale's sway is; the fake robot's head under a policy is not readable, so this is unchecked. Watch that it does not unsettle a walk.
- **Autonomy with speech.** `autod --speak` is installed and has not yet run switched on. Check that the remarks are not too many, and that the microphone does not answer the duck's own voice.
- **The loop while walking.** Repeat section 5's check during a walk.
- **The voice.** Hugo at the model's own speed was chosen by measurement, not by ear. `sayd --voice` takes any of the model's eight, and a change makes a new cache.
- **New sentences are silent the first time.** Fine for phrases, which are all made at start. For the camera's `{thing}` phrases, the plan is to make every phrase for every class the detector knows ahead of time, as the fixed ones are.
- **"Hugo crisp".** No build or setting of KittenTTS by the name crisp was found. This uses nano 0.8 fp32, the fastest on the board of those measured.
