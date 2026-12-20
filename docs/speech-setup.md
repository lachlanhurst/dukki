# Microduck Unitree: speech (`sayd`)

How Dukki speaks: a small text-to-speech network that runs on the board, the `sayd` daemon that makes sentences, keeps them and plays them with the beak moving, and the words `autod` asks for while the duck is on its own. This is Dukki's addition; Pollen's robot quacks and does not talk. Follows on from `audio-setup.md` (the speaker) and `compute-setup.md` (the daemons).

Date: 09/12/2026. Written against vendor kernel 6.1.115-vendor-rk35xx, ONNX Runtime 1.28.0, espeak-ng 1.52.0. Verified the same day, with the robot seated on the bench and its policy held:
- `sayd` is installed and running on the robot. It made all 33 of its fixed phrases in about three minutes after it was first started and plays them through the head speaker at once when asked.
- Making sentences did not cost the control loop a tick: `robotctl health` counted 0 missed over a seven-minute benchmark that included four threads on the big cores (section 5).
- The beak following the words, and `autod` asking for remarks, were checked on the Mac against `robotd --fake`. **Neither has been confirmed on the robot yet** (section 6). The beak needs the joints powered: it cannot move on a limp robot.

Since then, on the robot:
- 09/12/2026: autonomy with speech, and the beak and head sway seen moving by the user.
- 11/12/2026: the duck says what its camera names (`autod --see`), talks about twice as often (`--talk 2`), is never quiet for long (`--muse-s 12`), and has 321 phrases against 33, written with choices and said in turns (section 4). The speaker went from 80 % to full (`audio-setup.md`). One run with the first three of those; the musing and the last settings are installed and not yet run.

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

Under the head, the body moves too (19/12/2026), slower again: the beak follows the syllables, the head sways about once in a second or two, and the body shifts its weight at the start of each phrase, as people do when they start to say something. A beat falls when the voice comes back after a pause, or on a loud syllable in a long phrase. A new phrase moves the weight to the other foot; a loud syllable leans again on the foot he is on; each draws a new amount forward, and at most every 0.9 s the body goes down into a crouch or comes up out of it. A beat is a stroke and not a position: each of the three movements runs on a spring, quick to start and soft to arrive, the roll first, the lean forward behind it and the height last, and once it has arrived the lean lets go of a third to a half of itself and wanders a little until the next beat, so the body is never held still. After the last word `sayd` lets the pose go itself, the lean first and the height after it, over 1.8 s: let go all at once the robot rocked and once hopped. `--body-roll` and `--body-pitch` set the sizes in radians and `--body-z` the crouch in metres; all three are 0 as built, which is a still body, and `push-daemons.sh` runs it with 0.14 rad each and 0.015 m. The crouch is asked whole or not at all, since the robot does nothing with half of one, and it costs balance while it is held. How it came to this from one small pose a sentence, which could not be seen, is in `policy-testing.md` sections 17.4 to 17.8.

`--body-head-lift` (radians, 0 as built, 0.52 from `push-daemons.sh`) raises the head while the body moves. The duck stands looking some 13° down, for the floor's sake, and the walk policy tips the head further down with the trunk, so without it he talked staring at the floor. The lift is a fixed offset on the head's pitch for the length of the sentence, with half the body's forward lean on top.

`sayd` sends it as `dukki.bodySway`, `{"z": m, "roll": rad, "pitch": rad, "head": rad}`, beside the head's. robotd clamps the pose to what the walk policy was trained to follow (20 mm down, 8 mm up, 0.14 rad) and the head offset to 0.7 rad, eases both with a time constant of 0.1 s, and adds them to the walk policy's body and head commands, on one condition: the robot is standing in place on that policy. While it does, the idle look-around is stopped. A walk is not stopped for it, which is what `robot.pose` would do, and the tick the robot is asked to move the sway is gone, since the policy was trained with a pose that ends in one step when the walking starts. A seated or held robot, a trick and a get-up never see it. It needs a walk policy trained to follow the body command (`policy-testing.md` section 17): bodyB 20991 for all of it, bodyA 20991 for the leans without the crouch; softJ 19492 ignores the pose, so these settings can be on with any of them in the slot (the head lift works under all three).

robotd moves the beak and the head for this whenever the joints are powered: while a policy drives, as for the pad's trigger, and also while the robot only holds a pose, in its seat after the first Start or at home after a stop. The second is a change to robotd on the `dukki` branch, made for speech: upstream moves the beak for a client only while driving, which left a seated duck talking with its beak still. A held robot's beak rests shut, not at the hold pose's angle: the poses have the mouth at 0, which on Dukki is the beak 8 degrees ajar, and it read as a beak that did not close after the last word. It is eased shut at 20 degrees a second on reaching a hold, so nothing snaps. A limp robot (no Start yet, or after a relax) talks with a still beak; nothing short of powering the joints can change that.

**The server** answers on `/run/sayd/say.sock`, one JSON-RPC request a line.

| Method | Parameters | What it does |
|---|---|---|
| `say.text` | `text`, `within_s` (optional) | Says the text. |
| `say.remark` | `occasion`, `with` (names and values, optional), `within_s` (optional) | Picks one of the occasion's phrases, not the one said last, fills it in and says it. With a `thing` in `with`, the thing's own phrases (`saw_dog` for `saw`) are used where the file has any. |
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
| `--words-only` | off | make only the frames with words in them, not the silence the network puts in front: a sentence is ready 0.15 to 0.2 s sooner on the robot, starts on its first word and not on a breath, and sounds very slightly different. Needs `front.onnx` and `decoder.onnx` in `--model-dir`, which `scripts/speech/push-voice-halves.sh` cuts from the graph and installs; without them every sentence is made whole. `llm-voice.md` section 9 |
| `--first-part-s` | `0` | above 0, a sentence that has to be made is said from this many seconds of it on, the rest made while that plays; implies `--words-only` and needs the same two files. `push-daemons.sh` gives Dukki 0.6 |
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

Two more occasions from 11/12/2026: `survey`, one stop to look around in five, and `musing`, which is not about anything. `--muse-s N` has the duck say a `musing` phrase after N to 2N seconds in which nothing was said, whatever it is doing, a nap apart; as written (0) it speaks only when there is an occasion.

`--talk` scales all of that: the chance of each remark is multiplied by it and the 12 s and the idle wait divided by it. Dukki runs `--talk 2` from 11/12/2026, after the user found 17 remarks in ten minutes too quiet. A test holds that a talkative duck walks the silent duck's course too.

### What it sees

`autod --see` (in Dukki's `AUTOD_ARGS` from 11/12/2026, with `--speak`) has the duck say what its camera names. While it is on its own, `autod` asks `mediad` for looks with the `things` detector (`vision-setup.md`) and reads the answers without ever waiting for one. The rule, with the value as written and the one Dukki runs:

| | As written | Dukki | |
|---|---|---|---|
| `--see-hz` | 2 | 4 | Looks a second asked of `mediad`. |
| `--see-looks` | 2 | 1 | Looks running a thing must be found in. Walking, the detector names things in single looks that are not there; Dukki takes them, for the talk. |
| `--see-score` | 0.5 | 0.55 | The least score that counts. |
| `--see-again-s` | 45 | 20 | The same thing is not spoken of again for this long, however long it stays in view. |
| `--see-gap-s` | 8 | 5 | Nothing seen is spoken of within this long of the end of anything else the duck says. |

With several things in view, the one longest unspoken of goes first. The brain's own remarks come first; what is seen is spoken of only on a tick the brain has nothing to say and nothing is being said.

`autod` raises `saw` with the thing's name as the detector spells it. In the phrases file a thing can have lines of its own, `saw_<thing>` with `_` for a space, and is then spoken to in those:

```text
saw_dog: [Hi|Hello|Hey] [dog|puppy|doggo].
saw_dog: Woof!
saw_potted_plant: Needs watering.
saw: [Look|Ooh|Oh], {a thing}!
```

A thing with no lines of its own gets one of the `saw` lines with its name in it. Every one of the 23 things the detector is switched on for has lines of its own in the shipped file, between 4 and 23 each, so all of them are made ahead of time; a test holds that.

**First run, 11/12/2026 22:08** (`talk1-auto-20261211-220820`, 9.4 minutes, `--talk 2`, 4 looks a second, two looks running, no musing yet): 27 remarks against 17 in the run before, 8 of them for things seen (person three times, dog twice, cup, suitcase, bed), and still silences of up to 68 s. The brain speaks on events, and a duck surveying or standing still has none. Hence `--muse-s 12`, the `survey` remarks, and one look at a score of 0.55 in place of two at 0.5, all on the robot from 22:18 the same evening and not yet run.

`sayd` was making the new file through the whole of that run: two small cores flat out (198 % of a core on average), 224 sentences made in the 9.4 minutes, the board a third busy. No control-loop tick was missed in 28,720, no bus read was dropped, and the robot did not fall. Five sentences were asked for before they were made and came too late to say.

Replayed over the detector's record of the earlier 11/12 autonomy run (10.5 minutes at 2 looks a second), the rule as written would have spoken 9 times, and with Dukki's waits 12 times; taking single looks, 35 times. What 4 looks a second does to that is for the next run to say.

### As many ways of saying it as the file can hold

Three things in `sayd` are for variety:

- **Choices.** `[this|that]` in a phrase is a choice, and the line stands for every way of choosing, so `[Hi|Hello|Hey] [dog|puppy|doggo].` is nine phrases. A choice may be empty (`[Oh. |]Hello.`); a line may stand for 64 phrases at most.
- **Turns.** Every way of saying an occasion is said once before any is said again, and the last of one round is not the first of the next. While the robot is still making a new file's sentences, the ones already made are preferred.
- **`{a thing}`** is the thing with its article, "a dog" or "an umbrella".

The shipped file has 321 phrases with nothing to fill in, against 33 on 09/12: 150 for the brain's occasions (28 for `musing`, 18 for `blocked`, 17 for `explore`, 12 for `idle`) and 171 for the 23 things. They are made in turns across the occasions, so a robot part of the way through has something to say on each. Each is made once, at about 2.5 s a sentence on the robot (224 in 9.4 minutes), so the whole file takes it about a quarter of an hour in the background the first time `sayd` starts with it.

From 12/12/2026 the file has 407: 37 more for remembered things (`saw_again`, `saw_moved`; `vision-setup.md` section 8) and 49 for greetings (`approach`, `greet`, `missed`; section 9), each with lines of its own for a person, a dog and a cat. A robot that already has the 321 makes the 86 new ones in about four minutes.

The phrases file also has two occasions nothing raises yet: `going_to` and `like`, each with a `{thing}` to fill in.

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
- **The body's movement.** On the robot from 19/12/2026 with bodyB 20991, in its fourth form by the end of the evening. Measured over two sentences: roll −7 to +6.5°, forward lean 2 to 10°, crouch to 16 mm, head 14 to 22° up from where it rests, feet moved 24 mm, no falls (`policy-testing.md` section 17.7). The user on that: it goes with the words; head a little higher, half the bob, and less mechanical. The springs, the stroke and release, 15 mm of crouch and 0.52 rad of head lift that answer it are on the robot from 20/12/2026: roll −5 to +5°, forward lean to 8°, crouch 6 to 9 mm, head level or a little above, feet moved 1 to 4 mm, and the user's verdict "this seems ok" (`policy-testing.md` section 17.8). Untried: carpet, pushes while he talks, the floor reading while he leans, an autonomy run.
- **Autonomy with speech.** Run switched on from 09/12/2026 (17 remarks in the 10.5 minutes of 11/12, all from the cache, no tick missed). Still to judge by ear: whether the remarks are too many or too few, and whether the microphone answers the duck's own voice.
- **Saying what it sees, and saying more.** On the robot from 11/12/2026. Still to hear from the user: whether it is talkative enough with the musing and the single looks, how often it greets a thing that is not there, and which lines to drop or reword.
- **Remembered things.** `autod --remember` (12/12/2026, `vision-setup.md` section 8) raises `saw_again` and `saw_moved` with the thing, with lines of their own in the phrases file for the common ones. Not yet heard on the robot.
- **Greetings.** `autod --greet` (12/12/2026, `vision-setup.md` section 9) raises `approach`, `greet` and `missed` with whom the duck is walking up to. These are said whatever was said just before, and held up to 4 s for the duck to finish a sentence. Not yet heard on the robot.
- **The loop while walking.** Repeat section 5's check during a walk.
- **The voice.** Hugo at the model's own speed was chosen by measurement, not by ear. `sayd --voice` takes any of the model's eight, and a change makes a new cache.
- **New sentences are silent the first time.** A sentence takes longer to make than to say on the small cores, and the network takes 3 s to load, so one made when first wanted is usually too late. Fine for phrases with nothing to fill in, which are all made at start; the general `{thing}` lines are only for a thing the file has no lines for.
- **"Hugo crisp".** No build or setting of KittenTTS by the name crisp was found. This uses nano 0.8 fp32, the fastest on the board of those measured.
