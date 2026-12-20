# Microduck Unitree: a voice of its own (tuning the language model)

A small language model tuned to talk like Dukki: what the robot tells it, the lines it is tuned on, how it is tuned and converted, and what comes out. Follows on from `llm-setup.md`, which showed that stock half-billion-parameter models run fast enough on the board's NPU and write nothing worth saying.

Date: 16/12/2026. The code is in microduck's `think` crate (branch `dukki-llm`) and this repository's `scripts/llm` (branch `llm`). Tuned and converted on blackbox the same evening, and on the robot from 17/12/2026: a daemon, `thinkd`, answers `autod`'s remarks with what the model writes and hands it to `sayd` as it is written (section 6). Asked by hand it speaks, the first word a third of a second after it is asked, and so it did in a first run with the duck on its own (section 6). What there is:

- **The prompt.** `think::situation` turns what the robot is doing, what it sees and how it is into a few lines of words. The same code writes the prompts of the training set and will write them on the robot.
- **The lines.** About 1,185 lines and 147 asides written by hand in Dukki's voice, and 110 openers, in `microduck/think/lines`. `think-data` puts them together into a training set.
- **A tuned model.** Qwen2.5 0.5B Instruct, tuned whole on 9,600 replies in under two minutes, converted to four bits for the RK3576 with no loss that shows. In 600 sampled replies 88 % start with an opener the robot can have ready as sound, 98 % of things spotted are named, and it remarks on a low battery in 47 % of replies when told the battery is low and 1 % when not. About one reply in eight has a sentence of the model's own; the rest are the written lines, chosen and put together for the situation.
- **The limit, plainly.** 1,200 lines are few enough for a model this size to learn by heart, and it does within one pass. Stopped early it writes its own sentences and many of them make no sense; run on it says the lines back. The model here sits between, nearer the second. More written lines were thought to be what would move that; with 5,300 (18/12/2026) it is the same model with four times as much to say (section 7). The owner's answer to that was that a duck saying written lines back is a lookup table, and that its own sentences are wanted, misses and all: section 8 is the model chosen for that, and section 9 what can be done about the wait for the first word without an opener in front.

## 1. The short version

```
# On the Mac: check the lines and make a training set from them
cd ../microduck
cargo run -p think --bin think-data -- --out /tmp/dukki-data --train 9600
rsync -a /tmp/dukki-data/ lachlan@blackbox.local:not_work/dukki/llm/data/v2/

# On blackbox, once: two Python environments and the base model, under ~/not_work/dukki/llm
rsync -a scripts/llm/ lachlan@blackbox.local:not_work/dukki/llm/scripts/
ssh lachlan@blackbox.local 'tmux new -d -s llm-setup "bash ~/not_work/dukki/llm/scripts/setup-blackbox.sh 2>&1 | tee ~/not_work/dukki/llm/setup.log"'

# On blackbox: tune, read what it says, convert (twenty-five minutes, most of it the conversion)
ssh lachlan@blackbox.local 'cd ~/not_work/dukki/llm && tmux new -d -s tune "scripts/tune.sh v2 > runs/v2.log 2>&1"'
ssh lachlan@blackbox.local 'less ~/not_work/dukki/llm/runs/v2/samples-600/samples.txt'

# To the robot: the model, the openers it was tuned with, and the daemons (section 6)
rsync -a lachlan@blackbox.local:not_work/dukki/llm/runs/v2/dukki-v2-w4a16.rkllm .
scp dukki-v2-w4a16.rkllm root@microduck.local:/opt/robot/llm/models/
scp /tmp/dukki-data/openers.txt root@microduck.local:/opt/robot/llm/
ssh root@microduck.local ln -sfn dukki-v2-w4a16.rkllm /opt/robot/llm/models/dukki.rkllm
scripts/compute/push-daemons.sh thinkd sayd autod
ssh root@microduck.local thinkd remark saw thing=dog --sees dog:0.9:0.5 --wait   # said out loud
ssh root@microduck.local thinkd status

# The bench, for timings without the daemons
scp ../microduck/target/aarch64-unknown-linux-gnu/release/think-bench root@microduck.local:/root/
ssh root@microduck.local
export ORT_DYLIB_PATH=libonnxruntime.so.1
M=/opt/robot/llm/models/dukki.rkllm
./think-bench llm --model $M --tuned --cpus 4,5
./think-bench talk --model $M --tuned --cpus 4,5 --split clause --tts-cpus 4-7 --tts-threads 4 --openers /opt/robot/llm/openers.txt --play
./think-bench openers --openers /opt/robot/llm/openers.txt --wav-dir /root/openers      # each opener as a wav, to hear
```

The converted model, the openers, 300 prompts and the robot's `think-bench` as built are also on the Mac in `~/not_work/microduck/data/llm-20261216/dukki-v2/`.

## 2. What the model is told

A model this small cannot be handed numbers: it does not know whether 61 °C is warm or 21 V is low. `think::situation` turns the numbers into words by thresholds that can be read and tested, and says only what is out of the ordinary. A battery that is fine has no line.

```
doing: just spotted a dog
sees: dog, near, left; chair, far, ahead
mood: excited
battery: low
said: Nice plant. / Hello there.
```

| line | when | words |
|---|---|---|
| `doing` | always | one phrase for each of `autod`'s 21 occasions: `pottering about` (musing), `standing about` (idle), `just spotted a dog` (saw), `blocked by something`, `stopped at a drop` (edge), `just got up after a fall`, ... |
| `sees` | when the camera has something | up to three things, each the detector's name, then `close` (under 0.5 m), `near` (under 1.5 m) or `far`, then `left`, `ahead` or `right` (0.3 rad either side); distance and side are left out when not known |
| `mood` | always | one of cheerful, curious, excited, smug, bored, tired, sleepy, grumpy, nervous, embarrassed, lonely |
| `battery` | below 25 % | `low`; below 10 % `nearly flat` |
| `motors` | hottest servo from 72 °C | `warm`; from 80 °C `hot` |
| `head` | processor from 75 °C | `warm`; from 82 °C `hot` |
| `time` | 22:00 to 04:59, 05:00 to 07:59 | `late at night`, `early morning` |
| `alone` | no person seen for 10 minutes | `a while`; for an hour `ages` |
| `place` | somewhere the map has not seen | `new` |
| `falls` | two or more in ten minutes | `several lately` |
| `said` | when it has spoken lately | the first eight words or so of its last one or two replies |

The thresholds are constants at the head of `situation.rs`. Switched on and standing still the servos settle at 55 to 60 °C and the one in the beak, beside the processor, at 68 (16/12/2026). `warm` starts above that at 72, or the duck would remark on its motors all evening. The servo's own driver trips at 90.

**The mood is worked out by code**, not by the model (`Situation::mood`). What has just happened comes first (a fall is embarrassed, or grumpy after several; an edge, being lost or needing help is nervous; boxed in is grumpy; found again is smug), then how the body is (a nearly flat battery is sleepy, anything hot is grumpy, a low battery is tired), then the company (people and pets are excited or cheerful), then the hour and how long it has been alone, and failing all that a draw among a few that suit the occasion. The draw is by a seed the caller gives; a seed that changes slowly, such as the minute, makes a mood last. A caller that knows better sets the mood itself.

**The decisions stay in code.** The model is told the battery is low so that it can complain about it. Whether the robot stops walking on a low battery is `autod`'s and `robotd`'s business, as now.

**Every token of prompt is time.** The runtime keeps the system text from one reply to the next, and takes about 4 ms a token for the rest (`llm-setup.md` section 3). The prompts of the training set are 33 tokens at the middle, 50 at nine in ten and 77 at the most, so the first token of a reply should come after about 0.15 s, and 0.35 s at worst. That is why `said` is clipped. A reply is 19 tokens at the middle and 52 at the most, about a second to write.

**The system text does not name the robot.** It is "You are a small duck robot. Say one thing out loud." The model is sampled with a penalty on words already in front of it (1.1, as in `llm-setup.md`), which keeps a reply from going in circles and leans it away from what `said` has. With "Dukki" in the system text the penalty fell on its own name: a model whose training replies said "Dukki" one time in thirty said it not once in 300. With the name left out it says it in 3 % of replies.

## 3. The lines

Nobody can write a line for every situation. What is written is parts, and a reply is up to three of them:

```
Oh!  A dog. A real one, with legs and everything.  Battery's getting low, by the way. Not that anyone asked.
───  ───────────────────────────────────────────  ───────────────────────────────────────────────────────
opener           the line itself                              an aside
```

- **The line** is chosen among the sections of the lines files that fit the situation: its occasion, and whichever of the thing, the mood, where the thing is and the readings the section names. A closer fit is likelier, and a section that names the mood or a reading counts for most.
- **The opener** is one of 110 short whole utterances in eleven groups (surprise, greet, think, smug, grumble, alarm, oops, tired, go, happy, sad). Four replies in five get one, from the groups the section names or else the mood's. Section 4 says why.
- **The aside** is a sentence on one reading that is out of the ordinary, added to about half the replies whose line did not already turn on it. This is how the model comes to mention the battery when the battery is low and not otherwise.

`think-data` makes up a situation, has `situation.rs` write its prompt, has `lines.rs` put a reply together, and does that 9,600 times. 89 % of those replies are different from each other, each written line is used about eight times, and 7 % of the lines are kept out altogether so that the tuning can be judged on lines the model has not seen. Half the prompts with a `said` line have in it a reply to the very same situation, followed by a different one: that is what teaches it to say something else.

What is written, 16/12/2026:

| file | lines | what |
|---|---|---|
| `musing.txt` | 335 | nothing going on, by mood; what fills a silence |
| `walking.txt` | 261 | waking, setting off, looking round, blocked, boxed in, edges, lost, found, tired |
| `things.txt` | 259 | 20 kinds of thing about the house, spotted, met again, moved |
| `friends.txt` | 221 | people, cats, dogs: spotted, walked up to, greeted, missed |
| `body.txt` | 109 | falls, needing help, being petted, a voice |
| `extras.txt` | 147 | asides: battery, motors, head, hour, alone, new place, falls |
| `openers.txt` | 110 | openers |

How a file is laid out is at the head of `microduck/think/src/lines.rs`, and what makes a line Dukki's is in `microduck/think/lines/README.md`. `think-data` refuses a line the voice cannot say, a condition that can never hold and a `{thing}` with nothing to fill it, and its report lists where the lines are thin. Thinnest now: a person or pet that has moved or gone (9 or 10 lines to choose among), walking up to someone (14), greeting (16), needing help (15), lost and found (16 to 18).

## 4. A quicker first word: openers

`llm-setup.md` measured 1.6 to 1.7 s from asking the model to the first sound, nearly all of it the voice making the first piece. The voice cannot be made quicker than it is; what can be done is to have the first piece made already.

Most of the model's replies now start with one of a fixed list of openers ("Oh!", "Well, well, well.", "Right then.", "Typical."), each a whole utterance that stands by itself. The robot makes all 110 into sound once. The model chooses one with its first two to four tokens; the splitter (`think::pieces`, `Splitter::openers`) cuts it off as a piece of its own the moment it is sure of it, and whoever speaks the pieces finds the sound ready and plays it while the voice makes the line. A reply that starts with no opener goes the old way.

**Measured on the robot (16/12/2026, `think-bench talk --tuned --openers`, twelve replies played):** the opener starts 0.35 s after the model is asked at the middle (0.20 to 0.45 s), where the first sound used to take 1.6 s. The line after it still takes the voice as long as before, so the opener ends, there is a pause, and the line starts at 1.8 s (2.6 s at worst): the wait is not shorter, it has a word in it. The silence between the two was 0.6 s at the middle and 1.5 s at worst. The one reply of the twelve with no opener started at 1.1 s. The tuned model writes at 24 tokens a second with its first token after 0.10 s, a reply in 0.75 s at the middle and 1.4 s at most, as the stock model did. `think-bench talk --openers` reports all three timings: `first_sound_s` (the opener), `line_s` (when the line starts) and `opener_gap_s` (the silence between). Whether that pause sounds like a duck drawing breath or like a stall is for the ear. Making the 110 openers took the voice 80 s on the four big cores, once.

Two things to listen for. The voice does not say every noise as it is spelt ("Ugh.", "Oof.", "Hmm.", "Phew."), so each opener wants hearing once: `think-bench openers` writes them as wavs. And four replies in five starting with an interjection may be too many; `think-data --opener-share` sets it for the next set.

## 5. Tuning and converting

On blackbox (RTX 5070 Ti), under `~/not_work/dukki/llm`. Two Python environments, because the card needs a recent PyTorch and Rockchip's converter pins an old one: `train-venv` (torch 2.11 cu128) and `convert-venv` (rkllm-toolkit 1.3.1 with torch 2.6, on the processor). `setup-blackbox.sh` makes both and fetches the base model.

The base is `Qwen/Qwen2.5-0.5B-Instruct`: Apache licence, the plainest architecture of the three models benched, and the converter's own example. The whole model is tuned (`finetune.py`, plain PyTorch), learning only from the reply. Batch 16, rate 2e-5 down a cosine to a twentieth, 600 steps: 1 min 40 s.

**What the checkpoints say** (`sample.py`: two replies to each of 300 situations, sampled as the robot samples; per cent of replies):

| after | starts with an opener | a training reply word for word | known sentences, put together | has a sentence of its own | names the thing spotted | remarks on the battery: told low / not told |
|---|---|---|---|---|---|---|
| 300 steps of the first set | 81 | 15 | 38 | 47 | 97 | 12 / 0 |
| 400 steps | 87 | 12 | 65 | 23 | 92 | 58 / 0 |
| 500 steps | 84 | 18 | 69 | 13 | 97 | 47 / 1 |
| **600 steps (converted)** | **88** | **16** | **73** | **12** | **98** | **47 / 1** |
| 4 times through the first set | 90 | 41 | 57 | 2 | 97 | 51 / 2 |

The loss on the held-out lines is lowest after 100 steps and rises from there: the model stops getting better at writing unseen lines of this kind almost at once and gets better at reciting the ones it has. Early checkpoints write their own sentences, and reading them, many make no sense ("I spy you're me. That's me, in a house."). Late ones are reliable and say what was written. At 600 steps the sentences of its own are mostly sound, some good ("I'm running out of puff. And juice.", "Cat. The most famous thing in my world.", "I'm having a lovely nothing. I'd like to formally announce that fact."), some not ("there's a thing with walls").

So what this model is: a chooser and joiner of written lines that fits them to the situation, with a little of its own. That is already what was wanted of it in one respect (the right kind of line for a dog, a fall, a low battery, a bored evening, said differently each time), and not yet in another (lines nobody wrote).

**Converting** (`convert_rkllm.py`): four-bit weights, sixteen-bit activations, two NPU cores, calibrated on 64 of our own prompts and replies, 618 MB. The converter can run what it built, so the script compares the converted model with the tuned one on 60 held-out replies:

| algorithm | time to convert | loss, tuned | loss, converted | same first choice of next token |
|---|---|---|---|---|
| `normal` | 2.5 min | 2.75 | 2.83 | 80 % |
| `grq` (Rockchip's for four bits; the default here) | 11 min | 2.75 | 2.75 | 88 % |

So four bits cost this model nothing that shows, given the slower algorithm. The converted model's replies, sampled on blackbox as the robot samples:

```
doing: spotted the cat again | sees: cat, far, ahead; bottle, far, left | mood: grumpy | battery: low | motors: hot
    Oh, hello. That cat hasn't moved. Reliable. I like that in a cat.
doing: pottering about | mood: curious | time: late at night
    Thought of the day. Why do chairs have four legs when we can have one and move on? It's very late. I'm a night duck now.
doing: just spotted a handbag | sees: handbag | mood: cheerful | head: warm
    Aha! A handbag. I don't have one. I've got a battery. My head's a bit warm, by the way. That'll be the thinking.
doing: spotted the bottle again | sees: bottle, near, ahead | mood: cheerful | motors: warm | time: early morning
    Breaking news. Dukki remembers that bottle. Dukki remembers everything. Nearly everything.
doing: stopped at a drop | mood: nervous
    Whoa, whoa, whoa. Good thing I looked. I nearly became a downstairs duck.
doing: pottering about | sees: backpack, far; laptop, close, left | mood: bored
    Big news. I'm bored. I'd twiddle my thumbs, but someone forgot to build them.
doing: just spotted a dining table | sees: dining table, close, left | mood: grumpy | motors: hot | time: early morning | alone: ages | place: new
    Now then. A table. I've never stood on this bit of floor. I'm warming up the motors. Not much new ground. Still nobody about. I'm not lonely. I'm a bit lonely.
```

The first, third and last show the three kinds: a written line fitted to a thing it was not written for, a sentence of the model's own that works, and a pile-up of readings where it loses the thread. The first also shows a reading passed over: a low battery and hot motors, and a remark about the cat.

## 6. On the robot: `thinkd`

Three daemons have a part in a remark, and only one of them is new.

```
autod  --say.remark-->  thinkd  --say.text (a piece at a time)-->  sayd  --> speaker, beak
       <--say.started, say.done (passed through)--                 <--
                          |
                          +-- robotd: robot.health every 20 s (battery, motors, processor)
```

**`thinkd`** (microduck `think/src/bin/thinkd.rs`) holds the model and sits where `sayd` sat: `autod` is given its socket in place of `sayd`'s (`--say-socket /run/thinkd/think.sock`) and speaks the same protocol to it. A `say.remark` it answers itself: the occasion, the thing and what the camera has in view become a situation (section 2), the model writes a reply, and the reply goes to `sayd` in pieces as it is written, the opener first. Every other request goes to `sayd` as it came, and what `sayd` announces comes back to `autod`, so `autod` knows when the duck is talking as it did before. One remark at a time; a second one meanwhile is answered `busy`, as `sayd` answers.

**The duck is not left without words by it.** A remark is passed on to `sayd`'s written phrases, as before there was a model, when the model or its runtime is not there, when the occasion is not one it was tuned on, and when a run fails. If `thinkd` itself is down `autod` finds no socket and is silent until systemd has it back and `autod` has looked again (about ten seconds).

**What it keeps in mind** (`think::mind`), since `autod` only says what has just happened:

- the battery, the hottest motor and the processor, from `robotd`'s health every 20 s;
- the hour, from the clock; when a person was last seen or spoken of; the falls of the last ten minutes;
- its last two replies, for the prompt's `said` line;
- the lines of its last forty pieces. A reply whose line was said lately is written again, once, before any of the line is spoken (an opener already said is kept, and the second writing's is dropped). The model picks its favourite lines more often than anybody wants to hear them.

**A standing condition is not news every time.** The first hour of this was at midnight, and every reply ended with a word about how late it was. A low battery, warm motors, a warm processor, the hour and being alone are now told to the model when they start or change, then no more often than every four minutes each, and one at a time. The mood is still worked out from all of them.

**The eye shows the mood** (19/12/2026, microduck `think/src/eyes.rs`). Every remark has a mood (section 2), and until now it showed only in the words. As the writing of a remark starts `thinkd` asks `expressd` to put that mood on the eye's `mood` layer (`docs/express-setup.md` section 4), so the colour changes about a second before the first word. It is shown for 30 s from when the remark was asked for (`thinkd --eye-s`; 0 leaves the eye alone): with the duck talking every ten seconds or so the eye is always in a mood while it is on its own, and goes back to showing standing and walking half a minute after it goes quiet. A fall still shows over it. An `expressd` that is not there costs one line in `thinkd`'s journal.

| Colour | Mood | Movement |
|---|---|---|
| Yellow | cheerful | steady |
| Yellow | excited | flashing |
| Green | curious | breathing, quickly |
| Lime | smug | steady |
| Pink | embarrassed | steady |
| Red-orange | grumpy | steady |
| Orange | nervous | a flutter that never goes dark |
| Amber | tired | breathing, slowly |
| Dim amber | sleepy | breathing, very slowly |
| Pale blue | lonely | breathing, slowly |
| Dim grey-blue | bored | steady |

Moods near each other share a colour and differ in how it moves. None wears a colour the eye uses for the robot's state (blue, cyan, violet, white), and nothing red goes on and off, which is a fall. `thinkd look` on the robot shows them one after another, four seconds each, with the name of each printed as it comes; `thinkd look grumpy --seconds 10` shows one. The colours were chosen on paper and have not been judged on the robot's eye. `think.status` and the journal's `a remark` line now carry the mood.

**`sayd` learnt to take a turn** (microduck `say/src/main.rs`). It used to say one sentence and refuse everything else meanwhile, and drop a sentence that took over three seconds to make. A piece sent with `more` keeps the turn for its sender; the pieces of a turn are said in order, each when it is made however long that took; `say.end` gives the turn up, and a sender that goes quiet loses it after four seconds. `say.started` and `say.done` say whether there is `more`, which is how `autod` and `thinkd` tell the gap between two pieces from the end. `say.prepare` makes sentences to keep and says none: `thinkd` asks for the openers when it finds `sayd`. As Dukki runs it (`push-daemons.sh`, `SAYD_ARGS`) the voice is made on the four big cores at nice 5 and kept loaded; `sayd`'s own way, two small cores at the lowest priority, takes longer to make a piece than to say it.

**`autod`** sends one thing more with a remark: `sees`, the things in the camera's latest look, each with which way it is from where the body is heading (the head may be turned) and how far, from where the foot of its box meets the floor, or from the map where the map can place it. `sayd` ignores it. (In the first run below `autod` still took the side from the camera's own ray and the distance from the map alone, and the duck was lost in its map for all but a minute or two of it: 5 of the 17 prompts with a `sees` line had a distance in them. The change went onto the robot after that run and has not had one of its own.) It also keeps the beak and the quacks waiting through the gap after a piece that has more to come.

### Installing

`setup-llm.sh` puts Rockchip's runtime on the board (`llm-setup.md`). The model and the openers it was tuned with go beside it by hand, the model under its own name with a link, so that the one before is a link away:

```
scp dukki-v2-w4a16.rkllm root@microduck.local:/opt/robot/llm/models/
scp openers.txt root@microduck.local:/opt/robot/llm/
ssh root@microduck.local ln -sfn dukki-v2-w4a16.rkllm /opt/robot/llm/models/dukki.rkllm
scripts/compute/push-daemons.sh thinkd sayd autod
```

The openers must be the ones the model was tuned with (`think-data` writes them beside the training set). `thinkd` runs as its own user in the `robot`, `video` and `render` groups. `video` is the one the language runtime needs: it opens the NPU by its card node, where the vision runtime uses the render node, and without the group it says "failed to open rknpu module, need to insmod rknpu driver", which is about permissions and nothing else.

To go back to the written phrases alone: push `autod` with `AUTOD_ARGS` set without `--say-socket`, or stop `thinkd`'s model being found (`thinkd` then passes everything on). `systemctl stop thinkd` by itself silences the duck.

### What was measured (17/12/2026)

The robot on bench power, its control loop at 50 Hz with no policy driving, every daemon up, the detector idle. Remarks asked by hand (`thinkd remark ... --wait`, which prints when each piece starts), all of them heard.

| | |
|---|---|
| model loaded by `thinkd` | 2.6 s, once at start |
| first token after a remark is asked | 0.17 and 0.26 s (the two looked at) |
| the opener heard | 0.2 to 0.5 s after asking |
| the line after it starts | 1.4 to 2.9 s, most often about 2.0 |
| a reply with no opener starts | 1.4 to 3.2 s (four of twenty-six) |
| a reply written | 1.4 s for the longer ones (0.75 s at the middle on the bench) |
| a whole remark said | 4.5 to 12 s, two to seven pieces |
| memory | `thinkd` 510 MB, `sayd` 120 MB, 1,040 MB still available |
| control loop | 0 missed ticks in 80,000 |
| bus reads dropped | `robotd`'s five-minute counts since boot: 1, 6, 6, 2, 5 (the bench runs and these remarks were in the 6s and the 5) |

The worst first word is a reply that starts with a long line and no opener ("I've been walking for ages and I'm still in the same house." took 3.2 s to begin): the voice makes a piece in about two thirds of the time it takes to say, longer while the model is still writing, and that piece is three and a half seconds long. Giving `sayd` a full share of the processors in place of its small one (`CPUWeight` 100 for 20) did not move the time to the line (2.0 s either way over eight remarks).

The model's own threads, the voice and the control loop did not get in each other's way here, but no policy was driving and the duck was not walking.

### With the duck on its own (17/12/2026, 00:16)

On the floor on its battery, `robotctl autonomous on`, the walk policy driving (softJ), the detector at four looks a second, the mapper working. The run was nine and a half minutes:

| | |
|---|---|
| remarks asked for by `autod` | 48: 47 written and said, 1 answered `busy`, none passed on, none refused |
| what they were for | 15 things seen, 11 musings, 9 blocked, 6 looks around, 2 setting off, and one each of hello, greeting, moved, lost and tired |
| written twice for a line said lately | 5 |
| first piece handed to `sayd` after asking | 0.37 s at the middle, 0.53 s at nine in ten, 0.67 s at most |
| control loop, policy driving | 0 missed ticks in 29,700 |
| bus reads dropped | 1 in the first five minutes; three receive overruns on the link in the run |
| falls | none |

So a word about every twelve seconds, each begun within half a second or so of the thing it was about. What it was told and what it said, as `thinkd` logged it:

```
doing: just spotted a bed | sees: bed, ahead | mood: sleepy
  Aha! A bed. Another thing to walk around.
doing: just spotted a person | sees: person, right | mood: cheerful
  I see legs. I assume the rest of you is up there somewhere.
doing: blocked by something | mood: curious
  Now then. Something big and solid says no. I say we'll see. Then I go round.
doing: pottering about | mood: bored
  Just saying. I've walked every bit of this floor. Twice. The sequel wasn't better.
doing: just spotted a couch | sees: couch, ahead | mood: sleepy
  Question. A couch.
doing: noticed the person has moved | sees: person, close, right; person, far, right | mood: smug
  You get around, don't you? I do.
```

**The mapping and the walking about in that run were poor, and the model does not look to be why.** The duck started lost in a map kept from 12/12 (every earlier run began with the map wiped), and the mapper turned down 26 searches of it in a row as fitting poorly, joined once at eight minutes and took that back 99 s later. Lost, the brain plans no routes and turns and looks about instead: it walked 17 % of the time and covered 2.3 m a minute, with one bout of 37 reaching its goal. In the 99 s the map was known it walked 62 % of the time and covered 6.2 m a minute, which is what the runs of 12/12 did throughout (4.7 to 5.6 m a minute), with the model and the voice no less busy. The mapper's three to five seconds a stop is the search of the whole map (it took 4.2 s on 11/12, before there was a model, and 0.25 s at the stops of this run that needed none). `autod`'s commands went stale no more often than on 12/12 (0.4 a minute against 0.2 to 0.5, the starts and stops of a run), and obstacle stops did not gather where the duck was talking: 21 % of them began mid-speech, and it was talking for 37 % of the time it walked. Not measured: the depth sensor's frame rate (its log was not kept) and the detector's. Two things are different for the talking, neither to do with the map: the duck talks for 31 % of a run where the phrases filled 12 %, and its head sways with it, so the head's roll is held at its limit about twice as often (16 times a minute against 9 to 11); and the board ran at 71 °C where it used to run at 50 to 58.

The weak ones are of two kinds: an opener that does not go with its line ("Question. A couch.", "Fun fact. What have we got here, then?"), and a sentence of the model's own that means nothing ("Hello, world. I've been changed."). The detector named a dog and a cat several times in this run; whether either was there was not checked.

**From a wiped map (17/12/2026, 11:07).** Six and a half minutes, the map wiped at the start as on 12/12, softJ, on battery, with the recorder, the detector's watcher and (from the second minute) the dashboard taking video (`mapsession-think2-softJ-20261217-110731`). Beside the three runs of 12/12 with the written phrases:

| | 17/12 with the model | 12/12 (three runs) |
|---|---|---|
| Time walking | 49 % | 48 to 53 % |
| Distance a minute | 3.9 m | 4.7 to 5.6 m |
| Routes planned a minute | 5.5 | 4.2 to 5.7 |
| Bouts that reached their goal | 7 of 36 | 14 to 23 of 42 to 59 |
| Obstacle stops a minute | 4.1 | 2.3 to 4.4 |
| Mapper time a stop, median | 82 ms | 111 to 118 ms |
| Depth frames a second | 15.2, longest gap 80 ms | 15.2, longest gap 78 to 79 ms |
| Detector looks for the watcher | 2.0 a second | 2.0 a second |
| Missed control ticks | 0 | 0 |
| Dropped bus reads in five minutes | 1 | 1 to 10 |
| Falls | 1 | 0 |

The mapper kept its place throughout but for 36 s after the fall, and found it again at the second stop. `autod`'s commands went stale only at the start and at the fall. Nothing the board does was slower for the model. The duck covered less ground a minute than on 12/12 and reached fewer goals; one run of six minutes, with a fall in it and from a different start, does not say why, and none of the timings points at the model. It talked for 32 % of the run again, and the head's roll was held at its limit 22 times a minute (11 to 13 on 12/12).

The fall was at the top of the stairs, and the duck was caught by hand as it went over. It had stopped at that edge and marked it 42 s before; the second time it came at it round the end of a wall, 0.34 m along, and the stop came with the edge no more than 8 cm past its beak at 0.37 m/s. The stairwell was in the depth sensor's view for 0.42 s before the stop, and the rule that reads a drop threw most of those frames away because the head was pitching, as it does in every walk. Nothing of it is the voice's: nothing was being said in the 3.6 s before, the control loop missed no tick, and the same rule threw away the same share of frames on 08/12 and 12/12. What happened, and the three changes made to `autod` for it (not yet on the robot), are in microduck `docs/design/autonomous.md` section 7 under "Walked over the edge".

Of 32 remarks asked, 29 were written (first piece 0.36 s median, 0.60 at nine in ten, 1.5 worst; one rewritten). `sees` now carries how far and which side while the duck has no map fix ("sees: couch, far, left"), and the standing notes were rationed: no reply spoke of the hour. One reply came out broken ("Hello, obstacle.ulan you."), and one spoke of night at eleven in the morning, with no hour in its prompt.

## 7. After the owner's review: the third set (18/12/2026)

**The review.** `scripts/llm/review_page.py` makes a page (from `review_page.html` beside it) with a sample of the written lines spread over every section, the replies the model gave in the two runs, every opener, and the questions about the voice that only the owner can answer; each line can be marked "cut" or "more like this". Of 156 lines the owner cut 13 and wanted more like 2; of 56 replies they cut 12; one opener ("Question."). Their answers: not Australian at all; cheek towards people as it is; its own name less often; "he"; fewer opening words, with the slower start that costs. The house questions and the ones about how the runs sounded were left unanswered. What the cuts have in common is in microduck `think/lines/README.md`; that reading is the writer's, since no mark came with a note.

**What changed for it.**

- The 13 lines are gone. "G'day!", "Righto.", "You beauty." and "Question." are out of the openers (106 left, all of them among the 110 the robot already has as sound); mate, fella, reckon, no worries, knackered and puffed are reworded; the detector's "tv" is said "TV" where it was "telly" (not yet heard in the robot's voice).
- Two replies in five are given an opener where four in five were (`think-data --opener-share`, now 0.4). A reply without one waits for its first sentence, 1.4 to 3.2 s as measured in section 6.
- The openers that announce a remark ("Fun fact.", "Big news.", "Just saying.", ten of them) are a group of their own, `announce`, named only by the sections of musing whose every line is a remark about itself. Most of the replies the owner cut were one of these in front of a line it did not go with.
- About one new line in a hundred has "Dukki" in the third person, which makes 1.7 % of replies where it was 5 %.

**More lines.** 4,424 were written in ten parts to one brief (the README, the cuts and the keeps, the rules of a line, what each section may and may not say), then screened by script for characters the voice cannot say, length, slang, a start that reads as an opener, and repeats or near-repeats of a line already there or of one another: 4,401 kept. With what was there that is **5,262 lines and 458 asides** in 146 sections, and `think-data` no longer finds a situation with fewer than 25 lines to choose among.

**Tuning.** Two sets from the same lines, each once through: v3a of 20,000 replies (a line about four times) and v3b of 40,000 (about seven). `sample.py` on the checkpoints, per cent of 600 replies:

| set, step | starts with an opener | a training reply word for word | put together from known sentences | has a sentence of its own |
|---|---|---|---|---|
| v2, 600 (on the robot until now) | 88 | 16 | 73 | 12 |
| v3a, 600 | 26 | 15 | 20 | 65 |
| v3a, 900 | 36 | 24 | 41 | 36 |
| v3a, 1250 | 40 | 28 | 45 | 27 |
| v3b, 1250 | 28 | 36 | 46 | 19 |
| v3b, 1900 | 31 | 37 | 56 | 7 |
| v3b, 2500 | 37 | 39 | 57 | 4 |

**Four times the lines did not make its own sentences good.** That was the hope of section 5 and of the open item "More lines", and it is not what happened. The loss on held-out lines is still lowest early (2.35 at 300 steps of v3b, 2.41 at 500 of v3a) and rises from there to 3.1: the model learns 5,300 lines by heart as it learnt 1,200, only later. And reading the checkpoints that write for themselves, a third to a half of their own sentences are wrong in the way the owner cut ("Dog, you're favourite dog.", "You've got new legs. You'd better put them back.", "No crumb of bread can come with me."): about one reply in three at v3a 600, one in ten at v3a 1250, one or two in a hundred at v3b 1900 and 2500. A model of this size can choose a line for the situation, put an aside on it and vary it a little; it cannot be trusted to make a joke. So the variety has to be written, and with four times the lines it is: the model of the first set had 1,200 lines to say back, this one has 5,300.

**v3b at 2,500 steps**, the one that says least of its own, was converted as before (`grq`, context 1024): loss on 60 held-out replies 3.04 tuned and 2.97 converted, the same first choice 85 % of the time, 618 MB (`data/llm-20261218/dukki-v3b/` on the Mac, with the openers it was tuned with). It names the thing it was told about in 97 % of replies about a thing, and remarks on a reading in 40 to 57 % of replies when the prompt has it and 2 to 6 % when it has not, as the second set did. It was the writer's choice and is not the owner's (section 8); it has not been on the robot.

## 8. Its own sentences, and no openers: the fourth set (18/12/2026)

**What the owner asked for**, shown the table above: more invented lines, "even if the output isn't optimal", since a robot that only says written lines back could have been a lookup table; and a quicker first word by some other means than an opener, which "feels a bit too much like a work around". That turns section 7's choice round. The checkpoints that write for themselves are the early ones, and what was counted against them there (a third to a half of their own sentences off) is the price the owner has said they will pay.

**The set.** v4: the same 5,262 lines, 20,000 replies, no openers at all (`think-data --opener-share 0`). Tuned once through, 1,250 steps, a checkpoint kept at 300, 450, 600, 900 and 1,250. Loss on held-out lines is lowest at 300 steps (2.40).

**What the checkpoints write**, per cent of 600 replies, at the temperature the robot has used (0.8) and a cooler one (0.6):

| step | temperature | a training reply word for word | put together from known sentences | has a sentence of its own | names the thing it was told about |
|---|---|---|---|---|---|
| 300 | 0.8 | 5 | 6 | 90 | 84 |
| 300 | 0.6 | 6 | 9 | 85 | 88 |
| 450 | 0.8 | 12 | 13 | 75 | 88 |
| 450 | 0.6 | 19 | 18 | 63 | 92 |
| 600 | 0.8 | 22 | 18 | 60 | 91 |
| 600 | 0.6 | 28 | 23 | 49 | 95 |
| 900 | 0.8 | 42 | 30 | 29 | 93 |
| 900 | 0.6 | 53 | 26 | 21 | 93 |

"A sentence of its own" is any sentence that is not in the written lines word for word, so it counts a written line with a word changed as well as a new thought. Read through, the cooler temperature is what makes the difference to sense: at 450 steps about two in five of the model's own sentences are off at 0.8 ("Something never seen by me is what's seen.") and about one in four or five at 0.6; at 600 steps and 0.6, fewer than one in five. What it gets right at 450 is the kind of thing that was wanted: "I'd ask the way out, but everything here just stands there.", "They've left. I'll say hello again when they're friends." (half right), "I'm so pleased I forgot where I was going. I never knew either."

**The model put forward is v4 at 450 steps, run at temperature 0.6** (`thinkd --temperature 0.6`): about three replies in five have a sentence of its own, one in five is a written line as written. The 600-step checkpoint is converted beside it as the steadier one (half its replies have a sentence of its own). Temperature is `thinkd`'s to set, so either can be made bolder or steadier on the robot without tuning again. Both convert as the others did: on 60 held-out replies the loss is 2.49 tuned and 2.52 converted at 450 steps, 2.51 and 2.54 at 600, the same first choice 84 % of the time, 618 MB each (`data/llm-20261218/dukki-v4/` on the Mac). On the robot from 18/12/2026 (the 450-step one as `dukki.rkllm`, `thinkd --temperature 0.6`; the 600-step one and the second set's beside it), and heard so far only in remarks asked for by hand, some sixty of them; the owner's word on those: "What I've heard sounds fine".

## 9. The wait for the first word is the voice

With no opener the first sound of a reply came 1.4 to 3.2 s after the remark was asked for (section 6). Where that goes, from the two runs' logs (146 pieces made):

- **The model is not the wait.** Its first token comes after 0.18 s at the middle and it writes 22 tokens a second, a whole reply in 1.0 s. The first sentence, which is all the voice needs to start, is four words at the middle (a quarter are one or two): written within about half a second of asking.
- **`thinkd` already hands the voice each sentence as the model finishes it**, while the rest is being written. Nothing waits for the whole reply.
- **The voice takes 0.55 s plus 0.4 s for each second of speech**: 0.84 s for a piece of one or two words, 1.0 s for three or four, 1.35 s for seven to nine. The 0.55 s is paid however short the piece.

**Most of the 0.55 s is silence.** The network (`scripts/speech/voice_split.py` shows this on any machine) puts 0.65 to 0.83 s of near silence in front of every sentence, the frames it gives the pad token, and some behind; "Cup spotted." is 0.75 s of words in 1.98 s of sound. Making silence costs what making words costs, and `sayd` then cuts it off. Leaving the pad out of what the network is given is not the answer: it changes the speech and saves nothing on a long sentence.

**The graph cuts in two at the decoder.** The front half (text to frames of 25 ms, with their pitch and loudness and the number of frames each token got) is a tenth of the time on the Mac and a fifth to a quarter on the robot (0.13 s for two words, 0.29 s for eleven); the decoder, frames to sound, is the rest, and its time goes with the number of frames it is given (9.5 ms a frame on the robot's four big cores, so 0.38 s for a second of sound). So:

1. **Words only** (built: `sayd --words-only`, microduck `say/src/kitten.rs`). The decoder is given the frames from six before the pad's run out to where the end mark's begin. Over 107 first sentences of the duck's the first word starts 2 to 5 frames before the pad's frames end, so nothing of a word is lost. On the Mac, `sayd make` with the same model files, whole against words only: 62 and 46 ms for "A cup.", 71 and 55 for "Cup spotted.", 111 and 75 for a sentence of seven words, 135 and 93 for one of eleven: a quarter to a third less. There is a second gain that was not looked for: what the network makes in the last quarter second of the pad is a faint breath, at a fiftieth of the words' level, and `sayd`'s trim (anything over 2 % of the peak) kept it in three of five sentences tried, so the first word was 0.22 to 0.30 s into the sound played. Words only starts on the word. **On the robot** (18/12/2026, `sayd make` from a scratch folder with the running `sayd`'s settings, five times each, nothing else talking), whole against words only: 0.72 and 0.57 s for "A cup.", 0.84 and 0.67 for "Cup spotted.", 0.92 and 0.72 for "Is the fridge alive?", 1.16 and 1.00 for seven words, 1.46 and 1.29 for eleven. That is 0.15 to 0.2 s off every piece, less than the Mac's proportions promised because the front half is a bigger share here, and the breath gone besides. `sayd` logs each half's time at debug level ("made in halves"). The phoneme program is not in it: `espeak-ng` starts and answers in 26 ms.
2. **In parts** (built after the owner had heard the sound of it: `sayd --first-part-s 0.6`). The decoder is given the first 0.6 s of the words by itself and that is handed to the speaker, which plays it while the rest is made a part at a time. Two parts share two frames each side of their join and are faded across it (0.1 s). How long the next part is, is worked out each time: as many frames as the decoder, at the pace it has just shown, makes in 0.8 of the time the sound already handed over has left to play. Idle the parts come out at 26, 36 and 54 frames; with the model writing beside it, shorter; a fixed half as long again each time, which was the first plan, would have run the sound dry at the second part whenever the model was busy. The first part of any sentence is a small piece of work whatever its length: the front half, and 26 frames. The speaker plays such a sentence through one `aplay` reading raw samples as they come, moves the beak by the loudness of what there is so far, and stops the beak's clock if the sound ever catches up with the maker (it says so in the log; in some forty remarks it has not). The level is set by the first part at 0.85 of the peak, since half of sentences get no louder than their first part and nine in ten no more than 1.2 times as loud, and anything over is bent, not clipped. The whole sentence is kept in the cache at the end as any other, so a sentence said twice is played from there. **On the robot** from a scratch folder, the first part of a sentence is made in 0.42 s for two words, 0.47 for four, 0.60 for eleven and 0.76 for fifteen (the front half grows with the sentence: 0.12 to 0.48 s), where the whole of the two-word one took 0.57 s words only and of the eleven-word one 1.29 s.

**What it costs: the sound is not quite the same.** The decoder evens out its levels over whatever stretch it is given (46 instance normalisations), so words made without the silence, or a part at a time, differ a little from the same words made whole. Frame by frame the spectra are 0.94 to 0.96 alike for words only and 0.93 to 0.94 in parts, where two runs of the whole graph are 0.99 alike (its last stage draws a random phase). Whether that can be heard, and whether a join can, is for the ear: `~/not_work/microduck/data/llm-20261218/voice-split/` has six sentences each as `sayd` made them before, words only (both made by `sayd` itself), and in parts with a first part of 0.6 s and of 1 s (from `voice_split.py`), and the same are on the robot to play through its own speaker (`/root/voice-try/hear.sh`). The owner, having listened on the robot (18/12/2026): "What I've heard sounds fine".

**On the robot, with the duck asked for remarks by hand** (18/12/2026, the fourth set's model, no openers). With `sayd` as it was, two remarks whose first sentence had to be made started 1.71 and 1.73 s after they were asked for. With `--words-only`, three started at 1.28, 1.46 and 1.48 s. (One whose first sentence was eleven words took 2.3 s; one that `thinkd` wrote twice, the first try being too like something just said, 3.0 s; a first sentence said before, "A chair.", is in the cache and starts at 0.3 s.) A piece takes longer to make here than in the scratch folder, 0.8 s for "A bottle." against 0.6, since the model is still writing the rest of the reply on two of the same cores.

| | first word after the remark is asked for |
|---|---|
| an opener in front (as the robot was until 18/12) | 0.2 to 0.5 s, then a pause, the line at about 2 s |
| no opener, `sayd` as it was | 1.7 s (two remarks; 1.4 to 3.2 s in the runs), and often a quarter second of breath before the word |
| no opener, words only | 1.3 to 1.5 s, on the word (three remarks) |
| no opener, in parts (on the robot now) | 1.25 s at the middle, 1.0 to 1.5 s, one of 1.8 (28 remarks whose first sentence had to be made) |

In parts gains less with the duck talking than from the scratch folder (0.2 s at the middle where the first part alone is 0.15 to 0.7 s sooner) because the model is writing the rest of its reply on two of the voice's four cores for the first second. Giving the voice two big cores of its own (`--make-cpus 6-7 --threads 2`) was tried and is slower: 1.47 s at the middle of eight, 1.2 to 2.1 s. What is left of the wait, for a first sentence of four words: the model's first sentence 0.3 to 0.6 s, the front half 0.15 to 0.3 s, the first part 0.3 s, and `aplay` starting.

**To put it on a robot.** The two halves are not something a robot's set-up fetches: `scripts/speech/push-voice-halves.sh` takes the graph from the robot, cuts it on the Mac (`voice_split.py --cut-only`, in a Python environment it makes once) and puts `front.onnx` and `decoder.onnx` beside it. `push-daemons.sh sayd thinkd` then starts `sayd` with `--words-only --first-part-s 0.6` and `thinkd` with `--temperature 0.6`, its defaults from 18/12/2026. A `sayd` asked for either and finding no halves makes every sentence whole, as it always did, and says so in its log.

**Other ways, not tried.** Cutting the first piece at a clause or after a few words (`think::pieces` can) saves the model's time for the rest of the sentence, a quarter second at most, and makes the voice say half a sentence with the fall of a whole one. Thinking ahead: a remark nobody is waiting for (musing, idling, setting off) can be written and made before it is due and said with no wait at all; a remark on something just seen cannot. The NPU: the decoder in parts has a fixed shape, which is what the NPU's converter wants, but its operations may not all be there and the NPU is where the language model is running at that moment. A different voice network is the owner's decision and has not been measured.

## 10. Open items

- **A longer run, and the owner's ear.** The two runs with the duck on its own were nine and a half minutes and six and a half. Still to see: whether left and right and near and far in `sees` are right when checked against the room, and how it wears over an evening. The runs' logs are in `data/llm-20261216/think-auto1` and `think-auto2`.
- **The fall at the top of the stairs** in the second run is `autod`'s and not the voice's. Its changes (a pitching head allowed for in the drop rule, marked edges that warn and stop by themselves, no side glance in a turn) are built and tested but not on the robot, and untried at the stair.
- **No openers, and the first word.** The fourth set has none (section 8), so every reply waits for the voice: 1.25 s at the middle with the voice in parts, where it was 1.7 s (section 9). Not yet heard or timed with the duck walking on its own, when the camera, the mapper and the policy want the processors too; "the sound caught up with the maker" in `sayd`'s log is the thing to look for. What would take more off: the front half (0.15 to 0.5 s, growing with the sentence, and nothing has been tried on it), and remarks nobody is waiting for written and made ahead of time.
- **How much of its own the duck should say.** The fourth set at 450 steps and temperature 0.6 is the writer's guess at "more invented, misses accepted", and the owner found what they heard of it fine. The measure is a run with the duck on its own; `thinkd --temperature` moves it either way without a new model.
- **The sounds kept.** Every piece ever said is kept in `/var/cache/sayd`, which is what makes a line said twice quick the second time. Nothing clears it: a hundred kilobytes a piece, so months before it matters on this card.
- **More lines.** Done to 5,262. Tuned to the end the model says them back (section 7); stopped early it writes its own in their manner, some of them off (section 8). What more lines buy an early checkpoint has not been measured: the second set was never sampled without openers.
- **The owner's read of the voice.** Had on 18/12/2026 for the lines, the name, the accent and the openers (section 7). Still not asked or not answered: how the two runs sounded (the pause after an opener, how much it talks), and what is true of the house (pets, a vacuum cleaner, stairs up, where the TV is), on which a few lines lean.
- **What the daemon does not do yet.** It does not know a new place from an old one (`place: new` is never sent: `autod` has the map and does not say), and it does not judge what the model wrote beyond a line said lately: a reply that is rubbish is spoken.
- **The moods on the eye** (section 6) want the owner's look: whether the eleven can be told apart on one LED at its brightness cap, and whether 30 s is the right time to hold one.
- **Without a model at all.** `lines::Book::compose` is the thing that made the training set, and it could run on the robot as it is: no wait, every line a written one, and every part cacheable as sound. It is the fallback when the model is late, and the measure the model has to beat.
