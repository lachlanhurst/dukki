# Microduck Unitree: seeing things (the `things` detector)

How Dukki names what its camera sees: a small object-detection network on the board's NPU, run by `mediad` beside the video, which reports people, cats, dogs, chairs, pot plants and the like as labelled boxes. This is Dukki's addition. Pollen's robot has two detectors of one class each, for other ducks and for people; this adds a third that has many classes, through the same code. Follows on from `camera-setup.md` (the camera and `mediad`) and `compute-setup.md` (the daemons).

Date: 09/12/2026, on the robot 11/12/2026. Written against vendor kernel 6.1.115-vendor-rk35xx, NPU driver 0.9.8 and runtime `librknnrt` 2.3.2.

What is done and checked:
- The model is built and quantised for the RK3576, and on Rockchip's simulator it keeps 96 % of what the float model finds (section 3).
- The code that reads it is in microduck (`duck-detect`, `mediad`, `robotd-params`), with tests, and builds for the board.
- It is installed and running on the robot (section 6): a look takes about 8 ms on the NPU, the boxes show in the console with their names, and the picture is upright.
- With the robot walking on its own, mapping and speaking, and the dashboard showing the video, no control-loop tick was missed and the board was a tenth busy on average (section 6).

**Not yet done:** judging it on Dukki's own view of a house (section 7).

## 1. The short version

```
# On blackbox (Linux): build the model. About ten minutes the first time, most of it downloads.
rsync -a scripts/detector/ lachlan@blackbox.local:not_work/dukki/detector/
ssh lachlan@blackbox.local 'cd ~/not_work/dukki/detector && ./build-things.sh'
rsync -a lachlan@blackbox.local:not_work/dukki/detector/out/ ~/dukki-things/

# On the board, as root, once: the NPU runtime
scp scripts/compute/setup-npu.sh root@microduck.local:
ssh root@microduck.local bash setup-npu.sh

# On the Mac: every daemon that reads robotd.toml (it has a new section), then the model
scripts/compute/push-daemons.sh robotd robotctl tofd expressd padd mediad mapd autod
scripts/compute/push-detector.sh ~/dukki-things

# On the board: switch it on in /var/lib/robot/robotd.toml, then systemctl restart mediad
[things_detector]
enabled = true
classes = "person, cat, dog, potted plant, chair, couch"
```

To see it, run the dashboard on the Mac: `python3 scripts/policy/map_view.py --open`. It shows the map and the autonomy as before, and beside them the camera with a box round each thing the detector finds, labelled with its name and score, and a list of what was seen in the last two minutes. C hides the camera, which also stops the robot encoding video for it.

The dashboard takes the video from `mediad` the way `mediad`'s own console does (WebRTC), through an ssh forward of the signalling port. It only watches. `mediad`'s console also has the buttons that power and drive the robot, and the board serves it on its loopback address only, so it needs a tunnel:

```
ssh -N -L 8080:127.0.0.1:8080 -L 8443:127.0.0.1:8443 root@microduck.local
# then open http://localhost:8080 and press connect
```

To read the same looks as text on the robot, one line each: `python3 things_watch.py` (`scripts/detector/things_watch.py`, copied to the board by hand).

The dashboard's camera panel was built with the robot off, against `scripts/policy/camera_feed.py`, a stand-in that speaks `mediad`'s signalling and sends a made-up picture and boxes. Run against the robot on 11/12/2026 it connected first time and needed no change: video, boxes, the list of things seen, and hiding the panel (which disconnects).

The daemons must go on before the new section goes into `robotd.toml`. They share one reader of that file, which refuses a section it does not know, and a daemon built before the section existed then runs on built-in defaults.

## 2. The model

Ultralytics' YOLO11n trained on COCO, as published, not retrained: 2.6 million parameters, 80 classes, 320 x 320 input. Its weights are under AGPL-3.0, which is why the model files are not in this repository; `build-things.sh` fetches the weights and makes the files.

Two files are made:

| File | What | Size |
|---|---|---|
| `things_detect.rknn` | 8-bit, for the RK3576's NPU | 7.6 MB |
| `things_detect.onnx` | float, run on the CPU if the NPU runtime will not load | 10.6 MB |

The network's output is one block of numbers, 84 rows of 2100: for each of 2100 candidate boxes, its centre, width and height, then a score for each of the 80 classes. The robot takes each candidate's best class, drops those under the threshold (0.4 unless set), and where boxes overlap by half keeps the best-scoring one whatever its class. So a dog the network half takes for a cat is reported once.

Which classes are reported is a setting, `[things_detector] classes`, a list of COCO's names separated by commas. A class that is off is not read at all, so a thing the network would sooner call a bench can still come back as the chair it also resembles. Left empty, all 80 are reported, zebras and stop signs included.

## 3. Quantising it

The NPU runs 8-bit networks. Converting is where a detector that worked on a laptop stops working, so `things_rknn.py` does three things:

1. **Rescales the boxes.** The whole output is one block and 8 bits give a block one scale. With boxes in pixels (up to about 450) every score rounds to 0 or 1. One constant in the network is divided by 320 so boxes come out as fractions of the picture and share a range with the scores. This is Pollen's fix for their detectors, and the robot's reader tells the two forms apart by the data.
2. **Calibrates on real pictures**, letterboxed as the robot letterboxes its frames. For now these are 128 of COCO's own pictures.
3. **Compares it with the float network** on Rockchip's simulator, over 300 of COCO's validation pictures: a detection is kept if the 8-bit network has a box of the same class over at least half of it.

Result on 09/12/2026, threshold 0.4:

| | |
|---|---|
| Float network found | 770 |
| 8-bit network kept | 737 (96 %) |
| 8-bit network found and the float one did not | 34 |
| person | 307 of 317 |
| chair | 20 of 22 |
| couch | 12 of 13 |
| dog | 10 of 10 |
| bird | 4 of 7 |

The full table by class is `check.json` beside the model. The build fails if fewer than 85 % are kept.

The robot's own reader was checked against this too. Run on the Mac over the same 300 pictures (`onnx_check` in microduck's `duck-detect/examples`), the float network through the Rust letterbox and decode finds 749 where the Python finds 770, class by class within a few (person 311 and 317, chair 22 and 22). The two shrink the picture differently, which accounts for the gap.

This says the conversion did no harm. It does not say how well the network sees from 15 cm off the floor, which COCO's pictures mostly are not taken from. Calibrating on frames from Dukki's own camera (put them in `data/calibration/dukki/` on blackbox and rebuild) and judging it on them is still to do.

## 4. On the robot

`mediad` already holds the camera and already has a place for detectors. The things detector is a third row in microduck's table of them (`robotd_params::DETECTORS`), and from that row it gets what the others have:

- **The overlay.** With `[things_detector] enabled = true` it looks at the camera all the time, at `hz` looks a second (2 unless set), and sends its boxes to every open console.
- **A subscription.** Another daemon can ask `mediad` for looks (`media.detect`) and gets each box with the direction of its centre and of its foot from the camera, whether or not the overlay is on. Nothing on Dukki asks yet but `things_watch.py`; this is what the next stage will use. A subscription runs its own looks, so with the overlay on as well the network runs twice as often.

Each look takes the frame as the camera delivered it, shrinks it to 320 x 320 with grey bars above and below, and runs the network. Dukki's camera is mounted upright (`CAMERA_ROTATE=0` in `push-daemons.sh`), so the picture is 1280 x 720 landscape and nothing is turned.

A model whose number of class rows does not match the detector's names is refused with an error, not read with the wrong names.

Settings, all in `[things_detector]` in `/var/lib/robot/robotd.toml`, read when `mediad` starts:

| Key | Default | |
|---|---|---|
| `enabled` | false | The always-on overlay |
| `hz` | 2 | Looks a second |
| `threshold` | 0.4 | Score a box needs |
| `classes` | empty: all 80 | Names to report, comma-separated |
| `model` | the installed set | A model file of your own |

The model lives in `/opt/robot/detector/things/current/`, a link into `releases/`, as upstream's updater keeps the duck's and the person's. `push-detector.sh` adds a release named for the file's checksum and moves the link. `robotctl detector update things` does nothing useful: the model is on no Hub repo, and it says so.

## 5. Checking a model on the board

`duck-bench`, from microduck's `duck-detect`, runs a model over a folder of JPEGs on the board and reports what it found, how long a look takes and the processor's temperature. It is not installed with the daemons:

```
cd ../microduck && cargo zigbuild --release --target aarch64-unknown-linux-gnu.2.31 -p duck-detect --bins
scp target/aarch64-unknown-linux-gnu/release/duck-bench root@microduck.local:/root/
ssh root@microduck.local /root/duck-bench --model /opt/robot/detector/things/current/things_detect.rknn \
    --names /opt/robot/detector/things/current/things_detect.names --frames /root/frames --threshold 0.4 --verbose
```

## 6. On the robot, 11/12/2026

Installed as in section 1, with the robot seated and its joints limp. `mediad` logs `detector on the npu` at start and a line every ten seconds with the looks it took.

**The model on the board.** `duck-bench` flat out over the 300 pictures of section 3, threshold 0.4:

| | |
|---|---|
| A run on the NPU | 8.2 ms median, 11.4 ms longest |
| Processor time a run | 2.7 ms |
| Detections | 753 in 300 pictures (person 317, chair 22, couch 12, dog 9, cat 3) |

753 sits with the 749 the same reader finds with the float network on the Mac and the 771 Rockchip's simulator finds, so the board runs the model as built.

**On the camera.** A whole look in `mediad`, shrinking the frame included, takes 11 to 30 ms. A saved frame and the console both show the picture upright with the boxes where the things are (`CAMERA_ROTATE=0` is right). From the floor in front of a couch it named the person on the couch, a laptop on a lap and the dog, look after look. Two faults seen in the first minutes:

- A dog's head filling the bottom of the picture was called a person in some looks and a dog in others.
- With only legs in view the person was missed, and the couch under a blanket was never named.

**What it costs, seated.** Ten minutes with the detector at 2 looks a second, five with it off, the camera running in both:

| | Detector on | Detector off |
|---|---|---|
| `mediad`'s share of one core | 7.6 % | 3.6 % |
| Control-loop ticks missed | 0 of 72,612 since `robotd` started | 0 |
| Processor temperature | 53 to 54.5 °C, fan running | 54.5 to 59 °C, then falling once the fan started |

The temperature column says little about the detector. The fan starts at 60 °C and stops at 50 °C, and the board warmed from 35 °C at boot to the fan's start in about thirteen minutes with the detector on for most of them and off for the last three. What the table shows is that with the fan running the board holds about 54 °C with the detector on.

Free memory with every daemon and the detector running: about 1.6 GB of 2 GB. All the daemons together, seated, use 16 to 20 % of one of the board's eight cores.

**The NPU driver raises its caller's priority.** A thread that runs a model on the NPU comes back from the kernel at nice -19 and stays there, with no privilege asked or given. In `mediad` that was the thread that looks through the camera and the main thread, both then above `robotd`'s control loop (nice 0). `duck-detect` now puts the thread's nice value back after every call into the runtime, and logs once that it did.

**Dropped reads of the servo bus.** `robotd` counted more of these than on 09/12 (about 2 a minute against under 1), so the detector was switched off and on to see whether it was the cause: 8 in five minutes off, 6 in five minutes on, and the same rate before and after the priority fix. It is not the detector. Each is a receive overrun on the bridge's serial port (`oe:` in `/proc/tty/driver/serial`), `robotd` carries on from the last good sample, and no tick was missed. Why the rate is up is open; the battery ran from 47 % to 3 % over the session, and a logger was asking `robotd` for its health every ten seconds.

**With everything running, 11/12/2026 evening.** Ten and a half minutes of autonomous mode on the floor (`things1-auto-20261211-204003`): the walk policy, mapping from a wiped map, speech, the detector, a program on the robot taking the detector's findings at 2 looks a second (`things_watch.py`), and the dashboard on the Mac showing the video with the detector's boxes. That is two sets of looks, 4 a second in all. `load_log.py` sampled the board every two seconds.

| | |
|---|---|
| Control-loop ticks missed | 0 of 31,657 |
| All the daemons together | 44 % of one core on average, 52 % at the 95th percentile (the board has eight cores) |
| `mediad` (camera, video for the dashboard, detector) | 21.5 % of one core, 37 % highest sample |
| `robotd` | 9.2 %, 15 % highest |
| `mapd` | 7.6 %, 15 % at the 95th percentile; a whole core for two or three seconds twice in the first minute |
| `autod` | 3.1 % |
| Whole board busy | 9 % on average, 20 % in the busiest sample |
| Processor temperature | 48 to 59 °C, no throttling; the fan started near 59 °C and it fell back to 51 °C |
| Free memory, lowest | 1,566 MB of 2 GB |
| NPU | 1 to 3 % busy |
| The detector's looks | 1,310 in 655 s, none late (longest gap 0.54 s), 10.8 ms median, 35 ms longest; `mediad` starved of frames in none |
| Dropped reads of the servo bus | 4, about one in three minutes |

The board has room to spare: the busiest two-second sample used a fifth of it. The two moments `mapd` took a whole core were while it was lost in the old map just after standing up and when the map was wiped; neither cost a tick. Most of `mediad`'s share is the video for the dashboard, not the detector: seated with the dashboard watching it is 22 %, and without a viewer 7.6 % with the detector and 3.6 % without.

The robot fell once (20:43:59, a second and a half into a route after a turn) and was up again in four seconds. Nothing in the log points at the board: no tick missed, no bus read dropped within half a minute of it, and the daemons' load in those seconds was the run's ordinary load. One run does not say whether the fall rate has changed.

Two things this run did not exercise. All 17 things the robot said were lines `sayd` had already made and kept, so no speech was synthesised during the walk (`sayd` used no processor time to speak of). And the bus drops were a fifth of the afternoon's seated rate, on a fuller battery, with a logger still asking `robotd` for its health every two seconds; that makes the logger an unlikely cause of the afternoon's rate and the flat battery a likelier one, on one comparison.

What the detector reported while the robot walked: something in 210 of the 1,310 looks. Person 142 looks, chair 33, cat 13, sports ball 10, bed 9, suitcase 7, dog 4, potted plant 4, and a handful of others. At a score of 0.6 or more: person 56, chair 6, cat 6, sports ball 3. Nobody checked these against the picture, so how many are right is not known; the sports balls, suitcases and the bird (one look, 0.79) are the ones to doubt first.

## 7. Still to do

- Judge it on Dukki's own view of the house, and calibrate on Dukki's frames (section 3). The faults above are the float network's as much as the conversion's: COCO's pictures are mostly not taken from 15 cm off the floor. The walking run's findings need the same check, against saved frames.
- Speech made on the spot during a walk: the run above only played lines already kept.
- The duck says what it sees from 11/12/2026 (`autod --see`, `speech-setup.md` section 4). How often it names a thing that is not there is part of the judging above.
- Remember what was seen and where, and show it on the dashboard's map.
