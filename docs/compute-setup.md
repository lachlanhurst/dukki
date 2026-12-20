# Microduck Unitree: compute setup

How to take a Radxa CM4 (RK3576) out of the box, put it on the Waveshare CM4-NANO-A carrier, write Armbian to its eMMC from a Mac, and end up with a board on the WiFi that you can reach as `microduck.local` over SSH with a key. This is done once per module. The hardware reasoning behind these choices is in `hardware.md` sections 4.1 to 4.5. The robot software on top of the base OS is set up by the board scripts in section 4 and the hand install of the Microduck daemons in section 5.8; upstream's `microduck/scripts/setup-board.sh` is the reference for anything they do not cover. In the robot the module sits on the head_ext carrier (`head-pcb.md`); the NANO-A stays the board it is flashed on.

Date: 19/09/2026. Written against Armbian 26.8.2 (Debian 13 "trixie", vendor kernel 6.1.115) for the `radxa-cm4-io` board, and macOS 26 on Apple silicon.

## 1. Sources

- Radxa CM4 downloads (loader, Radxa's own images, RKDevTool): https://docs.radxa.com/en/som/cm/cm4/download
- Radxa maskrom guide for the CM4: https://docs.radxa.com/en/som/cm/cm4/low-dev/rkdevtool_maskrom
- Radxa rkdeveloptool guide (generic): https://docs.radxa.com/en/rock3/rock3a/low-level-dev/rkdeveloptool
- rkdeveloptool source: https://github.com/rockchip-linux/rkdeveloptool
- RK3576 loaders: https://github.com/radxa/rkbin, branch `develop-v2026.01`, `bin/rk35/`
- Armbian for the Radxa CM4 IO board: https://www.armbian.com/radxa-cm4-io/
- Armbian first-boot presets: https://docs.armbian.com/user-guide/autoconfig/
- Armbian's wizard itself, `/usr/lib/armbian/armbian-firstlogin` inside the image. Several statements below come from reading it, not from the docs.
- Waveshare CM4-NANO-A wiki and schematic (`docs/datasheets/CM4-NANO-A_SchDoc.pdf`), for the BOOT switch and USB-C wiring.

## 2. The facts that shape this procedure

- The NANO-A's BOOT switch grounds the Pi nRPIBOOT position. On the Radxa CM4 that forces the RK3576 into USB maskrom mode and routes its download port to the carrier's USB-C. Maskrom is a Rockchip USB protocol. It does not present as a disk, so nothing mounts and Armbian Imager, Balena Etcher and Finder cannot see it. Only `rkdeveloptool` (Mac and Linux) or RKDevTool (Windows) can write the eMMC this way. The Raspberry Pi `rpiboot` procedure on Waveshare's wiki does not apply.
- Homebrew has no `rkdeveloptool` formula and the upstream autotools build fails with the autotools found on most Macs. The setup script compiles the sources directly with clang.
- On this module `rkdeveloptool ld` reports `Maskrom` even after the loader is running, and a second `db` upload reports "failed". The reliable test that the loader is resident is `rkdeveloptool rfi`, which prints the eMMC size. The loader is lost on any reset.
- Armbian only applies the first-boot presets and creates the user account from its first-login wizard, which runs on the first interactive login as root. Booting alone does not run it. The two `PRESET_*_KEY` variables are URLs that the wizard downloads with curl. Given literal key text, curl fails and the wizard exits before setting any password. The scripts here therefore put the public key straight into the image instead.
- The wizard sources the preset file with bash and exits silently if any line fails a syntax check. The flash script quotes every value with `printf %q` so passwords with quotes or dollar signs are safe.
- The image has systemd-resolved but no mDNS responder. Installing `avahi-daemon` and setting the hostname makes the board reachable as `microduck.local`.
- A wizard run that fails part way can leave `/etc/netplan/30-wifis-dhcp.yaml` without the WiFi passphrase. WiFi then works until the next boot. `board-finish-setup.sh` rewrites that file.

## 3. What you need

Hardware:

- Radxa CM4 module (2 GB, 32 GB eMMC) on the Waveshare CM4-NANO-A carrier. The header need not be soldered for this procedure.
- USB-C cable to a Mac. The carrier draws its 5 V from the same cable while flashing.
- Optional: a USB to 3.3 V serial adapter on header pins 8 and 10 (UART0, 1500000 baud) for a console if the network does not come up.

Software on the Mac:

- Homebrew, Xcode command line tools (clang, git), python3, xz. The setup script installs `libusb` and `e2fsprogs` from Homebrew.
- An SSH key pair. The scripts default to `~/.ssh/id_ed25519.pub`.

## 4. Scripts

All in `scripts/compute/`. They keep their downloads and builds in `RK_FLASH_DIR`, default `~/.microduck/rk-flash`, outside the repository.

| Script | Runs on | Does |
|---|---|---|
| `setup-flash-tools.sh` | Mac | Installs Homebrew deps, builds `rkdeveloptool` at a pinned commit, downloads the pinned RK3576 loader and Armbian image, checks sha256, decompresses. Re-runnable. |
| `flash-cm4.sh` | Mac | Clones the image, injects the first-boot preset file and your public key (for root and `/etc/skel`), verifies the board over USB, writes the eMMC, resets the board. `DRY_RUN=1` prepares the image without touching the board. |
| `board-finish-setup.sh` | Board, as root | Completes setup by hand when the wizard fails: fixes the netplan WiFi file, sets both passwords, creates the user with Armbian's group list (including `dialout`), sets the time zone and hostname, installs avahi for `microduck.local`, removes the preset file. Optional `DISABLE_PASSWORD_AUTH=1`. |
| `setup-camera.sh` | Board, as root | Installs the IMX219 overlay (CSI1, camera I2C on I2C6). `--check` after a reboot. See `camera-setup.md`. |
| `setup-camera-3a.sh` | Board, as root | Rockchip's 3A engine with the generated IMX219 tuning file, run as `microduck-rkaiq.service`. After `setup-camera.sh` and its reboot. See `camera-setup.md` section 6. |
| `setup-head-i2c.sh` | Board, as root | Installs the I2C8 overlay (header pins 3 and 5, 400 kHz) for the head ToF and BMI088, and the udev rule that names the bus `/dev/i2c-pihat` for `tofd`. `--check` scans the bus after a reboot. |
| `setup-audio.sh` | Board, as root | Installs the SAI2 overlay and `/etc/asound.conf` for the head speaker and microphone. See `audio-setup.md`. |
| `setup-bridge-link.sh` | Board, as root | Installs the UART7 overlay (header pins 16 and 18) for the bridge link, keeps any login console off the port, and adds a boot service that moves its interrupt off CPU 0. The port appears as `/dev/ttyS7`. `--check` after a reboot. See `hardware.md` section 5.5. |
| `setup-express.sh` | Board, as root | Installs the SPI1 overlay (MOSI on header pin 19) for the eye LED and the PWM overlay (header pin 11) for the head fan, with udev rules that give `/dev/spidev-eye` and the fan's PWM sysfs files to the `robot` group. `--check` after a reboot. See `express-setup.md`. |
| `setup-speech.sh` | Board, as root | Installs espeak-ng and fetches the text-to-speech network (KittenTTS 0.8 nano, 58 MB, checked against its SHA-256) into `/opt/robot/speech/kitten` for `sayd`. `--check` shows what is there. See `speech-setup.md`. |
| `setup-npu.sh` | Board, as root | Fetches Rockchip's NPU runtime (`librknnrt.so` 2.3.2, checked against its SHA-256) into `/usr/lib` for `mediad`'s detectors. Changes nothing under `/boot`: the RK3576's NPU node and driver are in this image already. `--check` shows the driver, the runtime and the installed models. See `vision-setup.md`. |
| `push-detector.sh` | Mac | Installs a built things-detector model (from `scripts/detector/build-things.sh`, run on blackbox) into `/opt/robot/detector/things` and restarts `mediad`. See `vision-setup.md`. |
| `setup-llm.sh` | Board, as root | Fetches Rockchip's language-model runtime (`librkllmrt.so` 1.3.1) and three small models converted for the RK3576 (1.8 GB) into `/opt/robot/llm`, each checked against its SHA-256, for the bench programs of microduck's `think` crate. Touches no daemon. `--check` shows what is there. See `llm-setup.md`. |
| `push-daemons.sh` | Mac | Cross-builds Microduck daemons from `../microduck` with `cargo zigbuild`, and installs them on the board through `install-daemons.sh`. See section 5.8. |
| `setup-media.sh` | Board, as root | GStreamer, the RK3576 builds of MPP and RGA, and udev rules for the VPU, `dma_heap` and `/dev/camera-main`. Run before pushing `mediad`. See `camera-setup.md` section 8. |
| `install-daemons.sh` | Board, as root | Installs a staged set of binaries, units and sysusers files in upstream's `/opt/robot/daemon/current` layout. Run by `push-daemons.sh`. |

Pinned versions live at the top of `setup-flash-tools.sh`. Change them together and re-run this whole procedure before trusting the result.

## 5. Procedure

### 5.1 Prepare the Mac

```
scripts/compute/setup-flash-tools.sh
```

About 400 MB downloads and a few seconds of compiling. Ends with "Ready".

### 5.2 Put the module into maskrom mode

1. Seat the module on the carrier. Check the three board-to-board connectors are fully home.
2. BOOT switch on.
3. Connect USB-C to the Mac. The carrier powers up in maskrom mode.
4. Confirm:

```
cd ~/.microduck/rk-flash && ./rkdeveloptool ld
```

Run it from that directory: rkdeveloptool writes a `log/` folder into the current directory. Expect one line with `Vid=0x2207,Pid=0x350e` and `Maskrom`. If nothing is listed, check the switch was on before power was applied, try another cable or port, and look for vendor 8711 (decimal for 0x2207) in `system_profiler SPUSBDataType`.

### 5.3 Write the eMMC

```
WIFI_SSID='your network' WIFI_KEY='your passphrase' \
USER_NAME='duck' USER_PASSWORD='choose one' ROOT_PASSWORD='choose one' \
scripts/compute/flash-cm4.sh
```

Optional variables: `WIFI_COUNTRY` (AU), `SSH_PUBKEY`, `TIMEZONE` (Australia/Melbourne), `LOCALE` (en_AU.UTF-8), `RK_FLASH_DIR`.

The script prints the preset file with secrets redacted, uploads the loader if `rfi` fails, prints the eMMC size, writes about 2.3 GB, and resets the board. Expect several minutes for the write. It deletes the prepared image afterwards because it holds the passphrase and passwords in clear text.

If it reports the board not responding after the loader upload, power cycle with the BOOT switch still on and run it again.

### 5.4 First boot

1. BOOT switch off.
2. Power cycle. Leave it for a few minutes. Armbian resizes the root filesystem and joins the WiFi from the presets.
3. Find the board's IP on the router. Its hostname is `radxa-cm4-io`.
4. Log in as root first. This is what triggers the wizard:

```
ssh root@<ip>
```

Your key is already authorised for root, so no password is needed. If you have no key, the default root password is `1234`. The wizard runs on its own, reports the network configuration, sets the root password, creates the user, sets locale and time zone, deletes the preset file and restarts sshd. It kills other root shells while it does this. Let it finish.

5. Log in as the user:

```
ssh duck@<ip>
```

The key works here too, because `useradd` copied `/etc/skel/.ssh/authorized_keys` into the new home.

### 5.5 Name the board

The image has no mDNS responder, so at this point the board answers only by IP. Give it a name and install avahi, as root on the board:

```
hostnamectl set-hostname microduck
sed -i 's/radxa-cm4-io/microduck/g' /etc/hosts
apt update && apt install -y avahi-daemon
```

From then on the board is reachable from any Mac on the same network with:

```
ssh duck@microduck.local
```

macOS resolves `.local` names natively and the name follows the board if the router changes its IP. `board-finish-setup.sh` does the same thing (variable `BOARD_HOSTNAME`, default `microduck`). A DHCP reservation on the router is a sensible fallback for networks that block multicast DNS. Verified 19/09/2026 on the first module.

If `microduck.local` stops resolving and the board is otherwise fine, look at `journalctl -u avahi-daemon` for "Host name conflict, retrying with microduck-2". Seen 22/09/2026: the WiFi IPv6 address changed while avahi was probing its name at boot, avahi mistook its own re-announcement for another host, and answered only as `microduck-2.local` afterwards. An `scp` or `ssh` to the old name then sits in mDNS resolution for a long time rather than failing. Reach the board by IP, then either restart avahi or apply the durable fix, which `board-finish-setup.sh` now does as well:

```
sudo sed -i -E 's/^#?use-ipv6=.*/use-ipv6=no/; s/^#?publish-aaaa-on-ipv4=.*/publish-aaaa-on-ipv4=no/' /etc/avahi/avahi-daemon.conf
sudo systemctl restart avahi-daemon
```

Setting `use-ipv6=no` on its own is not enough. It was seen again on 22/09/2026 with only that setting. Avahi still published the IPv6 addresses as AAAA records over IPv4, so the same churn caused the same conflict. With `publish-aaaa-on-ipv4=no` as well, avahi announces only the IPv4 A record, and that does not change at boot. `grep -E 'use-ipv6|publish-aaaa' /etc/avahi/avahi-daemon.conf` should show both set to `no`. After a restart, the journal should show no `Registering new address record for fe80::` or `fd..` lines.

The script also installs `avahi-name-guard.timer`. Every minute it compares avahi's announced name with `hostname` and puts it back over D-Bus if a conflict has renamed it. Any reset it makes is logged with the tag `avahi-name-guard`, so `journalctl -t avahi-name-guard` shows whether conflicts are still happening.

The hostname itself is unaffected; only avahi's announced name changes.

Optional, on the Mac, in `~/.ssh/config`:

```
Host microduck
    HostName microduck.local
    User duck
```

which shortens the command to `ssh microduck` and applies to `scp` and `rsync` as well.

### 5.6 If the wizard fails

Symptoms: the user account does not exist, or root still accepts `1234`. Still as root on the board, see where it stops:

```
bash -n /root/.not_logged_in_yet; echo "syntax: $?"
bash -x /usr/lib/armbian/armbian-firstlogin 2>&1 | tail -30
```

Then finish by hand rather than fighting it:

```
scp scripts/compute/board-finish-setup.sh root@<ip>:
ssh root@<ip> bash board-finish-setup.sh
```

It reads the preset file for the values. If that file is already gone, pass them in the environment as documented at the top of the script.

### 5.7 Harden and verify

Once `ssh duck@microduck.local` works without a password:

```
ssh root@microduck.local DISABLE_PASSWORD_AUTH=1 bash board-finish-setup.sh
```

or by hand, add `PasswordAuthentication no` in `/etc/ssh/sshd_config.d/50-keys-only.conf` and `systemctl restart ssh`. Do not do this before key login is confirmed.

Reboot once and confirm the board comes back on WiFi as `microduck.local`. That proves the netplan file carries the passphrase. If it does not come back, use the UART0 console on header pins 8 and 10, or reflash.

Checks worth recording per module:

```
cat /proc/device-tree/model          # Radxa CM4 IO
hostname                             # microduck
uname -r                             # 6.1.115-vendor-rk35xx
lsblk                                # mmcblk0 about 29 GB
iw dev                               # wlan0 present
nmcli dev status 2>/dev/null || networkctl
id duck                              # includes dialout
```

### 5.8 Microduck daemons and the monitor

The firmware's own daemons are installed by hand for now, not through `updaterd`. The board is not a signed dev board yet. `push-daemons.sh` cross-builds from the `../microduck` checkout (branch `dukki`) on the Mac, stages each binary with its upstream unit and sysusers file, and runs `install-daemons.sh` on the board as root:

```
scripts/compute/push-daemons.sh                       # robotctl and tofd
scripts/compute/push-daemons.sh robotd                # robotd on the bridge; after setup-bridge-link.sh
scripts/compute/push-daemons.sh mediad                # camera; after setup-media.sh
scripts/compute/push-daemons.sh expressd              # eye LED and fan; after setup-express.sh
scripts/compute/push-daemons.sh sayd                  # speech; setup-speech.sh brings the model
scripts/compute/push-daemons.sh mapd                  # onboard map, with Dukki's mapper settings (MAPD_SET)
scripts/compute/push-daemons.sh robotd robotctl tofd expressd padd mediad mapd autod   # everything that reads robotd.toml
```

A new key in `robotd.toml` needs the last line. Every daemon on it parses the whole file with the same code and refuses a key it does not know; tofd, mediad and mapd then log "unusable params file" and run on their built-in defaults, which for mapd means no map. Push the binaries first, then install the file and restart robotd. tofd is built with its `quality` feature (`TOF_QUALITY=0` for upstream's build), so its frames carry the sensor's sigma and signal (`mapping-study.md` section 17).

The layout is the one upstream's `install.sh` produces: binaries under `/opt/robot/daemon/hand/bin`, `current` pointing at `hand`, units copied into `/etc/systemd/system`, and `/usr/local/bin/robotctl` linked through `current`. The upstream unit files therefore run unchanged. `install-daemons.sh` refuses to run if `current` points at a release the updater installed. It creates the `robot` group and adds `duck` to it, which is what lets `robotctl` reach the daemon sockets. Log in again after the first run.

On the `dukki` branch robotd's defaults already point at the bridge (`[bus] backend = "bridge"`, port `/dev/ttyS7`). Since the merge of upstream 0.23.0 (microduck `dukki`, 23/11/2026) robotd reads its settings from two files, merged key by key:

- `/etc/robot/robotd.toml`, the base: the `dukki` branch's `deploy/robotd.toml`, copied as it is and never edited by hand.
- `/var/lib/robot/robotd.toml`, the user layer, which wins over the base: the robot's own settings, `scripts/policy/robotd.toml`. `robotctl configure` and `robotctl pad bind` write here too, so copy the file back into the repository after using them.

Neither is installed by `push-daemons.sh`; both are copied to the board by hand, and robotd restarted. Do not copy the robot's settings to `/etc`: robotd moves settings it finds there that differ from the template into the user layer when there is none, and on every start strips from `/etc` any it also finds in the user layer, so a full file in `/etc` is cut down and shadowed. A user layer that does not load is set aside rather than stopping robotd, and the robot then runs on the template alone, with no joint zeros and Pollen's policies in the empty slots: check `robotctl health` and the journal ("set aside") after each copy. Builds before the merge read `/etc/robot/robotd.toml` alone.

Changing over a board from a build before the merge, before the merged robotd first starts: move the old `/etc/robot/robotd.toml` aside as `robotd.toml.pre-layers`, copy `deploy/robotd.toml` to `/etc/robot/robotd.toml` and `scripts/policy/robotd.toml` to `/var/lib/robot/robotd.toml`, then push and start the daemons. Dukki's board was changed over on 23/11/2026, with every daemon pushed from the merged build.

The settings, on 23/11/2026:

- `[bus] bridge_kp_per_gain = 0.005`, so the policy gain of 200 is kp 1.0 N·m/rad, what the Dukki policies trained at. robotd's default of 0.01 gives 2.0.
- `[bus.bridge_zero]`, the joint zeros from the calibration jig, and `[bus.bridge_imu_mount]`, the trunk IMU's measured mount: the tables in `hardware/calibration/bridge_zero.toml` and `hardware/calibration/bridge_imu_mount.toml`. Without the zeros robotd logs an error at startup and reads every servo in its own frame. `hardware.md` section 12 has how they were measured.
- `[policy]` and `[safety]` for the first policy runs (21/11/2026): only Dukki's walk policy, from `/opt/robot/policies/dukki/`, with every other slot `"none"` (their defaults are Pollen's networks); `action_scale = 1.0`, `legs_lowpass = 0.7`, `head_lowpass = 0.5`, `voltage_adapt` off, `limp_fall` on.
- `[idle]`, the idle look-around (on since the 0.23.0 merge), with its head roll and neck lean turned down to what Dukki's policies are trained on (`tilt_roll = 0.18`, `glance_neck = 0.12`). From 06/12/2026 also `survey_yaw = 0.9`: one head sweep at each stop before the glances, for the onboard map (`mapping-study.md` section 16).
- `[pad_drive]`, what full stick deflection asks for (22/11/2026): forward 0.3, back 0.2, sideways 0.2 m/s and turning 1.0 rad/s, inside the walk policy's trained range.

The current file is `scripts/policy/robotd.toml`; `policy-testing.md` has why each setting is what it is.

`ROBOTD_FAKE=1 scripts/compute/push-daemons.sh robotd` installs a drop-in, `/etc/systemd/system/robotd.service.d/fake.conf`, that runs `robotd --fake --no-policy`: a 50 Hz loop against a robot made of nothing, holding the startup pose. That is how robotd ran from 24/09/2026 until the bridge was connected, and it still serves a board with no bridge. Pushing robotd without the variable removes the drop-in. With no gamepad the fake robot's safety deadman logs "intents went stale" once a second, which is expected.

Then, as `duck`, in a terminal of at least 120 by 45:

```
robotctl monitor      # p pad, t ToF, c camera, q quits
robotctl health
```

State on 22/11/2026. The table was first written on 24/09/2026, firmware 0.15.0 (`a9ec4b2`), with robotd on `--fake`:

| Monitor block | Daemon | State |
|---|---|---|
| Robot, joints, loop rate, power | `robotd` | Working on the bridge with all fifteen servos since 21/11/2026, the loop at 50 Hz with no misses (`hardware.md` section 12). On 24/09/2026, as `robotd --fake`: 50.0 Hz with no missed ticks under `SCHED_OTHER`, with the fake robot's battery and motor figures |
| ToF (`t`) | `tofd` | Working. VL53L8CX found on `/dev/i2c-pihat` at 0x29 and ranging at 15 Hz about 2.6 s after start, upstream code unchanged |
| Camera (`c`) | `mediad` | Working. Frame answered in 27 ms, capture at 21 fps from the full sensor array. Needs `setup-media.sh` first; see `camera-setup.md` section 8 |
| Pad (`p`) | `padd` | Working with a PS4 controller since 22/11/2026: walking and turning on the sticks, sit and stand on Cross. Mouth on R2 and L2, with the quack and the wheee, since 23/11/2026; the beak closes fully. Pairing below |

`robotctl health` also reports `updaterd` and `configd` as unavailable; neither is installed. `expressd` reports its own state with `expressd status` (`express-setup.md` section 4).

#### The gamepad

`padd` reads the pad through evdev and sends robotd intents; `scripts/compute/push-daemons.sh padd` installs it. The Armbian image has the Bluetooth radio (`hci0`) but no Bluetooth stack, so first, on the board:

```
apt install bluez
systemctl enable --now bluetooth
```

The kernel's `hid-sony` driver handles the PS4 controller. Upstream pairs with `robotctl pad pair`, but that goes through `configd`, which is not installed. Pair with `scripts/compute/pair-pad.sh` instead, on the board as root, with the pad in pairing mode (hold Share and PS until the light bar double-flashes white). It pairs the first "Wireless Controller" it sees, or the address given. A one-shot `bluetoothctl pair` does not work: it registers no agent, bluetoothd refuses the pad's pairing request ("Authentication attempt without agent") and the pad leaves pairing mode. The script keeps one `bluetoothctl` session open with an agent for the whole attempt. Once paired and trusted, the pad reconnects when PS is pressed, and `padd` logs `pad connected — driving pad="PS4 Controller"`. The pad paired on 22/11/2026 is `DC:AF:68:BB:38:26`.

`padd` exits with a broken pipe whenever robotd restarts; systemd starts it again within 5 s.

The buttons, in PS4 names (`padd` uses Xbox names: Cross is A, Options is Start, Share is Select):

| Button | Does |
|---|---|
| Options | First press: torque on, holding the posture it finds (a seated robot ramps to the seat pose). Second press: the policy on; a seated robot rises through the sit-stand policy first. After that each press turns the policy off or on. Held 1.5 s: home pose |
| Left stick, right stick | Walk and turn, scaled to `[pad_drive]` in `robotd.toml` |
| Cross | Sit, then stand, through the sit-stand policy |
| PS, tapped | The duck on its own, on and then off (from 19/12/2026, `padd --home-autonomy`, which `push-daemons.sh padd` sets): see below |
| Share held 2 to 4 s | Rest: sits and goes limp |
| Share held 4 s or more | Powers the robot off |
| R2 | Opens the mouth as far as the trigger is pressed, and quacks once as it goes past 30% |
| L2 | Opens the mouth the same way, and plays the "wheee" for as long as it is held |
| L1, R1, Triangle | The emotions `yes`, `no` and `excited` (since the 0.23.0 merge): a nod, a head shake and an excited look-up with the beak opening, played by the stand-up policy. All three stay inside its trained head and body ranges (`upstream/microduck.md`). They need the emotion files beside robotd, which `push-daemons.sh robotd` installs in `current/emotions` (from 23/11/2026; before that robotd answered "no skill named yes") |
| Circle | Ground pick: Dukki has no such policy, so leave it alone |

A tap of PS starts and stops an autonomy run with no computer and no network: it asks robotd for what `robotctl autonomous on` and `off` ask for. On, the robot greets, the pad goes quiet at once, and autod wipes the map (`--fresh-map`), stands the robot up if its policy is off, and goes. Any other touch of the pad takes over as before, and the duck carries on 30 s after the last touch (`[autonomous] pad_idle_s`). A second tap of PS switches it off: the robot coos, stands still, and the pad drives. Only a tap counts, since holding PS for ten seconds is how the pad powers itself off. Upstream has the flashlight on this button, which Dukki does not have; all four D-pad arrows are taken (they choose what the sticks do: left walk, right walk and look, up head only, down crouch and lean), and Square is bound to `jump` in `robotd.toml`. Nothing records a run started this way: `map_record.py` still needs starting from a computer.

The mouth follows the triggers only while the policy is running (Options pressed twice): with the robot limp or holding a pose, robotd keeps the mouth where its hold pose has it. The sounds need no policy. Two settings in `robotd.toml` make the mouth close and move smoothly (microduck `dukki` 1d8b1bb4): `[bus] bridge_mouth_kp = 4.0`, since at the legs' kp the beak stopped about 3° short of closed, and `[control] mouth_alpha = 0.2`, which eases the opening so the stiffer mouth does not snap.

The sounds come from a voice bank in `/var/lib/robot/sounds`, rendered once from the SoC serial, so the voice is this board's own. Without it robotd logs "no voice bank" and stays silent. `scripts/compute/push-daemons.sh sounds` installs the `sounds` tool and renders the bank (done 23/11/2026, seed 1638971388, 82 sounds); restart robotd afterwards, as it looks for the bank only at startup. `robotctl quack` then plays a quack through the head speaker. robotd's `[audio] device` still names Pollen's codec, so it logs "no such sound card" and plays on ALSA's `default`, which is the head speaker (`setup-audio.sh`).

### 5.9 ONNX Runtime for the policy

robotd runs its policy through ONNX Runtime, which it loads at run time as `libonnxruntime.so` (the `ort` crate, `load-dynamic`), not linked. Install Microsoft's release build into `/usr/local/lib`, the way upstream's `setup-board.sh` (`install_onnxruntime`) does, at the version it pins (1.28.0 on 21/10/2026; `ort` 2.0.0-rc.11 needs 1.23 or newer):

```
V=1.28.0; tmp=$(mktemp -d)
curl -fsSL -o $tmp/ort.tgz https://github.com/microsoft/onnxruntime/releases/download/v$V/onnxruntime-linux-aarch64-$V.tgz
tar -xzf $tmp/ort.tgz -C $tmp
f=$(find $tmp -name 'libonnxruntime.so*' -type f | head -1)
sudo install -m 0644 $f /usr/local/lib/ && sudo ln -sf $(basename $f) /usr/local/lib/libonnxruntime.so && sudo ldconfig
```

Do not use Debian's `libonnxruntime1.21`, which the board already has because `gstreamer1.0-plugins-bad` depends on it. It is built with half-precision instructions (ARMv8.2 FEAT_FP16, `fmov v25.4h, #0.5` in its startup code), and the RK3576's Cortex-A72 and A53 are ARMv8.0 (`/proc/cpuinfo` lists no `fphp` or `asimdhp`): any process that loads it dies with "Illegal instruction" before it can run a policy. Leave the package installed for GStreamer; the bare name `libonnxruntime.so` resolves to `/usr/local/lib` once the release build is there. Found 21/10/2026 timing inference; robotd had only run with `--no-policy` until then.

Inference time, measured 21/10/2026 with microduck's `duck-control/examples/pickup-bench` on the 61-input, 512-256-128 policies (Pollen's `velstand.onnx` and `alpha_walking.onnx`, the same network as Dukki's), single-threaded as robotd runs it, 10,000 inferences each: 0.15 ms mean and 0.21 ms at the 99th percentile on a Cortex-A72 core (where the scheduler puts it unpinned), 0.37 and 0.50 ms on a Cortex-A53. The pickup detector, when enabled, adds 0.16 ms. Next to the bridge's 4.25 ms from a servo's sample to its torque response (`hardware.md` section 5.5), inference is small.

## 6. Known gaps

- The image boots Radxa's CM4 IO board device tree, not a Pi-carrier tree. Header functions the NANO-A needs are enabled afterwards by their own scripts, each installing an Armbian user overlay: CSI with `setup-camera.sh` (`camera-setup.md`), I2C8 with `setup-head-i2c.sh`, SAI2 with `setup-audio.sh` (`audio-setup.md`), UART7 for the bridge link with `setup-bridge-link.sh` (`hardware.md` 5.5), and SPI1 for the eye LED and PWM1 channel 2 for the fan with `setup-express.sh` (`express-setup.md`). The overlays are named for the NANO-A's header, but head_ext wires the same CM4 pins (`head-pcb.md` section 4), so they apply unchanged there. UART7 had no overlay until 05/10/2026.
- Armbian Imager 2.0 can write a customised image to a microSD card and the RK3576 falls through to SD when the eMMC is blank. That is a workable alternative for a first look, followed by `armbian-install` to copy onto the eMMC, but it is not what this document describes and has not been tried here.
