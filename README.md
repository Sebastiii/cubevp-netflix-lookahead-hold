Hi Javs 👋

First of all, thanks a lot for the a581177 nightly: removing "Steady between shots" fixed the pumping on HDMI-IN for good (Matrix is clean now) 🙏
I kept digging into the one place where pumping was still there, Netflix in **Dynamic** mode, and I think we found the real cause, with a small fix that works. Below is everything we saw, with numbers. Sorry, it's a long one 😅

Setup: Fire TV Cube 3, nightly 20261202-a581177, preset with tone mapping at default values (Dynamic), output to an Epson projector through an AVR.

---

## 1. Netflix pumping in Dynamic = look-ahead "holes" (main point)

**What we see**: on Netflix (protected video, `hardware look-ahead on (protected video)`), Dynamic pumps (short bright flashes), Static never does. Test titles: start of *The Count of Monte Cristo* (*La Comtesse de Monte-Cristo*, French title) and *The Blue Road* around 9:00-10:30.

**What does NOT help** (so it isn't the software curve):
- Rise 10 s / Fall 30 s / Target speed 0.10x (checked applied in `presets.conf`): the logged curve becomes smooth and slow, but the picture still pumps.
- My old CB1 limiter: no change either.

**Cause, from your own `vtrace` (debugfs) at frame level**: on the protected path, `cubevp_alg` applies the per-frame tagged curve when the displayed pts has one (`AHEAD`), otherwise it falls back to `user_gains` (`USER`, counted in `tagged_misses`). From time to time a displayed frame has **no curve made for it**, so for 1-2 frames (40-80 ms) it drops to the base curve, which is much brighter than the curves around it:

| | g[48] | g[80] | g[112] |
|---|---|---|---|
| AHEAD curves around the hole | ~3800-4095 | **~1680-1880** | ~447-449 |
| the hole (source USER, curve key 0) | 4094 | **4094** | 436 |

So the mid gain more than doubles for one or two frames: that's the flash. Output luma right after a hole: 99 -> 111, 95 -> 103.

Counts (2160p25):
- *Monte Cristo*, first ~11.5 s of picture: 7 holes = the 7-8 pumps I counted by eye. Same timestamps when replayed (deterministic): 12.7 / 13.0 / 14.0 / 16.4 / 18.9 / 23.9 s into the trace.
- *The Blue Road*: about 17 holes in ~50 s. That's why this one pumps "all the time".
- No hole while the hardware look-ahead isn't running yet (the first ~1-2 s use the base curve anyway). Static is fine because there's only one curve, so a hole is invisible.

## 2. Fix that works: hold the last curve for a short time (GPL-2.0 patch in this repo)

[`cubevp-hold-a581177.patch`](cubevp-hold-a581177.patch) (only `cubevp/cubevp.c` changes, against a581177):
- On a hit: keep a copy of the applied curve (gain, cgain, oetf) and its time.
- On a miss (`source == USER`): if the last hit was less than `hold_ms` ago, apply the kept curve again instead of the base curve, and count it in `hold_used`.
- New params: `hold_ms` (0644, default 250, **0 = old behaviour**) and `hold_used` (ro). In `vtrace` a held frame shows as source AHEAD with curve key 0.

Results (same titles, same passages):

| | hold_ms=250 | hold_ms=0 (A/B, switched live) |
|---|---|---|
| *Monte Cristo* | **no pumping**, 9/9 holes held | pumping is back |
| *The Blue Road* | **no pumping**, every hole held (`hold_used` 9 -> 45) | pumping is back (~13 holes in ~48 s, `hold_used` stays at 45) |

Tone mapping is still fully dynamic with the hold on: 612 different curves over the *Blue Road* passage, mid gain between 1658 and 4094. The hold only fills the holes, it never lasts beyond 250 ms, and the first frames of a playback (no curve yet) still use the base curve, as before.

Feel free to take it as is, rewrite it, or fix it upstream on the brain side 😉

**Question**: why do some frames get no curve at all? From the module source, my guess would be a `vd2_read` that returns false when the window changes (so no histogram is published for that frame), or cubevpd sending its curve too late for that pts. You'll know better than me 🙂

## 3. Very dark scene = neutral/base curve sent on purpose?

At the end of the *Monte Cristo* trace (dark shot, output luma ~60) the curves come from cubevpd (real curve key, not a hole) but are exactly the base values `4094/4094/436`. Same at the very start. It might be the known "very dark scenes fall back to the default curve" item in your changelog. I'm just mentioning that it shows up here too.

## 4. Profiles: `sdr=Default` points to a preset that no longer exists

`profiles.conf` has `sdr=Default`, but there's no preset called "Default", so the log loops on `profiles: sdr: no preset "Default"`. I had cleaned up my presets and created a new `Sebastiii` one: the profile -> preset link still points to the deleted one (it isn't updated when a preset is deleted or recreated). Not reproduced from scratch yet.

## 5. After a reboot: HDMI output stuck in 720p60 while Android is in 2160p (zoomed screen)

Seen twice after rebooting the Cube: the projector shows the top-left part of the home screen, stretched (scrcpy looks normal). State at that moment:
- `display/mode = 720p60hz`, `amhdmitx attr = 422,12bit`
- Android: mode 4 = 3840x2160 @ 59.94 (override 1920x1080), `fb0/window_axis 0 0 3839 2159`, `free_scale 0x10001`

So the output mode doesn't match the OSD. Opening Kodi (it switches the mode) fixes it: afterwards `2160p24hz`, `444,8bit`, and the GUI is fine again when leaving Kodi. I can't tell yet who sets 720p at boot (cubevpd's mode sequence or Fire OS). If you have an idea where to look, I'll grab the logs on the next one.

**Update, a lead from the cubevpd log** (no timestamps, and the boot kmsg had already rotated): both times the 720p comes right after one of your HPD re-plugs:

```
cubevpd: apps told Dolby Vision, HDR10 and HLG (re-plugged)
output: 720p60hz 422,8bit (was 720p60hz rgb,8bit)
...
cubevpd: apps told Dolby Vision, for Kodi (re-plugged)
output: 720p24hz 422,8bit (was 720p60hz rgb,8bit)
```

So my guess: after the re-plug, the output falls back to the safe **720p60 RGB** mode (EDID not readable yet, AVR still busy?), and cubevpd then only fixes the colour format (RGB -> 4:2:2) but keeps the 720p, while Android stays in 2160p. Maybe cubevpd could also put the resolution back when the output comes back at 720p after a re-plug while the UI is at 2160p? 🙂 I'll grab the kmsg right away next time it happens.

## 6. Short flashes: not only on HDMI-IN, also on the GUI

The short flashes I reported on HDMI-IN also happen **on the home screen/GUI** (seen today, no video playing). So they are probably not tone-mapping related, more an HDMI link / sync / HDCP thing (or the AVR/projector). As before, nothing shows in kmsg or in the cubevpd log when it happens. I'll keep an eye on it.

---

## Files in this repo

- [`cubevp-hold-a581177.patch`](cubevp-hold-a581177.patch): the hold fix, against `cubevp/cubevp.c` of the a581177 module source.
- [`src/cubevp.c`](src/cubevp.c): the full patched file (GPL-2.0, same as the original).
- [`traces/`](traces/): what the numbers above come from.
  - `nf-sampler.sh <seconds>`: runs on the Cube as root, reads the module params every 0.1 s into `nf-trace.txt`, arms `vtrace=8192` and copies the debugfs `cubevp/vtrace` dump at the end.
  - `vtrace_decode.py dump.bin`: prints every source/curve change (the record layout is in the script header). A hole = `src=1 curve=0`; a held curve = `src=3 curve=0`.
  - `vt-*.bin` / `tr-*.txt`: dumps and param logs. The vtrace buffer is a ring that wasn't cleared between runs, so the last dump (`vt-ab-hold0.bin`) holds all three runs. Times from its first entry:

    | time in `vt-ab-hold0.bin` | what | hold_ms |
    |---|---|---|
    | 12-26 s | *Monte Cristo*, start | 250 |
    | 344-447 s | *The Blue Road* (~370-420 s = the pumping passage) | 250 |
    | 620-669 s | *Monte Cristo* again, A/B | 0 |

  - `tr-*.txt` columns: time, then the params listed on the first line (`tagged_hits`, `tagged_misses`, `hold_used` are the last three).

---

Thanks again for all your work on this, the picture is really great now that Netflix is calm too 😄

Cheers,
Sebastiii
