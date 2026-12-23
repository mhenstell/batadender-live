# batadender-live

batadender's databending effects on a live video input. It captures a USB webcam, a USB HDMI capture
card or an HDMI-to-CSI-2 bridge (TC358743 and similar, on a Raspberry Pi), bends every frame through
batadender's effect chain, and shows the result full screen on the first HDMI output. A web page on any
phone or computer on the network edits the chain while it runs. It can also upload movie files and
play one, looping, in place of the input (see [Movies](#movies)).

It runs on Ubuntu 22.04 / 24.04 and on a Raspberry Pi 4 or 5 (Raspberry Pi OS Bookworm or Trixie, with
or without desktop). Capture, display and the HDMI-bridge handling are the same as videowall-live's
`grid-live`.

## How it relates to batadender

Each frame is treated exactly as batadender treats an image. The frame becomes a 24-bit BMP (BGR,
bottom row first, rows padded to 4 bytes). Its bytes are read as 8-bit µ-law audio at 48 kHz, the
first 100 bytes pass through, and the effect chain runs on the rest:

```sh
sox -t ul -c 1 -r 48k IN.bmp -t ul OUT.bmp trim 0 100s : EFFECTS...
```

Running sox for each frame would be far too slow. Instead, `fx.cpp` is a port of sox 14.4.2's echo,
flanger, overdrive, phaser, reverse and tremolo, together with its µ-law conversion and its automatic
dither. It splits each frame across all CPU cores. Without dither it gives the same bytes as sox
(see [Testing](#testing)).

- **Same effects, same ranges.** The page has batadender's six effects, with its sliders, ranges and
  defaults. **Load** and **Save** use batadender's chain files, so chains move freely between the
  desktop program and the live one.
- **Dither** is on by default, as in batadender, where sox adds it automatically. It makes a little
  noise that changes every frame, so turn it off for a still picture to stay still.
- **Reverse** turns the whole picture upside down and mirrors it, as it does in batadender. Effects
  before and after it work on the reversed byte stream.
- **Effects sox would refuse** are left out, and the page says why. batadender itself would fail the
  whole render. Examples are a phaser speed below 0.1 Hz or above 2 Hz, a phaser decay above 0.99,
  and a tremolo depth of 0. batadender's slider ranges allow these values.
- **Tremolo depth** goes from 0 to 1 on the slider, but sox reads it as a percentage. So the GUI's
  full depth of 1 is a 1% tremolo, faint stripes. The page keeps batadender's slider ranges, but a
  chain file or `PUT /api/chain` can set any value sox accepts, e.g. a depth of 50.
- **Processing size.** Frames are bent at a chosen width (default 960) and scaled up to the screen,
  sharp or smooth. The effects work in samples, which here are bytes. A delay of 60 ms is 2880 bytes,
  less than two rows at 1920 wide but three rows at 320 wide, so the same chain looks different at
  each size. Smaller sizes are also much faster.

## Build

```sh
sudo apt install build-essential cmake pkg-config \
    libglfw3-dev libepoxy-dev libturbojpeg0-dev nlohmann-json3-dev libdrm-dev libgbm-dev \
    libegl-mesa0 libgles2 libgl1-mesa-dri v4l-utils \
    libavformat-dev libavcodec-dev libavutil-dev libswscale-dev
cd live
cmake -B build && cmake --build build
```

The FFmpeg libraries (`libav*`, `libswscale`) are for movies. On Raspberry Pi OS they come from the
Raspberry Pi repository, whose FFmpeg includes the Pi's hardware video decoders.

This builds `build/batadender-live` and `build/batadender-fx`, which runs the effects on a single
file. On systems other than Linux, only `batadender-fx` is built.

## Run

```sh
v4l2-ctl --list-devices                     # find the capture device, e.g. /dev/video0
build/batadender-live --list-formats        # what it offers
build/batadender-live --list-monitors       # monitor indexes and names
build/batadender-live --device /dev/video0
```

Then open `http://THIS-MACHINE:8767/` on a phone or another computer.

How it shows the picture depends on whether a desktop is running:

- **With a desktop** (X11 or Wayland), it opens a full-screen window on the first HDMI monitor. If no
  monitor is named HDMI, it uses the first external one. Press **Esc** or **Q** in the window, or
  Ctrl+C, to quit.
- **Without one** (Raspberry Pi OS Lite, or a text console), it draws straight to the screen through
  DRM/KMS, on the first connected HDMI port. Ctrl+C quits, and the console comes back. If no monitor
  is connected, it waits for one.

Useful options (`--help` lists all of them):

| Option | Meaning |
| --- | --- |
| `--device /dev/videoN` | capture device (default `/dev/video0`) |
| `--size 1280x720` / `--fps 30` | capture size and rate to ask a USB device for (default 1920x1080, 60). HDMI bridges follow the source instead |
| `--format MJPG` | force a capture format. By default it takes the highest frame rate, preferring uncompressed |
| `--matrix 601` / `--range full` | fix colours if they look washed out or too contrasty |
| `--monitor N` or `--monitor NAME` | which monitor to use, e.g. `HDMI-A-2` |
| `--mode 1920x1080@60` | screen mode without a desktop (default: the monitor's preferred mode) |
| `--threads N` | threads for the effects (default: one per core) |
| `--listen 127.0.0.1` | keep the control page to this machine (default: every network) |
| `--port N` | the control page's port (default 8767) |
| `--state PATH` | where the chain and settings are kept (default `~/.config/batadender-live/state.json`) |
| `--movies DIR` | where uploaded movies are kept (default `~/.local/share/batadender-live/movies`) |
| `--windowed` | run in a window, for testing |

The chain, the output settings and the movie playing are saved a second after each change, and
loaded at the next start. When the input signal is lost, the output goes black. If the device is unplugged, the program
waits and reconnects.

**HDMI-to-CSI-2 bridges** on a Raspberry Pi are handled as in `grid-live`. The program loads an EDID
offering 1080p30 and below, which a 2-lane camera connector can carry, and follows the source's mode
changes. `--edid keep` leaves the bridge's EDID alone, and `--edid FILE` loads your own.

**Start at boot** with `/etc/systemd/system/batadender-live.service` (adjust the user and path):

```ini
[Unit]
Description=batadender-live
After=network-online.target

[Service]
User=pi
ExecStart=/home/pi/batadender/live/build/batadender-live --device /dev/video0
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
```

Then run `sudo systemctl enable --now batadender-live`. Logs: `journalctl -u batadender-live -f`.
The user needs to be in the `video` and `render` groups (the Pi's default user is).

Anyone on the network can use the control page; it doesn't ask for a password.

## Movies

The page's **Source** panel switches between the live input and the movies uploaded to the device.
**Upload movie…** sends a file from the phone or computer the page is open on. Once it has arrived and
FFmpeg has checked it, it starts playing. A movie loops until you choose another one or the live input,
and it plays again after a restart. **×** deletes a movie; deleting the one playing switches back to
the input.

- **Formats.** Anything FFmpeg plays: MP4, MOV, MKV, WebM, AVI, MPEG-TS, MPEG-2 and more, with H.264,
  HEVC, VP9, AV1, MPEG-2 and so on, up to 4096x4096. The sound is ignored. Movies with non-square
  pixels (DVD-style anamorphic video) keep their proper shape.
- **Speed.** A movie plays at its own frame rate whatever the effects cost. As with the live input,
  frames that come while one is still being bent are skipped. On a Raspberry Pi 4, H.264 up to 1080p
  is decoded in hardware, and HEVC on a Pi 4 or 5, which leaves the CPU to the effects. Other formats,
  and everything on a PC, are decoded on the CPU.
- **Storage.** Movies are kept in `~/.local/share/batadender-live/movies` (or `--movies DIR`). An upload
  needs its size plus 64 MB free, and the page shows how much space is left. An upload that breaks off
  or won't play leaves nothing behind. You can also copy files into the folder directly; the page lists
  them.
- While a movie plays, the capture keeps running, so switching back to the input is immediate. If a
  movie stops working, for example because its file was removed, the input takes over and the page
  says why.

## Control page and API

The page shows a live preview, the source, the chain with batadender's sliders, and the output
settings. It also
has a **Save frame (.bmp)** link, which saves the current output as a BMP file like the one
batadender writes. Changes from one browser show up in the others within a couple of seconds.

| Request | Does |
| --- | --- |
| `GET /api/state` | `{"version", "chain", "problems", "settings", "movie", "movies", "movieError", "status"}` |
| `PUT /api/chain` | set the chain; the body is a chain in batadender's file format |
| `PUT /api/settings` | any of `{"width": 0 or pixels, "smooth": bool, "dither": bool}`; width 0 means the input's own size |
| `GET /api/schema` | the effects, with their parameters' labels, ranges and defaults |
| `PUT /api/source` | `{"movie": "NAME"}` plays a movie, `{"movie": null}` shows the live input |
| `GET /api/movies` | `{"movies": [{"name", "size", "modified"}], "free": bytes}` |
| `PUT /api/movies/NAME` | upload a movie; the body is the file (with a Content-Length). If NAME is taken it becomes `NAME (2)`. Returns `{"name", "codec", "width", "height", "fps", "duration"}` |
| `DELETE /api/movies/NAME` | delete a movie |
| `GET /api/preview.jpg` | the output now, at most 640 wide |
| `GET /api/frame.bmp` | the output now, as a BMP file at the processing size |
| `GET /status` | source, input, movie, effects and output: sizes, frame rates, milliseconds per frame, latency, the movie's position |

For example, `curl -T clip.mp4 http://THIS-MACHINE:8767/api/movies/clip.mp4` uploads a movie, and
`curl -X PUT -d '{"movie": "clip.mp4"}' http://THIS-MACHINE:8767/api/source` plays it.

## Speed

The effects run on the CPU, and their cost grows with the number of pixels. Rough figures for the
whole bend of one frame:

| Machine | 1920x1080, one echo | 1920x1080, all six effects | 960x540, all six |
| --- | --- | --- | --- |
| Apple M2, 8 threads (`batadender-fx --bench`) | 8 ms | 47 ms | 12.5 ms |

In a 2-core Ubuntu VM, with a 30 fps input at the default 960x540, a chain of echo, flanger, reverse
and tremolo took 35–60 ms a frame and ran at 17–29 fps. On a Raspberry Pi, start at 640 or 960 wide and watch the
**Effects** line on the page. If its frame rate is below the input's, lower the processing size or
drop the most expensive effects: the flanger, and a phaser with a long delay and high decay. Frames
that arrive while one is being bent are skipped, so the output always shows the newest frame.

## Testing

`test/compare_sox.py` runs 21 chains on random bytes and on a BMP, through both sox and
`batadender-fx`, and compares the outputs byte for byte. Three comparisons are made for each case:

- `sox -D` against `--no-dither --threads 1`
- `sox -R` against `--sox-seed` (sox's own dither sequence)
- `sox -D` against the multithreaded `--no-dither`

```sh
sudo apt install sox
python3 test/compare_sox.py build/batadender-fx
```

All three comparisons are exact for every case. That was checked on macOS and Linux, and under
AddressSanitizer and UndefinedBehaviorSanitizer.

## License

GPL-3.0, like batadender. The effects in `fx.cpp` are ported from sox 14.4.2 (LGPL-2.1 or later).
