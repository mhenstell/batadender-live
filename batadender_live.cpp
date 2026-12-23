// batadender-live: batadender's databending effects on a live video input, shown full screen.
//
// Captures a V4L2 device (a USB HDMI capture card, a USB webcam, a PCIe card, or an HDMI-to-CSI-2
// bridge such as the TC358743 on a Raspberry Pi), runs every frame through batadender's effect
// chain, and shows the result full screen on the first HDMI output. A small web page on the same
// machine edits the chain while it runs, and can upload movie files to play, looping, in place of
// the input.
//
// Each frame is treated exactly as batadender treats an image: as a 24-bit BMP file (BGR pixels,
// rows bottom to top, each padded to 4 bytes, after a 54-byte header) whose bytes are 8-bit u-law
// audio at 48 kHz. The first 100 bytes pass through and the effect chain runs on the rest, as
// `sox ... trim 0 100s : EFFECTS` does. The effects are a native port of sox's (fx.cpp), split
// across the CPU cores, since running sox itself takes far too long per frame.
//
// Pipeline:
//   capture thread:    V4L2 dequeue -> copy (or MJPEG decode) -> newest-frame handoff
//   movie thread:      (while a movie plays, in place of the capture) FFmpeg decode -> handoff
//   processing thread: frame -> BMP pixels at the processing size -> effect chain -> RGBA
//   render thread:     upload -> one full-screen quad (OpenGL ES 3.0) -> screen
//   HTTP threads:      the control page and its API (default port 8767, all interfaces), one
//                      per connection so an upload doesn't hold up the rest
//
// The capture, display and HTTP code comes from videowall-live's grid-live, which runs the same
// way on desktop Ubuntu and the Raspberry Pi 4 and 5: a full-screen window when a desktop is
// running, otherwise straight to the screen through DRM/KMS (e.g. Raspberry Pi OS Lite).

#include <epoxy/egl.h>
#include <epoxy/gl.h>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <drm_fourcc.h>
#include <gbm.h>
#include <xf86drm.h>
#include <xf86drmMode.h>
#include <nlohmann/json.hpp>
#include <turbojpeg.h>
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/hwcontext.h>
#include <libavutil/imgutils.h>
#include <libavutil/pixdesc.h>
#include <libswscale/swscale.h>
}

#include <arpa/inet.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "fx.h"
#include "page.h"  // kPage: web/index.html, made by CMake

using json = nlohmann::ordered_json;  // output: keys in the order written (batadender's field order)
using ijson = nlohmann::json;        // input, as fx::chainFromJson takes it

// ---------------------------------------------------------------------------------------------
// Utilities

static std::atomic<bool> g_quit{false};
static constexpr double kSignalTimeout = 1.0;  // seconds without frames before the output blanks
static constexpr size_t kBmpHeader = 54;       // a 24-bit BMP's headers (file + BITMAPINFOHEADER)

static void logMsg(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void logMsg(const char* fmt, ...) {
    // One write per line, so lines from different threads don't interleave
    char buf[1024];
    int n = snprintf(buf, sizeof buf, "[batadender-live] ");
    va_list ap;
    va_start(ap, fmt);
    int m = vsnprintf(buf + n, sizeof buf - n - 1, fmt, ap);
    va_end(ap);
    n = std::min<int>(n + std::max(m, 0), sizeof buf - 2);
    buf[n++] = '\n';
    fwrite(buf, 1, n, stderr);
}

static double nowSec() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

static int xioctl(int fd, unsigned long req, void* arg) {
    int r;
    do r = ioctl(fd, req, arg);
    while (r < 0 && errno == EINTR);
    return r;
}

static std::string fourccStr(uint32_t f) {
    std::string s;
    for (int i = 0; i < 4; i++) s += char((f >> (8 * i)) & 0xff);
    while (!s.empty() && s.back() == ' ') s.pop_back();
    return s;
}

static std::string upper(std::string s) {
    for (auto& c : s) c = char(toupper((unsigned char)c));
    return s;
}

// ---------------------------------------------------------------------------------------------
// Options

struct Options {
    std::string device = "/dev/video0";
    int width = 1920, height = 1080;  // requested capture size
    int fps = 60;                      // requested capture rate
    std::string format;                // forced capture fourcc; empty = best available
    std::string monitor;               // index or name substring; empty = the first HDMI output
    bool windowed = false;
    bool vsync = true;
    bool kms = false;   // draw straight to the screen even if a desktop seems to be running
    std::string mode;   // KMS screen mode, e.g. 1920x1080 or 1920x1080@60; empty = preferred
    std::string listen = "0.0.0.0";
    int port = 8767;
    std::string statePath;
    std::string moviesDir;  // where uploaded movies are kept
    std::string matrix;  // "", "601", "709"
    std::string range;   // "", "limited", "full"
    std::string edid = "builtin";  // HDMI bridges: "builtin", "keep" or a file
    std::string subdev;            // HDMI bridge subdev node; empty = find it
    int threads = 0;               // effect threads; 0 = one per CPU core
    bool listFormats = false, listMonitors = false;
};

static const char* kUsage =
    "Usage: batadender-live [options]\n"
    "\n"
    "Runs a live video input through batadender's effect chain and shows it full screen. Edit the\n"
    "chain from a web browser at http://THIS-MACHINE:8767/.\n"
    "\n"
    "Capture:\n"
    "  --device PATH        V4L2 capture device (default /dev/video0)\n"
    "  --size WxH           capture size to request (default 1920x1080; HDMI bridges follow\n"
    "                       the source instead)\n"
    "  --fps N              capture rate to request (default 60; same)\n"
    "  --format FOURCC      force a pixel format: NV12, YUYV, UYVY, YU12, BGR3, RGB3, MJPG\n"
    "                       (default: highest frame rate, uncompressed preferred)\n"
    "  --matrix 601|709     YUV matrix (default: what the driver reports, else 709 for HD)\n"
    "  --range limited|full YUV range (default: what the driver reports, else limited)\n"
    "  --list-formats       list the device's formats, sizes and rates, then exit\n"
    "\n"
    "HDMI-to-CSI-2 bridges (TC358743 etc., detected automatically):\n"
    "  --edid builtin|keep|FILE\n"
    "                       EDID to offer the source. builtin (default): 1080p30 and below,\n"
    "                       which fits the Pi 4B's 2-lane camera connector. keep: leave the\n"
    "                       bridge's EDID alone. FILE: binary or hex text\n"
    "  --subdev PATH        the bridge's /dev/v4l-subdevN, if it isn't found automatically\n"
    "\n"
    "Display (a full-screen window on a desktop; with no desktop running, e.g. Raspberry Pi OS\n"
    "Lite, straight to the screen):\n"
    "  --monitor N|NAME     monitor index or name, e.g. HDMI-A-2 (default: the first HDMI output;\n"
    "                       failing that, on a desktop the first external monitor, without one\n"
    "                       the first connected monitor)\n"
    "  --list-monitors      list monitors, then exit\n"
    "  --kms                draw straight to the screen even if DISPLAY or WAYLAND_DISPLAY is set\n"
    "  --mode WxH[@HZ]      screen mode without a desktop (default: the monitor's preferred mode)\n"
    "  --windowed           show in a window on the desktop instead of full screen (for testing)\n"
    "  --no-vsync           on a desktop, don't wait for vertical blank (lower latency, may tear)\n"
    "\n"
    "Effects and control page:\n"
    "  --threads N          threads for the effects (default: one per CPU core)\n"
    "  --listen ADDR        address for the control page (default 0.0.0.0: every network;\n"
    "                       127.0.0.1 keeps it to this machine)\n"
    "  --port N             its port (default 8767)\n"
    "  --state PATH         where the effect chain and settings are kept (default\n"
    "                       $XDG_CONFIG_HOME/batadender-live/state.json)\n"
    "  --movies DIR         where movies uploaded from the page are kept (default\n"
    "                       $XDG_DATA_HOME/batadender-live/movies)\n"
    "\n"
    "Quit with Esc or Q in the window, or Ctrl+C.\n";

static bool parseArgs(int argc, char** argv, Options& o) {
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) {
                fprintf(stderr, "%s needs a value\n", a.c_str());
                exit(2);
            }
            return argv[++i];
        };
        if (a == "-h" || a == "--help") {
            fputs(kUsage, stdout);
            exit(0);
        } else if (a == "--device") o.device = next();
        else if (a == "--size") {
            std::string v = next();
            if (sscanf(v.c_str(), "%dx%d", &o.width, &o.height) != 2 || o.width <= 0 || o.height <= 0) {
                fprintf(stderr, "bad --size %s (want e.g. 1920x1080)\n", v.c_str());
                return false;
            }
        } else if (a == "--fps") o.fps = std::max(1, atoi(next().c_str()));
        else if (a == "--format") o.format = upper(next());
        else if (a == "--matrix") o.matrix = next();
        else if (a == "--range") o.range = next();
        else if (a == "--list-formats") o.listFormats = true;
        else if (a == "--edid") o.edid = next();
        else if (a == "--subdev") o.subdev = next();
        else if (a == "--monitor") o.monitor = next();
        else if (a == "--list-monitors") o.listMonitors = true;
        else if (a == "--windowed") o.windowed = true;
        else if (a == "--kms") o.kms = true;
        else if (a == "--mode") o.mode = next();
        else if (a == "--no-vsync") o.vsync = false;
        else if (a == "--threads") o.threads = std::max(0, atoi(next().c_str()));
        else if (a == "--listen") o.listen = next();
        else if (a == "--port") o.port = atoi(next().c_str());
        else if (a == "--state") o.statePath = next();
        else if (a == "--movies") o.moviesDir = next();
        else {
            fprintf(stderr, "unknown option %s\n\n%s", a.c_str(), kUsage);
            return false;
        }
    }
    if (o.format == "MJPEG") o.format = "MJPG";
    if (o.format == "I420") o.format = "YU12";
    if (o.format == "RGB24") o.format = "RGB3";
    if (o.format == "BGR24") o.format = "BGR3";
    if (!o.matrix.empty() && o.matrix != "601" && o.matrix != "709") {
        fprintf(stderr, "--matrix must be 601 or 709\n");
        return false;
    }
    if (!o.range.empty() && o.range != "limited" && o.range != "full") {
        fprintf(stderr, "--range must be limited or full\n");
        return false;
    }
    if (o.statePath.empty()) {
        const char* xdg = getenv("XDG_CONFIG_HOME");
        const char* home = getenv("HOME");
        std::string base = xdg && *xdg ? xdg : std::string(home ? home : ".") + "/.config";
        o.statePath = base + "/batadender-live/state.json";
    }
    if (o.moviesDir.empty()) {
        const char* xdg = getenv("XDG_DATA_HOME");
        const char* home = getenv("HOME");
        std::string base = xdg && *xdg ? xdg : std::string(home ? home : ".") + "/.local/share";
        o.moviesDir = base + "/batadender-live/movies";
    }
    return true;
}

// ---------------------------------------------------------------------------------------------
// Shared state between threads

// What the control page sets
struct Settings {
    int width = 960;      // processing width; 0 = the input's own size (never more than it)
    bool smooth = false;  // scale up to the screen smoothly instead of in sharp pixels
    bool dither = true;   // sox's automatic dither, as batadender gets it
};

struct SharedState {
    std::mutex m;
    fx::Chain chain = fx::defaultChain();
    std::vector<std::string> problems;  // per effect: why sox would refuse it
    Settings settings;
    std::string movie;     // the movie playing in place of the input; "" = the input
    uint64_t version = 1;  // changes with the chain, the settings or the movie
    bool dirty = false;    // not yet saved
    double changedAt = 0;
} g_state;

// Callers hold g_state.m
static void changed() {
    g_state.version++;
    g_state.dirty = true;
    g_state.changedAt = nowSec();
}

// Where the picture comes from: a movie while one plays, else the capture input
static std::atomic<bool> g_movieActive{false};
static std::atomic<double> g_sourceFrame{-1e9};  // when the processing thread last got a frame
static std::atomic<double> g_procSeconds{0};     // how long the last one took

// Whether there's a picture to show: frames are coming from the source (allowing for slow effects)
static bool hasPicture() {
    return nowSec() - g_sourceFrame.load() < kSignalTimeout + 2 * g_procSeconds.load();
}

struct InputStatus {
    std::mutex m;
    std::string device, format, error;
    std::string hdmi;  // HDMI bridges: the source's timings, e.g. 1920x1080p30.00
    int w = 0, h = 0;
    double fps = 0;
    bool streaming = false;
    std::atomic<double> lastFrame{-1e9};
} g_input;

struct ProcessingStatus {
    std::mutex m;
    int w = 0, h = 0;
    double fps = 0, ms = 0;  // frames processed per second; milliseconds each took
    int threads = 0;
} g_proc;

struct OutputStatus {
    std::mutex m;
    std::string monitor;
    int w = 0, h = 0, refresh = 0;
    double fps = 0;  // frames actually drawn per second
} g_output;

// Input -> output latency: from when a captured frame started arriving to when the screen started
// showing it after processing (the page flip's vertical blank; on a desktop, when the swap
// returned). Measured on each processed frame's first showing; summarised once a second.
struct LatencyStats {
    std::mutex m;
    std::vector<double> window;  // seconds, since windowStart
    double windowStart = 0;
    double median = 0, min = 0, max = 0;  // the last summary, seconds
    int samples = 0;
    double at = -1e9;  // when it was made
} g_latency;

static void addLatency(double s, double now) {  // render thread
    if (!(s > 0 && s < 5)) return;              // clocks that don't match, or a stale frame
    std::lock_guard<std::mutex> l(g_latency.m);
    auto& w = g_latency.window;
    if (w.empty()) g_latency.windowStart = now;
    w.push_back(s);
    if (now - g_latency.windowStart < 1.0) return;
    std::sort(w.begin(), w.end());
    g_latency.median = w[w.size() / 2];
    g_latency.min = w.front();
    g_latency.max = w.back();
    g_latency.samples = int(w.size());
    g_latency.at = now;
    w.clear();
}

// ---------------------------------------------------------------------------------------------
// Captured frames and the capture -> processing handoff

enum class PixFmt { None, YUYV, UYVY, NV12, YU12, RGB24, BGR24, RGBX };

struct Frame {
    PixFmt fmt = PixFmt::None;
    int w = 0, h = 0, stride = 0;  // stride: bytes per row of the first plane
    bool bt709 = true, fullRange = false;
    double sar = 1;  // pixel shape (width / height); movies can have non-square pixels
    std::vector<uint8_t> data;
    double t = 0;  // when it started arriving (nowSec clock), 0 = unknown
};

// Triple buffer: the capture thread always has a buffer to write, the processing thread always gets
// the newest finished frame, and neither waits on the other (except the processing thread, for a
// new frame).
class FrameQueue {
public:
    Frame& back() { return bufs_[write_]; }  // the producing thread only
    void publish() {
        {
            std::lock_guard<std::mutex> l(m_);
            std::swap(write_, ready_);
            fresh_ = true;
        }
        cv_.notify_one();
    }
    // Processing thread only: the newest frame, waiting up to timeout for one; valid until the
    // next take()
    const Frame* take(double timeout) {
        std::unique_lock<std::mutex> l(m_);
        if (!cv_.wait_for(l, std::chrono::duration<double>(timeout), [&] { return fresh_; })) return nullptr;
        std::swap(read_, ready_);
        fresh_ = false;
        return &bufs_[read_];
    }

private:
    Frame bufs_[3];
    int write_ = 0, ready_ = 1, read_ = 2;
    bool fresh_ = false;
    std::mutex m_;
    std::condition_variable cv_;
};

// ---------------------------------------------------------------------------------------------
// V4L2 capture (grid-live's, without its zero-copy path: the effects need the pixels on the CPU)

#ifndef V4L2_CAP_IO_MC
#define V4L2_CAP_IO_MC 0x20000000
#endif

struct FormatInfo {
    uint32_t fourcc;
    PixFmt pix;
    int rank;  // lower is better at equal frame rate (uncompressed: no decode cost or artefacts)
};

static const FormatInfo kFormats[] = {
    {V4L2_PIX_FMT_NV12, PixFmt::NV12, 0},    {V4L2_PIX_FMT_YUYV, PixFmt::YUYV, 1},
    {V4L2_PIX_FMT_UYVY, PixFmt::UYVY, 2},    {V4L2_PIX_FMT_YUV420, PixFmt::YU12, 3},
    {V4L2_PIX_FMT_BGR24, PixFmt::BGR24, 4},  {V4L2_PIX_FMT_RGB24, PixFmt::RGB24, 5},
    {V4L2_PIX_FMT_MJPEG, PixFmt::RGBX, 6},   {V4L2_PIX_FMT_JPEG, PixFmt::RGBX, 7},
};

static const FormatInfo* formatInfo(uint32_t fourcc) {
    for (const auto& f : kFormats)
        if (f.fourcc == fourcc) return &f;
    return nullptr;
}

// Best frame rate the device offers for a format at a size (0 if it doesn't say)
static double bestFps(int fd, uint32_t fourcc, int w, int h) {
    v4l2_frmivalenum iv{};
    iv.pixel_format = fourcc;
    iv.width = w;
    iv.height = h;
    double best = 0;
    for (iv.index = 0; xioctl(fd, VIDIOC_ENUM_FRAMEINTERVALS, &iv) == 0; iv.index++) {
        if (iv.type == V4L2_FRMIVAL_TYPE_DISCRETE) {
            if (iv.discrete.numerator) best = std::max(best, double(iv.discrete.denominator) / iv.discrete.numerator);
        } else {
            if (iv.stepwise.min.numerator)
                best = std::max(best, double(iv.stepwise.min.denominator) / iv.stepwise.min.numerator);
            break;
        }
    }
    return best;
}

static bool sizeSupported(int fd, uint32_t fourcc, int w, int h) {
    v4l2_frmsizeenum fs{};
    fs.pixel_format = fourcc;
    for (fs.index = 0; xioctl(fd, VIDIOC_ENUM_FRAMESIZES, &fs) == 0; fs.index++) {
        if (fs.type == V4L2_FRMSIZE_TYPE_DISCRETE) {
            if (int(fs.discrete.width) == w && int(fs.discrete.height) == h) return true;
        } else {
            const auto& s = fs.stepwise;
            return w >= int(s.min_width) && w <= int(s.max_width) && h >= int(s.min_height) && h <= int(s.max_height);
        }
    }
    return fs.index == 0;  // the driver doesn't list sizes: let S_FMT decide
}

// ---- HDMI-to-CSI-2 bridges (TC358743 and similar)
//
// These have no fixed size: the source decides, after reading the EDID we give the bridge. Capture
// queries the source's timings (DV timings), sets them, and restarts whenever they change. The
// calls go to the video node, or, with media-controller drivers, to the bridge's subdev node.
// (The VIDIOC_SUBDEV_* versions of the DV timing, EDID and event ioctls have the same numbers as
// the VIDIOC_* ones, so one set of calls works on either.)

static std::string timingsStr(const v4l2_bt_timings& bt) {
    double total = double(V4L2_DV_BT_FRAME_WIDTH(&bt)) * double(V4L2_DV_BT_FRAME_HEIGHT(&bt));
    char s[64];
    snprintf(s, sizeof s, "%ux%u%s%.2f", bt.width, bt.height, bt.interlaced ? "i" : "p",
             total > 0 ? double(bt.pixelclock) / total : 0.0);
    return s;
}

static void edidDetailedTiming(uint8_t* d, int clock10kHz, int hActive, int hBlank, int hFront, int hSync,
                               int vActive, int vBlank, int vFront, int vSync) {
    d[0] = clock10kHz & 0xff;
    d[1] = clock10kHz >> 8;
    d[2] = hActive & 0xff;
    d[3] = hBlank & 0xff;
    d[4] = uint8_t((hActive >> 8) << 4 | (hBlank >> 8));
    d[5] = vActive & 0xff;
    d[6] = vBlank & 0xff;
    d[7] = uint8_t((vActive >> 8) << 4 | (vBlank >> 8));
    d[8] = hFront & 0xff;
    d[9] = hSync & 0xff;
    d[10] = uint8_t((vFront & 0xf) << 4 | (vSync & 0xf));
    d[11] = uint8_t((hFront >> 8) << 6 | (hSync >> 8) << 4 | (vFront >> 4) << 2 | (vSync >> 4));
    d[12] = 800 & 0xff;  // image size 800 x 450 mm
    d[13] = 450 & 0xff;
    d[14] = uint8_t((800 >> 8) << 4 | (450 >> 8));
    d[17] = 0x1E;  // progressive, digital separate sync, +hsync +vsync
}

static void edidChecksum(uint8_t* block) {
    unsigned sum = 0;
    for (int i = 0; i < 127; i++) sum += block[i];
    block[127] = uint8_t((256 - sum % 256) % 256);
}

// EDID (base block + CEA-861 extension) offering only modes a 2-lane CSI-2 link can carry, as on
// the Raspberry Pi 4B's camera connector: 1080p30 (preferred), 1080p25/24, 720p60/50, 576p,
// 480p and VGA. 1080p50/60 need a 4-lane link: pass --edid with your own EDID for those.
static std::vector<uint8_t> builtinEdid() {
    std::vector<uint8_t> e(256, 0);
    uint8_t* b = e.data();
    const uint8_t header[8] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
    memcpy(b, header, 8);
    auto letter = [](char c) { return unsigned(c - 'A' + 1); };
    unsigned mfg = letter('B') << 10 | letter('T') << 5 | letter('D');  // manufacturer "BTD"
    b[8] = uint8_t(mfg >> 8);
    b[9] = uint8_t(mfg & 0xff);
    b[10] = 0x01;         // product code
    b[16] = 1;            // week
    b[17] = 2026 - 1990;  // year
    b[18] = 1;            // EDID 1.3
    b[19] = 3;
    b[20] = 0x80;  // digital input
    b[21] = 80;    // 80 x 45 cm
    b[22] = 45;
    b[23] = 120;   // gamma 2.2
    b[24] = 0x0E;  // RGB colour, sRGB; the first detailed timing is the preferred mode
    // sRGB primaries and D65 white, 10 bits each
    const double xy[8] = {0.640, 0.330, 0.300, 0.600, 0.150, 0.060, 0.3127, 0.3290};
    int v[8];
    for (int i = 0; i < 8; i++) v[i] = int(std::lround(xy[i] * 1024));
    b[25] = uint8_t((v[0] & 3) << 6 | (v[1] & 3) << 4 | (v[2] & 3) << 2 | (v[3] & 3));
    b[26] = uint8_t((v[4] & 3) << 6 | (v[5] & 3) << 4 | (v[6] & 3) << 2 | (v[7] & 3));
    for (int i = 0; i < 8; i++) b[27 + i] = uint8_t(v[i] >> 2);
    b[35] = 0x20;  // established timing: 640x480 @ 60 Hz
    for (int i = 38; i < 54; i++) b[i] = 0x01;  // no standard timings
    edidDetailedTiming(b + 54, 7425, 1920, 280, 88, 44, 1080, 45, 4, 5);  // 1920x1080p30 (CEA VIC 34)
    edidDetailedTiming(b + 72, 7425, 1280, 370, 110, 40, 720, 30, 5, 5);  // 1280x720p60 (CEA VIC 4)
    // Range limits: 24-61 Hz vertical, 15-46 kHz horizontal, 80 MHz pixel clock
    const uint8_t range[18] = {0, 0, 0, 0xFD, 0, 24, 61, 15, 46, 8, 0x00, 0x0A, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20};
    memcpy(b + 90, range, 18);
    const uint8_t name[18] = {0, 0, 0, 0xFC, 0, 'b', 'a', 't', 'a', 'd', 'e', 'n', 'd', 'e', 'r', '\n', 0x20, 0x20};
    memcpy(b + 108, name, 18);
    b[126] = 1;  // one extension block
    edidChecksum(b);

    uint8_t* c = b + 128;  // CEA-861 extension
    c[0] = 0x02;
    c[1] = 0x03;
    const uint8_t blocks[] = {
        0x48, 0x22, 0x21, 0x20, 0x04, 0x13, 0x02, 0x11, 0x01,  // video: VIC 34, 33, 32, 4, 19, 2, 17, 1
        0x65, 0x03, 0x0C, 0x00, 0x10, 0x00,                    // HDMI vendor block, physical address 1.0.0.0
        0xE2, 0x00, 0x4A,  // video capability: RGB range selectable (signalled in the AVI InfoFrame), underscan
    };
    memcpy(c + 4, blocks, sizeof blocks);
    c[2] = uint8_t(4 + sizeof blocks);  // detailed timings (none) start after the data blocks
    c[3] = 0x81;                        // underscan, RGB only, no audio, 1 native mode (1080p30)
    edidChecksum(c);
    return e;
}

// An EDID file: binary, or hex text (whitespace ignored) such as v4l2-ctl and edid-decode accept
static bool loadEdidFile(const std::string& path, std::vector<uint8_t>& out, std::string& err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        err = strerror(errno);
        return false;
    }
    std::string raw((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    bool hex = !raw.empty() && std::all_of(raw.begin(), raw.end(), [](char c) {
        return isxdigit((unsigned char)c) || isspace((unsigned char)c);
    });
    out.clear();
    if (hex) {
        std::string digits;
        for (char c : raw)
            if (isxdigit((unsigned char)c)) digits += c;
        if (digits.size() % 2) {
            err = "odd number of hex digits";
            return false;
        }
        for (size_t i = 0; i < digits.size(); i += 2) out.push_back(uint8_t(std::stoi(digits.substr(i, 2), nullptr, 16)));
    } else {
        out.assign(raw.begin(), raw.end());
    }
    if (out.empty() || out.size() % 128 || out.size() > 4 * 128) {
        err = "expected 1 to 4 blocks of 128 bytes, got " + std::to_string(out.size()) + " bytes";
        return false;
    }
    return true;
}

// The bridge's subdev node: the first /dev/v4l-subdevN with DV timing capabilities
static int findDvSubdev(std::string& path) {
    for (int i = 0; i < 64; i++) {
        std::string p = "/dev/v4l-subdev" + std::to_string(i);
        int fd = open(p.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) continue;
        v4l2_dv_timings_cap cap{};
        if (xioctl(fd, VIDIOC_SUBDEV_DV_TIMINGS_CAP, &cap) == 0) {
            path = p;
            return fd;
        }
        close(fd);
    }
    return -1;
}

static uint32_t mbusCodeFor(uint32_t fourcc) {
    switch (fourcc) {
        case V4L2_PIX_FMT_UYVY: return MEDIA_BUS_FMT_UYVY8_1X16;
        case V4L2_PIX_FMT_YUYV: return MEDIA_BUS_FMT_YUYV8_1X16;
        case V4L2_PIX_FMT_RGB24: return MEDIA_BUS_FMT_RGB888_1X24;
        case V4L2_PIX_FMT_BGR24: return MEDIA_BUS_FMT_BGR888_1X24;
        default: return 0;
    }
}

static bool listFormats(const std::string& device) {
    int fd = open(device.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        fprintf(stderr, "%s: %s\n", device.c_str(), strerror(errno));
        return false;
    }
    v4l2_capability cap{};
    if (xioctl(fd, VIDIOC_QUERYCAP, &cap) == 0) printf("%s: %s (%s)\n", device.c_str(), cap.card, cap.driver);
    v4l2_input in{};
    int cur = 0;
    if (xioctl(fd, VIDIOC_G_INPUT, &cur) == 0) in.index = cur;
    int dv = -1;
    std::string subPath;
    if (xioctl(fd, VIDIOC_ENUMINPUT, &in) == 0 && (in.capabilities & V4L2_IN_CAP_DV_TIMINGS)) dv = fd;
    else if ((cap.device_caps & V4L2_CAP_IO_MC) && (dv = findDvSubdev(subPath)) >= 0)
        printf("  HDMI bridge: %s\n", subPath.c_str());
    if (dv >= 0) {
        v4l2_dv_timings t{};
        if (xioctl(dv, VIDIOC_QUERY_DV_TIMINGS, &t) == 0) printf("  HDMI signal: %s\n", timingsStr(t.bt).c_str());
        else printf("  HDMI signal: none (%s)\n", strerror(errno));
        if (dv != fd) close(dv);
    }
    v4l2_fmtdesc d{};
    d.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    for (d.index = 0; xioctl(fd, VIDIOC_ENUM_FMT, &d) == 0; d.index++) {
        printf("  %-4s  %s%s\n", fourccStr(d.pixelformat).c_str(), d.description,
               formatInfo(d.pixelformat) ? "" : "  (not supported by batadender-live)");
        v4l2_frmsizeenum fs{};
        fs.pixel_format = d.pixelformat;
        for (fs.index = 0; xioctl(fd, VIDIOC_ENUM_FRAMESIZES, &fs) == 0; fs.index++) {
            if (fs.type != V4L2_FRMSIZE_TYPE_DISCRETE) {
                printf("        %ux%u .. %ux%u\n", fs.stepwise.min_width, fs.stepwise.min_height,
                       fs.stepwise.max_width, fs.stepwise.max_height);
                break;
            }
            printf("        %ux%u  up to %.2f fps\n", fs.discrete.width, fs.discrete.height,
                   bestFps(fd, d.pixelformat, fs.discrete.width, fs.discrete.height));
        }
    }
    if (d.index == 0) printf("  (no single-planar capture formats: try another /dev/videoN)\n");
    close(fd);
    return true;
}

// MJPEG frame -> RGBX. A corrupt frame returns false; recoverable damage (e.g. truncated data)
// still shows.
static bool decodeJpeg(tjhandle tj, const uint8_t* src, size_t len, Frame& f) {
    int w, h, sub, cs;
    if (tjDecompressHeader3(tj, src, len, &w, &h, &sub, &cs) != 0) return false;
    f.fmt = PixFmt::RGBX;
    f.w = w;
    f.h = h;
    f.stride = w * 4;
    f.data.resize(size_t(f.stride) * h);
    return tjDecompress2(tj, src, len, f.data.data(), w, f.stride, h, TJPF_RGBX, TJFLAG_FASTDCT) == 0 ||
           tjGetErrorCode(tj) != TJERR_FATAL;
}

class Capture {
public:
    Capture(const Options& o, FrameQueue& q) : o_(o), q_(q) {}
    ~Capture() {
        closeDevice();
        if (tj_) tjDestroy(tj_);
    }

    void run() {
        while (!g_quit) {
            retryDelay_ = 1.0;
            if (openDevice()) stream();
            closeDevice();
            {
                std::lock_guard<std::mutex> l(g_input.m);
                g_input.streaming = false;
                g_input.fps = 0;
            }
            // Retry (no signal, device unplugged or busy), sooner after an HDMI source change
            for (double t = 0; t < retryDelay_ && !g_quit; t += 0.05)
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }

private:
    struct Buf {
        void* p;
        size_t len;
    };
    static constexpr double kRestartAfter = 2.0;  // seconds without a frame before capture restarts

    void fail(const std::string& msg) {
        if (msg != lastError_) logMsg("%s: %s", o_.device.c_str(), msg.c_str());
        lastError_ = msg;
        std::lock_guard<std::mutex> l(g_input.m);
        g_input.error = msg;
    }

    bool chooseFormat(uint32_t& out, int w, int h) {
        struct Cand {
            uint32_t fourcc;
            double fps;
            int rank;
        };
        std::vector<Cand> cands;
        std::string offered;
        v4l2_fmtdesc d{};
        d.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        for (d.index = 0; xioctl(fd_, VIDIOC_ENUM_FMT, &d) == 0; d.index++) {
            offered += (offered.empty() ? "" : ", ") + fourccStr(d.pixelformat);
            const FormatInfo* fi = formatInfo(d.pixelformat);
            if (!fi) continue;
            if (!o_.format.empty() && fourccStr(d.pixelformat) != o_.format) continue;
            if (!hdmi_ && !sizeSupported(fd_, d.pixelformat, w, h)) continue;
            // HDMI bridges: UYVY is what the TC358743 sends natively, and at 16 bits a pixel it's
            // the cheapest on the CSI-2 link
            int rank = hdmi_ && d.pixelformat == V4L2_PIX_FMT_UYVY ? -1 : fi->rank;
            cands.push_back({d.pixelformat, hdmi_ ? 0 : bestFps(fd_, d.pixelformat, w, h), rank});
        }
        if (cands.empty()) {
            fail("no usable format at " + std::to_string(w) + "x" + std::to_string(h) +
                 (o_.format.empty() ? "" : " in " + o_.format) + " (device offers: " +
                 (offered.empty() ? "nothing" : offered) + "; see --list-formats)");
            return false;
        }
        // Highest rate up to the one asked for, then the cheapest format to convert
        std::sort(cands.begin(), cands.end(), [&](const Cand& a, const Cand& b) {
            double fa = std::min(a.fps, double(o_.fps)), fb = std::min(b.fps, double(o_.fps));
            if (std::fabs(fa - fb) > 0.5) return fa > fb;
            return a.rank < b.rank;
        });
        out = cands[0].fourcc;
        return true;
    }

    // Give the bridge our EDID unless it already has it (loading one makes the source renegotiate)
    void applyEdid(int dv) {
        if (o_.edid == "keep") return;
        std::vector<uint8_t> want;
        std::string err;
        if (o_.edid == "builtin") want = builtinEdid();
        else if (!loadEdidFile(o_.edid, want, err)) {
            logMsg("EDID %s: %s; leaving the bridge's EDID alone", o_.edid.c_str(), err.c_str());
            return;
        }
        uint32_t blocks = uint32_t(want.size() / 128);
        std::vector<uint8_t> have(want.size());
        v4l2_edid e{};
        e.blocks = blocks;
        e.edid = have.data();
        if (xioctl(dv, VIDIOC_G_EDID, &e) == 0 && e.blocks == blocks && have == want) return;
        e = {};
        e.blocks = blocks;
        e.edid = want.data();
        if (xioctl(dv, VIDIOC_S_EDID, &e) < 0)
            logMsg("couldn't load the EDID into the HDMI bridge: %s", strerror(errno));
        else
            logMsg("loaded the %s EDID into the HDMI bridge; the source may take a few seconds to start",
                   o_.edid == "builtin" ? "built-in" : o_.edid.c_str());
    }

    // Read the HDMI source's timings and set them; w and h become the source's size
    bool setupHdmi(int& w, int& h) {
        int dv = sub_ >= 0 ? sub_ : fd_;
        if (!edidDone_) {
            edidDone_ = true;
            applyEdid(dv);
        }
        v4l2_dv_timings t{};
        if (xioctl(dv, VIDIOC_QUERY_DV_TIMINGS, &t) < 0) {
            int e = errno;
            fail(e == ENOLINK  ? "no HDMI signal"
                 : e == ENOLCK ? "HDMI signal not stable yet"
                 : e == ERANGE ? "the HDMI source's mode is more than the bridge can capture "
                                 "(set the source to 1080p30 or lower)"
                               : std::string("VIDIOC_QUERY_DV_TIMINGS: ") + strerror(e));
            return false;
        }
        if (t.bt.interlaced) {
            fail("interlaced HDMI input (" + timingsStr(t.bt) + ") isn't supported: set the source to progressive");
            return false;
        }
        if (xioctl(dv, VIDIOC_S_DV_TIMINGS, &t) < 0) {
            fail(std::string("VIDIOC_S_DV_TIMINGS: ") + strerror(errno));
            return false;
        }
        w = int(t.bt.width);
        h = int(t.bt.height);
        hdmiTimings_ = timingsStr(t.bt);
        return true;
    }

    // Media-controller drivers: the bridge's output format has to match the video node's
    bool setSubdevFormat(uint32_t fourcc, int w, int h) {
        v4l2_subdev_format sf{};
        sf.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        sf.pad = 0;
        sf.format.width = w;
        sf.format.height = h;
        sf.format.code = mbusCodeFor(fourcc);
        sf.format.field = V4L2_FIELD_NONE;
        uint32_t code = sf.format.code;
        if (!code) {
            fail(fourccStr(fourcc) + " can't be used with this HDMI bridge: try --format UYVY");
            return false;
        }
        if (xioctl(sub_, VIDIOC_SUBDEV_S_FMT, &sf) < 0 || sf.format.code != code) {
            fail("the HDMI bridge won't output " + fourccStr(fourcc) + ": try --format UYVY");
            return false;
        }
        return true;
    }

    bool openDevice() {
        fd_ = open(o_.device.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd_ < 0) {
            fail(strerror(errno));
            return false;
        }
        v4l2_capability cap{};
        if (xioctl(fd_, VIDIOC_QUERYCAP, &cap) < 0) {
            fail(std::string("not a V4L2 device: ") + strerror(errno));
            return false;
        }
        uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
        if (!(caps & V4L2_CAP_VIDEO_CAPTURE) || !(caps & V4L2_CAP_STREAMING)) {
            fail("not a streaming video capture node (try another /dev/videoN)");
            return false;
        }

        // HDMI bridge? Either the video node handles DV timings itself, or (media-controller
        // drivers) the bridge has its own subdev node
        hdmi_ = false;
        hdmiTimings_.clear();
        v4l2_input in{};
        int cur = 0;
        if (xioctl(fd_, VIDIOC_G_INPUT, &cur) == 0) in.index = cur;
        if (xioctl(fd_, VIDIOC_ENUMINPUT, &in) == 0 && (in.capabilities & V4L2_IN_CAP_DV_TIMINGS)) {
            hdmi_ = true;
        } else if ((caps & V4L2_CAP_IO_MC) || !o_.subdev.empty()) {
            std::string path = o_.subdev;
            sub_ = path.empty() ? findDvSubdev(path) : open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
            if (sub_ < 0 && !o_.subdev.empty()) {
                fail(o_.subdev + ": " + strerror(errno));
                return false;
            }
            hdmi_ = sub_ >= 0;
        }
        int w = o_.width, h = o_.height;
        if (hdmi_ && !setupHdmi(w, h)) return false;

        uint32_t fourcc;
        if (!chooseFormat(fourcc, w, h)) return false;
        if (sub_ >= 0 && !setSubdevFormat(fourcc, w, h)) return false;
        fmt_ = {};
        fmt_.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt_.fmt.pix.width = w;
        fmt_.fmt.pix.height = h;
        fmt_.fmt.pix.pixelformat = fourcc;
        fmt_.fmt.pix.field = hdmi_ ? V4L2_FIELD_NONE : V4L2_FIELD_ANY;
        if (xioctl(fd_, VIDIOC_S_FMT, &fmt_) < 0) {
            fail(std::string("VIDIOC_S_FMT: ") + strerror(errno));
            return false;
        }
        auto& pix = fmt_.fmt.pix;
        info_ = formatInfo(pix.pixelformat);
        if (!info_) {
            fail("driver switched to unsupported format " + fourccStr(pix.pixelformat));
            return false;
        }
        if (hdmi_ && (int(pix.width) != w || int(pix.height) != h)) {
            fail("driver gave " + std::to_string(pix.width) + "x" + std::to_string(pix.height) + " for a " +
                 hdmiTimings_ + " HDMI signal");
            return false;
        }
        if (pix.bytesperline == 0) {
            int bpp = (info_->pix == PixFmt::YUYV || info_->pix == PixFmt::UYVY) ? 2
                      : (info_->pix == PixFmt::RGB24 || info_->pix == PixFmt::BGR24) ? 3 : 1;
            pix.bytesperline = pix.width * bpp;
        }

        if (!hdmi_) {
            v4l2_streamparm parm{};
            parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            parm.parm.capture.timeperframe = {1, uint32_t(o_.fps)};
            xioctl(fd_, VIDIOC_S_PARM, &parm);  // best effort; not every driver supports it
        }

        // YUV interpretation: what the driver reports (e.g. from the HDMI InfoFrame), then any
        // command-line override. When the driver doesn't say: HDMI bridges follow the V4L2 rule
        // (the encoding implied by the colourspace: BT.601 unless it's Rec. 709; the TC358743
        // outputs BT.601), other devices the HD convention (BT.709 for 720p and up).
        bool extended = pix.priv == V4L2_PIX_FMT_PRIV_MAGIC;
        uint32_t enc = extended ? pix.ycbcr_enc : uint32_t(V4L2_YCBCR_ENC_DEFAULT);
        bt709_ = hdmi_ ? pix.colorspace == V4L2_COLORSPACE_REC709 : pix.height >= 720;
        if (enc == V4L2_YCBCR_ENC_601 || enc == V4L2_YCBCR_ENC_XV601) bt709_ = false;
        if (enc == V4L2_YCBCR_ENC_709 || enc == V4L2_YCBCR_ENC_XV709) bt709_ = true;
        fullRange_ = extended && pix.quantization == V4L2_QUANTIZATION_FULL_RANGE;
        if (!o_.matrix.empty()) bt709_ = o_.matrix == "709";
        if (!o_.range.empty()) fullRange_ = o_.range == "full";

        v4l2_requestbuffers rb{};
        rb.count = 4;
        rb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        rb.memory = V4L2_MEMORY_MMAP;
#ifdef V4L2_MEMORY_FLAG_NON_COHERENT
        // Ask for CPU-cached buffers. DMA buffers are otherwise mapped uncached on ARM, which makes
        // reading them slow; the driver keeps the cache coherent on each dequeue.
        {
            v4l2_requestbuffers probe{};
            probe.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            probe.memory = V4L2_MEMORY_MMAP;
            if (xioctl(fd_, VIDIOC_REQBUFS, &probe) == 0 &&
                (probe.capabilities & V4L2_BUF_CAP_SUPPORTS_MMAP_CACHE_HINTS))
                rb.flags = V4L2_MEMORY_FLAG_NON_COHERENT;
        }
#endif
        if (xioctl(fd_, VIDIOC_REQBUFS, &rb) < 0 || rb.count < 2) {
            fail(std::string("VIDIOC_REQBUFS: ") + strerror(errno));
            return false;
        }
        for (uint32_t i = 0; i < rb.count; i++) {
            v4l2_buffer b{};
            b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            b.memory = V4L2_MEMORY_MMAP;
            b.index = i;
            if (xioctl(fd_, VIDIOC_QUERYBUF, &b) < 0) {
                fail(std::string("VIDIOC_QUERYBUF: ") + strerror(errno));
                return false;
            }
            void* p = mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, b.m.offset);
            if (p == MAP_FAILED) {
                fail(std::string("mmap: ") + strerror(errno));
                return false;
            }
            bufs_.push_back({p, b.length});
        }
        for (uint32_t i = 0; i < rb.count; i++) {
            if (!queue(i)) return false;
        }
        if (hdmi_) {  // restart when the source changes mode or goes away
            v4l2_event_subscription es{};
            es.type = V4L2_EVENT_SOURCE_CHANGE;
            xioctl(sub_ >= 0 ? sub_ : fd_, VIDIOC_SUBSCRIBE_EVENT, &es);
        }
        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (xioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
            fail(std::string("VIDIOC_STREAMON: ") + strerror(errno) +
                 ((caps & V4L2_CAP_IO_MC) ? " (media-controller device: its pipeline may need setting up with media-ctl)"
                                        : ""));
            return false;
        }
        streaming_ = true;
        if (info_->pix == PixFmt::RGBX && !tj_) tj_ = tjInitDecompress();

        char desc[256];
        snprintf(desc, sizeof desc, "%s, %s%ux%u %s, %s %s range", (char*)cap.card,
                 hdmi_ ? ("HDMI " + hdmiTimings_ + " as ").c_str() : "", pix.width, pix.height,
                 fourccStr(pix.pixelformat).c_str(), bt709_ ? "BT.709" : "BT.601", fullRange_ ? "full" : "limited");
        if (desc != lastOpened_) logMsg("%s: %s", o_.device.c_str(), desc);
        lastOpened_ = desc;
        std::lock_guard<std::mutex> l(g_input.m);
        g_input.device = o_.device;
        g_input.format = fourccStr(pix.pixelformat);
        g_input.w = pix.width;
        g_input.h = pix.height;
        g_input.hdmi = hdmiTimings_;
        g_input.streaming = true;
        return true;
    }

    void closeDevice() {
        if (fd_ >= 0) {
            if (streaming_) {
                int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                xioctl(fd_, VIDIOC_STREAMOFF, &type);
                streaming_ = false;
            }
            for (auto& b : bufs_) munmap(b.p, b.len);
            bufs_.clear();
            close(fd_);
            fd_ = -1;
        }
        if (sub_ >= 0) close(sub_);
        sub_ = -1;
    }

    size_t frameBytes() const {
        const auto& pix = fmt_.fmt.pix;
        size_t n = size_t(pix.bytesperline) * pix.height;
        return info_->pix == PixFmt::NV12 || info_->pix == PixFmt::YU12 ? n * 3 / 2 : n;
    }

    // Copy (or decode) one captured buffer into the queue's back frame
    bool convert(const uint8_t* src, size_t len) {
        const auto& pix = fmt_.fmt.pix;
        Frame& f = q_.back();
        f.bt709 = bt709_;
        f.fullRange = fullRange_;
        if (info_->pix == PixFmt::RGBX) return decodeJpeg(tj_, src, len, f);
        size_t need = frameBytes();
        if (len < need) return false;
        f.fmt = info_->pix;
        f.w = pix.width;
        f.h = pix.height;
        f.stride = pix.bytesperline;
        f.data.resize(need);
        memcpy(f.data.data(), src, need);
        return true;
    }

    static bool sourceChanged(int fd) {
        bool changed = false;
        v4l2_event ev{};
        while (xioctl(fd, VIDIOC_DQEVENT, &ev) == 0)
            if (ev.type == V4L2_EVENT_SOURCE_CHANGE) changed = true;
        return changed;
    }

    bool queue(uint32_t index) {
        v4l2_buffer b{};
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        b.index = index;
        if (xioctl(fd_, VIDIOC_QBUF, &b) == 0) return true;
        fail(std::string("VIDIOC_QBUF: ") + strerror(errno));
        return false;
    }

    // When a dequeued frame started arriving, on the nowSec clock, for the latency figure. Drivers
    // stamp a buffer at the start of the frame or at its end, and some (the Pi's unicam) stamp the
    // start while their flags say end, so which it is comes from how long before the buffer was
    // ready the stamp was: about a whole frame means the start. With no stamp, the frame ended
    // when the buffer was ready.
    double frameStart(const v4l2_buffer& b) {
        double ready = nowSec();
        double ts = 0;
        if ((b.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC)
            ts = b.timestamp.tv_sec + b.timestamp.tv_usec * 1e-6;  // CLOCK_MONOTONIC, as nowSec
        double stamp = ts > 0 ? ts : ready;
        if (lastStamp_ > 0) {  // the frame period: consecutive stamps, missed frames left out
            double d = stamp - lastStamp_;
            if (d > 0.004 && d < 0.25 && (period_ == 0 || d < period_ * 1.5))
                period_ = period_ == 0 ? d : period_ * 0.9 + d * 0.1;
        }
        lastStamp_ = stamp;
        if (period_ == 0) return 0;
        if (ts > 0 && std::abs(ready - ts) < 1.0) {
            double lag = ready - ts;
            lagAvg_ = lagAvg_ < 0 ? lag : lagAvg_ * 0.9 + lag * 0.1;
            bool sof = lagAvg_ > period_ * (!stampNoted_ ? 0.5 : stampIsStart_ ? 0.4 : 0.6);  // with hysteresis
            if (++stamped_ >= 30 && (sof != stampIsStart_ || !stampNoted_)) {
                stampIsStart_ = sof;
                stampNoted_ = true;
            }
            // and a frame can't be ready before it's all arrived (stamps from the future are wrong)
            return std::min(sof ? ts : ts - period_, ready - period_ * 0.9);
        }
        return ready - period_;
    }

    void stream() {
        int frames = 0;
        double fpsStart = nowSec(), lastFrame = fpsStart;
        lastStamp_ = period_ = 0;
        lagAvg_ = -1;
        stamped_ = 0;
        while (!g_quit) {
            pollfd p[2] = {{fd_, POLLIN | POLLPRI, 0}, {sub_, POLLPRI, 0}};
            int r = poll(p, sub_ >= 0 ? 2 : 1, 200);
            double now = nowSec();
            if (now - fpsStart >= 1.0) {
                std::lock_guard<std::mutex> l(g_input.m);
                g_input.fps = frames / (now - fpsStart);
                frames = 0;
                fpsStart = now;
            }
            if (now - lastFrame > kRestartAfter) {  // signal lost or changed without an event
                fail("no frames for " + std::to_string(int(kRestartAfter)) + " s: restarting capture");
                retryDelay_ = hdmi_ ? 0.2 : 1.0;
                return;
            }
            if (r < 0 && errno != EINTR) return;
            if (r <= 0) continue;
            if (((p[0].revents & POLLPRI) && sourceChanged(fd_)) ||
                (sub_ >= 0 && (p[1].revents & POLLPRI) && sourceChanged(sub_))) {
                logMsg("%s: HDMI source changed: restarting capture", o_.device.c_str());
                retryDelay_ = 0.2;
                return;
            }
            if (!(p[0].revents & (POLLIN | POLLERR))) continue;

            v4l2_buffer b{};
            b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            b.memory = V4L2_MEMORY_MMAP;
            if (xioctl(fd_, VIDIOC_DQBUF, &b) < 0) {
                if (errno == EAGAIN) continue;
                fail(std::string("capture stopped: ") + strerror(errno));
                return;
            }
            bool good = !(b.flags & V4L2_BUF_FLAG_ERROR);
            double start = frameStart(b);
            size_t used = b.bytesused ? b.bytesused : bufs_[b.index].len;
            if (!g_movieActive) {  // (while a movie plays, the input is only watched)
                good = good && convert((const uint8_t*)bufs_[b.index].p, used);
                q_.back().t = start;
                if (good) q_.publish();
            }
            if (!queue(b.index)) return;
            if (good) {
                frames++;
                lastFrame = now;
                g_input.lastFrame = now;
                if (!lastError_.empty()) {
                    lastError_.clear();
                    std::lock_guard<std::mutex> l(g_input.m);
                    g_input.error.clear();
                }
            }
        }
    }

    const Options& o_;
    FrameQueue& q_;
    int fd_ = -1;
    int sub_ = -1;           // the HDMI bridge's subdev node (media-controller drivers), else -1
    bool hdmi_ = false;      // the input is an HDMI bridge with DV timings
    bool edidDone_ = false;  // the EDID is set once per run
    bool streaming_ = false;
    std::string hdmiTimings_;
    v4l2_format fmt_{};
    const FormatInfo* info_ = nullptr;
    std::vector<Buf> bufs_;
    tjhandle tj_ = nullptr;
    bool bt709_ = true, fullRange_ = false;
    double retryDelay_ = 1.0;
    std::string lastError_, lastOpened_;
    double lastStamp_ = 0, period_ = 0, lagAvg_ = -1;  // frameStart's estimates, per session
    bool stampIsStart_ = false, stampNoted_ = false;
    int stamped_ = 0;
};

// ---------------------------------------------------------------------------------------------
// Movies: an uploaded movie file plays in place of the input, looping until it's stopped
//
// Uploads are kept in the movies folder (--movies). A decode thread reads the chosen file with
// FFmpeg (in hardware where the Raspberry Pi has a decoder for it, as in grid-live) and hands each
// picture to the processing thread at the movie's own frame rate, through a FrameQueue of its own.
// As with the live input, pictures that arrive while one is still being bent are skipped, so the
// movie keeps its speed however long the effects take. At the end of the file it starts again.
// While a movie plays, the capture keeps running (so switching back is instant) but its frames
// are dropped.

static std::string avErr(int e) {
    char b[AV_ERROR_MAX_STRING_SIZE] = {};
    av_strerror(e, b, sizeof b);
    return b;
}

// One open movie file: demuxer and decoder
struct MovieFile {
    AVFormatContext* fmt = nullptr;
    AVCodecContext* dec = nullptr;
    AVBufferRef* hw = nullptr;
    int stream = -1;
    const AVCodec* decCodec = nullptr;  // the decoder in use, and whether it uses the DRM hwaccel
    bool decDrm = false;
    std::string codec, decoder;
    bool hardware = false;
    int w = 0, h = 0;
    double fps = 30, duration = 0;
    ~MovieFile() {
        avcodec_free_context(&dec);
        avformat_close_input(&fmt);
        av_buffer_unref(&hw);
    }
};

// The DRM hwaccel (HEVC on the Pi): its own buffers, copied out after decoding
static AVPixelFormat preferDrmPrime(AVCodecContext*, const AVPixelFormat* fmts) {
    for (const AVPixelFormat* p = fmts; *p != AV_PIX_FMT_NONE; p++)
        if (*p == AV_PIX_FMT_DRM_PRIME) return *p;
    for (const AVPixelFormat* p = fmts; *p != AV_PIX_FMT_NONE; p++)
        if (!(av_pix_fmt_desc_get(*p)->flags & AV_PIX_FMT_FLAG_HWACCEL)) return *p;
    return fmts[0];
}

// The Pi 4's H.264 decoder (V4L2): pictures in ordinary memory, which the effects need anyway
static AVPixelFormat preferSoftware(AVCodecContext*, const AVPixelFormat* fmts) {
    for (const AVPixelFormat* p = fmts; *p != AV_PIX_FMT_NONE; p++)
        if (!(av_pix_fmt_desc_get(*p)->flags & AV_PIX_FMT_FLAG_HWACCEL)) return *p;
    return fmts[0];
}

// Open the file's container and find its video. With full, read ahead to learn every stream's
// details (needed the first time; a loop only needs this for formats without a header).
static AVFormatContext* openDemuxer(const std::string& path, AVIOInterruptCB interrupt, bool full, int& stream,
                                    std::string& err) {
    AVFormatContext* f = avformat_alloc_context();
    f->interrupt_callback = interrupt;
    int r = avformat_open_input(&f, path.c_str(), nullptr, nullptr);
    if (r < 0) {  // avformat_open_input frees the context on failure
        err = "can't open the file (" + avErr(r) + ")";
        return nullptr;
    }
    if ((full || (f->ctx_flags & AVFMTCTX_NOHEADER)) && (r = avformat_find_stream_info(f, nullptr)) < 0) {
        err = "can't read the file (" + avErr(r) + ")";
        avformat_close_input(&f);
        return nullptr;
    }
    stream = av_find_best_stream(f, AVMEDIA_TYPE_VIDEO, -1, -1, nullptr, 0);
    if (stream < 0 || (f->streams[stream]->disposition & AV_DISPOSITION_ATTACHED_PIC)) {
        err = "there's no video in this file";
        avformat_close_input(&f);
        return nullptr;
    }
    for (unsigned i = 0; i < f->nb_streams; i++)  // only the video is read (there's no sound)
        if (int(i) != stream) f->streams[i]->discard = AVDISCARD_ALL;
    return f;
}

// A decoder for the file's video with the given codec (drm: through the DRM hwaccel)
static AVCodecContext* openDecoder(MovieFile& m, const AVCodec* codec, bool drm) {
    const AVStream* st = m.fmt->streams[m.stream];
    AVCodecContext* d = avcodec_alloc_context3(codec);
    avcodec_parameters_to_context(d, st->codecpar);
    d->pkt_timebase = st->time_base;
    if (drm) {
        if (!m.hw && av_hwdevice_ctx_create(&m.hw, AV_HWDEVICE_TYPE_DRM, nullptr, nullptr, 0) < 0) {
            avcodec_free_context(&d);
            return nullptr;
        }
        d->hw_device_ctx = av_buffer_ref(m.hw);
        d->get_format = preferDrmPrime;
    } else if (codec->capabilities & AV_CODEC_CAP_HARDWARE) {
        d->get_format = preferSoftware;
    } else {
        d->thread_count = 2;  // the effects want the rest of the cores
        d->thread_type = FF_THREAD_FRAME | FF_THREAD_SLICE;
    }
    if (avcodec_open2(d, codec, nullptr) < 0) avcodec_free_context(&d);
    return d;
}

// Back to the very start of the file for the next loop: the file opened again (seeking by time
// can land past the stream headers some formats need, losing the first pictures) and a fresh
// decoder (some hardware decoders lose the last pictures of each loop after a flush)
static bool restartMovieFile(MovieFile& m, const std::string& path, AVIOInterruptCB interrupt, std::string& err) {
    int stream = -1;
    AVFormatContext* f = openDemuxer(path, interrupt, false, stream, err);
    if (!f) return false;
    AVCodecContext* d = nullptr;
    std::swap(m.fmt, f);
    m.stream = stream;
    if (!(d = openDecoder(m, m.decCodec, m.decDrm))) {
        std::swap(m.fmt, f);
        avformat_close_input(&f);
        err = "can't restart the decoder";
        return false;
    }
    avformat_close_input(&f);
    avcodec_free_context(&m.dec);
    m.dec = d;
    return true;
}

// Open a movie and a decoder for its video: hardware first where the Pi has one that suits the
// file, then FFmpeg's own. interrupt: lets a blocked read give up (when stopping).
static std::unique_ptr<MovieFile> openMovieFile(const std::string& path, bool allowHw, AVIOInterruptCB interrupt,
                                                std::string& err) {
    auto m = std::make_unique<MovieFile>();
    if (!(m->fmt = openDemuxer(path, interrupt, true, m->stream, err))) return nullptr;
    AVStream* st = m->fmt->streams[m->stream];
    const AVCodecParameters* par = st->codecpar;
    m->codec = avcodec_get_name(par->codec_id);
    m->w = par->width;
    m->h = par->height;
    if (m->w < 16 || m->h < 16 || m->w > 4096 || m->h > 4096) {
        err = "the video is " + std::to_string(m->w) + "x" + std::to_string(m->h) + "; up to 4096x4096 plays";
        return nullptr;
    }
    AVRational rate = st->avg_frame_rate.num && st->avg_frame_rate.den ? st->avg_frame_rate : st->r_frame_rate;
    if (rate.num > 0 && rate.den > 0 && av_q2d(rate) >= 1 && av_q2d(rate) <= 240) m->fps = av_q2d(rate);
    if (m->fmt->duration > 0) m->duration = m->fmt->duration / double(AV_TIME_BASE);

    struct Try {
        const AVCodec* codec;
        bool drm;
    };
    std::vector<Try> tries;
    bool eightBit420 = par->format == AV_PIX_FMT_YUV420P || par->format == AV_PIX_FMT_YUVJ420P || par->format < 0;
    if (allowHw && par->codec_id == AV_CODEC_ID_H264 && m->w <= 1920 && m->h <= 1088 && eightBit420)
        if (const AVCodec* c = avcodec_find_decoder_by_name("h264_v4l2m2m")) tries.push_back({c, false});
    const AVCodec* sw = avcodec_find_decoder(par->codec_id);
    if (allowHw && sw && par->codec_id == AV_CODEC_ID_HEVC && access("/dev/video19", F_OK) == 0)
        tries.push_back({sw, true});  // the Pi's HEVC decoder
    if (sw) tries.push_back({sw, false});
    if (tries.empty()) {
        err = "can't decode " + m->codec + " video";
        return nullptr;
    }
    for (const Try& t : tries) {
        // A hardware decoder that isn't there is expected (e.g. not on a Pi): FFmpeg needn't say so
        bool probe = t.drm || (t.codec->capabilities & AV_CODEC_CAP_HARDWARE);
        int level = av_log_get_level();
        if (probe) av_log_set_level(AV_LOG_FATAL);
        AVCodecContext* d = openDecoder(*m, t.codec, t.drm);
        if (probe) av_log_set_level(level);
        if (d) {
            m->dec = d;
            m->decCodec = t.codec;
            m->decDrm = t.drm;
            m->decoder = t.drm ? std::string(t.codec->name) + " (drm)" : t.codec->name;
            m->hardware = t.drm || (t.codec->capabilities & AV_CODEC_CAP_HARDWARE);
            return m;
        }
        av_buffer_unref(&m->hw);
    }
    err = "can't start a decoder for " + m->codec + " video";
    return nullptr;
}

// ---- The movies folder

static std::string g_moviesDir;

// A file name for an upload: no folders, no control characters, not hidden, at most 150 bytes
static std::string safeName(const std::string& in) {
    std::string n = in;
    size_t slash = n.find_last_of("/\\");
    if (slash != std::string::npos) n = n.substr(slash + 1);
    std::string out;
    for (unsigned char ch : n)
        if (ch >= 0x20 && ch != 0x7f) out += char(ch);
    while (!out.empty() && (out[0] == '.' || out[0] == ' ')) out.erase(0, 1);
    while (!out.empty() && (out.back() == ' ' || out.back() == '.')) out.pop_back();
    if (out.size() > 150) {
        std::string ext = std::filesystem::path(out).extension().string();
        if (ext.size() > 12) ext.clear();
        size_t cut = 150 - ext.size();
        while (cut > 0 && (static_cast<unsigned char>(out[cut]) & 0xC0) == 0x80) cut--;  // whole UTF-8 characters
        out = out.substr(0, cut) + ext;
    }
    return out;
}

// The path of a movie in the folder, if name is one (and only a plain name, no folders)
static std::optional<std::string> moviePath(const std::string& name) {
    if (name.empty() || safeName(name) != name) return std::nullopt;
    std::filesystem::path p = std::filesystem::path(g_moviesDir) / name;
    std::error_code ec;
    if (!std::filesystem::is_regular_file(p, ec)) return std::nullopt;
    return p.string();
}

static json listMovies() {
    namespace fs = std::filesystem;
    struct Entry {
        std::string name;
        uintmax_t size;
        int64_t modified;
    };
    std::vector<Entry> list;
    std::error_code ec;
    for (fs::directory_iterator it(g_moviesDir, ec), end; !ec && it != end; it.increment(ec)) {
        std::string name = it->path().filename().string();
        std::error_code ec2;
        if (name.empty() || name[0] == '.' || !it->is_regular_file(ec2)) continue;
        struct stat st {};
        if (stat(it->path().c_str(), &st) != 0) continue;
        list.push_back({name, uintmax_t(st.st_size), int64_t(st.st_mtime)});
    }
    std::sort(list.begin(), list.end(), [](const Entry& a, const Entry& b) { return a.name < b.name; });
    json movies = json::array();
    for (const auto& e : list) movies.push_back({{"name", e.name}, {"size", e.size}, {"modified", e.modified}});
    fs::space_info sp = fs::space(g_moviesDir, ec);
    return {{"movies", movies}, {"free", ec ? json(nullptr) : json(sp.available)}};
}

// ---- Playback

class Movie {
public:
    ~Movie() { stop(); }
    // Play a movie from the folder, replacing any movie. It's opened here first, so one that won't
    // play is reported and whatever was showing carries on.
    bool play(const std::string& name, std::string& err) {
        std::lock_guard<std::mutex> c(ctl_);
        auto path = moviePath(name);
        if (!path) {
            err = "no movie called \"" + name + "\"";
            return false;
        }
        auto file = openMovieFile(*path, true, {}, err);
        if (!file) return false;
        halt();
        {
            std::lock_guard<std::mutex> l(m_);
            name_ = name;
            error_.clear();
            quit_ = false;
            pos_ = loopLen_ = 0;
            loops_ = 0;
            setInfo(*file);
        }
        g_movieActive = true;
        thread_ = std::thread([this, p = *path, f = std::move(file)]() mutable { run(p, std::move(f)); });
        return true;
    }
    // Back to the live input
    void stop() {
        std::lock_guard<std::mutex> c(ctl_);
        halt();
        std::lock_guard<std::mutex> l(m_);
        name_.clear();
    }
    FrameQueue& queue() { return q_; }
    json status() {
        std::lock_guard<std::mutex> l(m_);
        if (name_.empty()) return nullptr;
        return {{"name", name_},
                {"codec", codec_},
                {"decoder", decoder_},
                {"hardware", hardware_},
                {"width", w_},
                {"height", h_},
                {"fps", std::round(fps_ * 100) / 100},
                {"duration", std::round((loopLen_ > 0 ? loopLen_ : duration_) * 10) / 10},
                {"position", std::round(pos_ * 10) / 10},
                {"loops", loops_}};
    }
    // Why the last movie stopped by itself, if it did (cleared by the next play)
    std::string error() {
        std::lock_guard<std::mutex> l(m_);
        return error_;
    }

private:
    void halt() {  // with ctl_ held
        {
            std::lock_guard<std::mutex> l(m_);
            quit_ = true;
        }
        cv_.notify_all();
        if (thread_.joinable()) thread_.join();
        g_movieActive = false;
    }

    void setInfo(const MovieFile& f) {  // with m_ held
        codec_ = f.codec;
        decoder_ = f.decoder;
        hardware_ = f.hardware;
        w_ = f.w;
        h_ = f.h;
        fps_ = f.fps;
        duration_ = f.duration;
    }

    bool quitting() {
        std::lock_guard<std::mutex> l(m_);
        return quit_;
    }

    // Wait, unless stopping; false when stopping
    bool waitFor(double seconds) {
        std::unique_lock<std::mutex> l(m_);
        return !cv_.wait_for(l, std::chrono::duration<double>(seconds), [&] { return quit_; });
    }

    // The movie can't go on: back to the live input, saying why
    void failed(const std::string& err);

    // A decoded picture -> the queue's next frame: 4:2:0 8-bit as it is, anything else converted
    static bool convert(AVFrame* src, AVFrame* tmp, SwsContext*& sws, Frame& f) {
        int w = src->width & ~1, h = src->height & ~1;
        if (w < 2 || h < 2) return false;
        f.w = w;
        f.h = h;
        switch (src->colorspace) {
            case AVCOL_SPC_BT709: case AVCOL_SPC_BT2020_NCL: case AVCOL_SPC_BT2020_CL: f.bt709 = true; break;
            case AVCOL_SPC_BT470BG: case AVCOL_SPC_SMPTE170M: case AVCOL_SPC_FCC: f.bt709 = false; break;
            default: f.bt709 = h >= 720;
        }
        f.fullRange = src->color_range == AVCOL_RANGE_JPEG || src->format == AV_PIX_FMT_YUVJ420P;
        f.sar = src->sample_aspect_ratio.num > 0 && src->sample_aspect_ratio.den > 0
                    ? std::clamp(av_q2d(src->sample_aspect_ratio), 0.25, 4.0)
                    : 1.0;
        if (av_pix_fmt_desc_get(AVPixelFormat(src->format))->flags & AV_PIX_FMT_FLAG_HWACCEL) {
            av_frame_unref(tmp);  // a hardware decoder's buffer: copied out
            if (av_hwframe_transfer_data(tmp, src, 0) < 0) return false;
            src = tmp;
        }
        f.stride = w;
        f.data.resize(size_t(w) * h * 3 / 2);
        uint8_t* y = f.data.data();
        uint8_t* u = y + size_t(w) * h;
        if (src->format == AV_PIX_FMT_YUV420P || src->format == AV_PIX_FMT_YUVJ420P) {
            f.fmt = PixFmt::YU12;
            av_image_copy_plane(y, w, src->data[0], src->linesize[0], w, h);
            av_image_copy_plane(u, w / 2, src->data[1], src->linesize[1], w / 2, h / 2);
            av_image_copy_plane(u + size_t(w / 2) * (h / 2), w / 2, src->data[2], src->linesize[2], w / 2, h / 2);
        } else if (src->format == AV_PIX_FMT_NV12) {
            f.fmt = PixFmt::NV12;
            av_image_copy_plane(y, w, src->data[0], src->linesize[0], w, h);
            av_image_copy_plane(u, w, src->data[1], src->linesize[1], w, h / 2);
        } else {
            f.fmt = PixFmt::YU12;
            sws = sws_getCachedContext(sws, src->width, src->height, AVPixelFormat(src->format), w, h,
                                       AV_PIX_FMT_YUV420P, SWS_BILINEAR, nullptr, nullptr, nullptr);
            if (!sws) return false;
            uint8_t* dst[4] = {y, u, u + size_t(w / 2) * (h / 2), nullptr};
            int lines[4] = {w, w / 2, w / 2, 0};
            sws_scale(sws, src->data, src->linesize, 0, src->height, dst, lines);
            f.fullRange = false;  // swscale writes limited range by default
        }
        return true;
    }

    void run(std::string path, std::unique_ptr<MovieFile> file) {
        AVPacket* pkt = av_packet_alloc();
        AVFrame* fr = av_frame_alloc();
        AVFrame* tmp = av_frame_alloc();
        SwsContext* sws = nullptr;
        AVIOInterruptCB interrupt{[](void* self) { return int(static_cast<Movie*>(self)->quitting()); }, this};
        double tb = av_q2d(file->fmt->streams[file->stream]->time_base);
        // Movie time across loops: t = (timestamp - first) * tb + loopOffset
        int64_t first = AV_NOPTS_VALUE;
        double loopOffset = 0, loopLen = 0, lastT = -1;
        int64_t frames = 0, loopStart = 0;
        double clock0 = -1;  // the wall-clock time of movie time 0
        bool logged = false;
        std::string why;  // set when the movie can't go on

        // Hand the picture in the queue's back frame on at its time; false when stopping
        auto deliver = [&](double t) {
            double now = nowSec();
            if (clock0 < 0) clock0 = now - t;
            double due = clock0 + t;
            if (due > now) {
                if (!waitFor(due - now)) return false;
            } else if (now - due > 0.25) {
                clock0 = now - t;  // decoding fell behind: carry on from here rather than rush
            }
            q_.back().t = nowSec();
            q_.publish();
            std::lock_guard<std::mutex> l(m_);
            pos_ = loopLen > 0 ? std::fmod(t, loopLen) : t;
            loops_ = loopLen > 0 ? int64_t(t / loopLen) : 0;
            return true;
        };
        // Hand on every picture the decoder has ready; false when stopping or broken
        auto receive = [&]() -> bool {
            while (true) {
                int r = avcodec_receive_frame(file->dec, fr);
                if (r == AVERROR(EAGAIN) || r == AVERROR_EOF) return true;
                if (r < 0) return false;
                bool ok = convert(fr, tmp, sws, q_.back());
                int64_t ts = fr->best_effort_timestamp;
                av_frame_unref(fr);
                if (!ok) return false;
                double t;
                if (ts == AV_NOPTS_VALUE) t = lastT + 1 / file->fps;
                else {
                    if (first == AV_NOPTS_VALUE) first = ts;
                    t = (ts - first) * tb + loopOffset;
                }
                t = lastT >= 0 ? std::max(t, lastT) : std::max(t, 0.0);
                lastT = t;
                frames++;
                if (!deliver(t)) return false;
            }
        };

        bool allowHw = true;
        while (!quitting() && why.empty()) {
            if (!file) {  // reopened in software after the hardware decoder failed
                std::string err;
                if (!(file = openMovieFile(path, allowHw, interrupt, err))) {
                    why = err;
                    break;
                }
                tb = av_q2d(file->fmt->streams[file->stream]->time_base);
                std::lock_guard<std::mutex> l(m_);
                setInfo(*file);
            }
            if (!logged) {
                logMsg("movie: %s (%s %dx%d, %.3g fps, %s decoder %s)", path.c_str(), file->codec.c_str(), file->w,
                       file->h, file->fps, file->hardware ? "hardware" : "software", file->decoder.c_str());
                logged = true;
            }
            int r = av_read_frame(file->fmt, pkt);
            if (r == AVERROR_EOF || (r < 0 && file->fmt->pb && avio_feof(file->fmt->pb))) {
                // End of the file: drain the decoder, then back to the start
                avcodec_send_packet(file->dec, nullptr);
                if (!receive()) {
                    if (!quitting()) why = "can't decode the end of the file";
                    break;
                }
                int64_t n = frames - loopStart;
                if (n == 0) {
                    why = "no pictures in this file";
                    break;
                }
                if (loopLen == 0) {
                    loopLen = lastT - loopOffset + 1 / file->fps;
                    std::lock_guard<std::mutex> l(m_);
                    loopLen_ = loopLen;
                }
                loopOffset += loopLen;
                loopStart = frames;
                first = AV_NOPTS_VALUE;
                std::string err;
                if (!restartMovieFile(*file, path, interrupt, err) && !quitting()) why = err;
                continue;
            }
            if (r < 0) {
                if (!quitting()) why = "can't read the file (" + avErr(r) + ")";
                break;
            }
            if (pkt->stream_index != file->stream) {
                av_packet_unref(pkt);
                continue;
            }
            r = avcodec_send_packet(file->dec, pkt);
            if (r == AVERROR(EAGAIN)) {  // the decoder is full: take pictures, then send again
                if (!receive()) goto broken;
                r = avcodec_send_packet(file->dec, pkt);
            }
            av_packet_unref(pkt);
            if (r < 0 && r != AVERROR_INVALIDDATA) goto broken;
            if (!receive()) goto broken;
            continue;
        broken:
            if (quitting()) break;
            if (file->hardware) {
                // Some files the hardware decoder can't handle: start again with FFmpeg's own
                logMsg("movie: the hardware decoder failed; switching to software decoding");
                allowHw = false;
                logged = false;
                file.reset();
                first = AV_NOPTS_VALUE;
                continue;
            }
            why = "can't decode this video";
        }
        sws_freeContext(sws);
        av_frame_free(&tmp);
        av_frame_free(&fr);
        av_packet_free(&pkt);
        if (!why.empty()) failed(why);
    }

    std::mutex ctl_;  // one play or stop at a time
    std::mutex m_;
    std::condition_variable cv_;
    std::thread thread_;
    FrameQueue q_;
    bool quit_ = false;
    std::string name_, error_, codec_, decoder_;
    bool hardware_ = false;
    int w_ = 0, h_ = 0;
    double fps_ = 0, duration_ = 0, pos_ = 0, loopLen_ = 0;
    int64_t loops_ = 0;
};

static Movie g_movie;

// Decode thread, as it ends: the input takes over again, and the page hears why
void Movie::failed(const std::string& err) {
    std::string name;
    {
        std::lock_guard<std::mutex> l(m_);
        name = name_;
        error_ = name + ": " + err;
        name_.clear();
    }
    g_movieActive = false;
    logMsg("movie: %s: %s; showing the input again", name.c_str(), err.c_str());
    std::lock_guard<std::mutex> l(g_state.m);
    if (g_state.movie == name) {
        g_state.movie.clear();
        changed();
    }
}

// ---------------------------------------------------------------------------------------------
// Processing: captured frame -> BMP pixels -> effect chain -> RGBA for the screen

// A processed frame. bmp is what batadender would have written after the header: 24-bit BGR, rows
// bottom to top, each padded to 4 bytes. rgba is the same picture for the GPU (also bottom row
// first, which is how OpenGL counts texture rows).
struct Processed {
    int w = 0, h = 0;
    size_t rowBytes = 0;
    std::vector<uint8_t> bmp, rgba;
    double t = 0;  // when the captured frame started arriving
    uint64_t seq = 0;
};

// The newest processed frame, for the screen and the control page
struct OutFrame {
    std::mutex m;
    std::shared_ptr<const Processed> frame;
    uint64_t seq = 0;
} g_out;

// YUV -> RGB in 16.16 fixed point, with limited-range expansion folded in (the same matrix as
// grid-live's shader)
struct Yuv {
    int ys, rv, gu, gv, bu, yoff;
};

static Yuv yuvCoeffs(bool bt709, bool full) {
    double kr = bt709 ? 0.2126 : 0.299, kb = bt709 ? 0.0722 : 0.114, kg = 1 - kr - kb;
    double ys = full ? 1.0 : 255.0 / 219.0, cs = full ? 1.0 : 255.0 / 224.0;
    auto fx16 = [](double v) { return int(std::lround(v * 65536)); };
    return {fx16(ys), fx16(2 * (1 - kr) * cs), fx16(-2 * kb * (1 - kb) / kg * cs), fx16(-2 * kr * (1 - kr) / kg * cs),
            fx16(2 * (1 - kb) * cs), full ? 0 : 16};
}

static inline uint8_t clamp8(int v) { return uint8_t(v < 0 ? 0 : v > 255 ? 255 : v); }

static inline void yuvToBgr(const Yuv& c, int y, int u, int v, uint8_t* o) {
    int yy = (y - c.yoff) * c.ys + 32768;
    u -= 128;
    v -= 128;
    o[0] = clamp8((yy + c.bu * u) >> 16);
    o[1] = clamp8((yy + c.gu * u + c.gv * v) >> 16);
    o[2] = clamp8((yy + c.rv * v) >> 16);
}

// A captured frame -> BMP pixels at w x h (each output pixel takes the source pixel under its centre)
static void frameToBmp(const Frame& f, Processed& p, fx::ThreadPool& pool) {
    const int w = p.w, h = p.h;
    std::vector<int> xs(static_cast<size_t>(w));
    for (int x = 0; x < w; x++) xs[size_t(x)] = int((2LL * x + 1) * f.w / (2LL * w));
    const Yuv c = yuvCoeffs(f.bt709, f.fullRange);
    const uint8_t* base = f.data.data();
    int parts = std::min(h, pool.size() * 4);
    pool.run(parts, [&](int t) {
        for (int yo = h * t / parts; yo < h * (t + 1) / parts; yo++) {
            int sy = int((2LL * yo + 1) * f.h / (2LL * h));
            const uint8_t* row = base + size_t(sy) * size_t(f.stride);
            uint8_t* o = p.bmp.data() + size_t(h - 1 - yo) * p.rowBytes;  // BMP rows go bottom up
            switch (f.fmt) {
                case PixFmt::YUYV:
                    for (int x = 0; x < w; x++) {
                        int sx = xs[size_t(x)];
                        const uint8_t* q = row + (sx & ~1) * 2;
                        yuvToBgr(c, q[(sx & 1) * 2], q[1], q[3], o + 3 * x);
                    }
                    break;
                case PixFmt::UYVY:
                    for (int x = 0; x < w; x++) {
                        int sx = xs[size_t(x)];
                        const uint8_t* q = row + (sx & ~1) * 2;
                        yuvToBgr(c, q[1 + (sx & 1) * 2], q[0], q[2], o + 3 * x);
                    }
                    break;
                case PixFmt::NV12: {
                    const uint8_t* uv = base + size_t(f.stride) * f.h + size_t(sy / 2) * f.stride;
                    for (int x = 0; x < w; x++) {
                        int sx = xs[size_t(x)];
                        yuvToBgr(c, row[sx], uv[sx & ~1], uv[(sx & ~1) + 1], o + 3 * x);
                    }
                    break;
                }
                case PixFmt::YU12: {
                    size_t cs = size_t(f.stride / 2);
                    const uint8_t* u = base + size_t(f.stride) * f.h + size_t(sy / 2) * cs;
                    const uint8_t* v = u + cs * size_t(f.h / 2);
                    for (int x = 0; x < w; x++) {
                        int sx = xs[size_t(x)];
                        yuvToBgr(c, row[sx], u[sx / 2], v[sx / 2], o + 3 * x);
                    }
                    break;
                }
                case PixFmt::RGB24:
                case PixFmt::RGBX: {
                    int bpp = f.fmt == PixFmt::RGB24 ? 3 : 4;
                    for (int x = 0; x < w; x++) {
                        const uint8_t* q = row + xs[size_t(x)] * bpp;
                        o[3 * x] = q[2];
                        o[3 * x + 1] = q[1];
                        o[3 * x + 2] = q[0];
                    }
                    break;
                }
                case PixFmt::BGR24:
                    for (int x = 0; x < w; x++) memcpy(o + 3 * x, row + xs[size_t(x)] * 3, 3);
                    break;
                case PixFmt::None: break;
            }
            memset(o + 3 * w, 0, p.rowBytes - 3 * size_t(w));  // row padding
        }
    });
}

static void bmpToRgba(Processed& p, fx::ThreadPool& pool) {
    int parts = std::min(p.h, pool.size() * 4);
    pool.run(parts, [&](int t) {
        for (int y = p.h * t / parts; y < p.h * (t + 1) / parts; y++) {
            const uint8_t* s = p.bmp.data() + size_t(y) * p.rowBytes;
            uint8_t* d = p.rgba.data() + size_t(y) * p.w * 4;
            for (int x = 0; x < p.w; x++, s += 3, d += 4) {
                d[0] = s[2];
                d[1] = s[1];
                d[2] = s[0];
                d[3] = 255;
            }
        }
    });
}

// The processing size for an input: the settings' width (never more than the input's), the
// height keeping the input's shape (non-square pixels made square)
static void processingSize(int inW, int inH, double sar, int want, int& w, int& h) {
    int dispW = std::max(2, int(std::lround(inW * sar)));
    w = want > 0 && want < dispW ? want : dispW;
    h = std::max(1, int(std::lround(double(inH) * w / dispW)));
}

static void processLoop(FrameQueue& capQ, fx::ThreadPool& pool) {
    fx::Engine engine;
    uint64_t version = 0;
    Settings settings;
    std::vector<std::shared_ptr<Processed>> recycled;  // frames to reuse once nothing else holds them
    std::vector<uint8_t> scratch;
    uint64_t seq = 0;
    int frames = 0;
    double rateStart = nowSec(), busy = 0;
    {
        std::lock_guard<std::mutex> l(g_proc.m);
        g_proc.threads = pool.size();
    }
    while (!g_quit) {
        FrameQueue& q = g_movieActive ? g_movie.queue() : capQ;
        const Frame* f = q.take(0.1);
        double now = nowSec();
        if (now - rateStart >= 1.0) {
            std::lock_guard<std::mutex> l(g_proc.m);
            g_proc.fps = frames / (now - rateStart);
            g_proc.ms = frames ? 1000 * busy / frames : 0;
            frames = 0;
            busy = 0;
            rateStart = now;
        }
        if (!f || f->w < 2 || f->h < 2 || f->fmt == PixFmt::None) continue;
        if (f->t > 0 && now - f->t > 1.0) continue;  // left over from before the source changed
        g_sourceFrame = now;
        double t0 = nowSec();
        {
            std::lock_guard<std::mutex> l(g_state.m);
            if (g_state.version != version) {
                version = g_state.version;
                settings = g_state.settings;
                engine.setChain(g_state.chain, settings.dither);
            }
        }
        std::shared_ptr<Processed> p;
        for (auto& r : recycled)
            if (r.use_count() == 1) {
                std::atomic_thread_fence(std::memory_order_acquire);  // whoever let it go is done reading
                p = r;
                break;
            }
        if (!p) {
            recycled.push_back(std::make_shared<Processed>());
            p = recycled.back();
        }
        processingSize(f->w, f->h, f->sar, settings.width, p->w, p->h);
        p->rowBytes = (size_t(p->w) * 3 + 3) & ~size_t(3);
        size_t n = p->rowBytes * size_t(p->h);
        scratch.resize(n);
        p->bmp.resize(n);
        p->rgba.resize(size_t(p->w) * p->h * 4);
        Processed in{};  // frameToBmp's target: the scratch buffer, as the effects can't work in place
        in.w = p->w;
        in.h = p->h;
        in.rowBytes = p->rowBytes;
        in.bmp.swap(scratch);
        frameToBmp(*f, in, pool);
        engine.process(in.bmp.data(), n, kBmpHeader, p->bmp.data(), n, pool, ++seq);
        in.bmp.swap(scratch);
        bmpToRgba(*p, pool);
        p->t = f->t;
        p->seq = seq;
        {
            std::lock_guard<std::mutex> l(g_out.m);
            g_out.frame = p;
            g_out.seq = seq;
        }
        {
            std::lock_guard<std::mutex> l(g_proc.m);
            g_proc.w = p->w;
            g_proc.h = p->h;
        }
        frames++;
        g_procSeconds = nowSec() - t0;
        busy += g_procSeconds;
    }
}

// ---------------------------------------------------------------------------------------------
// Rendering (OpenGL ES 3.0: the Raspberry Pi 4 and 5 and desktop GPUs)

static void glesHints(int api) {
    glfwWindowHint(GLFW_CLIENT_API, GLFW_OPENGL_ES_API);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
    glfwWindowHint(GLFW_CONTEXT_CREATION_API, api);
}

#define GLSL_HEADER "#version 300 es\nprecision highp float;\nprecision highp int;\nprecision highp sampler2D;\n"

// One triangle over the viewport; texture row 0 (the frame's bottom row) at the bottom
static const char* kVS = GLSL_HEADER R"(
out vec2 vUv;
void main() {
    vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
    vUv = p;
    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
)";

static const char* kFS = GLSL_HEADER R"(
in vec2 vUv;
uniform sampler2D uImage;
out vec4 oColor;
void main() {
    oColor = vec4(texture(uImage, vUv).rgb, 1.0);
}
)";

static GLuint compileShader(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[2048];
        glGetShaderInfoLog(s, sizeof log, nullptr, log);
        logMsg("shader compile failed: %s", log);
        exit(1);
    }
    return s;
}

static GLuint linkProgram(const char* vs, const char* fs) {
    GLuint p = glCreateProgram(), v = compileShader(GL_VERTEX_SHADER, vs), f = compileShader(GL_FRAGMENT_SHADER, fs);
    glAttachShader(p, v);
    glAttachShader(p, f);
    glLinkProgram(p);
    GLint ok;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[2048];
        glGetProgramInfoLog(p, sizeof log, nullptr, log);
        logMsg("shader link failed: %s", log);
        exit(1);
    }
    glDeleteShader(v);
    glDeleteShader(f);
    return p;
}

class Renderer {
public:
    void init() {
        prog_ = linkProgram(kVS, kFS);
        glUseProgram(prog_);
        glUniform1i(glGetUniformLocation(prog_, "uImage"), 0);
        glGenVertexArrays(1, &vao_);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    }

    // Alternates between two textures, so writing a frame never waits for the GPU to finish
    // drawing the last one (matters on the Pi's tiled GPU)
    void upload(const Processed& p) {
        if (p.w != w_ || p.h != h_) {
            glDeleteTextures(2, tex_);
            glGenTextures(2, tex_);
            for (GLuint t : tex_) {
                glBindTexture(GL_TEXTURE_2D, t);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, p.w, p.h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            }
            filter_[0] = filter_[1] = 0;
            w_ = p.w;
            h_ = p.h;
            logMsg("processed frames: %dx%d", w_, h_);
        }
        cur_ ^= 1;
        glBindTexture(GL_TEXTURE_2D, tex_[cur_]);
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, p.w, p.h, GL_RGBA, GL_UNSIGNED_BYTE, p.rgba.data());
        have_ = true;
    }

    void clear() { have_ = false; }

    // The picture fitted to the screen (black bars where the shapes differ); smooth or sharp pixels
    void draw(int fbW, int fbH, bool show, bool smooth) {
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(0, 0, fbW, fbH);
        glClearColor(0, 0, 0, 1);
        glClear(GL_COLOR_BUFFER_BIT);
        if (!show || !have_) return;
        double s = std::min(double(fbW) / w_, double(fbH) / h_);
        int vw = int(std::lround(w_ * s)), vh = int(std::lround(h_ * s));
        glViewport((fbW - vw) / 2, (fbH - vh) / 2, vw, vh);
        glUseProgram(prog_);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, tex_[cur_]);
        GLint f = smooth ? GL_LINEAR : GL_NEAREST;
        if (filter_[cur_] != f) {
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, f);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, f);
            filter_[cur_] = f;
        }
        glBindVertexArray(vao_);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        glBindVertexArray(0);
    }

private:
    GLuint prog_ = 0, vao_ = 0, tex_[2] = {0, 0};
    GLint filter_[2] = {0, 0};
    int cur_ = 0, w_ = 0, h_ = 0;
    bool have_ = false;
};

// ---------------------------------------------------------------------------------------------
// State: the effect chain and settings, kept across restarts

static json settingsJson(const Settings& s) {
    return {{"width", s.width}, {"smooth", s.smooth}, {"dither", s.dither}};
}

static bool parseSettings(const ijson& j, Settings& s, std::string& err) {
    if (!j.is_object()) {
        err = "settings are a JSON object";
        return false;
    }
    if (j.contains("width")) {
        if (!j["width"].is_number_integer() || j["width"].get<int>() < 0 || j["width"].get<int>() > 7680) {
            err = "width: 0 (the input's own size) or a width in pixels";
            return false;
        }
        s.width = j["width"].get<int>();
        if (s.width > 0 && s.width < 16) s.width = 16;
    }
    for (const char* k : {"smooth", "dither"}) {
        if (!j.contains(k)) continue;
        if (!j[k].is_boolean()) {
            err = std::string(k) + ": true or false";
            return false;
        }
        (std::string(k) == "smooth" ? s.smooth : s.dither) = j[k].get<bool>();
    }
    return true;
}

static std::vector<std::string> problemsFor(const fx::Chain& c) {
    fx::Engine e;
    e.setChain(c, true);
    return e.problems();
}

static void saveState(const std::string& path) {
    json j;
    {
        std::lock_guard<std::mutex> l(g_state.m);
        if (!g_state.dirty) return;
        g_state.dirty = false;
        j = {{"chain", fx::chainToJson(g_state.chain)},
             {"settings", settingsJson(g_state.settings)},
             {"movie", g_state.movie.empty() ? json(nullptr) : json(g_state.movie)}};
    }
    std::error_code ec;
    std::filesystem::create_directories(std::filesystem::path(path).parent_path(), ec);
    std::string tmp = path + ".tmp";
    {
        std::ofstream f(tmp);
        if (!(f << j.dump(2) << '\n')) {
            logMsg("couldn't save the effect chain to %s", path.c_str());
            return;
        }
    }
    if (rename(tmp.c_str(), path.c_str()) != 0) logMsg("couldn't save the effect chain to %s", path.c_str());
}

static void loadState(const std::string& path) {
    std::ifstream f(path);
    if (!f) {
        logMsg("no saved effect chain at %s: starting with batadender's default (one Echo)", path.c_str());
        std::lock_guard<std::mutex> l(g_state.m);
        g_state.problems = problemsFor(g_state.chain);
        return;
    }
    std::stringstream ss;
    ss << f.rdbuf();
    ijson j = ijson::parse(ss.str(), nullptr, false);
    fx::Chain chain;
    Settings settings;
    std::string err;
    if (j.is_discarded()) err = "invalid JSON";
    else if (!j.is_object()) err = "not an object";
    else if (j.contains("chain") && !fx::chainFromJson(j["chain"], chain, err)) {
    } else if (j.contains("settings") && !parseSettings(j["settings"], settings, err)) {
    } else if (j.contains("movie") && !j["movie"].is_null() && !j["movie"].is_string()) {
        err = "movie: a file name or null";
    }
    std::lock_guard<std::mutex> l(g_state.m);
    if (!err.empty()) {
        logMsg("ignoring %s: %s", path.c_str(), err.c_str());
    } else {
        if (j.contains("chain")) g_state.chain = chain;
        g_state.settings = settings;
        g_state.movie = j.contains("movie") && j["movie"].is_string() ? j["movie"].get<std::string>() : "";
        logMsg("loaded the effect chain from %s: %zu effects", path.c_str(), g_state.chain.size());
    }
    g_state.problems = problemsFor(g_state.chain);
    g_state.version++;
}

// ---------------------------------------------------------------------------------------------
// HTTP: the control page and its API
//
//   GET  /                 the control page
//   GET  /api/schema       the effects and their parameters (names, labels, ranges, defaults)
//   GET  /api/state        {"version", "chain", "problems", "settings", "status"}
//   PUT  /api/chain        body: an effect chain in batadender's format -> the new state
//   PUT  /api/settings     body: {"width": 0 or pixels, "smooth": bool, "dither": bool}, any of
//                          them -> the new state
//   PUT  /api/source       body: {"movie": a movie's name, or null for the live input}
//   GET  /api/movies       {"movies": [{"name", "size", "modified"}], "free": bytes}
//   PUT  /api/movies/NAME  body: a movie file, saved in the movies folder (as NAME, or NAME (2)
//                          etc. if taken) once FFmpeg can read it -> {"name", "codec", ...}
//   DELETE /api/movies/NAME
//   GET  /api/preview.jpg  the output now, at most 640 pixels wide
//   GET  /api/frame.bmp    the output now as a BMP file, at the processing size
//   GET  /status           the status alone: source, input, movie, processing, output

static json statusJson() {
    json in, proc, out;
    {
        std::lock_guard<std::mutex> l(g_input.m);
        in = {{"device", g_input.device}, {"streaming", g_input.streaming}, {"format", g_input.format},
              {"width", g_input.w},       {"height", g_input.h},           {"fps", std::round(g_input.fps * 10) / 10},
              {"error", g_input.error},   {"hdmi", g_input.hdmi}};
    }
    in["signal"] = nowSec() - g_input.lastFrame.load() < kSignalTimeout;
    {
        std::lock_guard<std::mutex> l(g_proc.m);
        proc = {{"width", g_proc.w},
                {"height", g_proc.h},
                {"fps", std::round(g_proc.fps * 10) / 10},
                {"ms", std::round(g_proc.ms * 10) / 10},
                {"threads", g_proc.threads}};
    }
    {
        std::lock_guard<std::mutex> l(g_output.m);
        out = {{"monitor", g_output.monitor}, {"width", g_output.w}, {"height", g_output.h},
               {"refresh", g_output.refresh}, {"fps", std::round(g_output.fps * 10) / 10}};
    }
    {
        std::lock_guard<std::mutex> l(g_latency.m);
        auto ms = [](double s) { return std::round(s * 10000) / 10; };
        out["latency"] = nullptr;
        if (nowSec() - g_latency.at < 2.5)
            out["latency"] = {{"ms", ms(g_latency.median)}, {"minMs", ms(g_latency.min)}, {"maxMs", ms(g_latency.max)},
                              {"samples", g_latency.samples}};
    }
    return {{"source", g_movieActive ? "movie" : "input"},
            {"input", in},
            {"movie", g_movie.status()},
            {"processing", proc},
            {"output", out}};
}

static json stateJson() {
    json j;
    {
        std::lock_guard<std::mutex> l(g_state.m);
        j = {{"version", g_state.version},
             {"chain", fx::chainToJson(g_state.chain)},
             {"problems", g_state.problems},
             {"settings", settingsJson(g_state.settings)},
             {"movie", g_state.movie.empty() ? json(nullptr) : json(g_state.movie)}};
    }
    j["movies"] = listMovies();
    j["movieError"] = g_movie.error();
    j["status"] = statusJson();
    return j;
}

static std::string dumpJson(const json& j) { return j.dump(-1, ' ', false, json::error_handler_t::replace); }

static std::shared_ptr<const Processed> latestFrame() {
    std::lock_guard<std::mutex> l(g_out.m);
    return g_out.frame;
}

// The frame as a BMP file: the 54-byte headers batadender's input would have, then the pixels
static std::string bmpFile(const Processed& p) {
    std::string s(kBmpHeader, '\0');
    auto put = [&](size_t at, uint32_t v, int bytes) {
        for (int i = 0; i < bytes; i++) s[at + size_t(i)] = char((v >> (8 * i)) & 0xff);
    };
    size_t image = p.bmp.size();
    s[0] = 'B';
    s[1] = 'M';
    put(2, uint32_t(kBmpHeader + image), 4);
    put(10, uint32_t(kBmpHeader), 4);
    put(14, 40, 4);  // BITMAPINFOHEADER
    put(18, uint32_t(p.w), 4);
    put(22, uint32_t(p.h), 4);  // positive: rows bottom up
    put(26, 1, 2);
    put(28, 24, 2);
    put(34, uint32_t(image), 4);
    put(38, 2835, 4);  // 72 dpi
    put(42, 2835, 4);
    s.append(reinterpret_cast<const char*>(p.bmp.data()), image);
    return s;
}

// The frame as a JPEG, at most maxW wide
static bool previewJpeg(const Processed& p, int maxW, std::string& out) {
    int w = std::min(p.w, maxW), h = std::max(1, int(std::lround(double(p.h) * w / p.w)));
    std::vector<uint8_t> rgb(size_t(w) * h * 3);
    for (int y = 0; y < h; y++) {
        int sy = int((2LL * y + 1) * p.h / (2LL * h));
        const uint8_t* s = p.bmp.data() + size_t(p.h - 1 - sy) * p.rowBytes;  // top row first
        uint8_t* d = rgb.data() + size_t(y) * w * 3;
        for (int x = 0; x < w; x++) {
            const uint8_t* q = s + 3 * int((2LL * x + 1) * p.w / (2LL * w));
            d[3 * x] = q[2];
            d[3 * x + 1] = q[1];
            d[3 * x + 2] = q[0];
        }
    }
    tjhandle tj = tjInitCompress();
    if (!tj) return false;
    unsigned char* jpeg = nullptr;
    unsigned long size = 0;
    bool ok = tjCompress2(tj, rgb.data(), w, w * 3, h, TJPF_RGB, &jpeg, &size, TJSAMP_420, 80, TJFLAG_FASTDCT) == 0;
    if (ok) out.assign(reinterpret_cast<const char*>(jpeg), size);
    tjFree(jpeg);
    tjDestroy(tj);
    return ok;
}

static std::string httpResponse(int code, const std::string& body, const char* type = "application/json",
                                const std::string& extra = "") {
    const char* reason = code == 200 ? "OK" : code == 204 ? "No Content" : code == 400 ? "Bad Request"
                       : code == 404 ? "Not Found" : code == 411 ? "Length Required" : code == 413 ? "Payload Too Large"
                       : code == 415 ? "Unsupported Media Type" : code == 503 ? "Service Unavailable"
                       : code == 507 ? "Insufficient Storage" : "Error";
    std::string r = "HTTP/1.1 " + std::to_string(code) + " " + reason +
                    "\r\n"
                    "Access-Control-Allow-Origin: *\r\n"
                    "Access-Control-Allow-Methods: GET, PUT, POST, DELETE, OPTIONS\r\n"
                    "Access-Control-Allow-Headers: Content-Type\r\n"
                    "Cache-Control: no-store\r\n"
                    "Connection: close\r\n" +
                    extra;
    if (code != 204) r += std::string("Content-Type: ") + type + "\r\nContent-Length: " + std::to_string(body.size()) + "\r\n";
    return r + "\r\n" + (code != 204 ? body : "");
}

static void sendAll(int fd, const std::string& s) {
    size_t off = 0;
    while (off < s.size()) {
        ssize_t n = send(fd, s.data() + off, s.size() - off, MSG_NOSIGNAL);
        if (n <= 0) return;
        off += size_t(n);
    }
}

static std::string errorResponse(int code, const std::string& msg) {
    return httpResponse(code, dumpJson({{"error", msg}}));
}

static std::string urlDecode(const std::string& s) {
    std::string r;
    for (size_t i = 0; i < s.size(); i++) {
        if (s[i] == '%' && i + 2 < s.size() && isxdigit((unsigned char)s[i + 1]) && isxdigit((unsigned char)s[i + 2])) {
            r += char(std::stoi(s.substr(i + 1, 2), nullptr, 16));
            i += 2;
        } else r += s[i];
    }
    return r;
}

static std::string megabytes(uintmax_t b) {
    char s[32];
    snprintf(s, sizeof s, "%.0f MB", double(b) / 1e6);
    return s;
}

// Receive up to n bytes, waiting at most idle seconds for some: 0 at the end of the stream, -1 on
// an error, a timeout or when quitting
static ssize_t recvSome(int c, char* buf, size_t n, double idle) {
    double start = nowSec();
    while (!g_quit) {
        pollfd p{c, POLLIN, 0};
        int r = poll(&p, 1, 250);
        if (r < 0 && errno != EINTR) return -1;
        if (r > 0) {
            ssize_t k = recv(c, buf, n, 0);
            if (k < 0 && (errno == EINTR || errno == EAGAIN)) continue;
            return k;
        }
        if (nowSec() - start > idle) return -1;
    }
    return -1;
}

// PUT /api/movies/NAME: the body goes straight to a hidden file in the movies folder, which takes
// the movie's name once FFmpeg has checked it can play it
static std::string handleUpload(int c, const std::string& rawName, int64_t length, const std::string& first) {
    namespace fs = std::filesystem;
    static std::atomic<unsigned> seq{0};
    std::string name = safeName(rawName);
    if (name.empty()) return errorResponse(400, "the movie needs a file name");
    if (length < 0) return errorResponse(411, "send the file with a Content-Length");
    if (length == 0) return errorResponse(400, "the file is empty");
    std::error_code ec;
    fs::create_directories(g_moviesDir, ec);
    fs::space_info sp = fs::space(g_moviesDir, ec);
    const uintmax_t reserve = 64u << 20;  // leave the disk some room
    if (!ec && uintmax_t(length) + reserve > sp.available)
        return errorResponse(507, "not enough space: " + megabytes(sp.available) + " free, and the movie is " +
                                      megabytes(uintmax_t(length)));
    std::string tmp = (fs::path(g_moviesDir) / (".upload-" + std::to_string(getpid()) + "-" +
                                                 std::to_string(seq++) + ".part")).string();
    int fd = open(tmp.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
    if (fd < 0) return errorResponse(500, "can't write to " + g_moviesDir + ": " + strerror(errno));
    logMsg("receiving movie %s (%s)", name.c_str(), megabytes(uintmax_t(length)).c_str());
    std::string fail;
    auto writeAll = [&](const char* p, size_t n) {
        while (n) {
            ssize_t w = write(fd, p, n);
            if (w < 0) {
                if (errno == EINTR) continue;
                fail = std::string("can't save it: ") + strerror(errno);
                return false;
            }
            p += w;
            n -= size_t(w);
        }
        return true;
    };
    int64_t got = std::min<int64_t>(int64_t(first.size()), length);
    bool ok = writeAll(first.data(), size_t(got));
    std::vector<char> buf(1 << 20);
    while (ok && got < length) {
        ssize_t n = recvSome(c, buf.data(), size_t(std::min<int64_t>(int64_t(buf.size()), length - got)), 30);
        if (n <= 0) {
            fail = g_quit ? "batadender-live stopped during the upload" : "the upload broke off";
            ok = false;
            break;
        }
        ok = writeAll(buf.data(), size_t(n));
        got += n;
    }
    if (close(fd) != 0 && ok) {
        fail = std::string("can't save it: ") + strerror(errno);
        ok = false;
    }
    if (!ok) {
        unlink(tmp.c_str());
        logMsg("movie %s: %s", name.c_str(), fail.c_str());
        return errorResponse(400, fail);
    }
    std::string err;
    auto file = openMovieFile(tmp, false, {}, err);  // software only: the hardware decoder may be busy
    if (!file) {
        unlink(tmp.c_str());
        logMsg("movie %s: not playable: %s", name.c_str(), err.c_str());
        return errorResponse(415, "this file won't play: " + err);
    }
    // Its name, or NAME (2) etc. if that's taken (link() won't replace a file, rename() would)
    fs::path stem = fs::path(name).stem(), ext = fs::path(name).extension();
    std::string final = name;
    for (int i = 2; link(tmp.c_str(), (fs::path(g_moviesDir) / final).c_str()) != 0; i++) {
        if (errno != EEXIST || i > 999) {
            unlink(tmp.c_str());
            return errorResponse(500, std::string("can't save it: ") + strerror(errno));
        }
        final = stem.string() + " (" + std::to_string(i) + ")" + ext.string();
    }
    unlink(tmp.c_str());
    logMsg("movie uploaded: %s (%s %dx%d, %.3g fps, %.1f s)", final.c_str(), file->codec.c_str(), file->w, file->h,
           file->fps, file->duration);
    return httpResponse(200, dumpJson({{"name", final},
                                       {"codec", file->codec},
                                       {"width", file->w},
                                       {"height", file->h},
                                       {"fps", std::round(file->fps * 100) / 100},
                                       {"duration", std::round(file->duration * 10) / 10}}));
}

static std::string handleRequest(const std::string& method, const std::string& path, const std::string& body) {
    auto error = errorResponse;
    bool put = method == "PUT" || method == "POST";
    if (method == "OPTIONS") return httpResponse(204, "");
    if (method == "GET" && (path == "/" || path == "/index.html"))
        return httpResponse(200, kPage, "text/html; charset=utf-8");
    if (method == "GET" && path == "/api/schema") return httpResponse(200, fx::schemaJson().dump());
    if (method == "GET" && path == "/api/state") return httpResponse(200, dumpJson(stateJson()));
    if (method == "GET" && path == "/status") return httpResponse(200, dumpJson(statusJson()));
    if (put && path == "/api/chain") {
        ijson j = ijson::parse(body, nullptr, false);
        if (j.is_discarded()) return error(400, "invalid JSON");
        fx::Chain c;
        std::string err;
        if (!fx::chainFromJson(j, c, err)) return error(400, err);
        auto problems = problemsFor(c);
        {
            std::lock_guard<std::mutex> l(g_state.m);
            g_state.chain = std::move(c);
            g_state.problems = std::move(problems);
            changed();
        }
        return httpResponse(200, dumpJson(stateJson()));
    }
    if (put && path == "/api/settings") {
        ijson j = ijson::parse(body, nullptr, false);
        if (j.is_discarded()) return error(400, "invalid JSON");
        std::string err;
        {
            std::lock_guard<std::mutex> l(g_state.m);
            Settings s = g_state.settings;
            if (!parseSettings(j, s, err)) return error(400, err);
            g_state.settings = s;
            changed();
        }
        return httpResponse(200, dumpJson(stateJson()));
    }
    if (put && path == "/api/source") {
        ijson j = ijson::parse(body, nullptr, false);
        if (j.is_discarded() || !j.is_object() || !j.contains("movie") || !(j["movie"].is_null() || j["movie"].is_string()))
            return error(400, "send {\"movie\": a movie's name, or null for the live input}");
        std::string name = j["movie"].is_string() ? j["movie"].get<std::string>() : "";
        if (name.empty()) {
            g_movie.stop();
            logMsg("showing the input");
        } else {
            std::string err;
            if (!g_movie.play(name, err)) return error(400, name + ": " + err);
        }
        {
            std::lock_guard<std::mutex> l(g_state.m);
            // (unless the movie has already given up, and the input taken over again)
            g_state.movie = name.empty() || g_movieActive ? name : "";
            changed();
        }
        return httpResponse(200, dumpJson(stateJson()));
    }
    if (method == "GET" && path == "/api/movies") return httpResponse(200, dumpJson(listMovies()));
    if (method == "DELETE" && path.rfind("/api/movies/", 0) == 0) {
        std::string name = urlDecode(path.substr(12));
        auto file = moviePath(name);
        if (!file) return error(404, "no movie called \"" + name + "\"");
        bool playing;
        {
            std::lock_guard<std::mutex> l(g_state.m);
            playing = g_state.movie == name;
        }
        if (playing) {
            g_movie.stop();
            std::lock_guard<std::mutex> l(g_state.m);
            g_state.movie.clear();
            changed();
        }
        if (unlink(file->c_str()) != 0) return error(500, std::string("can't delete it: ") + strerror(errno));
        logMsg("movie deleted: %s", name.c_str());
        return httpResponse(200, dumpJson(stateJson()));
    }
    if (method == "GET" && (path == "/api/preview.jpg" || path == "/api/frame.bmp")) {
        auto f = latestFrame();
        if (!f || !hasPicture()) return error(503, "no picture: no input signal");
        if (path == "/api/frame.bmp")
            return httpResponse(200, bmpFile(*f), "image/bmp",
                                "Content-Disposition: attachment; filename=\"batadender-live.bmp\"\r\n");
        std::string jpeg;
        if (!previewJpeg(*f, 640, jpeg)) return error(500, "couldn't make the preview");
        return httpResponse(200, jpeg, "image/jpeg");
    }
    return error(404, "not found");
}

static void handleClient(int c) {
    timeval tv{2, 0};
    setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    std::string req;
    char buf[8192];
    size_t hdrEnd;
    while ((hdrEnd = req.find("\r\n\r\n")) == std::string::npos) {
        if (req.size() > 32768) return sendAll(c, httpResponse(413, "{}"));
        ssize_t n = recv(c, buf, sizeof buf, 0);
        if (n <= 0) return;
        req.append(buf, size_t(n));
    }
    std::istringstream head(req.substr(0, hdrEnd));
    std::string method, target, line;
    head >> method >> target;
    std::getline(head, line);
    int64_t length = -1;
    while (std::getline(head, line)) {
        auto colon = line.find(':');
        if (colon == std::string::npos) continue;
        std::string name = line.substr(0, colon);
        for (auto& ch : name) ch = char(tolower((unsigned char)ch));
        if (name == "content-length") length = strtoll(line.c_str() + colon + 1, nullptr, 10);
    }
    std::string path = target.substr(0, target.find('?'));
    if (method == "PUT" && path.rfind("/api/movies/", 0) == 0)
        return sendAll(c, handleUpload(c, urlDecode(path.substr(12)), length, req.substr(hdrEnd + 4)));
    if (length > (1 << 20)) return sendAll(c, httpResponse(413, "{}"));
    if (length < 0) length = 0;
    std::string body = req.substr(hdrEnd + 4);
    while (int64_t(body.size()) < length) {
        ssize_t n = recv(c, buf, sizeof buf, 0);
        if (n <= 0) return;
        body.append(buf, size_t(n));
    }
    body.resize(size_t(length));
    sendAll(c, handleRequest(method, path, body));
}

// After the response: stop sending, and read what the client still sends for a moment before
// closing, so it gets the response instead of a reset (e.g. an upload refused before its end)
static void closeClient(int c) {
    shutdown(c, SHUT_WR);
    char buf[16384];
    double start = nowSec();
    while (nowSec() - start < 2.0 && recvSome(c, buf, sizeof buf, 1.0) > 0) {
    }
    close(c);
}

static std::atomic<int> g_clients{0};  // connections being served

static int openServer(const std::string& addr, int port) {
    int s = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in sa{};
    sa.sin_family = AF_INET;
    sa.sin_port = htons(uint16_t(port));
    if (inet_pton(AF_INET, addr.c_str(), &sa.sin_addr) != 1) {
        logMsg("bad --listen address %s", addr.c_str());
        close(s);
        return -1;
    }
    if (bind(s, (sockaddr*)&sa, sizeof sa) < 0 || listen(s, 16) < 0) {
        logMsg("can't listen on %s:%d: %s (is batadender-live already running?)", addr.c_str(), port, strerror(errno));
        close(s);
        return -1;
    }
    return s;
}

// Serves each connection on a thread of its own, and saves the state a second after it last
// changed (a slider being dragged changes it many times a second; the SD card needn't see every one)
static void serve(int s, const Options& o) {
    while (!g_quit) {
        pollfd p{s, POLLIN, 0};
        int r = poll(&p, 1, 250);
        bool due;
        {
            std::lock_guard<std::mutex> l(g_state.m);
            due = g_state.dirty && nowSec() - g_state.changedAt > 1.0;
        }
        if (due) saveState(o.statePath);
        if (r <= 0) continue;
        int c = accept4(s, nullptr, nullptr, SOCK_CLOEXEC);
        if (c < 0) continue;
        if (g_clients >= 32) {
            sendAll(c, errorResponse(503, "too many connections"));
            close(c);
            continue;
        }
        g_clients++;
        std::thread([c] {
            handleClient(c);
            closeClient(c);
            g_clients--;
        }).detach();
    }
    for (int i = 0; i < 100 && g_clients > 0; i++) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    saveState(o.statePath);
}

// ---------------------------------------------------------------------------------------------
// Display (grid-live's)
//
// Two ways to get the picture on the monitor, both giving the renderer an OpenGL ES 3.0 context:
//   - DesktopDisplay: a full-screen window under X11 or Wayland (GLFW)
//   - KmsDisplay: straight to the screen with no desktop running, e.g. Raspberry Pi OS Lite
//     (DRM/KMS for the display, GBM buffers, EGL for the context, page flips on vertical blank)

class Display {
public:
    virtual ~Display() = default;
    virtual void framebufferSize(int& w, int& h) = 0;
    // Show the frame just drawn. inputT: when the captured frame in it started arriving, if this
    // is its first showing (for the latency figure), else 0.
    virtual void present(double inputT) = 0;
    virtual bool closed() = 0;  // the user closed the window or pressed Esc/Q
};

static void setOutputStatus(const std::string& name, int refresh) {
    std::lock_guard<std::mutex> l(g_output.m);
    g_output.monitor = name;
    g_output.refresh = refresh;
}

class DesktopDisplay : public Display {
public:
    static std::unique_ptr<Display> open(const Options& o) {
        if (!init()) {
            logMsg("can't reach the desktop; to draw straight to the screen instead, use --kms");
            return nullptr;
        }
        GLFWmonitor* mon = pickMonitor(o.monitor);
        if (!mon) {
            if (o.monitor.empty()) logMsg("no monitors found");
            else logMsg("monitor \"%s\" not found; available:", o.monitor.c_str());
            list();
            return nullptr;
        }
        const GLFWvidmode* mode = glfwGetVideoMode(mon);
        glfwWindowHint(GLFW_AUTO_ICONIFY, GLFW_FALSE);  // stay up when you click on another monitor
        if (!o.windowed) {
            // Full screen at the monitor's current mode (no mode switch)
            glfwWindowHint(GLFW_RED_BITS, mode->redBits);
            glfwWindowHint(GLFW_GREEN_BITS, mode->greenBits);
            glfwWindowHint(GLFW_BLUE_BITS, mode->blueBits);
            glfwWindowHint(GLFW_REFRESH_RATE, mode->refreshRate);
        }
        GLFWwindow* win = nullptr;
        for (int api : {GLFW_NATIVE_CONTEXT_API, GLFW_EGL_CONTEXT_API}) {
            glesHints(api);
            win = o.windowed ? glfwCreateWindow(1280, 720, "batadender-live", nullptr, nullptr)
                             : glfwCreateWindow(mode->width, mode->height, "batadender-live", mon, nullptr);
            if (win) break;
            if (api == GLFW_NATIVE_CONTEXT_API) logMsg("retrying with EGL");
        }
        if (!win) {
            logMsg("couldn't open an OpenGL ES 3.0 window");
            glfwTerminate();
            return nullptr;
        }
        glfwMakeContextCurrent(win);
        glfwSwapInterval(o.vsync ? 1 : 0);
        if (!o.windowed) glfwSetInputMode(win, GLFW_CURSOR, GLFW_CURSOR_HIDDEN);
        glfwSetKeyCallback(win, [](GLFWwindow* w, int key, int, int action, int) {
            if (action == GLFW_PRESS && (key == GLFW_KEY_ESCAPE || key == GLFW_KEY_Q)) glfwSetWindowShouldClose(w, 1);
        });
        std::string name = o.windowed ? "window" : glfwGetMonitorName(mon);
        setOutputStatus(name, mode->refreshRate);
        int ww, wh;
        glfwGetWindowSize(win, &ww, &wh);
        logMsg("output: %s, %dx%d @ %d Hz, desktop (%s)", name.c_str(), ww, wh, mode->refreshRate,
               (const char*)glGetString(GL_RENDERER));
        auto d = std::make_unique<DesktopDisplay>();
        d->win_ = win;
        d->vsync_ = o.vsync;
        return d;
    }

    static bool list() {
        if (!init()) return false;
        int count = 0;
        GLFWmonitor** mons = glfwGetMonitors(&count);
        for (int i = 0; i < count; i++) {
            const GLFWvidmode* m = glfwGetVideoMode(mons[i]);
            int x, y;
            glfwGetMonitorPos(mons[i], &x, &y);
            printf("%d: %s  %dx%d @ %d Hz at (%d, %d)%s\n", i, glfwGetMonitorName(mons[i]), m->width, m->height,
                   m->refreshRate, x, y, i == 0 ? "  [primary]" : "");
        }
        if (count == 0) printf("no monitors found\n");
        return true;
    }

    ~DesktopDisplay() override {
        if (win_) glfwDestroyWindow(win_);
        glfwTerminate();
    }
    void framebufferSize(int& w, int& h) override { glfwGetFramebufferSize(win_, &w, &h); }
    void present(double inputT) override {
        glfwSwapBuffers(win_);
        if (inputT > 0 && vsync_) addLatency(nowSec() - inputT, nowSec());  // roughly: the desktop may show it later
        if (vsync_) glfwPollEvents();
        else glfwWaitEventsTimeout(0.001);
    }
    bool closed() override { return glfwWindowShouldClose(win_); }

private:
    static bool init() {
        glfwSetErrorCallback([](int code, const char* msg) { logMsg("GLFW error %d: %s", code, msg); });
        return glfwInit();
    }

    // Default: the first monitor named HDMI, else the first external one (GLFW lists the primary
    // monitor first), else the only one
    static GLFWmonitor* pickMonitor(const std::string& sel) {
        int count = 0;
        GLFWmonitor** mons = glfwGetMonitors(&count);
        if (count == 0) return nullptr;
        if (sel.empty()) {
            for (int i = 0; i < count; i++)
                if (upper(glfwGetMonitorName(mons[i])).find("HDMI") != std::string::npos) return mons[i];
            return mons[count > 1 ? 1 : 0];
        }
        bool digits = std::all_of(sel.begin(), sel.end(), [](char c) { return isdigit((unsigned char)c); });
        if (digits) {
            int i = atoi(sel.c_str());
            return i < count ? mons[i] : nullptr;
        }
        for (int i = 0; i < count; i++)
            if (upper(glfwGetMonitorName(mons[i])).find(upper(sel)) != std::string::npos) return mons[i];
        return nullptr;
    }

    GLFWwindow* win_ = nullptr;
    bool vsync_ = true;
};

static const char* connectorTypeName(uint32_t t) {
    switch (t) {
        case DRM_MODE_CONNECTOR_VGA: return "VGA";
        case DRM_MODE_CONNECTOR_DVII: return "DVI-I";
        case DRM_MODE_CONNECTOR_DVID: return "DVI-D";
        case DRM_MODE_CONNECTOR_DVIA: return "DVI-A";
        case DRM_MODE_CONNECTOR_Composite: return "Composite";
        case DRM_MODE_CONNECTOR_SVIDEO: return "SVIDEO";
        case DRM_MODE_CONNECTOR_Component: return "Component";
        case DRM_MODE_CONNECTOR_DisplayPort: return "DP";
        case DRM_MODE_CONNECTOR_HDMIA: return "HDMI-A";
        case DRM_MODE_CONNECTOR_HDMIB: return "HDMI-B";
        case DRM_MODE_CONNECTOR_TV: return "TV";
        case DRM_MODE_CONNECTOR_eDP: return "eDP";
        case DRM_MODE_CONNECTOR_VIRTUAL: return "Virtual";
        case DRM_MODE_CONNECTOR_DSI: return "DSI";
        case DRM_MODE_CONNECTOR_DPI: return "DPI";
        default: return "Unknown";
    }
}

class KmsDisplay : public Display {
public:
    // nullptr if the screen can't be used; waiting is set when that's only because the monitor
    // isn't connected (yet), so it's worth trying again
    static std::unique_ptr<Display> open(const Options& o, bool& waiting) {
        auto d = std::make_unique<KmsDisplay>();
        waiting = false;
        return d->setup(o, waiting) ? std::move(d) : nullptr;
    }

    static bool list() {
        std::string path;
        int fd = openCard(path);
        if (fd < 0) {
            printf("no display device found (/dev/dri/card*)\n");
            return false;
        }
        drmModeRes* res = drmModeGetResources(fd);
        printf("%s:\n", path.c_str());
        for (int i = 0; i < res->count_connectors; i++) {
            drmModeConnector* c = drmModeGetConnector(fd, res->connectors[i]);
            if (!c) continue;
            bool on = c->connection == DRM_MODE_CONNECTED;
            printf("%d: %s  %s\n", i, name(c).c_str(), on ? "connected" : "not connected");
            for (int m = 0; on && m < c->count_modes; m++) {
                const auto& md = c->modes[m];
                printf("     %ux%u%s @ %u Hz%s\n", md.hdisplay, md.vdisplay,
                       md.flags & DRM_MODE_FLAG_INTERLACE ? "i" : "", md.vrefresh,
                       md.type & DRM_MODE_TYPE_PREFERRED ? "  [preferred]" : "");
            }
            drmModeFreeConnector(c);
        }
        drmModeFreeResources(res);
        close(fd);
        return true;
    }

    ~KmsDisplay() override {
        waitFlip();
        if (saved_) {  // give the screen back (the text console reappears)
            drmModeSetCrtc(fd_, saved_->crtc_id, saved_->buffer_id, saved_->x, saved_->y, &conn_, 1, &saved_->mode);
            drmModeFreeCrtc(saved_);
        }
        if (dpy_ != EGL_NO_DISPLAY) {
            eglMakeCurrent(dpy_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
            if (surf_ != EGL_NO_SURFACE) eglDestroySurface(dpy_, surf_);
            if (ctx_ != EGL_NO_CONTEXT) eglDestroyContext(dpy_, ctx_);
            eglTerminate(dpy_);
        }
        if (flipping_) gbm_surface_release_buffer(gsurf_, flipping_);
        if (prev_) gbm_surface_release_buffer(gsurf_, prev_);
        if (gsurf_) gbm_surface_destroy(gsurf_);
        if (gbm_) gbm_device_destroy(gbm_);
        if (fd_ >= 0) close(fd_);
    }

    void framebufferSize(int& w, int& h) override {
        w = mode_.hdisplay;
        h = mode_.vdisplay;
    }

    // Swap, then show the new buffer: the first time by setting the mode, after that by a page
    // flip on vertical blank. A flip is left pending while the next frame is drawn (three buffers:
    // on screen, waiting to flip, being drawn), so the GPU has a whole refresh per frame however
    // late in one the drawing starts; waiting for the last flip paces the loop to the refresh rate.
    void present(double inputT) override {
        eglSwapBuffers(dpy_, surf_);
        gbm_bo* bo = gbm_surface_lock_front_buffer(gsurf_);
        if (!bo) {
            logMsg("KMS: no buffer to show");
            g_quit = true;
            return;
        }
        uint32_t fb = framebufferFor(bo);
        if (!fb) {
            logMsg("KMS: couldn't make a framebuffer: %s", strerror(errno));
            g_quit = true;
            gbm_surface_release_buffer(gsurf_, bo);
            return;
        }
        if (!modeSet_) {  // the first frame
            saved_ = drmModeGetCrtc(fd_, crtc_);
            if (drmModeSetCrtc(fd_, crtc_, fb, 0, 0, &conn_, 1, &mode_) != 0) {
                logMsg("KMS: can't take over the screen: %s (if a desktop is running, run batadender-live inside "
                       "it instead)", strerror(errno));
                g_quit = true;
            }
            modeSet_ = true;
            prev_ = bo;
            return;
        }
        waitFlip();  // the last frame is on screen now
        if (drmModePageFlip(fd_, crtc_, fb, DRM_MODE_PAGE_FLIP_EVENT, this) != 0) {
            logMsg("KMS: page flip failed: %s", strerror(errno));
            g_quit = true;
            gbm_surface_release_buffer(gsurf_, bo);
            return;
        }
        flipPending_ = true;
        flipping_ = bo;
        flippingT_ = inputT;
    }

    // Wait for the pending flip, then free the buffer it took off the screen
    void waitFlip() {
        double start = nowSec();
        while (flipPending_) {
            if (nowSec() - start > 1.0) {  // a flip takes one refresh; this one never came
                logMsg("KMS: the screen stopped responding; quitting");
                g_quit = true;
                flipPending_ = false;
                return;  // flipping_ may still be shown: it's kept
            }
            pollfd p{fd_, POLLIN, 0};
            if (poll(&p, 1, 100) <= 0) continue;
            drmEventContext ev{};
            ev.version = 2;
            ev.page_flip_handler = [](int, unsigned, unsigned sec, unsigned usec, void* data) {
                auto* self = (KmsDisplay*)data;
                self->flipPending_ = false;
                self->flipTime_ = sec + usec * 1e-6;  // the vertical blank it flipped in: CLOCK_MONOTONIC
            };
            drmHandleEvent(fd_, &ev);
        }
        if (flippingT_ > 0) addLatency(flipTime_ - flippingT_, nowSec());
        flippingT_ = 0;
        if (flipping_) {
            if (prev_) gbm_surface_release_buffer(gsurf_, prev_);
            prev_ = flipping_;
            flipping_ = nullptr;
        }
    }

    bool closed() override { return false; }  // no keyboard here: Ctrl+C or SIGTERM quits

private:
    static std::string name(const drmModeConnector* c) {
        return std::string(connectorTypeName(c->connector_type)) + "-" + std::to_string(c->connector_type_id);
    }

    static bool isHdmi(const drmModeConnector* c) {
        return c->connector_type == DRM_MODE_CONNECTOR_HDMIA || c->connector_type == DRM_MODE_CONNECTOR_HDMIB;
    }

    // The display controller's card: the first /dev/dri/cardN with connectors (on a Raspberry Pi
    // the 3D GPU is a separate, render-only card)
    static int openCard(std::string& path) {
        for (int i = 0; i < 16; i++) {
            std::string p = "/dev/dri/card" + std::to_string(i);
            int fd = ::open(p.c_str(), O_RDWR | O_CLOEXEC);
            if (fd < 0) continue;
            drmModeRes* res = drmModeGetResources(fd);
            bool kms = res && res->count_connectors > 0 && res->count_crtcs > 0;
            if (res) drmModeFreeResources(res);
            if (kms) {
                path = p;
                return fd;
            }
            close(fd);
        }
        return -1;
    }

    bool setup(const Options& o, bool& waiting) {
        std::string path;
        fd_ = openCard(path);
        if (fd_ < 0) {
            logMsg("KMS: no display device found (/dev/dri/card*). Is the vc4-kms-v3d overlay enabled, and "
                   "are you in the video group?");
            return false;
        }
        if (!pickConnector(o, waiting)) return false;
        if (!pickMode(o.mode)) return false;
        if (!setupEgl()) return false;
        setOutputStatus(connName_, int(mode_.vrefresh));
        logMsg("output: %s, %ux%u @ %u Hz, direct to screen (%s)", connName_.c_str(), mode_.hdisplay,
               mode_.vdisplay, mode_.vrefresh, (const char*)glGetString(GL_RENDERER));
        return true;
    }

    // --monitor: an index or name from --list-monitors; default: the first connected HDMI output,
    // else the first connected one
    bool pickConnector(const Options& o, bool& waiting) {
        drmModeRes* res = drmModeGetResources(fd_);
        const std::string& sel = o.monitor;
        bool digits = !sel.empty() && std::all_of(sel.begin(), sel.end(), [](char c) { return isdigit((unsigned char)c); });
        drmModeConnector* chosen = nullptr;
        for (int pass = sel.empty() ? 0 : 1; pass < 2 && !chosen; pass++) {
            for (int i = 0; i < res->count_connectors && !chosen; i++) {
                drmModeConnector* c = drmModeGetConnector(fd_, res->connectors[i]);
                if (!c) continue;
                bool match = !sel.empty() ? (digits ? i == atoi(sel.c_str()) : upper(name(c)).find(upper(sel)) != std::string::npos)
                             : pass == 0  ? c->connection == DRM_MODE_CONNECTED && isHdmi(c)
                                          : c->connection == DRM_MODE_CONNECTED;
                if (match) chosen = c;
                else drmModeFreeConnector(c);
            }
        }
        if (!chosen && !sel.empty()) {  // no such output
            drmModeFreeResources(res);
            logMsg("KMS: no output \"%s\"; there are (--monitor N or NAME):", sel.c_str());
            list();
            return false;
        }
        if (!chosen || chosen->connection != DRM_MODE_CONNECTED || chosen->count_modes == 0) {
            waiting = true;  // nothing plugged in (yet)
            if (chosen) drmModeFreeConnector(chosen);
            drmModeFreeResources(res);
            return false;
        }
        conn_ = chosen->connector_id;
        connName_ = name(chosen);
        modes_.assign(chosen->modes, chosen->modes + chosen->count_modes);

        // A CRTC (display pipe) for it: the one already driving it, else any its encoders can use
        crtc_ = 0;
        if (drmModeEncoder* e = chosen->encoder_id ? drmModeGetEncoder(fd_, chosen->encoder_id) : nullptr) {
            crtc_ = e->crtc_id;
            drmModeFreeEncoder(e);
        }
        for (int i = 0; i < chosen->count_encoders && !crtc_; i++) {
            drmModeEncoder* e = drmModeGetEncoder(fd_, chosen->encoders[i]);
            if (!e) continue;
            for (int j = 0; j < res->count_crtcs && !crtc_; j++)
                if (e->possible_crtcs & (1u << j)) crtc_ = res->crtcs[j];
            drmModeFreeEncoder(e);
        }
        drmModeFreeConnector(chosen);
        drmModeFreeResources(res);
        if (!crtc_) {
            logMsg("KMS: no display pipe available for %s", connName_.c_str());
            return false;
        }
        return true;
    }

    // --mode WxH or WxH@Hz; default: the monitor's preferred mode
    bool pickMode(const std::string& spec) {
        int w = 0, h = 0, hz = 0;
        if (!spec.empty() && sscanf(spec.c_str(), "%dx%d@%d", &w, &h, &hz) < 2) {
            logMsg("bad --mode %s (want e.g. 1920x1080 or 1920x1080@60)", spec.c_str());
            return false;
        }
        const drmModeModeInfo* best = nullptr;
        for (const auto& m : modes_) {
            bool progressive = !(m.flags & DRM_MODE_FLAG_INTERLACE);
            if (spec.empty()) {
                if (m.type & DRM_MODE_TYPE_PREFERRED) {
                    best = &m;
                    break;
                }
            } else if (int(m.hdisplay) == w && int(m.vdisplay) == h && progressive &&
                       (!hz || std::abs(int(m.vrefresh) - hz) <= 1)) {
                if (!best || m.vrefresh > best->vrefresh) best = &m;  // highest rate unless one was asked for
            }
        }
        if (!best && spec.empty()) best = &modes_[0];
        if (!best) {
            logMsg("KMS: %s has no %s mode; it offers:", connName_.c_str(), spec.c_str());
            for (const auto& m : modes_) fprintf(stderr, "  %ux%u @ %u Hz\n", m.hdisplay, m.vdisplay, m.vrefresh);
            return false;
        }
        mode_ = *best;
        return true;
    }

    bool setupEgl() {
        gbm_ = gbm_create_device(fd_);
        if (!gbm_) {
            logMsg("KMS: couldn't create a GBM device (is Mesa installed? see README)");
            return false;
        }
        uint32_t format = GBM_FORMAT_XRGB8888;
        gsurf_ = gbm_surface_create(gbm_, mode_.hdisplay, mode_.vdisplay, format,
                                    GBM_BO_USE_SCANOUT | GBM_BO_USE_RENDERING);
        if (!gsurf_) {
            logMsg("KMS: couldn't create a %ux%u screen buffer", mode_.hdisplay, mode_.vdisplay);
            return false;
        }
        if (epoxy_has_egl_extension(EGL_NO_DISPLAY, "EGL_EXT_platform_base"))
            dpy_ = eglGetPlatformDisplayEXT(EGL_PLATFORM_GBM_KHR, gbm_, nullptr);
        else
            dpy_ = eglGetDisplay((EGLNativeDisplayType)gbm_);
        EGLint major, minor;
        if (dpy_ == EGL_NO_DISPLAY || !eglInitialize(dpy_, &major, &minor)) {
            logMsg("KMS: couldn't initialise EGL (0x%x)", eglGetError());
            return false;
        }
        eglBindAPI(EGL_OPENGL_ES_API);
        const EGLint want[] = {EGL_SURFACE_TYPE, EGL_WINDOW_BIT, EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8,
                               EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT, EGL_NONE};
        EGLint n = 0;
        eglChooseConfig(dpy_, want, nullptr, 0, &n);
        std::vector<EGLConfig> configs(size_t(std::max(n, 0)));
        eglChooseConfig(dpy_, want, configs.data(), n, &n);
        EGLConfig config = nullptr;
        for (EGLConfig c : configs) {  // the one whose pixel format matches the screen buffer
            EGLint id = 0;
            if (eglGetConfigAttrib(dpy_, c, EGL_NATIVE_VISUAL_ID, &id) && uint32_t(id) == format) {
                config = c;
                break;
            }
        }
        if (!config) {
            logMsg("KMS: no EGL config for an XRGB8888 OpenGL ES 3 screen");
            return false;
        }
        const EGLint ctxAttrs[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
        ctx_ = eglCreateContext(dpy_, config, EGL_NO_CONTEXT, ctxAttrs);
        surf_ = eglCreateWindowSurface(dpy_, config, (EGLNativeWindowType)gsurf_, nullptr);
        if (ctx_ == EGL_NO_CONTEXT || surf_ == EGL_NO_SURFACE || !eglMakeCurrent(dpy_, surf_, surf_, ctx_)) {
            logMsg("KMS: couldn't create an OpenGL ES 3.0 context (0x%x)", eglGetError());
            return false;
        }
        return true;
    }

    // A KMS framebuffer for a GBM buffer, made once and kept with the buffer
    uint32_t framebufferFor(gbm_bo* bo) {
        if (auto* id = static_cast<uint32_t*>(gbm_bo_get_user_data(bo))) return *id;
        uint32_t handles[4] = {}, strides[4] = {}, offsets[4] = {}, id = 0;
        uint64_t modifiers[4] = {};
        uint64_t modifier = gbm_bo_get_modifier(bo);
        int planes = gbm_bo_get_plane_count(bo);
        for (int i = 0; i < planes && i < 4; i++) {
            handles[i] = gbm_bo_get_handle_for_plane(bo, i).u32;
            strides[i] = gbm_bo_get_stride_for_plane(bo, i);
            offsets[i] = gbm_bo_get_offset(bo, i);
            modifiers[i] = modifier;
        }
        uint32_t w = gbm_bo_get_width(bo), h = gbm_bo_get_height(bo), format = gbm_bo_get_format(bo);
        int r = -1;
        if (modifier != DRM_FORMAT_MOD_INVALID)
            r = drmModeAddFB2WithModifiers(fd_, w, h, format, handles, strides, offsets, modifiers, &id,
                                           DRM_MODE_FB_MODIFIERS);
        if (r != 0) {
            handles[0] = gbm_bo_get_handle(bo).u32;
            strides[0] = gbm_bo_get_stride(bo);
            offsets[0] = 0;
            r = drmModeAddFB2(fd_, w, h, format, handles, strides, offsets, &id, 0);
        }
        if (r != 0) return 0;
        gbm_bo_set_user_data(bo, new uint32_t(id), [](gbm_bo* b, void* data) {
            auto* fb = static_cast<uint32_t*>(data);
            drmModeRmFB(gbm_device_get_fd(gbm_bo_get_device(b)), *fb);
            delete fb;
        });
        return id;
    }

    int fd_ = -1;
    uint32_t conn_ = 0, crtc_ = 0;
    std::string connName_;
    std::vector<drmModeModeInfo> modes_;
    drmModeModeInfo mode_{};
    drmModeCrtc* saved_ = nullptr;  // what the screen showed before (the text console)
    bool modeSet_ = false;
    gbm_device* gbm_ = nullptr;
    gbm_surface* gsurf_ = nullptr;
    gbm_bo* prev_ = nullptr;      // the buffer on screen, released once the next one replaces it
    gbm_bo* flipping_ = nullptr;  // the buffer a pending flip puts on screen
    bool flipPending_ = false;
    double flippingT_ = 0;  // when the captured frame in flipping_ started arriving (0: not a new one)
    double flipTime_ = 0;   // when the last flip happened
    EGLDisplay dpy_ = EGL_NO_DISPLAY;
    EGLContext ctx_ = EGL_NO_CONTEXT;
    EGLSurface surf_ = EGL_NO_SURFACE;
};

// Direct to the screen unless this machine's own desktop is running (or --kms says so). A DISPLAY
// with a host part (e.g. localhost:10.0 from ssh -X) is another computer's screen, so it doesn't count.
static bool useKms(const Options& o) {
    if (o.kms) return true;
    if (o.windowed) return false;
    const char* wayland = getenv("WAYLAND_DISPLAY");
    const char* x11 = getenv("DISPLAY");
    return !(wayland && *wayland) && !(x11 && x11[0] == ':');
}

// ---------------------------------------------------------------------------------------------
// Main

int main(int argc, char** argv) {
    Options o;
    if (!parseArgs(argc, argv, o)) return 2;
    if (o.listFormats) return listFormats(o.device) ? 0 : 1;
    bool kms = useKms(o);
    if (o.listMonitors) return (kms ? KmsDisplay::list() : DesktopDisplay::list()) ? 0 : 1;
    // libepoxy loads the OpenGL ES library only once drawing starts, and aborts if it's missing.
    // Raspberry Pi OS Lite doesn't install it, so check up front.
    if (!dlopen("libGLESv2.so.2", RTLD_LAZY)) {
        logMsg("OpenGL ES library libGLESv2.so.2 not found; install it with: sudo apt install libgles2");
        return 1;
    }

    loadState(o.statePath);
    g_moviesDir = o.moviesDir;
    av_log_set_level(AV_LOG_ERROR);
    {  // uploads cut short by a crash or power cut
        std::error_code ec;
        for (std::filesystem::directory_iterator it(g_moviesDir, ec), end; !ec && it != end; it.increment(ec)) {
            std::string n = it->path().filename().string();
            if (n.rfind(".upload-", 0) == 0 && n.size() > 5 && n.compare(n.size() - 5, 5, ".part") == 0)
                std::filesystem::remove(it->path(), ec);
        }
    }
    int server = openServer(o.listen, o.port);
    if (server < 0) return 1;
    {
        std::string movie, err;
        {
            std::lock_guard<std::mutex> l(g_state.m);
            movie = g_state.movie;
        }
        if (!movie.empty() && !g_movie.play(movie, err)) {
            logMsg("movie %s: %s; showing the input", movie.c_str(), err.c_str());
            std::lock_guard<std::mutex> l(g_state.m);
            g_state.movie.clear();
            changed();
        }
    }

    signal(SIGINT, [](int) { g_quit = true; });
    signal(SIGTERM, [](int) { g_quit = true; });
    signal(SIGPIPE, SIG_IGN);

    // Capture, effects and the control page run from the start, also while waiting for a monitor
    FrameQueue q;
    fx::ThreadPool pool(o.threads);
    Capture cap(o, q);
    std::thread capThread([&] { cap.run(); });
    std::thread procThread([&] { processLoop(q, pool); });
    std::thread httpThread([&] { serve(server, o); });
    logMsg("control page: http://%s:%d/", o.listen == "0.0.0.0" ? "<this machine>" : o.listen.c_str(), o.port);
    auto stop = [&](int code) {
        g_quit = true;
        g_movie.stop();
        capThread.join();
        procThread.join();
        httpThread.join();
        close(server);
        return code;
    };

    std::unique_ptr<Display> display;
    if (kms) {
        // With nothing plugged in, wait (checking once a second) instead of exiting, so a service
        // started at boot just comes up when a monitor is connected
        bool waiting = false, said = false;
        while (!g_quit && !(display = KmsDisplay::open(o, waiting)) && waiting) {
            if (!said) {
                logMsg("waiting for a monitor to be connected%s", o.monitor.empty() ? "" : (" to " + o.monitor).c_str());
                std::lock_guard<std::mutex> l(g_output.m);
                g_output.monitor = "none connected";
                said = true;
            }
            for (int i = 0; i < 10 && !g_quit; i++) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    } else {
        display = DesktopDisplay::open(o);
    }
    if (!display) return stop(g_quit ? 0 : 1);

    Renderer r;
    r.init();

    uint64_t shownSeq = 0;
    double inputT = 0;
    double rateStart = nowSec();
    int rateFrames = 0;
    while (!g_quit && !display->closed()) {
        double now = nowSec();
        if (++rateFrames, now - rateStart >= 2.0) {
            std::lock_guard<std::mutex> l(g_output.m);
            g_output.fps = rateFrames / (now - rateStart);
            rateStart = now;
            rateFrames = 0;
        }
        std::shared_ptr<const Processed> f;
        {
            std::lock_guard<std::mutex> l(g_out.m);
            if (g_out.seq != shownSeq) {
                f = g_out.frame;
                shownSeq = g_out.seq;
            }
        }
        double timeIt = 0;  // a new frame's first showing is timed
        if (f) {
            r.upload(*f);
            inputT = f->t;
            timeIt = inputT;
            f.reset();  // the processing thread may reuse it
        }
        bool smooth;
        {
            std::lock_guard<std::mutex> l(g_state.m);
            smooth = g_state.settings.smooth;
        }
        int fbW, fbH;
        display->framebufferSize(fbW, fbH);
        {
            std::lock_guard<std::mutex> l(g_output.m);
            g_output.w = fbW;
            g_output.h = fbH;
        }
        bool hasSignal = hasPicture();
        if (!hasSignal) r.clear();
        r.draw(fbW, fbH, hasSignal, smooth);
        display->present(hasSignal ? timeIt : 0);
    }

    return stop(0);  // then the display, destroyed here, gives the screen back
}
