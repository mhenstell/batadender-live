// fx: batadender's effect chain, computed natively. See fx.h.
//
// The effects are ports of sox 14.4.2 (echo.c, flanger.c, overdrive.c, phaser.c, synth.c, reverse.c,
// dither.c, g711.c; LGPL 2.1 or later), kept to sox's own order of floating-point operations so the
// results match it bit for bit.

#include "fx.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <optional>

namespace fx {

// ---------------------------------------------------------------------------------------------
// ThreadPool

ThreadPool::ThreadPool(int threads) {
    int n = threads > 0 ? threads : int(std::max(1u, std::thread::hardware_concurrency()));
    for (int i = 1; i < n; i++) workers_.emplace_back([this] { loop(); });
}

ThreadPool::~ThreadPool() {
    {
        std::lock_guard<std::mutex> l(m_);
        quit_ = true;
    }
    cv_.notify_all();
    for (auto& t : workers_) t.join();
}

void ThreadPool::work(Job& j) {
    for (;;) {
        int i = j.next.fetch_add(1);
        if (i >= j.count) return;
        (*j.fn)(i);
        if (j.pending.fetch_sub(1) == 1) {
            std::lock_guard<std::mutex> l(j.m);
            j.done.notify_all();
        }
    }
}

void ThreadPool::loop() {
    uint64_t seen = 0;
    for (;;) {
        std::shared_ptr<Job> j;
        {
            std::unique_lock<std::mutex> l(m_);
            cv_.wait(l, [&] { return quit_ || gen_ != seen; });
            if (quit_) return;
            seen = gen_;
            j = job_;
        }
        if (j) work(*j);
    }
}

void ThreadPool::run(int count, const std::function<void(int)>& fn) {
    if (count <= 0) return;
    std::lock_guard<std::mutex> one(runM_);
    auto j = std::make_shared<Job>();
    j->fn = &fn;
    j->count = count;
    j->pending = count;
    if (count > 1 && !workers_.empty()) {
        {
            std::lock_guard<std::mutex> l(m_);
            job_ = j;
            gen_++;
        }
        cv_.notify_all();
    }
    work(*j);
    {
        std::unique_lock<std::mutex> l(j->m);
        j->done.wait(l, [&] { return j->pending.load() == 0; });
    }
    std::lock_guard<std::mutex> l(m_);
    if (job_ == j) job_.reset();
}

// ---------------------------------------------------------------------------------------------
// Effects and chains

static const KindInfo kInfo[kKinds] = {
    {"Echo",
     {{"gain_in", "gain in", 0, 1, 0.5},
      {"gain_out", "gain out", 0, 1, 1.0},
      {"delay", "delay (ms)", 0, 1000, 60},
      {"decay", "decay", 0, 1, 0.5}}},
    {"Flanger", {}},
    {"Overdrive", {{"gain", "gain", 0, 100, 20}, {"colour", "colour", 0, 100, 20}}},
    {"Phaser",
     {{"gain_in", "gain in", 0, 1, 0.3},
      {"gain_out", "gain out", 0, 1, 0.9},
      {"delay", "delay (ms)", 0, 5, 1.0},
      {"decay", "decay", 0, 1, 0.5},
      {"speed", "speed (Hz)", 0, 20, 0.2}}},
    {"Reverse", {}},
    {"Tremolo", {{"speed", "speed (Hz)", 0, 20, 5.0}, {"depth", "depth", 0, 1, 0.8}}},
};

const KindInfo& info(Kind k) { return kInfo[int(k)]; }

Effect defaultEffect(Kind k) {
    Effect e;
    e.kind = k;
    for (const auto& p : info(k).params) e.values.push_back(p.def);
    return e;
}

Chain defaultChain() { return {defaultEffect(Kind::Echo)}; }

// batadender keeps parameters as f32 and passes them to sox as text, in Rust's shortest form for
// an f32 (e.g. 0.3, not 0.30000001192092896); sox reads that text back as a double. This is that
// double.
static double canon(double x) {
    char buf[64];
    auto r = std::to_chars(buf, buf + sizeof buf - 1, float(x));
    *r.ptr = 0;
    return strtod(buf, nullptr);
}

bool chainFromJson(const nlohmann::json& j, Chain& out, std::string& err) {
    if (!j.is_array()) {
        err = "an effect chain is a JSON array";
        return false;
    }
    Chain c;
    for (const auto& item : j) {
        std::string name;
        const nlohmann::json* fields = nullptr;
        if (item.is_string()) name = item.get<std::string>();
        else if (item.is_object() && item.size() == 1) {
            name = item.begin().key();
            fields = &item.begin().value();
        } else {
            err = "each effect is \"Name\" or {\"Name\": {parameters}}";
            return false;
        }
        int k = 0;
        while (k < kKinds && name != kInfo[k].name) k++;
        if (k == kKinds) {
            err = "unknown effect \"" + name + "\"";
            return false;
        }
        Effect e = defaultEffect(Kind(k));
        if (fields && !fields->is_null()) {
            if (!fields->is_object()) {
                err = name + ": parameters must be an object";
                return false;
            }
            const auto& params = kInfo[k].params;
            for (size_t i = 0; i < params.size(); i++) {
                auto it = fields->find(params[i].key);
                if (it == fields->end()) continue;
                if (!it->is_number() || !std::isfinite(it->get<double>())) {
                    err = name + ": " + params[i].key + " must be a number";
                    return false;
                }
                e.values[i] = canon(it->get<double>());
            }
        }
        c.push_back(std::move(e));
    }
    out = std::move(c);
    return true;
}

nlohmann::ordered_json chainToJson(const Chain& c) {
    nlohmann::ordered_json a = nlohmann::ordered_json::array();
    for (const auto& e : c) {
        const KindInfo& k = info(e.kind);
        if (k.params.empty()) {
            a.push_back(k.name);
            continue;
        }
        nlohmann::ordered_json f = nlohmann::ordered_json::object();
        for (size_t i = 0; i < k.params.size(); i++) f[k.params[i].key] = canon(e.values[i]);
        a.push_back({{k.name, f}});
    }
    return a;
}

nlohmann::ordered_json schemaJson() {
    nlohmann::ordered_json a = nlohmann::ordered_json::array();
    for (const auto& k : kInfo) {
        nlohmann::ordered_json params = nlohmann::ordered_json::array();
        for (const auto& p : k.params)
            params.push_back({{"key", p.key}, {"label", p.label}, {"min", p.min}, {"max", p.max}, {"default", p.def}});
        a.push_back({{"name", k.name}, {"params", params}});
    }
    return a;
}

// ---------------------------------------------------------------------------------------------
// u-law (g711.c) and sox's sample conversions

namespace {

constexpr double kRate = 48000;  // -r 48k
constexpr int32_t kMax = INT32_MAX, kMin = INT32_MIN;  // SOX_SAMPLE_MAX / MIN

int16_t ulawToLinear16(uint8_t u) {
    u = uint8_t(~u);
    int t = ((u & 0x0F) << 3) + 0x84;
    t <<= (u & 0x70) >> 4;
    return int16_t((u & 0x80) ? (0x84 - t) : (t - 0x84));
}

uint8_t linear14ToUlaw(int v) {  // v: -8192 .. 8191
    static const int segEnd[8] = {0x3F, 0x7F, 0xFF, 0x1FF, 0x3FF, 0x7FF, 0xFFF, 0x1FFF};
    int mask;
    if (v < 0) {
        v = -v;
        mask = 0x7F;
    } else {
        mask = 0xFF;
    }
    if (v > 8159) v = 8159;
    v += 0x84 >> 2;
    int seg = 0;
    while (seg < 8 && v > segEnd[seg]) seg++;
    if (seg >= 8) return uint8_t(0x7F ^ mask);
    return uint8_t(((seg << 4) | ((v >> (seg + 1)) & 0xF)) ^ mask);
}

struct Tables {
    int32_t dec[256];      // u-law byte -> sox sample (SOX_ULAW_BYTE_TO_SAMPLE)
    uint8_t enc[16384];    // 14-bit offset-binary -> u-law byte (lsx_14linear2ulaw)
    uint8_t rt[256];       // a byte through sox untouched (trim): decoded and encoded again
    Tables() {
        for (int i = 0; i < 16384; i++) enc[i] = linear14ToUlaw(i - 8192);
        for (int b = 0; b < 256; b++) dec[b] = int32_t(ulawToLinear16(uint8_t(b))) * 65536;
        for (int b = 0; b < 256; b++) rt[b] = encode(dec[b]);
    }
    // SOX_SAMPLE_TO_ULAW_BYTE: round to 14 bits (clipping the top), then the table
    uint8_t encode(int32_t s) const {
        if (s > kMax - (1 << 17)) return enc[16383];
        return enc[(uint32_t(s + (1 << 17)) >> 18) ^ 0x2000];
    }
};

const Tables& tables() {
    static const Tables t;
    return t;
}

// SOX_ROUND_CLIP_COUNT, assigned to a sox_sample_t
inline int32_t roundClip(double d) {
    if (d < 0) return d <= kMin - 0.5 ? kMin : int32_t(d - 0.5);
    return d >= kMax + 0.5 ? kMax : int32_t(d + 0.5);
}

// sox's random numbers (ranqd1)
struct Lcg {
    uint32_t r;
    int32_t next() {
        r = r * 1664525u + 1013904223u;
        return int32_t(r);
    }
};

// lsx_generate_wave_table
enum class Wave { Sine, Triangle };
double waveValue(Wave w, size_t t, size_t size, double min, double max, double phase) {
    uint32_t phaseOffset = uint32_t(phase / M_PI / 2 * double(size) + 0.5);
    uint32_t point = uint32_t((t + phaseOffset) % size);
    double d;
    if (w == Wave::Sine) {
        d = (sin((double)point / double(size) * 2 * M_PI) + 1) / 2;
    } else {
        d = (double)point * 2 / double(size);
        switch (4 * point / size) {
            case 0: d = d + 0.5; break;
            case 1:
            case 2: d = 1.5 - d; break;
            case 3: d = d - 1.5; break;
        }
    }
    return d * (max - min) + min;
}

// The flanger with sox's defaults (batadender gives it no arguments): delay 0, depth 2 ms, regen 0,
// width 71%, speed 0.5 Hz, sine sweep, linear interpolation; mono
struct FlangerConsts {
    size_t len, lfoLen;
    double inGain, delayGain, feedback;
    std::vector<float> lfo;
    FlangerConsts() {
        double delayMin = 0. / 1000, delayDepth = 2. / 1000, delayGainPct = 71. / 100, speed = 0.5;
        feedback = 0. / 100;
        inGain = 1 / (1 + delayGainPct);
        delayGain = delayGainPct / (1 + delayGainPct);
        delayGain *= 1 - fabs(feedback);
        len = size_t((delayMin + delayDepth) * kRate + 0.5);
        len += 2;
        lfoLen = size_t(kRate / speed);
        lfo.resize(lfoLen);
        for (size_t t = 0; t < lfoLen; t++)
            lfo[t] = float(waveValue(Wave::Sine, t, lfoLen, floor(delayMin * kRate + .5), double(len) - 2., 3 * M_PI_2));
    }
};

const FlangerConsts& flangerConsts() {
    static const FlangerConsts f;
    return f;
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Compiled chain

struct Engine::Stage {
    Kind kind = Kind::Echo;
    size_t tail = 0;     // samples it adds after the end of its input (echo's drain)
    size_t preroll = 0;  // samples of run-in before a part of the frame to match a run from the start
    // Echo
    double eGin = 0, eGout = 0, eDecay = 0;
    size_t eS = 0;
    // Overdrive
    double oGain = 1, oColour = 0;
    // Phaser
    std::vector<int> mod;
    size_t pLen = 0;
    double pGin = 0, pGout = 0, pDecay = 0;
    // Tremolo
    double tFreq = 0, tOffset = 0, tPhase = 0.25, tGain = 1;
};

struct Engine::Segment {
    std::vector<Stage> stages;
    size_t tail = 0, preroll = 0;
};

Engine::Engine() = default;
Engine::~Engine() = default;

static std::string rangeProblem(const char* name, double v, double min, double max) {
    if (v >= min && v <= max) return "";
    char buf[160];
    snprintf(buf, sizeof buf, "parameter `%s' must be between %g and %g", name, min, max);
    return buf;
}

// One effect of the chain: its stage, or why sox would refuse it. null: sox drops it as having
// no effect (overdrive with 0 dB gain).
static std::string compile(const Effect& e, Engine::Stage& s, bool& null) {
    null = false;
    s.kind = e.kind;
    auto v = [&](size_t i) { return canon(i < e.values.size() ? e.values[i] : info(e.kind).params[i].def); };
    switch (e.kind) {
        case Kind::Echo: {  // echo gain-in gain-out delay decay (read with %f: floats)
            float gin = float(v(0)), gout = float(v(1)), delay = float(v(2)), decay = float(v(3));
            if (gin < 0) return "gain-in must be positive";
            if (gin > 1) return "gain-in must be less than 1.0";
            if (gout < 0) return "gain-out must be positive";
            ptrdiff_t samples = ptrdiff_t(delay * kRate / 1000.0);
            if (samples < 1) return "delay must be positive (at least 0.021 ms)";
            if (samples > ptrdiff_t(50 * 50U * 1024)) return "delay must be less than 53.3 seconds";
            if (decay < 0) return "decay must be positive";
            if (decay > 1) return "decay must be less than 1.0";
            s.eGin = gin;
            s.eGout = gout;
            s.eDecay = decay;
            s.eS = size_t(samples);
            s.tail = s.preroll = s.eS;
            return "";
        }
        case Kind::Flanger: s.preroll = flangerConsts().len; return "";
        case Kind::Overdrive: {
            double gain = v(0), colour = v(1);
            std::string p = rangeProblem("gain", gain, 0, 100);
            if (p.empty()) p = rangeProblem("colour", colour, 0, 100);
            if (!p.empty()) return p;
            s.oGain = exp(gain * M_LN10 * 0.05);
            s.oColour = colour / 200;
            null = s.oGain == 1;
            s.preroll = 8192;  // the DC blocker's feedback (0.995 a sample) dies out to 1e-18
            return "";
        }
        case Kind::Phaser: {  // phaser gain-in gain-out delay decay speed -t
            double gin = v(0), gout = v(1), delay = v(2), decay = v(3), speed = v(4);
            std::string p = rangeProblem("in_gain", gin, .0, 1);
            if (p.empty()) p = rangeProblem("out_gain", gout, .0, 1e9);
            if (p.empty()) p = rangeProblem("delay_ms", delay, .0, 5);
            if (p.empty()) p = rangeProblem("decay", decay, .0, .99);
            if (p.empty()) p = rangeProblem("mod_speed", speed, .1, 2);
            if (!p.empty()) return p;
            s.pLen = size_t(delay * .001 * kRate + .5);
            if (s.pLen == 0) return "delay must be at least 0.011 ms (sox crashes below that)";
            size_t modLen = size_t(kRate / speed + .5);
            s.mod.resize(modLen);
            for (size_t t = 0; t < modLen; t++) {
                double d = waveValue(Wave::Triangle, t, modLen, 1., double(s.pLen), M_PI_2);
                d += d < 0 ? -0.5 : +0.5;
                s.mod[t] = int(d);
            }
            s.pGin = gin;
            s.pGout = gout;
            s.pDecay = decay;
            // Its feedback loop is at most pLen samples long and loses decay each time round:
            // run in until a wrong start has shrunk to 1e-13
            double rounds = decay > 0 ? std::ceil(std::log(1e-13) / std::log(decay)) : 0;
            s.preroll = size_t(std::min(4e6, (rounds + 1) * double(s.pLen)));
            return "";
        }
        case Kind::Reverse: return "";
        case Kind::Tremolo: {  // tremolo speed depth = synth sine fmod speed (100 - depth/2) 25
            double speed = v(0), depth = v(1);
            if (speed < 0) return "speed must be positive";
            if (depth <= 0 || depth > 100) return "depth must be more than 0 and at most 100 (it's a percentage)";
            char offset[100];
            snprintf(offset, sizeof offset, "%g", 100 - depth / 2);
            s.tFreq = speed;
            s.tOffset = strtod(offset, nullptr) / 100;
            s.tPhase = 25. / 100;
            s.tGain = 1;
            return "";
        }
    }
    return "unknown effect";
}

void Engine::setChain(const Chain& c, bool dither) {
    problems_.assign(c.size(), "");
    segments_.clear();
    segments_.push_back(std::make_unique<Segment>());
    bool active = false;  // any effect that changes the audio: sox then dithers its output
    // The last effect that sets the output gain (SOX_EFF_GAIN), as segment and stage indexes, if it's
    // a tremolo
    std::optional<std::pair<size_t, size_t>> lastGain;
    for (size_t i = 0; i < c.size(); i++) {
        if (c[i].kind == Kind::Reverse) {
            segments_.push_back(std::make_unique<Segment>());
            continue;
        }
        Stage s;
        bool null;
        problems_[i] = compile(c[i], s, null);
        if (!problems_[i].empty() || null) continue;
        Segment& seg = *segments_.back();
        seg.stages.push_back(std::move(s));
        seg.tail += seg.stages.back().tail;
        seg.preroll += seg.stages.back().preroll;
        active = true;
        Kind k = c[i].kind;
        if (k == Kind::Echo || k == Kind::Overdrive || k == Kind::Phaser) lastGain.reset();
        if (k == Kind::Tremolo) lastGain = std::make_pair(segments_.size() - 1, seg.stages.size() - 1);
    }
    dither_ = dither && active;
    // synth (tremolo) offers its output gain for later effects to adjust, and the dither effect
    // lowers it to leave room for its noise. (The output stage would lower it too without dither,
    // but after `trim 0 100s :` sox reuses the first chain's output stage, already started.)
    if (lastGain && dither_) {
        const double m = double(1 << 17);
        segments_[lastGain->first]->stages[lastGain->second].tGain *= (kMax - m * (2 * 1 + 1)) / (kMax - m);
    }
}

size_t Engine::fullLength(size_t n, size_t headerLen) const {
    size_t head = std::min(n, headerLen < 100 ? 100 - headerLen : size_t(0));
    size_t len = n - head;
    for (const auto& s : segments_) len += s->tail;
    return head + len;
}

namespace {

// One stage's running state, for one part of a frame
struct State {
    const Engine::Stage* s = nullptr;
    std::vector<double> buf;
    size_t pos = 0, pos2 = 0;
    double a = 0, b = 0;

    // Start at stream position p0, as if the samples before it had been zero
    void start(const Engine::Stage& st, size_t p0) {
        s = &st;
        a = b = 0;
        switch (st.kind) {
            case Kind::Echo:
                buf.assign(st.eS, 0.0);
                pos = p0 % st.eS;
                break;
            case Kind::Flanger: {
                const auto& f = flangerConsts();
                buf.assign(f.len, 0.0);
                pos = (f.len - p0 % f.len) % f.len;
                pos2 = p0 % f.lfoLen;
                break;
            }
            case Kind::Phaser:
                buf.assign(st.pLen, 0.0);
                pos = p0 % st.pLen;
                pos2 = p0 % st.mod.size();
                break;
            default: break;
        }
    }

    // Samples x[0 .. n) at stream positions p .. p+n, in place. Positions from inLen on are past the
    // end of this stage's input: they count as silence (echo's drain).
    void run(int32_t* x, size_t n, size_t p, size_t inLen) {
        const Engine::Stage& st = *s;
        switch (st.kind) {
            case Kind::Echo: {
                const size_t S = st.eS;
                for (size_t k = 0; k < n; k++) {
                    double din = p + k < inLen ? (double)x[k] / 256 : 0.0;
                    double dout = din * st.eGin;
                    dout += buf[pos] * st.eDecay;
                    dout = dout * st.eGout;
                    int32_t o = int32_t(dout);
                    o = o > (1 << 23) - 1 ? (1 << 23) - 1 : o < -(1 << 23) ? -(1 << 23) : o;
                    x[k] = o * 256;
                    buf[pos] = din;
                    if (++pos == S) pos = 0;
                }
                break;
            }
            case Kind::Flanger: {
                const auto& f = flangerConsts();
                const size_t len = f.len;
                for (size_t k = 0; k < n; k++) {
                    pos = (pos + len - 1) % len;
                    double delay = f.lfo[pos2];
                    double frac = modf(delay, &delay);
                    size_t id = size_t(delay);
                    double in = p + k < inLen ? (double)x[k] : 0.0;
                    buf[pos] = in + a * f.feedback;
                    double d0 = buf[(pos + id) % len];
                    double d1 = buf[(pos + id + 1) % len];
                    double delayed = d0 + (d1 - d0) * frac;
                    a = delayed;
                    x[k] = roundClip(in * f.inGain + delayed * f.delayGain);
                    if (++pos2 == f.lfoLen) pos2 = 0;
                }
                break;
            }
            case Kind::Overdrive: {
                for (size_t k = 0; k < n; k++) {
                    double d = (p + k < inLen ? (double)x[k] : 0.0) * (1. / (kMax + 1.)), d0 = d;
                    d *= st.oGain;
                    d += st.oColour;
                    d = d < -1 ? -2. / 3 : d > 1 ? 2. / 3 : d - d * d * d * (1. / 3);
                    b = d - a + .995 * b;  // last_out
                    a = d;                 // last_in
                    x[k] = roundClip((d0 * .5 + b * .75) * (kMax + 1.));
                }
                break;
            }
            case Kind::Phaser: {
                const size_t len = st.pLen, modLen = st.mod.size();
                for (size_t k = 0; k < n; k++) {
                    double in = p + k < inLen ? (double)x[k] : 0.0;
                    double d = in * st.pGin + buf[(pos + size_t(st.mod[pos2])) % len] * st.pDecay;
                    if (++pos2 == modLen) pos2 = 0;
                    if (++pos == len) pos = 0;
                    buf[pos] = d;
                    x[k] = roundClip(d * st.pGout);
                }
                break;
            }
            case Kind::Tremolo: {
                const double scale = 1 - fabs(st.tOffset);
                for (size_t k = 0; k < n; k++) {
                    double q = double(p + k);
                    double phase = (st.tFreq + q * 0.0) * q / kRate;
                    phase = fmod(phase + st.tPhase, 1.0);
                    double out = sin(2 * M_PI * phase);
                    out = out * scale + st.tOffset;
                    out *= p + k < inLen ? (double)x[k] : 0.0;
                    x[k] = out < 0 ? int32_t(out * st.tGain - .5) : int32_t(out * st.tGain + .5);
                }
                break;
            }
            case Kind::Reverse: break;
        }
    }
};

// dither.c (TPDF, no noise shaping) to 14 bits, then u-law
inline uint8_t ditherEncode(int32_t s, Lcg& rng) {
    int32_t r1 = rng.next() >> 14;
    int32_t r2 = rng.next() >> 14;
    double d = ((double)s + r1 + r2) / (1 << 18);
    int i = d < 0 ? int(d - .5) : int(d + .5);
    int32_t o = i <= -8192 ? kMin : i > 8191 ? int32_t(8191 * 262144) : int32_t(i * 262144);
    return tables().encode(o);
}

}  // namespace

void Engine::process(const uint8_t* data, size_t n, size_t headerLen, uint8_t* out, size_t outLen, ThreadPool& pool,
                     uint64_t seed) {
    const Tables& T = tables();
    // trim 0 100s: the file's first 100 bytes only go through u-law and back
    size_t head = std::min(n, headerLen < 100 ? 100 - headerLen : size_t(0));
    for (size_t i = 0; i < std::min(head, outLen); i++) out[i] = T.rt[data[i]];
    if (outLen <= head) return;
    const size_t need = outLen - head;
    uint8_t* outStream = out + head;

    const uint8_t* srcBytes = data + head;
    const int32_t* srcInt = nullptr;
    size_t len = n - head;
    for (size_t si = 0; si < segments_.size(); si++) {
        const Segment& seg = *segments_[si];
        bool last = si + 1 == segments_.size();
        size_t outLenSeg = len + seg.tail;
        size_t produce = last ? std::min(outLenSeg, need) : outLenSeg;
        if (!last) bufB_.resize(outLenSeg);
        int32_t* outInt = last ? nullptr : bufB_.data();

        // This segment's stages and the length of each one's input
        std::vector<size_t> inLens;
        size_t l = len;
        for (const auto& st : seg.stages) {
            inLens.push_back(l);
            l += st.tail;
        }
        int parts = soxSeed_ ? 1 : int(std::clamp<size_t>(produce / 65536, 1, size_t(pool.size())));
        const bool dither = last && dither_;
        auto part = [&](int t) {
            size_t a = produce * size_t(t) / size_t(parts), b = produce * size_t(t + 1) / size_t(parts);
            if (a >= b) return;
            size_t p0 = a - std::min(a, seg.preroll);
            std::vector<State> states(seg.stages.size());
            for (size_t e = 0; e < states.size(); e++) states[e].start(seg.stages[e], p0);
            Lcg rng{soxSeed_ ? 1013904223u  // ranqd1(0): sox -R's first draw seeds the dither
                             : uint32_t(seed * 0x9E3779B97F4A7C15ull >> 32) ^ uint32_t(a * 2654435761u)};
            constexpr size_t B = 4096;
            int32_t blk[B];
            for (size_t p = p0; p < b; p += B) {
                size_t m = std::min(B, b - p);
                for (size_t k = 0; k < m; k++) {
                    size_t q = p + k;
                    blk[k] = q >= len ? 0 : srcBytes ? T.dec[srcBytes[q]] : srcInt[q];
                }
                for (size_t e = 0; e < states.size(); e++) states[e].run(blk, m, p, inLens[e]);
                if (p + m <= a) continue;  // all preroll
                size_t k0 = p < a ? a - p : 0;
                if (outInt) {
                    std::copy(blk + k0, blk + m, outInt + p + k0);
                } else if (dither) {
                    for (size_t k = k0; k < m; k++) outStream[p + k] = ditherEncode(blk[k], rng);
                } else {
                    for (size_t k = k0; k < m; k++) outStream[p + k] = T.encode(blk[k]);
                }
            }
        };
        pool.run(parts, part);

        if (last) {
            if (produce < need) memset(outStream + produce, 0, need - produce);
        } else {  // reverse: the whole stream so far, back to front
            int32_t* v = bufB_.data();
            size_t half = outLenSeg / 2;
            int rparts = int(std::clamp<size_t>(half / 262144, 1, size_t(pool.size())));
            pool.run(rparts, [&](int t) {
                size_t a = half * size_t(t) / size_t(rparts), b = half * size_t(t + 1) / size_t(rparts);
                for (size_t i = a; i < b; i++) std::swap(v[i], v[outLenSeg - 1 - i]);
            });
            bufA_.swap(bufB_);
            srcInt = bufA_.data();
            srcBytes = nullptr;
            len = outLenSeg;
        }
    }
}

}  // namespace fx
