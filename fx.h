// fx: batadender's effect chain, computed natively so it runs on live video.
//
// batadender databends an image by treating its bytes as 8-bit u-law audio at 48 kHz and running
// them through sox:
//
//   sox -t ul -c 1 -r 48k IN -t ul OUT trim 0 100s : EFFECT ARGS...
//
// The first 100 bytes (the BMP header and a few pixels) pass through, and the effect chain runs on
// the rest. This is a port of sox 14.4.2's echo, flanger, overdrive, phaser, reverse and tremolo
// (synth), its u-law conversion and its automatic TPDF dither, arranged so a frame can be split
// across threads. Without dither (sox -D), or single-threaded with sox's -R seed, it matches sox
// byte for byte (test/compare_sox.py). Split across threads, the phaser and overdrive rebuild
// their feedback state from a run-in before each thread's part of the frame, which matches to well
// below one output step (in the tests, exactly). With dither, each thread draws its own noise.
//
// Effect chains use batadender's JSON format (its Save/Load files), so chains move freely between
// the desktop program and the live one.
#pragma once

#include <nlohmann/json.hpp>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace fx {

// Runs fn(0) .. fn(count - 1) across a fixed set of threads (the caller's included) and waits for
// all of them. One job at a time.
class ThreadPool {
public:
    explicit ThreadPool(int threads = 0);  // 0: one per CPU core
    ~ThreadPool();
    ThreadPool(const ThreadPool&) = delete;
    ThreadPool& operator=(const ThreadPool&) = delete;
    int size() const { return int(workers_.size()) + 1; }
    void run(int count, const std::function<void(int)>& fn);

private:
    struct Job {
        const std::function<void(int)>* fn;
        int count;
        std::atomic<int> next{0}, pending;
        std::mutex m;
        std::condition_variable done;
    };
    static void work(Job& j);
    void loop();

    std::vector<std::thread> workers_;
    std::mutex m_, runM_;
    std::condition_variable cv_;
    std::shared_ptr<Job> job_;
    uint64_t gen_ = 0;
    bool quit_ = false;
};

// The effects, with the parameters, ranges and defaults of batadender's effect panel
enum class Kind { Echo, Flanger, Overdrive, Phaser, Reverse, Tremolo };
constexpr int kKinds = 6;

struct ParamInfo {
    const char* key;    // field name in batadender's JSON
    const char* label;  // as the effect panel shows it
    double min, max, def;
};

struct KindInfo {
    const char* name;  // as in batadender's JSON and its Add menu
    std::vector<ParamInfo> params;
};

const KindInfo& info(Kind k);

struct Effect {
    Kind kind = Kind::Echo;
    std::vector<double> values;  // in info(kind).params order
};
using Chain = std::vector<Effect>;

Effect defaultEffect(Kind k);
Chain defaultChain();  // what batadender starts with: one Echo

// batadender's format: [{"Echo": {"gain_in": 0.5, ...}}, "Flanger", ...]. Missing parameters take
// their defaults; values outside the panel's ranges are kept (sox decides whether it takes them).
bool chainFromJson(const nlohmann::json& j, Chain& out, std::string& err);
nlohmann::ordered_json chainToJson(const Chain& c);
// The effects and their parameters, for a front end: [{"name", "params": [{"key", "label", "min",
// "max", "default"}]}]
nlohmann::ordered_json schemaJson();

class Engine {
public:
    Engine();
    ~Engine();

    // dither: add sox's automatic dither (on in batadender, which doesn't pass -D)
    void setChain(const Chain& c, bool dither);
    // Per effect of the chain: why sox would refuse it ("" if it's fine). batadender's render then
    // fails as a whole; here that effect is left out instead.
    const std::vector<std::string>& problems() const { return problems_; }
    bool dithering() const { return dither_; }

    // Process a "file" whose first headerLen bytes are virtual (not given, e.g. a 24-bit BMP's
    // 54-byte header) and the rest is data[0 .. n). out gets outLen bytes of the processed file
    // from the same offset; outLen may exceed n by the echo effects' tails (see fullLength) and
    // anything past the end of the processed file is zero. out must not overlap data.
    // seed varies the dither from frame to frame.
    void process(const uint8_t* data, size_t n, size_t headerLen, uint8_t* out, size_t outLen, ThreadPool& pool,
                 uint64_t seed);
    // The length sox's output would have (from the same offset), echo tails included
    size_t fullLength(size_t n, size_t headerLen) const;

    // Testing: dither exactly as `sox -R` does (implies one thread)
    void soxSeed(bool on) { soxSeed_ = on; }

    struct Stage;    // one effect, compiled
    struct Segment;  // effects between reverses

private:
    std::vector<std::string> problems_;
    std::vector<std::unique_ptr<Segment>> segments_;  // a reverse between each two
    bool dither_ = false, soxSeed_ = false;
    std::vector<int32_t> bufA_, bufB_;  // stream between segments
};

}  // namespace fx
