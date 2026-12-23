// batadender-fx: apply an effect chain to a file the way batadender does, without sox.
//
//   batadender-fx CHAIN.json IN.bmp OUT.bmp
//
// is the same as batadender's Render & Save, i.e.
//
//   sox -t ul -c 1 -r 48k IN.bmp -t ul OUT.bmp trim 0 100s : EFFECTS...
//
// with the chain's effects. With --no-dither --threads 1 (or --sox-seed) the output is identical
// to sox's with -D (or -R); test/compare_sox.sh checks that.

#include "fx.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>
#include <vector>

static const char* kUsage =
    "Usage: batadender-fx [options] CHAIN.json IN OUT\n"
    "\n"
    "Applies an effect chain (as saved by batadender's Effect Chain > Save, or by batadender-live)\n"
    "to IN as batadender does: its bytes are treated as 8-bit u-law audio at 48 kHz, the first 100\n"
    "pass through, and the effects run on the rest. OUT is as long as sox's output would be.\n"
    "\n"
    "  --no-dither   don't add sox's automatic dither (like sox -D)\n"
    "  --sox-seed    dither exactly as sox -R does (one thread)\n"
    "  --threads N   threads to use (default: one per CPU core)\n"
    "  --bench N     process N times and report the time per run\n";

static bool readFile(const std::string& path, std::string& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    out.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return true;
}

int main(int argc, char** argv) {
    bool dither = true, soxSeed = false;
    int threads = 0, bench = 0;
    std::vector<std::string> args;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "-h" || a == "--help") {
            fputs(kUsage, stdout);
            return 0;
        } else if (a == "--no-dither") dither = false;
        else if (a == "--sox-seed") soxSeed = true;
        else if ((a == "--threads" || a == "--bench") && i + 1 < argc) (a == "--threads" ? threads : bench) = atoi(argv[++i]);
        else if (a.size() > 1 && a[0] == '-') {
            fprintf(stderr, "unknown option %s\n\n%s", a.c_str(), kUsage);
            return 2;
        } else args.push_back(a);
    }
    if (args.size() != 3) {
        fputs(kUsage, stderr);
        return 2;
    }

    std::string text, input;
    if (!readFile(args[0], text)) {
        fprintf(stderr, "%s: %s\n", args[0].c_str(), strerror(errno));
        return 1;
    }
    nlohmann::json j = nlohmann::json::parse(text, nullptr, false);
    fx::Chain chain;
    std::string err;
    if (j.is_discarded()) err = "not valid JSON";
    else fx::chainFromJson(j, chain, err);
    if (!err.empty()) {
        fprintf(stderr, "%s: %s\n", args[0].c_str(), err.c_str());
        return 1;
    }
    if (!readFile(args[1], input)) {
        fprintf(stderr, "%s: %s\n", args[1].c_str(), strerror(errno));
        return 1;
    }

    fx::Engine engine;
    engine.setChain(chain, dither);
    engine.soxSeed(soxSeed);
    bool refused = false;
    for (size_t i = 0; i < chain.size(); i++)
        if (!engine.problems()[i].empty()) {
            fprintf(stderr, "%s: %s (sox would refuse the chain; left out here)\n", fx::info(chain[i].kind).name,
                    engine.problems()[i].c_str());
            refused = true;
        }

    fx::ThreadPool pool(soxSeed ? 1 : threads);
    const auto* in = reinterpret_cast<const uint8_t*>(input.data());
    size_t outLen = engine.fullLength(input.size(), 0);
    std::vector<uint8_t> out(outLen);
    engine.process(in, input.size(), 0, out.data(), outLen, pool, 1);
    if (bench > 0) {
        auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < bench; i++) engine.process(in, input.size(), 0, out.data(), outLen, pool, uint64_t(i + 2));
        double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / bench;
        fprintf(stderr, "%.2f ms per run (%zu bytes, %d threads)\n", ms, input.size(), pool.size());
    }

    std::ofstream f(args[2], std::ios::binary);
    if (!f.write(reinterpret_cast<const char*>(out.data()), std::streamsize(out.size()))) {
        fprintf(stderr, "%s: can't write\n", args[2].c_str());
        return 1;
    }
    return refused ? 3 : 0;
}
