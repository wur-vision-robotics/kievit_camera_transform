// Live viewer for the Kievit detection stream: prints every detection_data
// frame with each box's pixel centre, plus status changes and silence warnings.

#include <zmq.hpp>
#include <zmq_addon.hpp>
#include <nlohmann/json.hpp>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <string>
#include <vector>

namespace {

using json = nlohmann::json;
using u64 = std::uint64_t;

volatile std::sig_atomic_t g_stop = 0;

u64 mono_ns() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<u64>(ts.tv_sec) * 1000000000ull + static_cast<u64>(ts.tv_nsec);
}

u64 get_u64(const json& j, const char* key) {
    return j.contains(key) && j[key].is_number_unsigned() ? j[key].get<u64>() : 0;
}

void print_detection(const json& msg, bool show_empty) {
    const json& h = msg.value("header", json::object());
    const json& dets = msg.value("detections", json::array());
    if (dets.empty() && !show_empty) return;
    u64 ts = get_u64(h, "timestamp"), cap = get_u64(h, "capture_time");
    u64 cap_mono = get_u64(h, "capture_monotonic"), now = mono_ns();
    std::printf("frame %-7llu cam %llu  %llux%llu  age %6.1f ms  now-capture %6.1f ms  inf %5.1f ms  %zu nest%s\n",
                static_cast<unsigned long long>(get_u64(h, "frame_id")),
                static_cast<unsigned long long>(get_u64(h, "camera_id")),
                static_cast<unsigned long long>(get_u64(h, "frame_width")),
                static_cast<unsigned long long>(get_u64(h, "frame_height")), ts >= cap ? (ts - cap) / 1e6 : 0.0,
                now >= cap_mono && cap_mono ? (now - cap_mono) / 1e6 : 0.0, msg.value("inference_ms", 0.0),
                dets.size(), dets.size() == 1 ? "" : "s");
    int i = 0;
    for (const auto& d : dets) {
        const json& b = d.value("bbox", json::array());
        if (b.size() != 4) {
            std::printf("   #%d  malformed bbox %s\n", i++, b.dump().c_str());
            continue;
        }
        double x0 = b[0], y0 = b[1], x1 = b[2], y1 = b[3];
        std::printf("   #%d  class %d  conf %.2f  centre (%7.1f, %7.1f)  bottom-centre (%7.1f, %7.1f)  "
                    "box [%.1f, %.1f, %.1f, %.1f]  %.0fx%.0f px\n",
                    i++, d.value("class_id", -1), d.value("confidence", 0.0), (x0 + x1) / 2, (y0 + y1) / 2,
                    (x0 + x1) / 2, y1, x0, y0, x1, y1, x1 - x0, y1 - y0);
    }
    std::fflush(stdout);
}

void usage() {
    std::printf("Usage: zmq_watch [--endpoint URI] [--all] [--status]\n"
                "Prints every detection with its pixel centre.\n"
                "  --endpoint URI  default ipc:///tmp/kievit/detections.ipc\n"
                "  --all           also print frames with 0 detections\n"
                "  --status        print every status heartbeat, not only changes\n");
}

}  // namespace

int main(int argc, char** argv) {
    std::string endpoint = "ipc:///tmp/kievit/detections.ipc";
    bool show_empty = false, every_status = false;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--endpoint" && i + 1 < argc) {
            endpoint = argv[++i];
        } else if (a == "--all") {
            show_empty = true;
        } else if (a == "--status") {
            every_status = true;
        } else {
            usage();
            return a == "--help" || a == "-h" ? 0 : 2;
        }
    }
    std::signal(SIGINT, [](int) { g_stop = 1; });
    std::signal(SIGTERM, [](int) { g_stop = 1; });

    zmq::context_t ctx;
    zmq::socket_t sub(ctx, zmq::socket_type::sub);
    sub.set(zmq::sockopt::linger, 0);
    sub.set(zmq::sockopt::rcvhwm, 100);
    sub.set(zmq::sockopt::rcvtimeo, 200);
    sub.set(zmq::sockopt::subscribe, "");
    sub.connect(endpoint);
    std::fprintf(stderr, "watching %s (Ctrl+C to stop)\n", endpoint.c_str());

    int last_code = -1;
    u64 last_rx = mono_ns();
    bool silent = false;
    while (!g_stop) {
        std::vector<zmq::message_t> parts;
        try {
            if (!zmq::recv_multipart(sub, std::back_inserter(parts))) {
                if (!silent && mono_ns() - last_rx > 2000000000ull) {
                    std::printf("!! no messages for 2 s (communication fault per protocol)\n");
                    std::fflush(stdout);
                    silent = true;
                }
                continue;
            }
        } catch (const zmq::error_t& e) {
            if (e.num() == EINTR) break;
            throw;
        }
        last_rx = mono_ns();
        if (silent) std::printf("-- stream back\n");
        silent = false;
        if (parts.size() != 2) {
            std::printf("!! malformed: %zu parts\n", parts.size());
            continue;
        }
        std::string topic = parts[0].to_string();
        json msg;
        try {
            msg = json::parse(parts[1].to_string());
        } catch (const json::exception& e) {
            std::printf("!! bad JSON on %s: %s\n", topic.c_str(), e.what());
            continue;
        }
        if (topic == "detection_data") {
            print_detection(msg, show_empty);
        } else if (topic == "status_data") {
            int code = msg.value("code", -1);
            if (every_status || code != last_code) {
                std::printf("== STATUS %d %s  %s\n", code, msg.value("name", std::string("?")).c_str(),
                            msg.value("message", std::string()).c_str());
                std::fflush(stdout);
            }
            last_code = code;
        } else {
            std::printf("!! unknown topic '%s'\n", topic.c_str());
        }
    }
    return 0;
}
