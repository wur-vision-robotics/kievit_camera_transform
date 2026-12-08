// Protocol v1.0 conformance checker for the Kievit detection stream.
// Subscribes to the detection module's PUB socket and validates every
// message against the Communication Protocol (transport, framing, header,
// detection_data, status_data, heartbeat and liveness).

#include <zmq.hpp>
#include <zmq_addon.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <unistd.h>
#include <vector>

namespace {

using json = nlohmann::json;
using u64 = std::uint64_t;

constexpr const char* kDefaultEndpoint = "ipc:///tmp/kievit/detections.ipc";
constexpr u64 kNsPerMs = 1000000ull;
constexpr u64 kNsPerS = 1000000000ull;
constexpr u64 kLivenessNs = 2 * kNsPerS;
constexpr u64 kHeartbeatMaxNs = 1500 * kNsPerMs;
constexpr u64 kClockToleranceNs = 2 * kNsPerS;
constexpr u64 kMaxCaptureAgeNs = 10 * kNsPerS;

volatile std::sig_atomic_t g_stop = 0;

u64 now_ns(clockid_t clock) {
    timespec ts{};
    clock_gettime(clock, &ts);
    return static_cast<u64>(ts.tv_sec) * kNsPerS + static_cast<u64>(ts.tv_nsec);
}

double ms(u64 ns) { return static_cast<double>(ns) / 1e6; }

struct Stat {
    u64 n = 0;
    double min = 0, max = 0, sum = 0;
    void add(double v) {
        if (n == 0 || v < min) min = v;
        if (n == 0 || v > max) max = v;
        sum += v;
        ++n;
    }
    std::string str(const char* unit) const {
        if (n == 0) return "n/a";
        char buf[128];
        std::snprintf(buf, sizeof buf, "min %.1f / avg %.1f / max %.1f %s (n=%llu)", min, sum / n, max, unit,
                      static_cast<unsigned long long>(n));
        return buf;
    }
};

class Report {
public:
    bool expect(bool ok, const std::string& check, const std::string& why) {
        auto& c = checks_[check];
        if (ok) {
            ++c.pass;
        } else {
            ++c.fail;
            if (c.samples.size() < 3) c.samples.push_back(why);
        }
        return ok;
    }
    void declare(const std::string& check) { checks_[check]; }
    void note(const std::string& text) {
        if (notes_.insert(text).second) std::cerr << "note: " << text << "\n";
    }
    bool failed() const {
        return std::any_of(checks_.begin(), checks_.end(), [](const auto& c) { return c.second.fail > 0; });
    }
    void print() const {
        std::cout << "\n=== Protocol v1.0 checks ===\n";
        for (const auto& [name, c] : checks_) {
            const char* tag = c.fail ? "FAIL" : (c.pass ? "PASS" : "----");
            std::printf("[%s] %-46s %llu/%llu ok\n", tag, name.c_str(), static_cast<unsigned long long>(c.pass),
                        static_cast<unsigned long long>(c.pass + c.fail));
            for (const auto& s : c.samples) std::printf("         e.g. %s\n", s.c_str());
        }
    }

private:
    struct Check {
        u64 pass = 0, fail = 0;
        std::vector<std::string> samples;
    };
    std::map<std::string, Check> checks_;
    std::set<std::string> notes_;
};

struct Header {
    u64 timestamp = 0, capture_time = 0, capture_monotonic = 0, frame_id = 0;
    unsigned camera_id = 0, width = 0, height = 0;
};

struct CameraState {
    std::optional<u64> last_frame_id;
    std::optional<u64> last_capture_mono;
    unsigned width = 0, height = 0;
    u64 frame_gaps = 0, frames = 0, empty_frames = 0, boxes = 0;
    Stat age_ms, interval_ms, inference_ms;
};

struct State {
    std::map<unsigned, CameraState> cameras;
    std::optional<u64> last_rx_mono, last_status_rx_mono;
    u64 start_mono = 0, max_silence = 0, messages = 0, detection_msgs = 0, status_msgs = 0;
    std::map<int, u64> status_codes;
    bool seen_ok = false;
    u64 detections_before_ok = 0;
    Stat heartbeat_ms;
};

bool uint_field(const json& j, const char* key, u64 max, u64& out) {
    if (!j.contains(key) || !j[key].is_number_unsigned()) return false;
    out = j[key].get<u64>();
    return out <= max;
}

std::string field_list(const json& j, const std::set<std::string>& known) {
    std::string extra;
    for (const auto& [k, v] : j.items())
        if (!known.count(k)) extra += (extra.empty() ? "" : ", ") + k;
    return extra;
}

std::optional<Header> check_header(const json& msg, Report& r, const std::string& topic, u64 rx_real,
                                   u64 rx_mono) {
    if (!r.expect(msg.contains("header") && msg["header"].is_object(), "header: object present",
                  topic + " without header object"))
        return std::nullopt;
    const json& h = msg["header"];
    Header out;
    u64 v = 0;
    bool ok = true;
    const struct {
        const char* key;
        u64 max;
        u64* dst;
    } u64_fields[] = {{"timestamp", UINT64_MAX, &out.timestamp},
                      {"capture_time", UINT64_MAX, &out.capture_time},
                      {"capture_monotonic", UINT64_MAX, &out.capture_monotonic},
                      {"frame_id", UINT64_MAX, &out.frame_id}};
    for (const auto& f : u64_fields) {
        bool good = uint_field(h, f.key, f.max, *f.dst);
        ok &= r.expect(good, std::string("header.") + f.key + ": uint64", topic + " header." + f.key + " = " +
                                                                              (h.contains(f.key) ? h[f.key].dump() : "missing"));
    }
    v = 0;
    ok &= r.expect(uint_field(h, "camera_id", 255, v), "header.camera_id: uint8",
                   "camera_id = " + (h.contains("camera_id") ? h["camera_id"].dump() : "missing"));
    out.camera_id = static_cast<unsigned>(v);

    // A status sent before the first frame (frame_id 0) may carry a 0 x 0 size.
    bool has_frame = out.frame_id != 0 || topic == "detection_data";
    const struct {
        const char* key;
        unsigned* dst;
    } size_fields[] = {{"frame_width", &out.width}, {"frame_height", &out.height}};
    for (const auto& f : size_fields) {
        v = 0;
        bool good = uint_field(h, f.key, 65535, v) && (v > 0 || !has_frame);
        ok &= r.expect(good, std::string("header.") + f.key + ": uint16 > 0",
                       topic + " frame " + std::to_string(out.frame_id) + ": " + f.key + " = " +
                           (h.contains(f.key) ? h[f.key].dump() : "missing"));
        *f.dst = static_cast<unsigned>(v);
    }
    auto extra = field_list(h, {"timestamp", "capture_time", "capture_monotonic", "frame_id", "camera_id",
                                "frame_width", "frame_height"});
    if (!extra.empty()) r.note("header has extra fields: " + extra);
    if (!ok) return out;

    // Clock sanity: realtime/monotonic values must be nanoseconds on this host.
    u64 skew = out.timestamp > rx_real ? out.timestamp - rx_real : rx_real - out.timestamp;
    r.expect(skew < kClockToleranceNs, "header.timestamp: Unix ns, near now",
             "timestamp differs from local clock by " + std::to_string(ms(skew)) + " ms");
    if (has_frame) {
        r.expect(out.capture_time <= out.timestamp, "header: capture_time <= timestamp",
                 "capture_time is " + std::to_string(ms(out.capture_time - out.timestamp)) + " ms after timestamp");
        bool mono_ok = out.capture_monotonic <= rx_mono && rx_mono - out.capture_monotonic < kMaxCaptureAgeNs;
        r.expect(mono_ok, "header.capture_monotonic: shared CLOCK_MONOTONIC",
                 "capture_monotonic " + std::to_string(out.capture_monotonic) + " vs local " +
                     std::to_string(rx_mono));
    }
    return out;
}

void check_detection(const json& msg, const Header& h, Report& r, State& s) {
    s.detection_msgs++;
    if (!s.seen_ok) s.detections_before_ok++;
    u64 count = 0;
    bool count_ok = r.expect(uint_field(msg, "detection_count", 100, count), "detection_count: uint16 in 0..100",
                             "detection_count = " +
                                 (msg.contains("detection_count") ? msg["detection_count"].dump() : "missing"));
    bool arr_ok = r.expect(msg.contains("detections") && msg["detections"].is_array(), "detections: array",
                           "detections missing or not an array");
    if (count_ok && arr_ok)
        r.expect(msg["detections"].size() == count, "detections: length == detection_count",
                 "frame " + std::to_string(h.frame_id) + ": count " + std::to_string(count) + " vs " +
                     std::to_string(msg["detections"].size()) + " entries");
    bool inf_ok = msg.contains("inference_ms") && msg["inference_ms"].is_number() &&
                  msg["inference_ms"].get<double>() >= 0;
    r.expect(inf_ok, "inference_ms: number >= 0",
             "inference_ms = " + (msg.contains("inference_ms") ? msg["inference_ms"].dump() : "missing"));
    auto extra = field_list(msg, {"topic", "header", "detection_count", "detections", "inference_ms"});
    if (!extra.empty()) r.note("detection_data has extra fields: " + extra);

    auto& cam = s.cameras[h.camera_id];
    if (arr_ok) {
        for (const auto& d : msg["detections"]) {
            std::string where = "frame " + std::to_string(h.frame_id) + ": ";
            if (!r.expect(d.is_object(), "detection: object", where + "entry is " + d.dump())) continue;
            u64 cls = 0;
            r.expect(uint_field(d, "class_id", 255, cls), "detection.class_id: uint8",
                     where + "class_id = " + (d.contains("class_id") ? d["class_id"].dump() : "missing"));
            bool conf_ok = d.contains("confidence") && d["confidence"].is_number() &&
                           d["confidence"].get<double>() >= 0.0 && d["confidence"].get<double>() <= 1.0;
            r.expect(conf_ok, "detection.confidence: number in [0,1]",
                     where + "confidence = " + (d.contains("confidence") ? d["confidence"].dump() : "missing"));
            bool bbox_ok = d.contains("bbox") && d["bbox"].is_array() && d["bbox"].size() == 4 &&
                           std::all_of(d["bbox"].begin(), d["bbox"].end(), [](const json& x) { return x.is_number(); });
            if (!r.expect(bbox_ok, "detection.bbox: 4 numbers",
                          where + "bbox = " + (d.contains("bbox") ? d["bbox"].dump() : "missing")))
                continue;
            double x0 = d["bbox"][0], y0 = d["bbox"][1], x1 = d["bbox"][2], y1 = d["bbox"][3];
            r.expect(x0 <= x1 && y0 <= y1, "detection.bbox: min <= max", where + "bbox = " + d["bbox"].dump());
            bool inside = h.width == 0 || h.height == 0 || (x0 >= 0 && y0 >= 0 && x1 <= h.width && y1 <= h.height);
            r.expect(inside, "detection.bbox: clipped to frame",
                     where + "bbox " + d["bbox"].dump() + " outside " + std::to_string(h.width) + "x" +
                         std::to_string(h.height));
            bool norm = x1 <= 1.0 && y1 <= 1.0 && h.width > 1;
            r.expect(!norm, "detection.bbox: absolute pixels (not normalized)", where + "bbox " + d["bbox"].dump());
            auto dx = field_list(d, {"class_id", "confidence", "bbox"});
            if (!dx.empty()) r.note("detection entry has extra fields: " + dx);
        }
        cam.boxes += msg["detections"].size();
        if (msg["detections"].empty()) cam.empty_frames++;
    }

    // Frame bookkeeping per camera.
    if (cam.last_frame_id) {
        r.expect(h.frame_id > *cam.last_frame_id, "frame_id: strictly increasing per camera",
                 "camera " + std::to_string(h.camera_id) + ": frame " + std::to_string(h.frame_id) + " after " +
                     std::to_string(*cam.last_frame_id));
        if (h.frame_id > *cam.last_frame_id + 1) cam.frame_gaps++;
    }
    if (cam.last_capture_mono && h.capture_monotonic > *cam.last_capture_mono)
        cam.interval_ms.add(ms(h.capture_monotonic - *cam.last_capture_mono));
    if (cam.width && (cam.width != h.width || cam.height != h.height))
        r.note("camera " + std::to_string(h.camera_id) + " changed frame size");
    cam.last_frame_id = h.frame_id;
    cam.last_capture_mono = h.capture_monotonic;
    cam.width = h.width;
    cam.height = h.height;
    cam.frames++;
    if (h.timestamp >= h.capture_time) cam.age_ms.add(ms(h.timestamp - h.capture_time));
    if (inf_ok) cam.inference_ms.add(msg["inference_ms"].get<double>());
}

void check_status(const json& msg, const Header& h, Report& r, State& s, u64 rx_mono, bool verbose) {
    static const std::map<int, std::string> names = {
        {100, "OK"}, {200, "CAMERA_LOST"}, {300, "CV_OVERLOAD"}, {400, "MODEL_FAULT"}, {500, "SHUTDOWN"}};
    s.status_msgs++;
    if (s.last_status_rx_mono) {
        u64 gap = rx_mono - *s.last_status_rx_mono;
        s.heartbeat_ms.add(ms(gap));
        r.expect(gap <= kHeartbeatMaxNs, "status_data: 1 Hz heartbeat (gap <= 1.5 s)",
                 "status gap " + std::to_string(ms(gap)) + " ms");
    }
    s.last_status_rx_mono = rx_mono;

    bool code_ok = msg.contains("code") && msg["code"].is_number_integer() && names.count(msg["code"].get<int>());
    r.expect(code_ok, "status.code: one of 100/200/300/400/500",
             "code = " + (msg.contains("code") ? msg["code"].dump() : "missing"));
    bool name_ok = msg.contains("name") && msg["name"].is_string();
    r.expect(name_ok, "status.name: string", "name missing or not a string");
    if (code_ok && name_ok)
        r.expect(msg["name"] == names.at(msg["code"].get<int>()), "status.name: matches code",
                 "code " + msg["code"].dump() + " with name " + msg["name"].dump());
    r.expect(msg.contains("message") && msg["message"].is_string(), "status.message: string",
             "message missing or not a string");
    auto extra = field_list(msg, {"topic", "header", "code", "name", "message"});
    if (!extra.empty()) r.note("status_data has extra fields: " + extra);
    if (!code_ok) return;

    int code = msg["code"].get<int>();
    s.status_codes[code]++;
    if (code == 100) s.seen_ok = true;
    if (verbose || code != 100 || s.status_codes[code] == 1)
        std::cerr << "status " << code << " " << (name_ok ? msg["name"].get<std::string>() : "?") << " camera "
                  << h.camera_id << " frame " << h.frame_id << " "
                  << (msg.contains("message") && msg["message"].is_string() ? msg["message"].get<std::string>() : "")
                  << "\n";
}

void handle(std::vector<zmq::message_t>& parts, Report& r, State& s, bool verbose) {
    u64 rx_mono = now_ns(CLOCK_MONOTONIC);
    u64 rx_real = now_ns(CLOCK_REALTIME);
    s.messages++;
    if (s.last_rx_mono) s.max_silence = std::max(s.max_silence, rx_mono - *s.last_rx_mono);
    s.last_rx_mono = rx_mono;

    if (!r.expect(parts.size() == 2, "framing: 2-part multipart", std::to_string(parts.size()) + " parts"))
        return;
    std::string topic = parts[0].to_string();
    bool ascii = std::all_of(topic.begin(), topic.end(), [](unsigned char c) { return c >= 0x20 && c < 0x7f; });
    r.expect(ascii, "framing: part 1 ASCII topic", "topic bytes not printable ASCII");
    if (!r.expect(topic == "detection_data" || topic == "status_data", "framing: known topic",
                  "unknown topic '" + topic + "'"))
        return;

    json msg;
    try {
        msg = json::parse(parts[1].to_string());
    } catch (const json::exception& e) {
        r.expect(false, "framing: part 2 UTF-8 JSON", topic + ": " + e.what());
        return;
    }
    r.expect(true, "framing: part 2 UTF-8 JSON", "");
    if (!r.expect(msg.is_object(), "payload: JSON object", topic + " payload is " + std::string(msg.type_name())))
        return;
    r.expect(msg.contains("topic") && msg["topic"] == topic, "payload.topic == part 1 topic",
             "part1 '" + topic + "' vs topic " + (msg.contains("topic") ? msg["topic"].dump() : "missing"));

    auto h = check_header(msg, r, topic, rx_real, rx_mono);
    if (!h) return;
    if (topic == "detection_data") {
        check_detection(msg, *h, r, s);
        if (verbose)
            std::cerr << "detection camera " << h->camera_id << " frame " << h->frame_id << " boxes "
                      << (msg.contains("detections") && msg["detections"].is_array() ? msg["detections"].size() : 0)
                      << " age " << ms(h->timestamp - std::min(h->timestamp, h->capture_time)) << " ms\n";
    } else {
        check_status(msg, *h, r, s, rx_mono, verbose);
    }
}

void check_endpoint(const std::string& endpoint, Report& r) {
    const std::string prefix = "ipc://";
    if (endpoint.rfind(prefix, 0) != 0) {
        r.note("endpoint is not ipc://, the protocol specifies IPC on the same host");
        return;
    }
    std::filesystem::path sock = endpoint.substr(prefix.size());
    auto dir = sock.parent_path();
    bool dir_ok = std::filesystem::is_directory(dir);
    r.expect(dir_ok, "transport: IPC directory exists", dir.string() + " does not exist");
    if (dir_ok)
        r.expect(access(dir.c_str(), W_OK) == 0, "transport: IPC directory writable", dir.string() + " not writable");
    std::error_code ec;
    bool bound = std::filesystem::is_socket(sock, ec);
    r.expect(bound, "transport: PUB socket bound (socket file present)",
             sock.string() + " missing: is the detection module running?");
}

void usage() {
    std::cout << "Usage: zmq_check [--endpoint URI] [--duration SECONDS] [--verbose]\n"
                 "Subscribes to the detection stream and checks it against Communication Protocol v1.0.\n"
                 "Default endpoint " << kDefaultEndpoint << ", duration 10 s. Exit 0 = conformant.\n";
}

}  // namespace

int main(int argc, char** argv) {
    std::string endpoint = kDefaultEndpoint;
    double duration_s = 10.0;
    bool verbose = false;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--endpoint" && i + 1 < argc) {
            endpoint = argv[++i];
        } else if (a == "--duration" && i + 1 < argc) {
            duration_s = std::stod(argv[++i]);
        } else if (a == "--verbose" || a == "-v") {
            verbose = true;
        } else if (a == "--help" || a == "-h") {
            usage();
            return 0;
        } else {
            usage();
            return 2;
        }
    }
    std::signal(SIGINT, [](int) { g_stop = 1; });
    std::signal(SIGTERM, [](int) { g_stop = 1; });

    Report r;
    State s;
    for (const char* c : {"framing: 2-part multipart", "status.code: one of 100/200/300/400/500",
                          "detections: length == detection_count", "status_data: 1 Hz heartbeat (gap <= 1.5 s)",
                          "liveness: no silence > 2 s", "init: status 100 received"})
        r.declare(c);
    check_endpoint(endpoint, r);

    zmq::context_t ctx;
    zmq::socket_t sub(ctx, zmq::socket_type::sub);
    sub.set(zmq::sockopt::linger, 0);
    sub.set(zmq::sockopt::rcvhwm, 1000);
    sub.set(zmq::sockopt::rcvtimeo, 100);
    sub.set(zmq::sockopt::subscribe, "");
    sub.connect(endpoint);
    std::cerr << "listening on " << endpoint << " for " << duration_s << " s (Ctrl+C to stop early)\n";

    s.start_mono = now_ns(CLOCK_MONOTONIC);
    s.last_rx_mono = s.start_mono;
    const u64 end = s.start_mono + static_cast<u64>(duration_s * 1e9);
    while (!g_stop && now_ns(CLOCK_MONOTONIC) < end) {
        std::vector<zmq::message_t> parts;
        try {
            if (!zmq::recv_multipart(sub, std::back_inserter(parts))) continue;
        } catch (const zmq::error_t& e) {
            if (e.num() == EINTR) break;
            throw;
        }
        handle(parts, r, s, verbose);
    }
    u64 stop = now_ns(CLOCK_MONOTONIC);

    // Liveness covers the wait for the first message and the tail after the last one.
    u64 silence = std::max(s.max_silence, stop - *s.last_rx_mono);
    r.expect(s.messages > 0 && silence <= kLivenessNs, "liveness: no silence > 2 s",
             s.messages ? "longest silence " + std::to_string(ms(silence)) + " ms" : "no messages received at all");
    r.expect(s.seen_ok, "init: status 100 received", "no status_data with code 100 during the run");

    r.print();
    std::cout << "\n=== Stream summary ===\n";
    std::printf("run time            %.1f s\n", ms(stop - s.start_mono) / 1000.0);
    std::printf("messages            %llu (detection_data %llu, status_data %llu)\n",
                static_cast<unsigned long long>(s.messages), static_cast<unsigned long long>(s.detection_msgs),
                static_cast<unsigned long long>(s.status_msgs));
    std::printf("heartbeat interval  %s\n", s.heartbeat_ms.str("ms").c_str());
    for (const auto& [code, n] : s.status_codes)
        std::printf("status %d           x%llu\n", code, static_cast<unsigned long long>(n));
    if (s.detections_before_ok)
        std::printf("detections before first status 100: %llu (a controller must ignore these)\n",
                    static_cast<unsigned long long>(s.detections_before_ok));
    for (const auto& [id, c] : s.cameras) {
        std::printf("camera %u            %ux%u, %llu frames, %llu empty, %llu boxes, %llu frame_id gaps\n", id,
                    c.width, c.height, static_cast<unsigned long long>(c.frames),
                    static_cast<unsigned long long>(c.empty_frames), static_cast<unsigned long long>(c.boxes),
                    static_cast<unsigned long long>(c.frame_gaps));
        std::printf("  message age       %s\n", c.age_ms.str("ms").c_str());
        std::printf("  frame interval    %s\n", c.interval_ms.str("ms").c_str());
        std::printf("  inference         %s\n", c.inference_ms.str("ms").c_str());
    }
    bool ok = !r.failed();
    std::cout << "\nRESULT: " << (ok ? "CONFORMANT" : "NOT CONFORMANT") << "\n";
    return ok ? 0 : 1;
}
