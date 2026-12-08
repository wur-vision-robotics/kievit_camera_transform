// C++17 / Linux. Always subscribes to the Kievit detector when run normally.
// Build and calibration instructions: README.md. No Python or IDS SDK required.
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <time.h>
#include <unistd.h>
#include <vector>

namespace nest {
using json = nlohmann::json;
using Vec = cv::Vec3d;
using Mat = cv::Matx33d;
constexpr auto U64_MAX = std::numeric_limits<std::uint64_t>::max();
constexpr std::uint64_t TIMEOUT_NS = 2000000000ULL;

void require(bool ok, const std::string& message) {
    if (!ok) throw std::invalid_argument(message);
}
double number(const json& j) {
    require(j.is_number(), "Expected a number (fill all null calibration values)");
    const double v = j.get<double>();
    require(std::isfinite(v), "Expected a finite number");
    return v;
}
std::uint64_t uint_value(const json& j, std::uint64_t low = 0,
                         std::uint64_t high = U64_MAX) {
    require(j.is_number_integer(), "Expected an integer");
    if (!j.is_number_unsigned()) require(j.get<std::int64_t>() >= 0, "Negative unsigned integer");
    const auto v = j.get<std::uint64_t>();
    require(v >= low && v <= high, "Integer out of range");
    return v;
}
void array_size(const json& j, std::size_t n) {
    require(j.is_array() && j.size() == n, "Incorrect array shape");
}
Vec vec3(const json& j) {
    array_size(j, 3);
    return {number(j[0]), number(j[1]), number(j[2])};
}
json to_json(const Vec& v) { return json::array({v[0], v[1], v[2]}); }
bool finite(const Vec& v) {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}
Mat rz(double a) {
    const auto c = std::cos(a), s = std::sin(a);
    return {c,-s,0, s,c,0, 0,0,1};
}
std::uint64_t monotonic_ns() {
    timespec ts{};
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        throw std::runtime_error("clock_gettime(CLOCK_MONOTONIC) failed");
    return static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ULL
         + static_cast<std::uint64_t>(ts.tv_nsec);
}
json read_json(const std::string& path) {
    std::ifstream stream(path);
    if (!stream) throw std::runtime_error("Cannot open " + path);
    // Parse the entire file: reject trailing garbage rather than ignoring it.
    return json::parse(std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>());
}

class Projector {
public:
    int camera_id, width, height;
    Mat K, R;
    Vec t, n;
    double d;
    std::vector<double> distortion;

    explicit Projector(const json& config) {
        camera_id = static_cast<int>(uint_value(config.at("camera_id"), 0, 255));
        const auto& size = config.at("image_size");
        array_size(size, 2);
        width = static_cast<int>(uint_value(size[0], 1, 65535));
        height = static_cast<int>(uint_value(size[1], 1, 65535));
        const auto& intrinsic = config.at("K");
        array_size(intrinsic, 3);
        for (int i = 0; i < 3; ++i) {
            array_size(intrinsic[i], 3);
            for (int j = 0; j < 3; ++j) K(i,j) = number(intrinsic[i][j]);
        }
        require(K(0,0) > 0 && K(1,1) > 0 && std::abs(K(0,1)) < 1e-12 &&
                std::abs(K(1,0)) < 1e-12 && std::abs(K(2,0)) < 1e-12 &&
                std::abs(K(2,1)) < 1e-12 && std::abs(K(2,2)-1) < 1e-12,
                "K must be an OpenCV zero-skew intrinsic matrix with positive focal lengths");
        require(config.at("distortion_model") == "opencv_pinhole", "Only opencv_pinhole distortion is supported");
        const auto& coeffs = config.at("distortion");
        require(coeffs.is_array(), "distortion must be an array");
        const auto count = coeffs.size();
        require(count == 0 || count == 4 || count == 5 || count == 8 || count == 12 || count == 14,
                "distortion must have 0,4,5,8,12,14 coefficients");
        for (const auto& v : coeffs) distortion.push_back(number(v));
        if (distortion.empty()) distortion.assign(5, 0);
        require(config.contains("pose") != config.contains("T_machine_camera"),
                "Supply exactly one of pose or T_machine_camera");
        if (config.contains("pose")) {
            const auto& pose = config.at("pose");
            t = vec3(pose.at("position_m"));
            const double degrees = std::acos(-1.0) / 180.0;
            const double yaw = number(pose.at("yaw_deg")) * degrees;
            const double pitch = number(pose.at("pitch_down_deg")) * degrees;
            const double roll = number(pose.at("roll_deg")) * degrees;
            const double c = std::cos(pitch), s = std::sin(pitch);
            const Mat ry(c,0,s, 0,1,0, -s,0,c);
            const Mat horizontal(0,0,1, -1,0,0, 0,-1,0);
            R = rz(yaw) * ry * horizontal * rz(roll);
        } else {
            const auto& T = config.at("T_machine_camera");
            array_size(T, 4);
            for (int i = 0; i < 4; ++i) {
                array_size(T[i], 4);
                for (int j = 0; j < 4; ++j) {
                    const double v = number(T[i][j]);
                    if (i < 3 && j < 3) R(i,j) = v;
                    else if (i < 3) t[i] = v;
                    else require(std::abs(v - (j == 3 ? 1.0 : 0.0)) < 1e-9, "Invalid transform bottom row");
                }
            }
        }
        require(cv::norm(cv::Mat(R.t()*R - Mat::eye())) < 1e-6 &&
                std::abs(cv::determinant(cv::Mat(R)) - 1) < 1e-6,
                "Camera rotation must be a proper orthonormal rotation");
        const auto& plane = config.at("ground_plane");
        n = vec3(plane.at("normal"));
        d = number(plane.at("d_m"));
        const double norm = cv::norm(n);
        require(std::isfinite(norm) && norm > 1e-12, "Ground normal must be nonzero");
        n /= norm;
        d /= norm;
        const double offset = n.dot(t) + d;
        require(std::isfinite(offset) && std::abs(offset) > 1e-9, "Camera lies on the ground plane or pose is invalid");
    }

    json pixel_to_ground(double u, double v) const {
        require(std::isfinite(u) && std::isfinite(v), "Pixel must be finite");
        std::vector<cv::Point2d> input{{u,v}}, xy;
        cv::undistortPoints(input, xy, cv::Mat(K), distortion, cv::noArray(), cv::noArray(),
                            cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 50, 1e-12));
        const Vec ray(xy[0].x, xy[0].y, 1.0);
        require(finite(ray), "Nonfinite undistorted ray");
        std::vector<cv::Point3d> object{{ray[0],ray[1],ray[2]}};
        std::vector<cv::Point2d> back;
        cv::projectPoints(object, Vec(0,0,0), Vec(0,0,0), cv::Mat(K), distortion, back);
        const double error = cv::norm(back[0] - input[0]);
        require(std::isfinite(error) && error <= 0.01, "Undistortion failed to converge within 0.01 pixel");
        const double norm = cv::norm(ray);
        require(std::isfinite(norm) && norm > 0, "Invalid ray norm");
        const Vec unit = ray / norm;
        const Vec direction = R * unit;
        const double denominator = n.dot(direction);
        json out = {{"pixel_uv", {u,v}}, {"ray_camera_unit", to_json(unit)},
                    {"point_camera_m", nullptr}, {"point_machine_m", nullptr},
                    {"range_m", nullptr}, {"valid", false}, {"reason", nullptr}};
        if (std::abs(denominator) < 1e-9) {
            out["reason"] = "ray_parallel_to_ground";
            return out;
        }
        const double distance = -(n.dot(t) + d) / denominator;
        if (distance <= 0) {
            out["reason"] = "ground_intersection_behind_camera";
            return out;
        }
        const Vec pc = distance * unit;
        const Vec pm = R * pc + t;
        require(std::isfinite(distance) && finite(pc) && finite(pm), "Nonfinite intersection");
        out["point_camera_m"] = to_json(pc);
        out["point_machine_m"] = to_json(pm);
        out["range_m"] = distance;
        out["valid"] = true;
        return out;
    }
};

void validate_message(const json& msg, const Projector& p) {
    require(msg.is_object(), "Message must be an object");
    const auto topic = msg.at("topic").get<std::string>();
    require(topic == "detection_data" || topic == "status_data", "Unknown topic");
    const auto& h = msg.at("header");
    for (const auto* key : {"timestamp", "capture_time", "capture_monotonic", "frame_id"}) uint_value(h.at(key));
    require(uint_value(h.at("camera_id"),0,255) == static_cast<unsigned>(p.camera_id), "camera_id differs from calibration");
    const auto width = uint_value(h.at("frame_width"),1,65535);
    const auto height = uint_value(h.at("frame_height"),1,65535);
    if (topic == "status_data") {
        uint_value(msg.at("code"),0,65535);
        require(msg.at("name").is_string() && msg.at("message").is_string(), "Invalid status name/message");
        return;
    }
    require(width == static_cast<unsigned>(p.width) && height == static_cast<unsigned>(p.height),
            "Frame size differs from calibration; adjust K for the actual ROI/resize");
    const auto count = uint_value(msg.at("detection_count"),0,100);
    const auto& detections = msg.at("detections");
    require(detections.is_array() && detections.size() == count, "detection_count mismatch");
    require(number(msg.at("inference_ms")) >= 0, "inference_ms must be nonnegative");
    for (const auto& det : detections) {
        uint_value(det.at("class_id"),0,255);
        const double score = number(det.at("confidence"));
        require(score >= 0 && score <= 1, "Invalid confidence");
        const auto& b = det.at("bbox");
        array_size(b,4);
        const double x0=number(b[0]), y0=number(b[1]), x1=number(b[2]), y1=number(b[3]);
        require(0 <= x0 && x0 <= x1 && x1 <= width && 0 <= y0 && y0 <= y1 && y1 <= height,
                "Invalid bbox bounds");
    }
}

json convert(const json& msg, const Projector& p, const std::string& anchor) {
    validate_message(msg,p);
    require(msg.at("topic") == "detection_data", "Expected detection_data");
    require(anchor == "center" || anchor == "bottom-center", "Unknown anchor");
    json detections = json::array();
    for (const auto& det : msg.at("detections")) {
        const auto& b = det.at("bbox");
        const double u = (number(b[0]) + number(b[2])) / 2;
        const double v = anchor == "center" ? (number(b[1]) + number(b[3])) / 2 : number(b[3]);
        json out = det;
        out.update(p.pixel_to_ground(u,v));
        detections.push_back(std::move(out));
    }
    return {{"topic","nest_coordinates"}, {"header",msg.at("header")}, {"anchor",anchor},
            {"geometry","flat_ground"}, {"units","m"},
            {"detection_count",detections.size()}, {"detections",detections}};
}

// State is separate from transport to make health handling deterministic to test.
struct ReceiverState {
    bool healthy = false;
    std::uint64_t last_valid_ns;
    std::uint64_t rejected_messages = 0;
    std::optional<json> latest;
    explicit ReceiverState(std::uint64_t now) : last_valid_ns(now) {}
    void begin_drain() { latest.reset(); }
    bool expire(std::uint64_t now) {
        if (now >= last_valid_ns && now-last_valid_ns >= TIMEOUT_NS) {
            healthy = false;
            latest.reset();
            return true;
        }
        return false;
    }
    void reject() { healthy = false; latest.reset(); ++rejected_messages; }
    void accept(const json& msg, std::uint64_t now) {
        last_valid_ns = now;
        if (msg.at("topic") == "status_data") {
            healthy = uint_value(msg.at("code")) == 100;
            if (!healthy) latest.reset();
        } else if (healthy && (!latest ||
            uint_value(msg.at("header").at("capture_monotonic")) >=
            uint_value(latest->at("header").at("capture_monotonic")))) latest = msg;
    }
};

volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }
bool text_output = false;

// Human-readable rendering of nest_coordinates and converter_fault messages.
void print_text(const json& j) {
    char line[256];
    if (j.value("topic", "") == "converter_fault") {
        std::cout << "!! " << j.value("reason", std::string("fault")) << '\n';
        return;
    }
    const auto& h = j.at("header");
    std::snprintf(line, sizeof line, "frame %-7llu cam %llu  age %5.0f ms  %zu nest%s\n",
                  static_cast<unsigned long long>(h.value("frame_id", 0ull)),
                  static_cast<unsigned long long>(h.value("camera_id", 0ull)),
                  j.value("age_s_at_conversion", 0.0) * 1e3, j.at("detections").size(),
                  j.at("detections").size() == 1 ? "" : "s");
    std::cout << line;
    int i = 0;
    for (const auto& d : j.at("detections")) {
        const auto& uv = d.at("pixel_uv");
        std::snprintf(line, sizeof line, "  #%d conf %.2f  pixel (%6.1f, %6.1f)  ", i++, d.value("confidence", 0.0),
                      uv[0].get<double>(), uv[1].get<double>());
        std::cout << line;
        if (!d.value("valid", false)) {
            std::cout << "no ground position: " << d.value("reason", std::string("invalid")) << '\n';
            continue;
        }
        const auto& p = d.at("point_machine_m");
        const double x = p[0], y = p[1], z = p[2];
        std::snprintf(line, sizeof line, "x %6.2f  y %6.2f  z %6.2f  ray %5.2f m\n", x, y, z,
                      std::sqrt(x * x + y * y + z * z));
        std::cout << line;
    }
}

void emit(const json& j) {
    if (text_output) print_text(j);
    else std::cout << j.dump() << '\n';
    std::cout << std::flush;
    if (!std::cout) throw std::runtime_error("Cannot write output");
}
// Drain the complete multipart envelope even when its part count is invalid.
// Only the first two parts are retained, preventing arbitrary memory accumulation.
std::optional<std::vector<std::string>> receive(zmq::socket_t& socket) {
    zmq::message_t part;
    if (!socket.recv(part, zmq::recv_flags::dontwait)) return std::nullopt;
    std::vector<std::string> parts;
    std::size_t count = 0;
    while (true) {
        if (count < 2) parts.emplace_back(part.to_string());
        ++count;
        if (!part.more()) break;
        if (!socket.recv(part, zmq::recv_flags::none)) throw std::runtime_error("Incomplete multipart message");
    }
    if (count != 2) parts.clear();
    return parts;
}

void subscribe(const Projector& p, const std::string& endpoint,
               const std::string& anchor, double max_age_s) {
    zmq::context_t context(1);
    zmq::socket_t socket(context, zmq::socket_type::sub);
    socket.set(zmq::sockopt::linger,0);
    socket.set(zmq::sockopt::rcvhwm,3);
    socket.set(zmq::sockopt::maxmsgsize,std::int64_t(1024*1024));
    socket.set(zmq::sockopt::subscribe,"detection_data");
    socket.set(zmq::sockopt::subscribe,"status_data");
    socket.connect(endpoint); // Detection module binds PUB; this process always connects SUB.
    std::cerr << "Subscribed to " << endpoint << '\n';
    ReceiverState state(monotonic_ns());
    std::string last_fault;
    auto fault = [&](const std::string& reason) {
        if (reason != last_fault) {
            emit({{"topic","converter_fault"}, {"reason",reason},
                  {"rejected_messages",state.rejected_messages}});
            last_fault = reason;
        }
    };
    fault("waiting_for_status_100");
    while (running) {
        zmq::pollitem_t item{socket.handle(),0,ZMQ_POLLIN,0};
        try { zmq::poll(&item,1,std::chrono::milliseconds(100)); }
        catch (const zmq::error_t& e) { if (e.num() == EINTR) continue; throw; }
        if (!running) break;
        state.begin_drain();
        if (state.expire(monotonic_ns())) fault("communication_timeout_2s");
        bool exhausted = true;
        for (int i = 0; i < 10000 && running; ++i) {
            auto parts = receive(socket);
            if (!parts) { exhausted = false; break; }
            try {
                require(parts->size() == 2, "Expected two multipart parts");
                const json msg = json::parse((*parts)[1]);
                require(msg.at("topic") == (*parts)[0], "Multipart and JSON topics disagree");
                validate_message(msg,p);
                state.accept(msg,monotonic_ns());
                if (msg.at("topic") == "status_data" && !state.healthy)
                    fault("status_" + std::to_string(uint_value(msg.at("code"))) + ": " + msg.at("message").get<std::string>());
            } catch (const std::exception& e) {
                state.reject();
                std::cerr << "Rejected message " << state.rejected_messages << ": " << e.what() << '\n';
                fault(std::string("malformed_message: ") + e.what());
            }
        }
        if (!running) break;
        if (exhausted) { state.latest.reset(); fault("receive_drain_limit"); }
        if (state.expire(monotonic_ns())) fault("communication_timeout_2s");
        if (!state.latest || !state.healthy) continue;
        const auto now = monotonic_ns();
        const auto captured = uint_value(state.latest->at("header").at("capture_monotonic"));
        if (captured > now || static_cast<double>(now-captured)/1e9 > max_age_s) {
            fault("stale_or_future_capture_time");
            continue;
        }
        json result;
        try {
            result = convert(*state.latest,p,anchor);
            result["age_s_at_conversion"] = static_cast<double>(now-captured)/1e9;
        } catch (const std::exception& e) {
            fault(std::string("conversion_error: ") + e.what());
            continue;
        }
        emit(result);
        last_fault.clear();
    }
}

json calibration_template() {
    return {{"camera_id",0}, {"image_size",{4096,2160}},
            {"K",{{nullptr,0,nullptr},{0,nullptr,nullptr},{0,0,1}}},
            {"distortion_model","opencv_pinhole"},
            {"distortion",{nullptr,nullptr,nullptr,nullptr,nullptr}},
            {"pose",{{"position_m",{0,0,nullptr}}, {"yaw_deg",0}, {"pitch_down_deg",nullptr}, {"roll_deg",0}}},
            {"ground_plane",{{"normal",{0,0,1}}, {"d_m",0}}}};
}
void write_template(const std::string& path) {
    // Exclusive create: never overwrite measured calibration.
    FILE* file = std::fopen(path.c_str(),"wx");
    if (!file) throw std::runtime_error("Cannot create template (already exists or path is unwritable): " + path);
    const std::string contents = calibration_template().dump(2) + '\n';
    const bool written = std::fwrite(contents.data(),1,contents.size(),file) == contents.size();
    const bool closed = std::fclose(file) == 0;
    require(written && closed,"Failed writing calibration template");
    std::cerr << "Fill null values and verify image_size, pose and ground plane before running.\n";
}
struct Options {
    std::string calibration = "calibration.json";
    std::string endpoint = "ipc:///tmp/kievit/detections.ipc";
    std::string anchor = "center", template_path, format = "auto";
    double max_age_s = 1;
    bool help = false;
};
Options options(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string key = argv[i];
        if (key == "--help" || key == "-h") { o.help = true; continue; }
        require(key == "--calibration" || key == "--endpoint" || key == "--anchor" ||
                key == "--max-age-s" || key == "--write-template" || key == "--format", "Unknown option: " + key);
        require(i+1 < argc, "Missing value for " + key);
        const std::string value = argv[++i];
        if (key == "--calibration") o.calibration = value;
        else if (key == "--endpoint") o.endpoint = value;
        else if (key == "--anchor") o.anchor = value;
        else if (key == "--write-template") o.template_path = value;
        else if (key == "--format") o.format = value;
        else {
            std::size_t consumed = 0;
            o.max_age_s = std::stod(value,&consumed);
            require(consumed == value.size(),"Invalid --max-age-s");
        }
    }
    require(o.anchor == "center" || o.anchor == "bottom-center", "Invalid --anchor");
    require(o.format == "auto" || o.format == "text" || o.format == "json", "Invalid --format");
    require(std::isfinite(o.max_age_s) && o.max_age_s > 0, "--max-age-s must be finite and positive");
    return o;
}
} // namespace nest

#ifndef NEST_NO_MAIN
int main(int argc, char** argv) {
    try {
        const auto o = nest::options(argc,argv);
        if (o.help) {
            std::cout << "Usage: nest_to_camera [--calibration calibration.json] [--endpoint IPC_URI]\n"
                         "                      [--anchor center|bottom-center] [--max-age-s 1.0]\n"
                         "                      [--format auto|text|json]  (auto: text on a terminal, JSON when piped)\n"
                         "Setup: nest_to_camera --write-template calibration.json\n"
                         "Normal execution ALWAYS subscribes to detection_data and status_data.\n";
            return 0;
        }
        if (!o.template_path.empty()) { nest::write_template(o.template_path); return 0; }
        nest::text_output = o.format == "text" || (o.format == "auto" && isatty(STDOUT_FILENO));
        const nest::Projector projector(nest::read_json(o.calibration));
        std::signal(SIGINT,nest::stop);
        std::signal(SIGTERM,nest::stop);
        nest::subscribe(projector,o.endpoint,o.anchor,o.max_age_s);
        return 0;
    } catch (const zmq::error_t& e) {
        if (!nest::running && e.num() == EINTR) return 0;
        std::cerr << "ZeroMQ error: " << e.what() << '\n';
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << '\n';
    }
    return 1;
}
#endif
