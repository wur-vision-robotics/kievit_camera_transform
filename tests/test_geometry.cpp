#define NEST_NO_MAIN
#include "../src/nest_to_camera.cpp"
#include <functional>

using namespace nest;
void check(bool value, const std::string& msg) { if (!value) throw std::runtime_error(msg); }
void close_vec(const json& got, Vec expected, double tolerance=1e-8) {
    check(cv::norm(vec3(got)-expected) < tolerance,"Unexpected coordinates: " + got.dump());
}
void rejects(const std::function<void()>& fn) {
    bool caught=false;
    try { fn(); } catch (const std::exception&) { caught=true; }
    check(caught,"Invalid input was accepted");
}
json fixture_config() {
    auto c=calibration_template();
    c["K"]={{2000,0,2048},{0,2000,1080},{0,0,1}};
    c["distortion"]={0,0,0,0,0};
    c["pose"]["position_m"]={0,0,2};
    c["pose"]["pitch_down_deg"]=45;
    return c;
}
json fixture_message() {
    return {{"topic","detection_data"},
            {"header",{{"timestamp",std::uint64_t(1713071000123456789ULL)},
                       {"capture_time",std::uint64_t(1713071000119000001ULL)},
                       {"capture_monotonic",std::uint64_t(10000000000ULL)},
                       {"frame_id",38219}, {"camera_id",0},
                       {"frame_width",4096}, {"frame_height",2160}}},
            {"detection_count",1}, {"inference_ms",287.4},
            {"detections",json::array({{{"class_id",0},{"confidence",0.41},
                                       {"bbox",{2038,1070,2058,1090}}}})}};
}
void test_geometry() {
    auto c=fixture_config();
    Projector p(c);
    auto hit=convert(fixture_message(),p,"center")["detections"][0];
    close_vec(hit["point_machine_m"],{2,0,0});
    close_vec(hit["point_camera_m"],{0,0,std::sqrt(8.0)});
    c["pose"]["pitch_down_deg"]=90;
    c["pose"]["position_m"]={3,4,2};
    close_vec(Projector(c).pixel_to_ground(2248,1080)["point_machine_m"],{3,3.8,0});
    c["pose"]["pitch_down_deg"]=45;
    c["pose"]["yaw_deg"]=90;
    close_vec(Projector(c).pixel_to_ground(2048,1080)["point_machine_m"],{3,6,0});
    c["pose"]["yaw_deg"]=0;
    c["pose"]["pitch_down_deg"]=0;
    check(Projector(c).pixel_to_ground(2048,1080)["reason"]=="ray_parallel_to_ground","Parallel ray");
    check(Projector(c).pixel_to_ground(2048,500)["reason"]=="ground_intersection_behind_camera","Behind ray");
}
void test_distortion_and_matrix() {
    auto c=fixture_config();
    c["pose"]={{"position_m",{.3,-.2,2}}, {"pitch_down_deg",55}, {"yaw_deg",17}, {"roll_deg",8}};
    c["ground_plane"]={{"normal",{-.1,.05,1}}, {"d_m",-.2}};
    // Exercise every OpenCV coefficient-vector length, including rational,
    // thin-prism and tilted-sensor distortion.
    for (int length : {0,4,5,8,12,14}) {
        std::vector<double> coeffs(length,0);
        if (length>=4) { coeffs[0]=-.18; coeffs[1]=.03; coeffs[2]=.001; coeffs[3]=-.002; }
        if (length>=5) coeffs[4]=.003;
        if (length>=8) coeffs[5]=.001;
        if (length>=12) coeffs[8]=.0001;
        if (length>=14) { coeffs[12]=.002; coeffs[13]=-.003; }
        c["distortion"]=coeffs;
        Projector p(c);
        for (cv::Point2d xy : {cv::Point2d(1,0),cv::Point2d(2,.3),cv::Point2d(1.5,-.4)}) {
            Vec pm(xy.x,xy.y,.1*xy.x-.05*xy.y+.2);
            Vec pc=p.R.t()*(pm-p.t);
            std::vector<cv::Point3d> obj{{pc[0],pc[1],pc[2]}};
            std::vector<cv::Point2d> uv;
            cv::projectPoints(obj,Vec(0,0,0),Vec(0,0,0),cv::Mat(p.K),p.distortion,uv);
            auto hit=p.pixel_to_ground(uv[0].x,uv[0].y);
            close_vec(hit["point_camera_m"],pc);
            close_vec(hit["point_machine_m"],pm);
            auto matrix_config=c;
            matrix_config.erase("pose");
            json T=json::array();
            for (int i=0;i<3;++i) T.push_back({p.R(i,0),p.R(i,1),p.R(i,2),p.t[i]});
            T.push_back({0,0,0,1});
            matrix_config["T_machine_camera"]=T;
            close_vec(Projector(matrix_config).pixel_to_ground(uv[0].x,uv[0].y)["point_machine_m"],pm);
        }
    }
}
void test_protocol() {
    Projector p(fixture_config());
    auto m=fixture_message();
    auto out=convert(m,p,"center");
    check(json::parse(out.dump())["header"]["capture_time"].get<std::uint64_t>()==1713071000119000001ULL,
          "Lost timestamp precision");
    check(uint_value(json::parse("18446744073709551615"))==U64_MAX,"Lost uint64 max");
    rejects([&]{uint_value(json::parse("18446744073709551616"));});
    rejects([&]{uint_value(-1);});
    rejects([&]{uint_value(1.0);});
    rejects([&]{uint_value(true);});
    m["detections"]=json::array(); m["detection_count"]=0;
    check(convert(m,p,"center")["detections"].empty(),"Empty frame was suppressed");
    m=fixture_message(); m["detection_count"]=2;
    rejects([&]{convert(m,p,"center");});
    m=fixture_message(); m["header"]["frame_width"]=4112;
    rejects([&]{convert(m,p,"center");});
    m=fixture_message(); m["header"]["camera_id"]=1;
    rejects([&]{convert(m,p,"center");});
    m=fixture_message(); m["detections"][0]["bbox"]={0,0,-1,2};
    rejects([&]{convert(m,p,"center");});
    m=fixture_message(); m["detections"][0]["confidence"]=2;
    rejects([&]{convert(m,p,"center");});
    rejects([&]{Projector invalid(calibration_template());});
    auto c=fixture_config(); c["pose"]["position_m"]={0,0,0};
    rejects([&]{Projector invalid(c);});
    c=fixture_config(); c["T_machine_camera"]={{1,0,0,0},{0,1,0,0},{0,0,1,2},{0,0,0,1}};
    rejects([&]{Projector invalid(c);});
    c.erase("pose"); c["T_machine_camera"][0][0]=-1;
    rejects([&]{Projector invalid(c);});
}
void test_health() {
    auto m=fixture_message();
    json ok={{"topic","status_data"},{"code",100}};
    json bad={{"topic","status_data"},{"code",200}};
    ReceiverState s(100);
    s.accept(m,100); check(!s.latest,"Detection accepted before OK");
    s.accept(ok,110); s.accept(m,120); check(s.latest.has_value(),"Missing live frame");
    auto newer=m; newer["header"]["capture_monotonic"]=10000000100ULL;
    s.accept(newer,130); s.accept(m,140);
    check(s.latest==newer,"Newest detection not retained");
    s.accept(bad,150); check(!s.latest && !s.healthy,"Fault did not discard pending frame");
    s.accept(m,160); check(!s.latest,"Detection accepted during fault");
    s.accept(ok,170); s.accept(m,180); check(s.latest.has_value(),"Recovery failed");
    s.begin_drain(); check(!s.latest,"Previous batch reused");
    s.reject(); check(!s.healthy && s.rejected_messages==1,"Malformed message not counted");
    s.accept(ok,200); s.accept(m,210);
    check(s.expire(210+TIMEOUT_NS),"Communication timeout missed");
    s.accept(m,211+TIMEOUT_NS); check(!s.latest,"Timeout recovery did not require status 100");
}
void test_transport() {
    // Real ZeroMQ multipart roundtrip without requiring OS network/IPC sockets.
    zmq::context_t context(0);
    zmq::socket_t sender(context,zmq::socket_type::pair), receiver(context,zmq::socket_type::pair);
    sender.set(zmq::sockopt::linger,0); receiver.set(zmq::sockopt::linger,0);
    sender.bind("inproc://nest-test"); receiver.connect("inproc://nest-test");
    check(!receive(receiver),"Empty nonblocking read");
    const std::string payload=fixture_message().dump();
    check(sender.send(zmq::buffer("detection_data",14),zmq::send_flags::sndmore).has_value(),"Send topic");
    check(sender.send(zmq::buffer(payload),zmq::send_flags::none).has_value(),"Send payload");
    auto parts=receive(receiver);
    check(parts && parts->size()==2 && (*parts)[0]=="detection_data" && (*parts)[1]==payload,"Multipart receive failed");
    for (int i=0;i<3;++i)
        check(sender.send(zmq::buffer("bad",3),i<2?zmq::send_flags::sndmore:zmq::send_flags::none).has_value(),"Send malformed");
    parts=receive(receiver); check(parts && parts->empty(),"Extra multipart parts accepted");
    check(!receive(receiver),"Malformed multipart not fully drained");
}
int main() {
    try {
        test_geometry(); std::cout<<"PASS geometry and axes\n";
        test_distortion_and_matrix(); std::cout<<"PASS distorted roundtrip, tilted plane and matrix pose\n";
        test_protocol(); std::cout<<"PASS protocol validation and uint64 timestamps\n";
        test_health(); std::cout<<"PASS health, latest-frame selection and timeout\n";
        test_transport(); std::cout<<"PASS ZeroMQ multipart transport (inproc)\n";
        return 0;
    } catch (const std::exception& e) { std::cerr<<"FAIL: "<<e.what()<<'\n'; return 1; }
}
