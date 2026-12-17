// Read-only mapping process. Never opens a camera or issues motion.
#include <rtabmap/core/Rtabmap.h>
#include <rtabmap/core/Odometry.h>
#include <rtabmap/core/OdometryInfo.h>
#include <rtabmap/core/CameraModel.h>
#include <rtabmap/core/SensorData.h>
#include <opencv2/core.hpp>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <thread>
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>

namespace fs = std::filesystem;
using namespace rtabmap;
static volatile std::sig_atomic_t running = 1;
static void halt(int) { running = 0; }
static double now() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}
struct Frame {
    std::string session;
    unsigned long long seq = 0;
    double stamp = 0, fx = 0, fy = 0, cx = 0, cy = 0;
    cv::Mat rgb, depth;
};
static bool read_frame(const fs::path &path, Frame &f) {
    std::ifstream in(path, std::ios::binary);
    std::string line, magic;
    if (!std::getline(in, line) || line.size() > 512) return false;
    std::istringstream h(line);
    int w = 0, height = 0;
    if (!(h >> magic >> f.session >> f.seq >> f.stamp >> w >> height >> f.fx >> f.fy >> f.cx >> f.cy)
        || magic != "PLRGBD1" || f.session.size() != 32 ||
        f.session.find_first_not_of("0123456789abcdef") != std::string::npos ||
        w <= 0 || w > 640 || height <= 0 || height > 480 ||
        !std::isfinite(f.stamp) || !std::isfinite(f.fx) || !std::isfinite(f.fy) ||
        !std::isfinite(f.cx) || !std::isfinite(f.cy) || f.fx <= 0 || f.fy <= 0) return false;
    f.rgb = cv::Mat(height, w, CV_8UC3);
    f.depth = cv::Mat(height, w, CV_32FC1);
    in.read(reinterpret_cast<char*>(f.rgb.data), w * height * 3);
    in.read(reinterpret_cast<char*>(f.depth.data), w * height * 4);
    return bool(in) && in.peek() == EOF;
}
static void publish(const fs::path &dir, const std::string &state, const Frame &f,
                    const Transform &pose, unsigned updates, bool saved = false) {
    auto tmp = dir / "status.tmp";
    std::ofstream out(tmp);
    out << std::setprecision(15) << "{\"status\":\"" << state
        << "\",\"session\":\"" << f.session << "\",\"frame_sequence\":" << f.seq
        << ",\"capture_ts\":" << f.stamp << ",\"updated_ts\":" << now()
        << ",\"map_updates\":" << updates << ",\"database_saved\":" << (saved ? "true" : "false")
        << ",\"frame\":\"map_camera_mount\",\"execution_allowed\":false,\"pose\":";
    if (!pose.isNull()) {
        float x,y,z,r,p,a;
        pose.getTranslationAndEulerAngles(x,y,z,r,p,a);
        if (std::isfinite(x)&&std::isfinite(y)&&std::isfinite(z)&&std::isfinite(r)&&std::isfinite(p)&&std::isfinite(a))
            out << "{\"x_m\":" << x << ",\"y_m\":" << y << ",\"z_m\":" << z
                << ",\"roll_rad\":" << r << ",\"pitch_rad\":" << p << ",\"yaw_rad\":" << a << "}";
        else out << "null";
    } else out << "null";
    out << "}\n";
    out.close();
    if (!out) throw std::runtime_error("status write failed");
    fs::rename(tmp, dir / "status.json");
}
int main(int argc, char **argv) {
    if (argc != 3) { std::cerr << "usage: pl_rtabmap_worker FEED_DIR NEW_DATABASE.db\n"; return 2; }
    fs::path dir(argv[1]), db(argv[2]);
    fs::create_directories(dir);
    int lock = open((dir/"worker.lock").c_str(), O_CREAT|O_RDWR, 0600);
    if (lock < 0 || flock(lock, LOCK_EX|LOCK_NB) != 0) {
        std::cerr << "mapping worker already active or lock unavailable\n"; return 2;
    }
    if (fs::exists(db)) { std::cerr << "Refusing to overwrite existing database\n"; return 2; }
    if (db.has_parent_path()) fs::create_directories(db.parent_path());
    std::signal(SIGINT, halt); std::signal(SIGTERM, halt);
    cv::setNumThreads(1);
    Frame last;
    unsigned updates=0;
    try {
        ParametersMap params;
        params["Rtabmap/TimeThr"]="700";
        params["Rtabmap/MemoryThr"]="300";
        params["Rtabmap/DetectionRate"]="0"; // caller gates map updates
        params["RGBD/CreateOccupancyGrid"]="true";
        params["Grid/CellSize"]="0.05";
        params["Grid/RangeMax"]="4";
        std::unique_ptr<Odometry> odom(Odometry::create(params));
        Rtabmap map;
        map.init(params, db.string());
        double last_update=0;
        publish(dir, "waiting_for_frames", last, Transform(), updates);
        while (running) {
            Frame f;
            if (!read_frame(dir/"frame.bin", f) || now()-f.stamp > 1.0 || now()-f.stamp < -0.1) {
                publish(dir,"waiting_for_fresh_frames",last,Transform(),updates);
                std::this_thread::sleep_for(std::chrono::milliseconds(200)); continue;
            }
            if (!last.session.empty() && f.session != last.session) {
                publish(dir,"camera_session_changed",last,Transform(),updates);
                break; // never silently mix coordinate frames from different controller runs
            }
            if (f.seq <= last.seq) {
                std::this_thread::sleep_for(std::chrono::milliseconds(30)); continue;
            }
            last=f;
            CameraModel camera(f.fx,f.fy,f.cx,f.cy,CameraModel::opticalRotation(),0,f.rgb.size());
            SensorData data(f.rgb,f.depth,camera,0,f.stamp);
            OdometryInfo info;
            Transform odom_pose=odom->process(data,&info);
            if (odom_pose.isNull()) {
                publish(dir,"tracking_lost",f,Transform(),updates); continue;
            }
            if (f.stamp-last_update >= 1.0) {
                if (map.process(data,odom_pose)) ++updates;
                last_update=f.stamp;
            }
            Transform correction=map.getMapCorrection();
            if (updates == 0 || correction.isNull()) {
                publish(dir,"initializing_map",f,Transform(),updates); continue;
            }
            publish(dir,"tracking",f,correction*odom_pose,updates);
        }
        map.close(true);
        publish(dir,"stopped",last,Transform(),updates,fs::exists(db));
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << "\n";
        try { publish(dir,"error",last,Transform(),updates); } catch (...) {}
        return 1;
    }
}
