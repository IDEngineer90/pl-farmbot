// No ROS, camera handle, motion or grants. Invoked by python3 -m mapping.live.
#include "pair.hpp"
#include <rtabmap/core/CameraModel.h>
#include <rtabmap/core/Memory.h>
#include <rtabmap/core/Odometry.h>
#include <rtabmap/core/Rtabmap.h>
#include <rtabmap/core/Statistics.h>
#include <rtabmap/core/LocalGrid.h>
#include <rtabmap/core/LocalGridMaker.h>
#include <rtabmap/core/Signature.h>
#include <rtabmap/core/global_map/OccupancyGrid.h>
#include <algorithm>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <thread>

namespace fs=std::filesystem;
using namespace rtabmap;
static volatile std::sig_atomic_t running=1;
static void halt(int) { running=0; }
static double wall() {
    return std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}
static void pose(std::ostream &out,const Transform &p) {
    if (p.isNull()) throw std::runtime_error("null pose");
    float x,y,z,r,b,a;
    p.getTranslationAndEulerAngles(x,y,z,r,b,a);
    for (float v : {x,y,z,r,b,a}) {
        if (!std::isfinite(v)) throw std::runtime_error("invalid pose");
        out << ' ' << v;
    }
}

class Grid {
    LocalGridCache cache;
    LocalGridMaker maker;
    OccupancyGrid assembled;
    cv::Mat image;
    float x=0,y=0;
public:
    explicit Grid(const ParametersMap &params):maker(params),assembled(&cache,params){}
    void refresh(Rtabmap &map,const std::map<int,Transform> &poses) {
        if (!map.getMemory() || poses.empty()) throw std::runtime_error("empty map graph");
        for (const auto &item:poses) {
            const int id=item.first;
            if (id<=0 || cache.find(id)!=cache.end()) continue;
            auto d=map.getMemory()->getNodeData(id,false,false,false,true);
            cv::Mat ground,obstacles,empty;
            float cell=d.gridCellSize();
            cv::Point3f view=d.gridViewPoint();
            if (cell>0)
                d.uncompressData(nullptr,nullptr,nullptr,nullptr,&ground,&obstacles,&empty);
            if (ground.empty() && obstacles.empty() && empty.empty()) {
                // Desktop databases may have only RGB-D keyframes. Recreate
                // occupancy with their own saved camera models and poses.
                auto images=map.getMemory()->getNodeData(id,true,false,false,false);
                images.uncompressData();
                if (images.depthRaw().empty() || images.cameraModels().empty())
                    throw std::runtime_error("map lacks depth and occupancy");
                Signature node(images);
                node.setPose(item.second);
                maker.createLocalMap(node,ground,obstacles,empty,view);
                cell=maker.getCellSize();
            }
            if (!ground.empty() || !obstacles.empty() || !empty.empty())
                cache.add(id,ground,obstacles,empty,cell,view);
        }
        if (cache.empty()) throw std::runtime_error("database has no occupancy grids");
        assembled.update(poses);
        image=assembled.getMap(x,y);
        if (image.empty() || image.type()!=CV_8SC1)
            throw std::runtime_error("missing signed occupancy grid");
    }

    void save(const fs::path &path) const {
        if (image.total()>16000000) throw std::runtime_error("comparison grid too large");
        std::ofstream out(path,std::ios::binary);
        out << std::setprecision(17) << "PLGRID1 " << image.cols << ' ' << image.rows << ' '
            << assembled.getCellSize() << ' ' << x << ' ' << y << '\n';
        for (int row=0;row<image.rows;++row)
            out.write(reinterpret_cast<const char*>(image.ptr(row)),image.cols);
        out.close();
        if (!out) throw std::runtime_error("cannot write comparison grid");
    }

    void publish(const fs::path &dir,const Pair &f,const Transform &base,
                 const Transform &odom,double gridStamp, double fixStamp) const {
        const double res=assembled.getCellSize();
        const int w=std::min(image.cols,256), h=std::min(image.rows,256);
        int col=std::clamp(int(std::floor((base.x()-x)/res))-w/2,0,image.cols-w);
        int row=std::clamp(int(std::floor((base.y()-y)/res))-h/2,0,image.rows-h);
        std::ofstream out(dir/"tracking.tmp",std::ios::binary);
        out << std::setprecision(17) << "PLMAP1 " << f.token << ' ' << f.session << ' '
            << f.seq << ' ' << f.stamp << ' ' << gridStamp << ' ' << fixStamp
            << ' ' << res << ' ' << x+col*res << ' ' << y+row*res << ' ' << w << ' ' << h;
        pose(out,base);
        pose(out,odom);
        out << '\n';
        for(int i=0;i<h;++i)
            out.write(reinterpret_cast<const char*>(image.ptr(i+row)+col),w);
        out.close();
        if (!out) throw std::runtime_error("cannot write map");
        fs::rename(dir/"tracking.tmp",dir/"tracking.bin");
    }
};

// Reconstruct both surveys in the same optimized graph, with no live feed.
// The supervisor runs this in a private directory on a disposable database.
static void changes(const std::string &db,int selected) {
    ParametersMap params;
    params["Mem/IncrementalMemory"]="false";
    params["Mem/InitWMWithAllNodes"]="true";
    params["Optimizer/Strategy"]="0";
    params["Grid/3D"]="false";
    params["Grid/Sensor"]="1";
    params["Grid/CellSize"]="0.05";
    params["Grid/RangeMax"]="4";
    Rtabmap map;
    map.init(params,db);
    std::map<int,Transform> poses,previous,current;
    std::multimap<int,Link> edges;
    map.getGraph(poses,edges,true,true);
    if (!map.getMemory()) throw std::runtime_error("no database memory");
    bool found=false;
    for (const auto &item:poses) {
        if (item.first<=0) continue;
        const int session=map.getMemory()->getMapId(item.first,true);
        if (session<0) throw std::runtime_error("unknown node session");
        if (session==selected) {
            found=true;
            current.insert(item);
        } else if (!found) {
            previous.insert(item);
        }
    }
    if (previous.empty() || current.empty())
        throw std::runtime_error("missing linked sessions in optimized graph");
    for (bool latest:{false,true}) {
        Grid grid(params);
        grid.refresh(map,latest?current:previous);
        grid.save(latest?"current.grid":"previous.grid");
    }
    map.close(false);
}

int main(int argc,char **argv) {
    try {
        if (argc==4 && std::string(argv[1])=="--changes") {
            cv::setNumThreads(1);
            changes(argv[2],std::stoi(argv[3]));
            return 0;
        }
        if (argc!=18) throw std::runtime_error("expected directory, database, mode, token, serial and 3x4 extrinsics");
        const fs::path dir=argv[1], db=argv[2];
        const bool loc=std::string(argv[3])=="localize";
        const bool extend=std::string(argv[3])=="extend";
        if ((!loc && !extend && std::string(argv[3])!="new") || (loc||extend)!=fs::exists(db))
            throw std::runtime_error("invalid database or mode");
        const std::string token=argv[4], serial=argv[5];
        float t[12];
        for(int i=0;i<12;++i) t[i]=std::stof(argv[i+6]);
        Transform mount(t[0],t[1],t[2],t[3],t[4],t[5],t[6],t[7],t[8],t[9],t[10],t[11]);
        std::signal(SIGINT,halt);
        std::signal(SIGTERM,halt);
        cv::setNumThreads(1);
        ParametersMap params;
        params["Mem/IncrementalMemory"]=loc?"false":"true";
        params["Mem/InitWMWithAllNodes"]=(loc||extend)?"true":"false";
        params["Rtabmap/StartNewMapOnLoopClosure"]=extend?"true":"false";
        if (extend) {
            params["Mem/ReduceGraph"]="false";
            params["Mem/RehearsalSimilarity"]="1.0";
        }
        params["RGBD/CreateOccupancyGrid"]="true";
        params["Grid/Sensor"]="1";
        params["Grid/3D"]="false";
        params["Grid/RangeMax"]="4";
        params["Grid/CellSize"]="0.05";
        params["Grid/RayTracing"]="false";
        params["Reg/Strategy"]="0";
        params["Rtabmap/DetectionRate"]="0";
        params["Rtabmap/PublishStats"]="true";
        params["Optimizer/Strategy"]="0"; // TORO on the Pi
        std::unique_ptr<Odometry> odom(Odometry::create(params));
        Rtabmap map;
        map.init(params,db.string());
        std::set<int> original;
        if (extend) {
            if (!map.getMemory()) throw std::runtime_error("missing map memory");
            original=map.getMemory()->getAllSignatureIds();
            if (original.empty()) throw std::runtime_error("empty reference map");
        }
        Grid grid(params);
        Pair f;
        std::uint64_t last=0;
        std::string session;
        double gridStamp=0,fixStamp=0,attempt=0,lastStamp=0;
        while (running) {
            std::string active;
            std::ifstream marker(dir/"capture.enabled");
            if (!(marker>>active) || active!=token) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
            std::ifstream in(dir/"rgbd.bin",std::ios::binary);
            if (!in) continue;
            f.read(in);
            if (f.token!=token) continue;
            if (f.serial!=serial || (!session.empty() && session!=f.session))
                throw std::runtime_error("camera changed");
            if (last==f.seq) continue;
            if (f.seq<last || f.stamp<=lastStamp || wall()<f.stamp || wall()-f.stamp>.5)
                throw std::runtime_error("stale or reordered frame");
            last=f.seq;
            lastStamp=f.stamp;
            session=f.session;
            cv::Mat ir(f.height,f.width,CV_8UC1,f.ir.data()),depth;
            cv::Mat(f.height,f.width,CV_16UC1,f.depth.data()).convertTo(depth,CV_32FC1,f.scale);
            CameraModel model(f.fx,f.fy,f.cx,f.cy,mount,0.,ir.size());
            SensorData data(ir.clone(),depth,model,0,f.stamp);
            Transform raw=odom->process(data);
            if (raw.isNull()) throw std::runtime_error("visual odometry lost");
            if (f.stamp-attempt>=0.4) {
                attempt=f.stamp;
                if (map.process(data,raw)) {
                    auto &stats=map.getStatistics();
                    // Do not publish a pose until a global match to a pre-existing
                    // node anchors this new session in the original map.
                    if (extend && !fixStamp && !original.count(stats.loopClosureId()))
                        continue;
                    if (!loc || stats.loopClosureId()>0 || stats.proximityDetectionId()>0)
                        fixStamp=f.stamp;
                    if (fixStamp>0) {
                        grid.refresh(map,map.getLocalOptimizedPoses());
                        gridStamp=f.stamp;
                    }
                }
            }
            if (gridStamp>0) {
                Transform correction=map.getMapCorrection();
                if (correction.isNull()) throw std::runtime_error("map correction lost");
                grid.publish(dir,f,correction*raw,raw,gridStamp,fixStamp);
            }
        }
        map.close(!loc);
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "mapping stopped: " << e.what() << '\n';
        return 1;
    }
}
