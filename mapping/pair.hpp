#pragma once
#include <cmath>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// One atomic file. D435 rectified left IR and Z16, little endian on Pi 5.
struct Pair {
    static constexpr int width=640, height=480, pixels=width*height;
    std::string session, token, serial;
    std::uint64_t seq=0;
    double stamp=0, fx=0, fy=0, cx=0, cy=0, scale=0;
    std::vector<unsigned char> ir;
    std::vector<std::uint16_t> depth;
    void read(std::istream &in) {
        char line[512];
        if (!in.getline(line,sizeof(line))) throw std::runtime_error("bad RGBD header");
        std::istringstream h(line);
        std::string magic,extra;
        if (!(h>>magic>>session>>token>>seq>>stamp>>serial>>fx>>fy>>cx>>cy>>scale) ||
            h>>extra || magic!="PLRGBD1" || !seq || !std::isfinite(stamp) ||
            session.size()!=32 || token.size()!=32 ||
            (session+token).find_first_not_of("0123456789abcdef")!=std::string::npos ||
            serial.empty() || serial.find_first_not_of("0123456789")!=std::string::npos ||
            !(fx>0 && fx<10000 && fy>0 && fy<10000 && cx>=0 && cx<width &&
              cy>=0 && cy<height && scale>0 && scale<=0.01))
            throw std::runtime_error("invalid RGBD calibration or session");
        ir.resize(pixels);
        depth.resize(pixels);
        if (!in.read(reinterpret_cast<char*>(ir.data()),pixels) ||
            !in.read(reinterpret_cast<char*>(depth.data()),pixels*2) ||
            in.peek()!=EOF) throw std::runtime_error("bad RGBD payload length");
    }
};
