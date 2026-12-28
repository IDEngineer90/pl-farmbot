#pragma once
#include <stdexcept>
#include <string>

// Keep all mapping-dependent RTAB parameters together. The supervisor
// passes an explicit mode after checking the operator request.
struct NativeMode {
    const bool localize;
    const bool extend;

    explicit NativeMode(const std::string &mode)
        : localize(mode=="localize"), extend(mode=="extend") {
        if (!localize && !extend && mode!="new")
            throw std::invalid_argument("invalid mapping mode");
    }

    bool needsExistingMap() const { return localize || extend; }
    bool savesMap() const { return !localize; }

    template<class Parameters> void configure(Parameters &params) const {
        params["Mem/IncrementalMemory"]=savesMap()?"true":"false";
        params["Mem/InitWMWithAllNodes"]=needsExistingMap()?"true":"false";
        params["Rtabmap/StartNewMapOnLoopClosure"]=extend?"true":"false";
        // Grid::refresh uses saved grids or reconstructs them from saved
        // keyframes. PL still checks the current depth independently.
        params["RGBD/CreateOccupancyGrid"]=savesMap()?"true":"false";
        if (extend) {
            params["Mem/ReduceGraph"]="false";
            params["Mem/RehearsalSimilarity"]="1.0";
        }
    }
};
