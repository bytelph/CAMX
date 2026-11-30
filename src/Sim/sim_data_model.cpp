#include "Sim/sim_data_model.h"

#include <utility>

namespace camx::sim {

void SimDataModel::initStock(const TriMesh& stock, int maxDepth, int Nz, int Nx, int Ny,
                             double errorK) {
    stock_ = stock;
    bounds_ = stock.boundingBox();
    triDexel_.init(stock, Nz, Nx, Ny);
    octree_.initialize(stock, maxDepth, errorK);
#ifdef CAMX_HAS_OPENVDB
    vdb_.initialize(stock, 0.5);  // 论文默认体素 0.5mm(3.3.2.2)
#endif
}

void SimDataModel::initStock(const TriMesh& stock, int maxDepth, int dexelN, double errorK) {
    initStock(stock, maxDepth, dexelN, dexelN, dexelN, errorK);
}

void SimDataModel::setTools(std::vector<Tool> tools) {
    tools_.tools = std::move(tools);
}

void SimDataModel::setProgram(std::vector<Instruction> program) {
    program_ = std::move(program);
}

} // namespace camx::sim
