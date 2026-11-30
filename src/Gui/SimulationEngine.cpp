#include "Gui/SimulationEngine.h"

#include <algorithm>

SimulationEngine::SimulationEngine(QObject* parent)
    : QObject(parent)
{
}

void SimulationEngine::handoff(const camx::sim::TriMesh& stock,
                               const std::vector<camx::sim::SweptCut>& cuts,
                               const camx::sim::SimOptions& opt,
                               camx::sim::OctreeStock octree,
                               int displaySubdivN)
{
    m_stock = stock;
    m_cuts = cuts;
    m_opt = opt;
    m_octree = std::move(octree);
    m_displaySubdivN = displaySubdivN;
    m_currentStep = 0;
    m_totalSteps = int(m_cuts.size());
    m_fineShown = false;
}

SimulationEngine::Frame SimulationEngine::latestFrame() const
{
    std::lock_guard<std::mutex> lk(m_frameMutex);
    return m_frame;  // shared_ptr 浅拷贝(原子引用计数)+ pose/step POD 拷贝
}

camx::sim::Posture SimulationEngine::currentToolPose() const
{
    if (m_cuts.empty())
        return camx::sim::Posture{};
    // 未应用任何切削段时,刀具置于首个切削段起点;否则置于最近一次切削段终点。
    return m_currentStep == 0 ? m_cuts.front().from : m_cuts[m_currentStep - 1].to;
}

void SimulationEngine::advanceTo(int target)
{
    target = std::clamp(target, 0, m_totalSteps);

    if (target != m_currentStep) {
        // 前进/回退前丢弃「停驻高模」的 Bricks,回到粗 SDF 状态再布尔:
        // 否则未被本步细分的叶子会残留上一停驻态的高模表面,与新切除混合成错误几何。
        m_octree.clearSubdivision();
        m_fineShown = false;

        if (target < m_currentStep) {
            // 回退:重建八叉树并重放到 target
            m_octree.initialize(m_stock, m_opt.maxDepth, m_opt.errorK);
            for (int i = 0; i < target; ++i)
                m_octree.subtractSweptTool(m_cuts[i], m_opt.stepSize, m_opt.slerpDirections);
        }
        else {
            for (int i = m_currentStep; i < target; ++i)
                m_octree.subtractSweptTool(m_cuts[i], m_opt.stepSize, m_opt.slerpDirections);
        }

        m_currentStep = target;
    }
}

void SimulationEngine::publish(bool lowLod)
{
    // 增量 MC 重建在 worker 线程执行(不阻塞 GUI),结果放进互斥保护的「最新帧」槽。
    // 优化 #2:dirty-leaf 增量表面更新——每步只重提取被本步布尔改动的叶子,其余叶子
    // 复制上一帧缓存区间,替代每帧全量 marching cubes 重建。
    // 优化 #4:播放/拖动(瞬态)只标记 LOD 聚类尺寸,真正的顶点聚类抽稀在渲染线程做——
    // 渲染线程有富余(逐帧 34ms 上传远小于 worker 的 58ms 布尔),不把 9ms 抽稀加进
    // 已是瓶颈的 worker,避免拉低播放帧率。停驻(单步/暂停/重置)置 0 → 上传全模。
    auto mesh = m_octree.reconstructSurfaceIncremental();
    const double lodCluster = (lowLod && mesh && !mesh->triangles.empty())
                                  ? m_lodFactor * m_octree.voxelSize()
                                  : 0.0;
    const camx::sim::Posture pose = currentToolPose();
    {
        std::lock_guard<std::mutex> lk(m_frameMutex);
        m_frame.mesh = std::move(mesh);
        m_frame.pose = pose;
        m_frame.step = m_currentStep;
        m_frame.lodCluster = lodCluster;
    }
    emit framePublished();
}

void SimulationEngine::showFine()
{
    // 已是当前步高模 → 只重推,不重复做昂贵的静态细分。
    if (!m_fineShown) {
        // 无切削(毛坯 step 0)时盒面本为平面,粗模已精确,跳过静态细分避免白白耗时。
        if (m_currentStep > 0)
            m_octree.staticSubdivide(m_displaySubdivN);
        m_fineShown = true;
    }
    publish();  // 停驻:高模(有 Bricks)
}

void SimulationEngine::cmdPlay()
{
    // 播完后再播放:回到起点重播(丢弃停驻高模,从粗 SDF 开始)。
    if (m_currentStep >= m_totalSteps) {
        m_octree.clearSubdivision();
        m_fineShown = false;
        m_octree.initialize(m_stock, m_opt.maxDepth, m_opt.errorK);
        m_currentStep = 0;
        publish();  // 立即显示毛坯起点帧,避免停驻高模残留
    }

    // 播放循环:逐段布尔 + 重建,直到播完或 GUI 线程 requestStop() 打断。
    // 默认播放中是瞬态帧,发抽稀低模(优化 #4)保证视口流畅;停驻态由 playFinished→cmdShowFine 补全模。
    // 若开启「播放中静态细分」选项(m_playSubdivide),则每步布尔后立即做 Bricks 细分并发布高模
    // (不抽稀),代价是每步多付 staticSubdivide + 逐 Brick MC 的开销(见 SimulationBar 的开关)。
    while (!m_stopPlay.load(std::memory_order_acquire) && m_currentStep < m_totalSteps) {
        advanceTo(m_currentStep + 1);
        if (m_playSubdivide.load(std::memory_order_acquire))
            showFine();      // 选项开启:静态细分 + 发布高模(内部幂等,step 0 跳过细分)
        else
            publish(true);   // 播放中:低模(粗模 + 顶点聚类抽稀)
    }

    emit playFinished();
}

void SimulationEngine::cmdStep(int delta)
{
    advanceTo(m_currentStep + delta);
    showFine();  // 单步停驻 → 高模
    emit commandDone();
}

void SimulationEngine::cmdSeekTo(int step)
{
    // 进度条拖动会高频触发:只做粗模快进(布尔重建),不叠加静态细分,保持拖动流畅。
    // 拖动是瞬态,发抽稀低模(优化 #4)进一步降上传成本;停驻后由暂停/单步补全模。
    advanceTo(step);
    publish(true);
    emit commandDone();
}

void SimulationEngine::cmdReset()
{
    advanceTo(0);
    showFine();  // step 0 无切削,内部会跳过细分,仅重推毛坯粗模
    emit commandDone();
}

void SimulationEngine::cmdShowFine()
{
    showFine();
    emit commandDone();
}
