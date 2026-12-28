# CAMX 开发指引

适用于整个仓库。默认使用中文沟通，代码命名和格式沿用所在模块的风格。

## 开始工作

- 先运行 `git status --short`，阅读相关文件的现有差异，保留用户未提交的修改。
- 用 `README.md` 了解项目，用 `PLAN.md` 查设计目标。确认功能是否落地时，检查 `src/CMakeLists.txt`、模块构建文件和调用点。`CLAUDE.md` 中的阶段、工具路径和测试说明可能过时。
- 避免直接编辑构建产物、`src/3rdparty/` 和 `reference/`。新增源码、QML 或测试时检查对应 CMake 注册。

## 代码导航

CAMX 是 Windows 上的 C++17 CAM 应用，使用 Qt 6 Quick/QML 和 OpenCASCADE。

- `src/Main/main.cpp` 负责启动。界面在 `src/Gui/qml/`，C++ 控制器和 `GraphicsViewport` 在 `src/Gui/`。排查交互时从 QML 信号、绑定追踪到控制器。
- `src/Graphics/` 封装 OCCT AIS 渲染，保持独立于 Qt。修改视口时注意 Qt Quick 渲染线程和 GUI 线程之间的状态同步。
- `src/Nc/`、`src/Sim/`、`src/ToolLib/` 分别负责数控程序、仿真和刀具库。算法放在对应模块，避免引入界面依赖。修改运动或切削逻辑时核对单位、坐标系和边界条件。
- Web 功能涉及 `src/WebView/` 和 `web/viewer/`。修改通信格式时同步检查两端。`Graphics` 和 `WebView` 随 `CAMX_WITH_OCCT` 启用。

## Windows PowerShell 工作流

在仓库根目录执行。当前 `build/` 使用 Visual Studio 2022 x64 多配置生成器。首次配置可用根目录脚本，默认 Qt 6.8.3，可通过 `QT_DIR` 和 `OCCT_DIR` 指定安装位置。

```powershell
.\build_release.bat
.\run_release.bat
```

调试时使用 `build_debug.bat` 和 `run_debug.bat`。已有缓存时脚本跳过首次配置。检查 `build/CMakeCache.txt` 中的生成器和依赖路径。Ninja 预设使用独立子目录和不同 Qt 路径，切勿在同一构建目录混用生成器。

## 验证

测试开关默认关闭。对已配置的 Visual Studio 构建，按需启用测试并重新构建。

```powershell
cmake -S . -B build -DCAMX_BUILD_TESTS=ON
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure
```

- 测试配置须与编译配置一致。若缺少 DLL，将当前 Qt 的 `bin` 和 OCCT 的 `win64/vc14/bin` 加入当前终端的 PATH。
- 测试位于 `tests/nc/`、`tests/sim/`、`tests/web/`。可先用 CTest 的 `-N` 查看测试名，再用 `-R '^sim\.'` 等参数按模块筛选。修复缺陷时尽量补充回归用例。
- CGAL 网格简化依赖 CGAL、Boost 和 Eigen 头文件。检查配置警告，缺少依赖时该功能会自动禁用。
- UI 修改应启动对应版本复查交互和 QML 警告。交付时说明改动、实际执行的验证和未验证项。
