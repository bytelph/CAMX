# CAMX

基于 C++17 / OCCT / Qt 的 CAM 软件。

完整方案见 [`PLAN.md`](PLAN.md)。

![CAMX 界面](images/mainui.png)


## 依赖

- CMake ≥ 3.21
- Qt 6.x（Widgets）
- MSVC 2019/2022 或 MinGW（C++17）
- 可选：OpenCASCADE（`-DCAMX_WITH_OCCT=ON`）、OpenVDB（`-DCAMX_WITH_OPENVDB=ON`）

## 构建（Windows）

```bash
# 1) 配置（指定 Qt 路径）
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 \
      -DCMAKE_PREFIX_PATH="C:/Qt/6.6.3/msvc2019_64"

# 或 Ninja（需先装 ninja 并让 cl 在 PATH 中）
cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH="C:/Qt/6.6.3/msvc2019_64"

# 2) 构建
cmake --build build --config Release

# 3) 运行
./build/Release/CAMX.exe   # VS 生成器
./build/CAMX.exe           # Ninja 生成器
```

## 参考文献

[1] 
[2]