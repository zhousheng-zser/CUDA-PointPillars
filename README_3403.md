# 基于海思 3403 (SVP-NPU) 的 PointPillars 推理

> 面向 NVIDIA Jetson（CUDA + TensorRT）的版本见 [README.md](./README.md)，本文件为海思 SS928V100（3403）交叉编译版本。

本仓库面向海思 SS928V100（3403）平台，通过 CMake 编译器名自动识别交叉编译环境，一条命令即可完成构建。

推理流程概览（3403 版）：

- CPU 将点云体素化为 10 通道特征
- NPU 运行 `pfn.om`（VFE，PFN/Pillar 特征网络）
- CPU 做 scatter（特征散射回 BEV 栅格）
- NPU 运行 `dense.om`（backbone + 检测头）
- CPU 做 anchor 解码与旋转 NMS（非极大值抑制）

## 环境准备

### 交叉编译工具链

- 海思 3403 工具链（GCC 7.3.0）：
  - 编译器：`/opt/linux/x86-arm/aarch64-mix210-linux/bin/aarch64-mix210-linux-gcc/g++`
  - sysroot：`/opt/linux/x86-arm/aarch64-mix210-linux/target`
- 海思 SDK（SVP-NPU 头文件与库）：
  - 头文件：`/opt/hisilicon/SS928V100_SDK_V2.0.2.2/smp/a55_linux/mpp/out/include/svp_npu`
  - 库：`.../out/lib/svp_npu`（`libsvp_acl.so`、`libprotobuf-c`）与 `.../out/lib`（`libsecurec.so`）
- 推荐在已配置好上述路径的 Docker 容器 `PointPillars`（挂载映射 `/home/md/zser` → `/home/zser`）内执行。

### 模型

在 `model/` 目录下准备两个 `.om` 模型：

- `model/pfn.om`：VFE 特征提取网络（输入 `10×1024×32×float`，输出 `64×1024`）
- `model/dense.om`：backbone + 检测头（输入 `64×432×496`，输出 cls/reg/dir 三路）

模型路径在 [config-inno.json](./config-inno.json) 中由 `lidar_model_3403` 数组指定，顺序为 `["pfn.om", "dense.om"]`。

### 雷达 SDK（inno-lidar）依赖

`receiver-inno` 依赖 inno-lidar 客户库、`libinno_sdk_wrapper.so` 包装库与 libhv。这些库若为较新工具链（glibc 2.34）预编译，与 mix210 工具链（glibc 2.29）不兼容，需用 mix210 工具链重编：

```shell
# 交叉编译 inno-lidar 客户库（动态 .so.3）与 inno_sdk_wrapper 包装库
cd Lidar/inno-lidar/build_script && ./build_3403.sh
```

重编后的产物应位于 `Lidar/inno-lidar/lib/`（`libinnolidarsdkclient.so.3` 等）与 `Lidar/inno-lidar/apps/example/`（`libinno_sdk_wrapper.so`）。

## 构建

CMake 会根据 `CMAKE_CXX_COMPILER` 的文件名自动判断：一旦包含 `aarch64-mix210` / `aarch64-linux` 前缀，就自动打开 `BUILD_3403`（无需显式传 `-DBUILD_3403=ON`）。一条命令：

```shell
sudo docker exec PointPillars bash -c 'cd /home/zser/CUDA-PointPillars && \
  cmake -B build_3403 \
    -DCMAKE_C_COMPILER=/opt/linux/x86-arm/aarch64-mix210-linux/bin/aarch64-mix210-linux-gcc \
    -DCMAKE_CXX_COMPILER=/opt/linux/x86-arm/aarch64-mix210-linux/bin/aarch64-mix210-linux-g++ && \
  cmake --build build_3403 -j$(nproc)'
```

产物为 `build_3403/` 下的 `receiver-inno`、`receiver-hsai`、`pointpillar`（AArch64 ELF，无 CUDA/TensorRT 依赖）。3403 构建只跳过 `pointpillar_core` / `pointpillar_core_inno` 这两个 NVIDIA 专属动态库。

> `-DBUILD_3403=ON` 可省略；显式传入效果相同，用于强制指定。

## 运行

程序通过相对路径 `../config/config-inno.json` 读取配置、通过配置里的模型路径加载 `.om`，建议部署目录结构如下：

```text
point_cloud_detect/
├── bin/
│   └── receiver-inno
├── config/
│   └── config-inno.json
└── model/
    ├── pfn.om
    └── dense.om
```

运行时需把雷达/依赖库目录加入 `LD_LIBRARY_PATH`（`inno_sdk_wrapper.so` 动态依赖客户库 `.so.3`），例如：

```shell
export LD_LIBRARY_PATH=/path/to/Lidar/inno-lidar/lib:$LD_LIBRARY_PATH
./bin/receiver-inno
```

## 实现

3403 端的推理实现位于 [src/pointpillar/pointpillar_3403.cpp](./src/pointpillar/pointpillar_3403.cpp)，通过 `create_core` 暴露统一的 `Core` 接口，调用方（`receiver-inno.cpp`）无需感知底层差异。

## 参考资料

- [PointPillars: Fast Encoders for Object Detection from Point Clouds](https://arxiv.org/abs/1812.05784)（论文，英文）