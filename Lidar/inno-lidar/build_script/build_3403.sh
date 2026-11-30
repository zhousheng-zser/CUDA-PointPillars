#!/bin/bash
# ============================================================================
# build_3403.sh — inno-lidar SDK 交叉编译脚本 (PointPillars / 海思3403版)
#
# 使用方式:
#   ./build_3403.sh            # 自动检测 PointPillars 容器内的海思工具链
#   CROSS=1 ./build_3403.sh    # 强制开启交叉编译
#   HOST=1  ./build_3403.sh    # 强制走本地 gcc (x86 host build)
#   make shared=1 ./build_3403.sh  # 构建动态库
# ============================================================================

# --- 1. 海思3403交叉编译器路径 (PointPillars 容器内实际位置) ---
HISI_TOOLCHAIN_ROOT="/opt/linux/x86-arm/aarch64-mix210-linux"
HISI_BIN="${HISI_TOOLCHAIN_ROOT}/bin"
HISI_TARGET_USR="${HISI_TOOLCHAIN_ROOT}/target/usr"
HISI_LIB="/opt/libarm"

CROSS_GCC="${HISI_BIN}/aarch64-mix210-linux-gcc"
CROSS_GXX="${HISI_BIN}/aarch64-mix210-linux-g++"

# --- 2. 判断是否走交叉编译 ---
platform=`uname -s`
USE_CROSS=0

if [[ "${HOST}" == "1" ]]; then
    echo "[build_3403] HOST=1 已指定, 跳过交叉编译"
elif [[ "${CROSS}" == "1" ]]; then
    echo "[build_3403] CROSS=1 已指定, 强制交叉编译"
    USE_CROSS=1
elif [ -x "${CROSS_GCC}" ]; then
    echo "[build_3403] 检测到海思交叉编译器: ${CROSS_GCC}"
    USE_CROSS=1
elif [[ "$(uname -m)" == *"aarch64"* ]]; then
    echo "[build_3403] 当前就是 aarch64 原生环境, 不使用交叉编译器"
else
    echo "[build_3403] ⚠ 未检测到交叉编译器, 将使用本机 gcc (x86)"
fi

# --- 3. 设置 CC/CXX ---
if [[ ${USE_CROSS} -eq 1 ]]; then
    export CC="${CROSS_GCC}"
    export CXX="${CROSS_GXX}"
    export AR="${HISI_BIN}/aarch64-mix210-linux-ar"
    export LD="${HISI_BIN}/aarch64-mix210-linux-ld"
    export RANLIB="${HISI_BIN}/aarch64-mix210-linux-ranlib"
    export CROSS_COMPILE="aarch64-mix210-linux-"
    echo "[build_3403] CC  = ${CC}"
    echo "[build_3403] CXX = ${CXX}"
    ARCH_TAG="-arm"
else
    ARCH_TAG="-x86"
fi

# MacOS / MinGW / QNX 保持原逻辑
if [ "$platform" == "Darwin" ]; then
    ARCH_TAG="-macos"
elif [[ "$platform" == *"MINGW64_NT"* ]]; then
    ARCH_TAG="-mingw64"
elif command -v qcc >/dev/null 2>&1; then
    ARCH_TAG="-qnx"
fi

# --- 4. 构建 ---
cd ../
echo "====== build clientsdk begin... (ARCH_TAG=${ARCH_TAG})"

build_dir="build_3403"
if [[ ! -d ${build_dir} ]]; then
    mkdir ${build_dir}
else
    rm -rf ${build_dir}/*
fi
cd ${build_dir}

cmake_param="-DARCH_TAG=${ARCH_TAG} -DCMAKE_BUILD_TYPE=Release"

# 交叉编译专属 CMake 参数
if [[ ${USE_CROSS} -eq 1 ]]; then
    cmake_param="${cmake_param} \
        -DCMAKE_SYSTEM_NAME=Linux \
        -DCMAKE_SYSTEM_PROCESSOR=aarch64 \
        -DCMAKE_C_COMPILER=${CC} \
        -DCMAKE_CXX_COMPILER=${CXX} \
        -DCMAKE_AR=${AR} \
        -DCMAKE_LINKER=${LD} \
        -DCMAKE_RANLIB=${RANLIB}"
        # 注意: CMAKE_SYSROOT 不手动传, 编译器已内置正确 sysroot (target 根目录)

    # 交叉编译时强制 MAKE_SHARED（client SDK 编动态库），并用 HISI_CROSS 只编 apps/example 的 wrapper（跳过 pybind11/demo/pcap 等 host 专属依赖）
    cmake_param="${cmake_param} -DMAKE_SHARED=1 -DHISI_CROSS=ON"

    # 第三方依赖 (libhv 等)
    if [ -d "${HISI_LIB}" ]; then
        cmake_param="${cmake_param} \
            -DHISI_LIB_ROOT=${HISI_LIB} \
            -DCMAKE_INCLUDE_PATH=${HISI_LIB}/include \
            -DCMAKE_LIBRARY_PATH=${HISI_LIB}:${HISI_LIB}/lib64"
    fi
fi

if [[ "$shared" == "1" ]]; then
    cmake_param="${cmake_param} -DMAKE_SHARED=1"
fi

echo "[build_3403] cmake ${cmake_param} .."
cmake ${cmake_param} ..

make clean && make -j$(nproc)

if [[ "$shared" != "1" && ${USE_CROSS} -ne 1 ]]; then
    make install
fi

cd -
if [[ -f lib/libinnolidarsdkclient.a || -f lib/libinnolidarsdkclient.so ]]; then
    echo "====== build inno_clientsdk success ^_^"
else
    echo "====== build inno_clientsdk failed!!!"
fi
