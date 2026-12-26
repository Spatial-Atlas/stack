# syntax=docker/dockerfile:1.7
ARG BASE_IMAGE
ARG TARGET_HARDWARE

FROM ${BASE_IMAGE:-spatial-atlas/foundation/os-amd64:latest} AS platform-amd64-generic
ARG NUMBER_OF_CORES

FROM ${BASE_IMAGE:-spatial-atlas/foundation/os-jetson:latest} AS platform-arm64-jetson
ARG NUMBER_OF_CORES=2

FROM platform-${TARGETARCH}-${TARGET_HARDWARE} AS base-stage
ARG TARGETARCH

# Set non-interactive mode for apt
ENV DEBIAN_FRONTEND=noninteractive

# Update package lists
RUN apt update

## Install version control tools
RUN apt install -y --no-install-recommends \
    git \
    gettext

## Install other tools
RUN apt install -y --no-install-recommends \
    stterm \
    thunar

## C++
### Install build toolchain
RUN apt install -y --no-install-recommends \
    build-essential \
    ccache \
    clang \
    clang-tidy \
    clang-format \
    clangd \
    cmake \
    lld \
    llvm \
    libgtest-dev \
    ninja-build

# Compile and install GeographicLib and GTSAM from source
ARG BUILD_TYPE="Release"
COPY infrastructure/compilation/cpp/toolchain.cmake /tmp/toolchain.cmake
COPY infrastructure/containers/scripts/build_and_install_expected.sh /tmp/scripts/build_and_install_expected.sh
COPY infrastructure/containers/scripts/build_and_install_geographiclib.sh /tmp/scripts/build_and_install_geographiclib.sh
COPY infrastructure/containers/scripts/build_and_install_gtsam.sh /tmp/scripts/build_and_install_gtsam.sh
COPY infrastructure/containers/scripts/build_and_install_proj.sh /tmp/scripts/build_and_install_proj.sh
COPY infrastructure/containers/scripts/build_and_install_gdal.sh /tmp/scripts/build_and_install_gdal.sh
COPY infrastructure/containers/scripts/build_and_install_pdal.sh /tmp/scripts/build_and_install_pdal.sh
COPY infrastructure/containers/scripts/build_and_install_flatbuffers.sh /tmp/scripts/build_and_install_flatbuffers.sh
RUN sh /tmp/scripts/build_and_install_expected.sh $BUILD_TYPE "${NUMBER_OF_CORES:-$(nproc)}" /tmp/toolchain.cmake
RUN sh /tmp/scripts/build_and_install_flatbuffers.sh $BUILD_TYPE "${NUMBER_OF_CORES:-$(nproc)}" /tmp/toolchain.cmake
RUN sh /tmp/scripts/build_and_install_geographiclib.sh $BUILD_TYPE "${NUMBER_OF_CORES:-$(nproc)}" /tmp/toolchain.cmake
RUN sh /tmp/scripts/build_and_install_gtsam.sh $BUILD_TYPE "${NUMBER_OF_CORES:-$(nproc)}" /tmp/toolchain.cmake
RUN sh /tmp/scripts/build_and_install_proj.sh $BUILD_TYPE "${NUMBER_OF_CORES:-$(nproc)}" /tmp/toolchain.cmake
RUN sh /tmp/scripts/build_and_install_gdal.sh $BUILD_TYPE "${NUMBER_OF_CORES:-$(nproc)}" /tmp/toolchain.cmake
RUN sh /tmp/scripts/build_and_install_pdal.sh $BUILD_TYPE "${NUMBER_OF_CORES:-$(nproc)}" /tmp/toolchain.cmake

### Logging C++
RUN apt install -y --no-install-recommends libfmt-dev

### Kinematics C++
RUN apt install -y --no-install-recommends \
    libeigen3-dev

### PointMatcher C++
RUN apt install -y --no-install-recommends \
    libyaml-cpp-dev

### SLAM C++
RUN apt install -y --no-install-recommends \
    libomp-dev

# Each FROM ... AS starts a named build stage. Both variants inherit from base-stage.
# Use --target production or --target devel to select the output image.
FROM base-stage AS production

# Clean up the package manager's cache after installing software.
RUN rm -rf /var/lib/apt/lists/*

# Labels
LABEL description="Raw Production Container (${TARGETARCH} micro-architecture)"
LABEL org.opencontainers.image.source https://github.com/spatial-atlas/monorepo

FROM base-stage AS devel

COPY infrastructure/containers/scripts/install_development_tools.sh /tmp/scripts/
COPY infrastructure/containers/scripts/install_intel_vtune.sh /tmp/scripts/
RUN bash /tmp/scripts/install_development_tools.sh "${TARGETARCH}"

# Clean up the package manager's cache after installing software.
RUN rm -rf /var/lib/apt/lists/*

# Labels
LABEL description="Raw Development Container with C++ and Python tools (${TARGETARCH} micro-architecture)"
LABEL org.opencontainers.image.source https://github.com/spatial-atlas/monorepo
