cmake_minimum_required(VERSION 3.15)
project(uxsim_cpp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find Python and nanobind for bindings
# SKBUILD_SABI_COMPONENT is set by scikit-build-core when wheel.py-api requests the stable ABI (Python >= 3.12), so the abi3 wheel links against the limited API.
find_package(Python 3.10 REQUIRED COMPONENTS Interpreter Development.Module ${SKBUILD_SABI_COMPONENT})
find_package(nanobind CONFIG REQUIRED)

# OpenMP for the deterministic parallel main-loop stages. Not REQUIRED: when it is
# unavailable the `#pragma omp` directives are ignored and the engine runs serially
# (the code calls no omp_* runtime functions, only pragmas), so the build still succeeds.
find_package(OpenMP)

# Python extension module
# bindings.cpp includes traffi.cpp directly via #include
# STABLE_ABI: on Python >= 3.12 build one abi3 extension usable by all later versions (nanobind ignores it on older Pythons, which get a version-specific extension).
nanobind_add_module(uxsim_cpp
    STABLE_ABI
    uxsim/trafficpp/bindings.cpp
)

# Install into the uxsim package directory
install(TARGETS uxsim_cpp
        LIBRARY DESTINATION uxsim
        COMPONENT python)

# Optimization flags
if(MSVC)
    target_compile_options(uxsim_cpp PRIVATE /O2)
else()
    target_compile_options(uxsim_cpp PRIVATE -O3)
endif()

# Link OpenMP when available (enables the parallel main-loop stages).
if(OpenMP_CXX_FOUND)
    target_link_libraries(uxsim_cpp PRIVATE OpenMP::OpenMP_CXX)
endif()

# Coverage flags (enabled via -DCOVERAGE=ON)
option(COVERAGE "Enable gcov coverage instrumentation" OFF)
if(COVERAGE AND NOT MSVC)
    target_compile_options(uxsim_cpp PRIVATE -O0 --coverage -fprofile-arcs -ftest-coverage)
    target_link_options(uxsim_cpp PRIVATE --coverage)
endif()

# Static linking for MinGW
if(MINGW)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -static-libgcc -static-libstdc++ -static -O3")
endif()
