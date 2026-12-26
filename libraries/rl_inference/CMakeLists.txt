cmake_minimum_required(VERSION 3.16)
project(rl_inference VERSION 0.0.0 LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)

# ---------------------------------------------------------------------------
# Optional inference runtimes
#
# All three runtimes are optional.  A backend is compiled only when its
# enable option is ON *and* the dependency can be found; otherwise the package
# still builds and availableInferenceBackends() simply omits that backend.
#
# Search order for the dependency root:
#   -DQUADRUPED_DEPS_ROOT=...  >  $ENV{QUADRUPED_DEPS_ROOT}
#   >  <repo>/../quadruped_deps  >  $HOME/quadruped_deps
# libtorch can also be pointed at directly with Torch_DIR (or CMAKE_PREFIX_PATH);
# ONNX Runtime with ONNXRUNTIME_ROOT; MNN with MNN_ROOT.
# ---------------------------------------------------------------------------
set(QUADRUPED_DEPS_ROOT "$ENV{QUADRUPED_DEPS_ROOT}" CACHE PATH
  "Root directory containing optional libtorch/, onnxruntime/ and mnn/ installs")
if(NOT QUADRUPED_DEPS_ROOT)
  get_filename_component(_rl_sibling_deps
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../quadruped_deps" ABSOLUTE)
  if(EXISTS "${_rl_sibling_deps}")
    set(QUADRUPED_DEPS_ROOT "${_rl_sibling_deps}" CACHE PATH
      "Root directory containing optional libtorch/, onnxruntime/ and mnn/ installs" FORCE)
  elseif(EXISTS "$ENV{HOME}/quadruped_deps")
    set(QUADRUPED_DEPS_ROOT "$ENV{HOME}/quadruped_deps" CACHE PATH
      "Root directory containing optional libtorch/, onnxruntime/ and mnn/ installs" FORCE)
  endif()
endif()

option(RL_INFERENCE_ENABLE_TORCH "Build the TorchScript (libtorch) backend when found" ON)
option(RL_INFERENCE_ENABLE_ONNX "Build the ONNX Runtime backend when found" ON)
option(RL_INFERENCE_ENABLE_MNN "Build the MNN backend when found" ON)

set(RL_INFERENCE_SOURCES src/backend_factory.cpp)
set(RL_INFERENCE_ENABLED_BACKENDS "")

# --- TorchScript / libtorch -------------------------------------------------
set(RL_INFERENCE_WITH_TORCH OFF)
if(RL_INFERENCE_ENABLE_TORCH)
  set(_rl_torch_hint "${QUADRUPED_DEPS_ROOT}/libtorch")
  set(_rl_restore_prefix_path "${CMAKE_PREFIX_PATH}")
  if(EXISTS "${_rl_torch_hint}")
    list(APPEND CMAKE_PREFIX_PATH "${_rl_torch_hint}")
  endif()
  find_package(Torch QUIET)
  set(CMAKE_PREFIX_PATH "${_rl_restore_prefix_path}")

  if(Torch_FOUND)
    set(RL_INFERENCE_WITH_TORCH ON)
    list(APPEND RL_INFERENCE_SOURCES src/torch_backend.cpp)
    list(APPEND RL_INFERENCE_ENABLED_BACKENDS torch)

    # TorchConfig sets TORCH_CXX_FLAGS (for this libtorch: -D_GLIBCXX_USE_CXX11_ABI=1)
    # and the imported target 'torch'; TORCH_LIBRARIES is the supported link set.
    set(RL_INFERENCE_TORCH_CXX_FLAGS "")
    if(TORCH_CXX_FLAGS)
      separate_arguments(RL_INFERENCE_TORCH_CXX_FLAGS NATIVE_COMMAND "${TORCH_CXX_FLAGS}")
    endif()
    if(NOT "${TORCH_CXX_FLAGS}" MATCHES "_GLIBCXX_USE_CXX11_ABI=1")
      message(WARNING
        "rl_inference: libtorch at '${Torch_DIR}' does not advertise "
        "_GLIBCXX_USE_CXX11_ABI=1; forcing ABI 1 for the rl_inference target. "
        "A libtorch built with the old ABI would fail to link/load.")
    endif()

    # Torch_DIR is <prefix>/share/cmake/Torch; derive the library directory for
    # RPATH so installed consumers do not need LD_LIBRARY_PATH.
    get_filename_component(_rl_torch_prefix "${Torch_DIR}/../../.." ABSOLUTE)
    if(EXISTS "${_rl_torch_prefix}/lib/libtorch.so")
      set(RL_INFERENCE_TORCH_LIB_DIR "${_rl_torch_prefix}/lib")
    elseif(EXISTS "${_rl_torch_hint}/lib/libtorch.so")
      set(RL_INFERENCE_TORCH_LIB_DIR "${_rl_torch_hint}/lib")
    else()
      message(WARNING
        "rl_inference: could not derive the libtorch library directory from "
        "Torch_DIR='${Torch_DIR}'; set LD_LIBRARY_PATH at runtime.")
    endif()
  endif()
endif()
if(RL_INFERENCE_WITH_TORCH)
  message(STATUS "rl_inference: [ENABLED ] torch backend (Torch_DIR=${Torch_DIR})")
elseif(RL_INFERENCE_ENABLE_TORCH)
  message(STATUS
    "rl_inference: [disabled] torch backend: libtorch not found via Torch_DIR, "
    "CMAKE_PREFIX_PATH or ${QUADRUPED_DEPS_ROOT}/libtorch")
else()
  message(STATUS "rl_inference: [disabled] torch backend (RL_INFERENCE_ENABLE_TORCH=OFF)")
endif()

# --- ONNX Runtime ------------------------------------------------------------
set(ONNXRUNTIME_ROOT "$ENV{ONNXRUNTIME_ROOT}" CACHE PATH
  "ONNX Runtime install root (contains include/ and lib/)")
if(NOT ONNXRUNTIME_ROOT AND QUADRUPED_DEPS_ROOT AND
   EXISTS "${QUADRUPED_DEPS_ROOT}/onnxruntime")
  set(ONNXRUNTIME_ROOT "${QUADRUPED_DEPS_ROOT}/onnxruntime" CACHE PATH
    "ONNX Runtime install root (contains include/ and lib/)" FORCE)
endif()

set(RL_INFERENCE_WITH_ONNX OFF)
if(RL_INFERENCE_ENABLE_ONNX)
  find_path(RL_INFERENCE_ONNXRUNTIME_INCLUDE_DIR
    NAMES onnxruntime_cxx_api.h
    HINTS "${ONNXRUNTIME_ROOT}/include" "$ENV{ONNXRUNTIME_ROOT}/include"
          "${QUADRUPED_DEPS_ROOT}/onnxruntime/include")
  find_library(RL_INFERENCE_ONNXRUNTIME_LIBRARY
    NAMES onnxruntime
    HINTS "${ONNXRUNTIME_ROOT}/lib" "$ENV{ONNXRUNTIME_ROOT}/lib"
          "${QUADRUPED_DEPS_ROOT}/onnxruntime/lib")

  if(RL_INFERENCE_ONNXRUNTIME_INCLUDE_DIR AND RL_INFERENCE_ONNXRUNTIME_LIBRARY)
    set(RL_INFERENCE_WITH_ONNX ON)
    list(APPEND RL_INFERENCE_SOURCES src/onnx_backend.cpp)
    list(APPEND RL_INFERENCE_ENABLED_BACKENDS onnx)
    get_filename_component(RL_INFERENCE_ONNXRUNTIME_LIB_DIR
      "${RL_INFERENCE_ONNXRUNTIME_LIBRARY}" DIRECTORY)
  endif()
endif()
if(RL_INFERENCE_WITH_ONNX)
  message(STATUS
    "rl_inference: [ENABLED ] onnx backend (include=${RL_INFERENCE_ONNXRUNTIME_INCLUDE_DIR}, "
    "lib=${RL_INFERENCE_ONNXRUNTIME_LIBRARY})")
elseif(RL_INFERENCE_ENABLE_ONNX)
  message(STATUS
    "rl_inference: [disabled] onnx backend: onnxruntime not found (ONNXRUNTIME_ROOT="
    "'${ONNXRUNTIME_ROOT}', searched ${QUADRUPED_DEPS_ROOT}/onnxruntime)")
else()
  message(STATUS "rl_inference: [disabled] onnx backend (RL_INFERENCE_ENABLE_ONNX=OFF)")
endif()

# --- MNN ---------------------------------------------------------------------
set(MNN_ROOT "$ENV{MNN_ROOT}" CACHE PATH "MNN install root (contains include/ and lib/)")
if(NOT MNN_ROOT AND QUADRUPED_DEPS_ROOT AND EXISTS "${QUADRUPED_DEPS_ROOT}/mnn")
  set(MNN_ROOT "${QUADRUPED_DEPS_ROOT}/mnn" CACHE PATH
    "MNN install root (contains include/ and lib/)" FORCE)
endif()

set(RL_INFERENCE_WITH_MNN OFF)
if(RL_INFERENCE_ENABLE_MNN)
  find_path(RL_INFERENCE_MNN_INCLUDE_DIR
    NAMES MNN/Interpreter.hpp
    HINTS "${MNN_ROOT}/include" "$ENV{MNN_ROOT}/include"
          "${QUADRUPED_DEPS_ROOT}/mnn/include")
  find_library(RL_INFERENCE_MNN_LIBRARY
    NAMES MNN
    HINTS "${MNN_ROOT}/lib" "$ENV{MNN_ROOT}/lib" "${QUADRUPED_DEPS_ROOT}/mnn/lib")

  if(RL_INFERENCE_MNN_INCLUDE_DIR AND RL_INFERENCE_MNN_LIBRARY)
    set(RL_INFERENCE_WITH_MNN ON)
    list(APPEND RL_INFERENCE_SOURCES src/mnn_backend.cpp)
    list(APPEND RL_INFERENCE_ENABLED_BACKENDS mnn)
    get_filename_component(RL_INFERENCE_MNN_LIB_DIR "${RL_INFERENCE_MNN_LIBRARY}" DIRECTORY)
  endif()
endif()
if(RL_INFERENCE_WITH_MNN)
  message(STATUS
    "rl_inference: [ENABLED ] mnn backend (include=${RL_INFERENCE_MNN_INCLUDE_DIR}, "
    "lib=${RL_INFERENCE_MNN_LIBRARY})")
elseif(RL_INFERENCE_ENABLE_MNN)
  message(STATUS
    "rl_inference: [disabled] mnn backend: MNN not found (MNN_ROOT='${MNN_ROOT}', "
    "searched ${QUADRUPED_DEPS_ROOT}/mnn)")
else()
  message(STATUS "rl_inference: [disabled] mnn backend (RL_INFERENCE_ENABLE_MNN=OFF)")
endif()

if(RL_INFERENCE_ENABLED_BACKENDS)
  message(STATUS "rl_inference: available backends: ${RL_INFERENCE_ENABLED_BACKENDS}")
else()
  message(STATUS "rl_inference: available backends: <none>")
endif()

# ---------------------------------------------------------------------------
# Library target
# ---------------------------------------------------------------------------
add_library(rl_inference SHARED ${RL_INFERENCE_SOURCES})
add_library(rl_inference::rl_inference ALIAS rl_inference)

target_compile_features(rl_inference PUBLIC cxx_std_17)

target_include_directories(rl_inference
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
  PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src")

target_link_libraries(rl_inference PRIVATE Threads::Threads)

if(RL_INFERENCE_WITH_TORCH)
  # Public so consumers compiled against the header can query availability and
  # inherit the CXX11 ABI setting required by libtorch.
  target_compile_definitions(rl_inference PUBLIC RL_INFERENCE_WITH_TORCH=1)
  target_link_libraries(rl_inference PRIVATE ${TORCH_LIBRARIES})
  if(RL_INFERENCE_TORCH_CXX_FLAGS)
    target_compile_options(rl_inference PUBLIC ${RL_INFERENCE_TORCH_CXX_FLAGS})
  endif()
  if(NOT "${TORCH_CXX_FLAGS}" MATCHES "_GLIBCXX_USE_CXX11_ABI=1")
    target_compile_definitions(rl_inference PUBLIC _GLIBCXX_USE_CXX11_ABI=1)
  endif()
endif()

if(RL_INFERENCE_WITH_ONNX)
  target_compile_definitions(rl_inference PUBLIC RL_INFERENCE_WITH_ONNX=1)
  target_include_directories(rl_inference PRIVATE "${RL_INFERENCE_ONNXRUNTIME_INCLUDE_DIR}")
  target_link_libraries(rl_inference PRIVATE "${RL_INFERENCE_ONNXRUNTIME_LIBRARY}")
endif()

if(RL_INFERENCE_WITH_MNN)
  target_compile_definitions(rl_inference PUBLIC RL_INFERENCE_WITH_MNN=1)
  target_include_directories(rl_inference PRIVATE "${RL_INFERENCE_MNN_INCLUDE_DIR}")
  target_link_libraries(rl_inference PRIVATE "${RL_INFERENCE_MNN_LIBRARY}" ${CMAKE_DL_LIBS})
endif()

# Runtime search path for the optional shared libraries.  This is what allows
# installed consumers to run without exporting LD_LIBRARY_PATH.
set(_rl_rpath_dirs "")
if(RL_INFERENCE_WITH_TORCH AND RL_INFERENCE_TORCH_LIB_DIR)
  list(APPEND _rl_rpath_dirs "${RL_INFERENCE_TORCH_LIB_DIR}")
endif()
if(RL_INFERENCE_WITH_ONNX)
  list(APPEND _rl_rpath_dirs "${RL_INFERENCE_ONNXRUNTIME_LIB_DIR}")
endif()
if(RL_INFERENCE_WITH_MNN)
  list(APPEND _rl_rpath_dirs "${RL_INFERENCE_MNN_LIB_DIR}")
endif()
if(_rl_rpath_dirs)
  list(APPEND _rl_rpath_dirs "$ORIGIN")
  list(REMOVE_DUPLICATES _rl_rpath_dirs)
  set_target_properties(rl_inference PROPERTIES
    BUILD_RPATH "${_rl_rpath_dirs}"
    INSTALL_RPATH "${_rl_rpath_dirs}")
endif()

# ---------------------------------------------------------------------------
# Install / export
# ---------------------------------------------------------------------------
install(TARGETS rl_inference
  EXPORT export_rl_inference
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include)

install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_rl_inference HAS_LIBRARY_TARGET)

# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  set(RL_INFERENCE_TEST_MODELS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/test/models")
  set(RL_INFERENCE_TEST_HIMLOCO_MODEL
    "${CMAKE_CURRENT_SOURCE_DIR}/../../descriptions/unitree/go2_description/config/himloco/himloco.pt")

  ament_add_gtest(test_rl_inference_factory test/test_factory.cpp TIMEOUT 120)
  target_link_libraries(test_rl_inference_factory rl_inference)
  target_compile_definitions(test_rl_inference_factory PRIVATE
    RL_INFERENCE_TEST_MODELS_DIR="${RL_INFERENCE_TEST_MODELS_DIR}")

  if(RL_INFERENCE_WITH_TORCH)
    ament_add_gtest(test_rl_inference_torch test/test_torch_backend.cpp TIMEOUT 240)
    target_link_libraries(test_rl_inference_torch rl_inference ${TORCH_LIBRARIES})
    target_include_directories(test_rl_inference_torch PRIVATE ${TORCH_INCLUDE_DIRS})
    target_compile_definitions(test_rl_inference_torch PRIVATE
      RL_INFERENCE_TEST_HIMLOCO_MODEL="${RL_INFERENCE_TEST_HIMLOCO_MODEL}")
  endif()

  if(RL_INFERENCE_WITH_ONNX)
    ament_add_gtest(test_rl_inference_onnx test/test_onnx_backend.cpp TIMEOUT 120)
    target_link_libraries(test_rl_inference_onnx rl_inference)
    target_compile_definitions(test_rl_inference_onnx PRIVATE
      RL_INFERENCE_TEST_MODELS_DIR="${RL_INFERENCE_TEST_MODELS_DIR}")
  endif()

  if(RL_INFERENCE_WITH_MNN)
    ament_add_gtest(test_rl_inference_mnn test/test_mnn_backend.cpp TIMEOUT 120)
    target_link_libraries(test_rl_inference_mnn rl_inference)
    target_compile_definitions(test_rl_inference_mnn PRIVATE
      RL_INFERENCE_TEST_MODELS_DIR="${RL_INFERENCE_TEST_MODELS_DIR}")
  endif()
endif()

ament_package()
