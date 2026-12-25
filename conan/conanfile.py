"""v0.0.2 external native dependency bundle for quadruped_ros2_control.

This is a consumer-only conanfile: it pins the pinned local recipes and emits
the CMake toolchain plus Conan-generated CMake configs and runtime environment
into build/conan. It does not build the ROS 2 workspace itself; colcon and ROS
2 remain the build system for that (see conan/README.md).

Usage (from the repository root, after creating the local recipes):
    conan install conan --output-folder=build/conan \
        -pr:h=conan/profiles/linux-x86_64-gcc11 \
        -pr:b=conan/profiles/linux-x86_64-gcc11 \
        --build=missing
"""

from conan import ConanFile
from conan.tools.cmake import CMakeDeps, CMakeToolchain


class QuadrupedV002ExternalDeps(ConanFile):
    name = "quadruped-v002-external-deps"
    version = "0.0.2"
    description = "Pinned external native deps for quadruped_ros2_control v0.0.2"
    license = "Apache-2.0"
    settings = "os", "compiler", "build_type", "arch"
    requires = (
        "mujoco/4.2.0",
        "unitree_sdk2/2.0.0+be1afa8",
    )

    def generate(self):
        # No layout(): --output-folder=build/conan is the generator folder, so
        # conan_toolchain.cmake, *-config.cmake and conanrun.sh all land there.
        tc = CMakeToolchain(self)
        tc.generate()
        deps = CMakeDeps(self)
        deps.generate()
