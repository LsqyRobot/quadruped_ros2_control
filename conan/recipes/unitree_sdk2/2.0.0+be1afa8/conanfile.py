import os
from pathlib import Path

from conan import ConanFile
from conan.errors import ConanInvalidConfiguration
from conan.tools.files import copy, get, save


# Minimal CMake package metadata for direct-prefix consumption (without
# CMakeDeps). The normal Conan flow uses the CMakeDeps-generated
# unitree_sdk2-config.cmake instead; both expose the same targets.
NATIVE_CONFIG = """\
include(CMakeFindDependencyMacro)
find_dependency(Threads REQUIRED)
include("${CMAKE_CURRENT_LIST_DIR}/unitree_sdk2Targets.cmake")
"""

NATIVE_VERSION = """\
set(PACKAGE_VERSION "2.0.0")
if(PACKAGE_VERSION VERSION_LESS PACKAGE_FIND_VERSION)
  set(PACKAGE_VERSION_COMPATIBLE FALSE)
elseif(PACKAGE_FIND_VERSION_MAJOR STREQUAL "2")
  set(PACKAGE_VERSION_COMPATIBLE TRUE)
  if(PACKAGE_VERSION VERSION_EQUAL PACKAGE_FIND_VERSION)
    set(PACKAGE_VERSION_EXACT TRUE)
  endif()
else()
  set(PACKAGE_VERSION_COMPATIBLE FALSE)
endif()
"""


class UnitreeSdk2Conan(ConanFile):
    """unitree_sdk2 pinned at be1afa825809fab7b0f1ebd42db6c25a6e080cdb.

    Upstream tracks prebuilt SDK archives and bundled CycloneDDS libraries in
    the repository, so this recipe repackages that exact source archive instead
    of compiling a possibly different binary. The Conan version label keeps
    upstream's 2.0.0 plus the pinned commit: 2.0.0+be1afa8.
    """

    name = "unitree_sdk2"
    version = "2.0.0+be1afa8"
    description = "Unitree SDK2 C++ SDK with bundled CycloneDDS (pinned commit be1afa8)"
    license = "BSD-3-Clause"
    homepage = "https://github.com/unitreerobotics/unitree_sdk2"
    url = "https://github.com/LsqyRobot/quadruped_ros2_control"
    # Mixed static SDK archive + shared CycloneDDS libs: keep package_type
    # "unknown" so CMakeDeps treats all libs as UNKNOWN IMPORTED.
    package_type = "unknown"
    settings = "os", "arch"

    def validate(self):
        if str(self.settings.os) != "Linux" or str(self.settings.arch) != "x86_64":
            raise ConanInvalidConfiguration(
                f"{self.ref} repackages the x86_64 binaries of the pinned commit only"
            )

    def source(self):
        source = self.conan_data["sources"][self.version]
        url = source["url"]
        # Offline/CI escape hatch: use an already downloaded GitHub archive.
        # sha256 is verified by get() for both remote and local sources.
        local_tarball = os.environ.get("QUADRUPED_CONAN_UNITREE_SDK2_TARBALL")
        if local_tarball:
            url = Path(local_tarball).expanduser().resolve().as_uri()
        get(self, url=url, sha256=source["sha256"],
            destination=self.source_folder, strip_root=True)

    def package(self):
        # copy() keeps the path relative to src, so point src at each subfolder
        # to reproduce the upstream install layout under the package prefix.
        copy(self, "LICENSE", src=self.source_folder,
             dst=os.path.join(self.package_folder, "licenses"))
        copy(self, "*", src=os.path.join(self.source_folder, "licenses"),
             dst=os.path.join(self.package_folder, "licenses"))
        # SDK headers + CycloneDDS C/C++ headers (same include/ layout as the
        # upstream install tree under /opt/unitree_robotics/include).
        copy(self, "*", src=os.path.join(self.source_folder, "include"),
             dst=os.path.join(self.package_folder, "include"))
        copy(self, "*", src=os.path.join(self.source_folder, "thirdparty", "include"),
             dst=os.path.join(self.package_folder, "include"))
        copy(self, "libunitree_sdk2.a", src=os.path.join(self.source_folder, "lib", "x86_64"),
             dst=os.path.join(self.package_folder, "lib"))
        copy(self, "libddsc.so*", src=os.path.join(self.source_folder, "thirdparty", "lib", "x86_64"),
             dst=os.path.join(self.package_folder, "lib"))
        copy(self, "libddscxx.so*", src=os.path.join(self.source_folder, "thirdparty", "lib", "x86_64"),
             dst=os.path.join(self.package_folder, "lib"))

        # Optional native CMake config for direct-prefix use. It mirrors the
        # upstream target names (unitree_sdk2, ddsc, ddscxx); CMakeDeps users
        # get the recipe's cpp_info mapping instead.
        native_dir = os.path.join(self.package_folder, "lib", "cmake", "unitree_sdk2")
        copy(self, "unitree_sdk2Targets.cmake", src=os.path.join(self.source_folder, "cmake"),
             dst=native_dir)
        save(self, os.path.join(native_dir, "unitree_sdk2Config.cmake"), NATIVE_CONFIG)
        save(self, os.path.join(native_dir, "unitree_sdk2ConfigVersion.cmake"), NATIVE_VERSION)

    def package_info(self):
        # hardware_unitree_sdk2 and unitree_mujoco link the un-namespaced
        # `unitree_sdk2` target, so keep that exact CMakeDeps target name.
        self.cpp_info.set_property("cmake_file_name", "unitree_sdk2")
        self.cpp_info.set_property("cmake_target_name", "unitree_sdk2")
        self.cpp_info.set_property("cmake_target_aliases", ["unitree_sdk2::unitree_sdk2"])
        self.cpp_info.includedirs = ["include", "include/ddscxx"]
        self.cpp_info.libdirs = ["lib"]
        # Link order matters for the static SDK archive: libunitree_sdk2.a
        # references ddscxx, and libddscxx.so references libddsc.so.0.
        self.cpp_info.libs = ["unitree_sdk2", "ddscxx", "ddsc"]
        self.cpp_info.system_libs = ["pthread"]
        # package_type is "unknown" (mixed static archive + shared ddsc libs), so
        # Conan's VirtualRunEnv does not consider this package "runnable" and
        # would omit its libdir from conanrun.sh. Declare it explicitly so the
        # bundled CycloneDDS libraries are loaded from the Conan package, never
        # from /opt/unitree_robotics or /usr/local via ldconfig.
        self.runenv_info.prepend_path("LD_LIBRARY_PATH",
                                      os.path.join(self.package_folder, "lib"))
