import os
from pathlib import Path

from conan import ConanFile
from conan.errors import ConanInvalidConfiguration
from conan.tools.files import copy, get


class MuJoCoBinaryConan(ConanFile):
    """MuJoCo 4.2.0 C++ SDK packaged from the official prebuilt release tarball.

    The upstream Linux release already contains headers, libmujoco.so.4.2.0 and
    relocatable CMake package files. This recipe only repackages that tarball;
    it does not rebuild MuJoCo and does not download anything from ConanCenter.
    """

    name = "mujoco"
    version = "4.2.0"
    description = "MuJoCo 4.2.0 C++ SDK (official prebuilt Linux x86_64 release)"
    license = "Apache-2.0"
    homepage = "https://github.com/google-deepmind/mujoco"
    url = "https://github.com/LsqyRobot/quadruped_ros2_control"
    package_type = "shared-library"
    settings = "os", "arch"

    def validate(self):
        if str(self.settings.os) != "Linux" or str(self.settings.arch) != "x86_64":
            raise ConanInvalidConfiguration(
                f"{self.ref} wraps the official Linux x86_64 binary release only"
            )

    def source(self):
        source = self.conan_data["sources"][self.version]
        url = source["url"]
        # Offline/CI escape hatch: use an already downloaded official tarball.
        # sha256 is still verified by get() for both remote and local sources.
        local_tarball = os.environ.get("QUADRUPED_CONAN_MUJOCO_TARBALL")
        if local_tarball:
            url = Path(local_tarball).expanduser().resolve().as_uri()
        get(self, url=url, sha256=source["sha256"],
            destination=self.source_folder, strip_root=True)

    def package(self):
        # copy() keeps the path relative to src, so point src at each subfolder
        # rather than at the tarball root (otherwise include/include/... appears).
        copy(self, "LICENSE", src=self.source_folder,
             dst=os.path.join(self.package_folder, "licenses"))
        copy(self, "THIRD_PARTY_NOTICES", src=self.source_folder,
             dst=os.path.join(self.package_folder, "licenses"))
        copy(self, "mujoco/*", src=os.path.join(self.source_folder, "include"),
             dst=os.path.join(self.package_folder, "include"))
        # Copies the real libmujoco.so.4.2.0 plus the libmujoco.so symlink.
        copy(self, "libmujoco.so*", src=os.path.join(self.source_folder, "lib"),
             dst=os.path.join(self.package_folder, "lib"))
        # Keep upstream CMake metadata for direct-prefix (non-CMakeDeps) users.
        copy(self, "*", src=os.path.join(self.source_folder, "lib", "cmake", "mujoco"),
             dst=os.path.join(self.package_folder, "lib", "cmake", "mujoco"))
        copy(self, "mujoco.pc", src=os.path.join(self.source_folder, "lib", "pkgconfig"),
             dst=os.path.join(self.package_folder, "lib", "pkgconfig"))

    def package_info(self):
        # The CMakeDeps-generated config is what a Conan toolchain consumer sees:
        #   find_package(mujoco) -> mujoco::mujoco
        self.cpp_info.set_property("cmake_file_name", "mujoco")
        self.cpp_info.set_property("cmake_target_name", "mujoco::mujoco")
        self.cpp_info.set_property("pkg_config_name", "mujoco")
        self.cpp_info.includedirs = ["include"]
        self.cpp_info.libdirs = ["lib"]
        self.cpp_info.libs = ["mujoco"]
        # Mirrors INTERFACE_COMPILE_DEFINITIONS of upstream mujocoTargets.cmake.
        self.cpp_info.defines = ["mjUSEPLATFORMSIMD"]
        self.cpp_info.system_libs = ["dl", "m", "pthread", "rt"]
