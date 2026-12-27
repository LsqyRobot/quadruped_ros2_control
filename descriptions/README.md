# Robot Descriptions

This folder contains the URDF/xacro and mesh files for the quadruped robots.

* Unitree
    * [Go1](unitree/go1_description/)
    * [Go2](unitree/go2_description/)
    * [A1](unitree/a1_description/)
    * [Aliengo](unitree/aliengo_description/)
    * [B2](unitree/b2_description/)
    * [AS2-W](unitree/as2w_description/) (official URDF import; integration pending)
* Xiaomi
    * [Cyberdog](magiclab&xiaomi/cyberdog_description/)
    * [MagicDog](magiclab&xiaomi/magicdog_description/)
* Deep Robotics
    * [Lite 3](deep_robotics/lite3_description/)
    * [X30](deep_robotics/x30_description/)
* Anybotics
    * [Anymal C](anybotics/anymal_c_description/)

## 1. Steps to transfer urdf to Mujoco model

* Install [Mujoco](https://github.com/google-deepmind/mujoco)
* Transfer the mesh files to mujoco supported format, like stl.
* Adjust the urdf tile to match the mesh file. Transfer the mesh file from .dae to .stl may change the scale size of the
  mesh file.
* use `xacro` to generate the urdf file.
  ```
  xacro robot.xacro > ../urdf/robot.urdf
  ```
* use mujoco to convert the urdf file to mujoco model.
  ```
  compile robot.urdf robot.xml
  ```

## 2. Simulation backends

当前 Go2 验证路径是 **MuJoCo + `hardware_unitree_sdk2`**（见根 README、[hardwares/README.md](../hardwares/README.md)
和 [docs/quickstart.md](../docs/quickstart.md)）。Gazebo integration（`gz_quadruped_hardware`、
`gz_quadruped_playground`、各 description 的 `gazebo*.xacro`/`gazebo.yaml`/`gazebo.launch.py`）
已移除；Webots 适配见后续文档/分支。
