# v0.0.3 追加 — himloco.pt → ONNX / MNN 转换与三后端验证


> **v0.0.5 目录迁移**：策略资产已迁到 `config/{onnx,pytorch,mnn}/<model>/`；以下历史命令/链接已同步到新路径。
>
> **v0.0.4 归档清理**：本目录原始 `.log` / `.typescript` 已从 git 移除并被 `.gitignore` 忽略；下文以代码字体出现的日志文件名仅作历史引用，验证结论与摘要保留在 README 与 JSON/stats/measurements 中。

- 日期：2026-12-26（Asia/Shanghai）
- 源模型：[descriptions/unitree/go2_description/config/pytorch/himloco/himloco.pt](../../../../descriptions/unitree/go2_description/config/pytorch/himloco/himloco.pt)
  （TorchScript，969 KB；输入 `obs_history[1,270]`，输出 `[1,12]`）
- 生成资产：`himloco.onnx`（978,197 B）、`himloco.mnn`（989,200 B），与 `.pt` 同目录；
  默认配置仍是 `inference_backend: "torch"`，切换只需改 `inference_backend`（`inference_model: ""`
  时会自动找同 stem 的 `.onnx`/`.mnn`）。

## 转换方式

```bash
# ONNX（torch 2.7.0 / onnx 1.20.0 / opset 17；本次用 isaaclab Python 环境）
/home/lsqy_robot/miniconda3/envs/env_isaaclab/bin/python3 \
  scripts/tools/convert_rl_policy.py \
  --input descriptions/unitree/go2_description/config/pytorch/himloco/himloco.pt \
  --onnx  descriptions/unitree/go2_description/config/onnx/himloco/himloco.onnx

# MNN（MNN 3.0.0，MNNConvert 由 mnn-3.0.0-source 以 -DMNN_BUILD_CONVERTER=ON 构建）
/home/lsqy_robot/miniconda3/envs/env_isaaclab/bin/python3 \
  scripts/tools/convert_rl_policy.py \
  --input descriptions/unitree/go2_description/config/pytorch/himloco/himloco.pt \
  --onnx  descriptions/unitree/go2_description/config/onnx/himloco/himloco.onnx \
  --mnn   descriptions/unitree/go2_description/config/mnn/himloco/himloco.mnn \
  --mnnconvert /tmp/mnn_src/build_convert/MNNConvert
```

- ONNX 输入名 `observations`、输出名 `actions`（与 StateRL 推理请求名一致）；opset 17。
- 日志：`convert_onnx.log`、`convert_mnn.log`。
- MNNConvert 对 ONNX `Clip` 打印过 `Clip_output_0 has empty input, the index is 2` 警告，
  但随后 `Converted Success!`，数值对比见下；MNNConvert 二进制未 commit（按需从源码构建），
  转换脚本支持 `--mnnconvert` 或 `$MNNCONVERT`。

## 三后端数值等价（himloco）

用 `rl_inference` 三个 C++ 后端加载同一份 `himloco.{pt,onnx,mnn}`，对同一个确定性随机输入
（270 维，seed=42，[-0.5, 0.5]）比较输出（脚本输出见 [compare_backends.txt](compare_backends.txt)）：

| 后端 | 模型 | 输出 | max diff vs Torch |
|---|---|---|---:|
| torch | himloco.pt | 1 输出 `output_0`, 12 floats | 0（基准） |
| onnx (ORT 1.18.1) | himloco.onnx | 1 输出 `actions`, 12 floats | **9.69e-07** |
| mnn (MNN 3.0.0) | himloco.mnn | 1 输出 `actions`, 12 floats | **2.50e-06** |

另用 Python ONNX Runtime 1.32 对零输入核对：ONNX vs TorchScript maxdiff `3.58e-07`。
`compare_backends.txt` 中三后端前 4 个输出值一致（`-2.15558 -0.717955 2.42429 -1.37728`）。

## RL 端到端实跑（ONNX / MNN）

临时把 `robot_control.yaml` 的 `inference_backend` 改为 `onnx` / `mnn`（`inference_model: ""`），
其余配置（500 Hz 更新、50 Hz sampler/inference、100 帧队列、himloco）不变，运行
`scripts/run_rl_pipeline_probe.sh`；运行后已恢复默认 `torch`：

| backend | Loaded model | updates | sampled/inference | 推理次数 | 日志 |
|---|---|---:|---:|---:|---|
| onnx | `.../himloco.onnx` | 500.0 Hz | 50.0 / 50.0 Hz | 300 | `onnx/control.log`、[onnx/stats.txt](onnx/stats.txt) |
| mnn | `.../himloco.mnn` | 500.0 Hz | 49.9–50.0 Hz | 300 | `mnn/control.log`、[mnn/stats.txt](mnn/stats.txt) |

两个后端都完成 FSM `passive → fixed down → fixed stand → rl`，日志含
`Loaded RL model ...`、`backend=onnx/mnn`，无推理错误；完整控制/MuJoCo 日志分别在
`onnx/`、`mnn/` 目录。

## 边界

- 这里验证了**策略数值等价 + RL 观测/推理链路实跑**；三个后端使用同一 himloco 策略，
  尚未做策略质量/长时稳定性/跌倒边界验收。
- 当前只转换了 `himloco`；其它 `model_folder` 需用同一脚本另行导出并放入对应目录。
- 转换所需的 Python 环境（ISAAC Lab 的 torch/onnx）和 MNNConvert 未纳入 `setup_env.sh`；
  仓库只提交转换后的 `.onnx`/`.mnn` 资产和转换脚本。
