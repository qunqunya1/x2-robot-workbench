# 插头 / 插座 YOLO 实例分割训练

## X2 实拍 YOLOv8n-seg v2（2026-11-28，随机留出）

原始照片按型号先后拍摄。本版先按文件名将 30 帧等分为 5 个时间段，每段使用固定种子 `20261128` 随机抽出一张验证、一张测试，其余四张训练。验证帧序号为 4、12、13、22、29，测试为 1、7、16、21、25。序号从 1 开始。每张均有插头、插座各一个实例。标注未记录逐图型号，时间分段用于覆盖拍摄前后，型号覆盖待核实。同批相近帧可能共享构图和工件。[划分与文件哈希](dataset_x2_camera_20261128_v2/manifest.json)

训练完成 160 轮，最佳权重来自第 160 轮，验证 Mask mAP50–95 为 91.6%。5 张测试图的 Mask mAP50–95 为插头 81.1%、插座 91.3%、两类均值 86.2%。在置信度 0.25 下，原分辨率掩膜 IoU ≥ 0.50 为插头 5/5、插座 5/5、双件 5/5，平均掩膜 IoU 分别为 93.1% 和 94.0%。[逐帧指标](runs/x2_yolov8n_seg_20261128_v2/test_metrics.json) · [标注与预测对照](runs/x2_yolov8n_seg_20261128_v2/test_mask_comparison.jpg)

可用 `start_yolo_preview.ps1` 的 `-Model` 参数显式加载新版权重。[best.pt](runs/x2_yolov8n_seg_20261128_v2/weights/best.pt)

在项目根目录复跑。从 `yolov8n-seg.yaml` 随机初始化，运行名可替换为其他新名称。

```powershell
$env:PYTHONUTF8 = '1'
$yoloPython = '..\开题报告\程序\dual_arm_peg_in_hole\.venv\Scripts\python.exe'
& $yoloPython -u '.\real_robot\yolo\train_segment.py' `
  --dataset dataset_x2_camera_20261128_v2 --source '部署/camera_data/labels' `
  --classes '部署/camera_data/classes.txt.txt' --split-seed 20261128 --holdout-count 5 `
  --trim-jpeg-trailer --model yolov8n-seg.yaml --epochs 160 --imgsz 640 `
  --batch 2 --nominal-batch 4 --name x2_yolov8n_seg_20261128_v2_rerun
```

## X2 实拍 YOLOv8n-seg v1（2026-11-28）

- 数据来自 [camera_data](../../部署/camera_data/)，含 30 张 1280×720 实拍图。类别编号 0 为 `plug`（插头），1 为 `socket`（插座）。按文件名排序后，19–23 帧用于验证、26–30 帧用于测试，其余 20 帧用于训练。每组的两类实例数均等于该组帧数。[划分与哈希](dataset_x2_camera_20261128_v1/manifest.json)
- 用 `yolov8n-seg.yaml` 随机初始化、从头训练。输入尺寸 640，batch 2，梯度累积的名义 batch 为 4，训练上限 160 轮，早停耐心值 25。三组是同次拍摄的不同帧，验证与测试均限于本批次的背景、工件和夹持条件。
- 第 64 轮早停，第 39 轮权重的验证 Mask mAP50–95 为 89.7%。留出测试的 Mask mAP50 为 99.5%，Mask mAP50–95 为 93.8%。在实机预览的 0.25 置信度阈值下，插头 5/5、插座 4/5、双件 4/5 的掩膜 IoU ≥ 0.50。按漏检计 0，分件原分辨率平均 IoU 为 94.0% 和 75.7%。漏检帧中最高分插座候选的置信度为 0.244，掩膜 IoU 为 87.6%。[逐帧指标](runs/x2_yolov8n_seg_20261128_v1/test_metrics.json) · [标注与预测对照](runs/x2_yolov8n_seg_20261128_v1/test_mask_comparison.jpg)
- 实机预览启动脚本可接受显式 `-Model` 参数。新权重为 [best.pt](runs/x2_yolov8n_seg_20261128_v1/weights/best.pt)，本轮训练、权重验证和掩膜推理均在本机完成。

在项目根目录启动本地 YOLO 预览。预览读取既有相机服务。

```powershell
& .\real_robot\x2_ultra_connector_real\start_yolo_preview.ps1 `
  -Model (Resolve-Path '.\real_robot\yolo\runs\x2_yolov8n_seg_20261128_v1\weights\best.pt').Path
```

使用已有的 Ultralytics CUDA 环境复跑。将运行名设为新的目录名。

```powershell
$env:PYTHONUTF8 = '1'
$yoloPython = '..\开题报告\程序\dual_arm_peg_in_hole\.venv\Scripts\python.exe'
& $yoloPython -u '.\real_robot\yolo\train_segment.py' `
  --dataset dataset_x2_camera_20261128_v1 --source '部署/camera_data/labels' `
  --classes '部署/camera_data/classes.txt.txt' --validation-frames 19:23 --test-frames 26:30 `
  --trim-jpeg-trailer --model yolov8n-seg.yaml --epochs 160 --imgsz 640 `
  --batch 2 --nominal-batch 4 --name x2_yolov8n_seg_20261128_v1_rerun
```

## 历史 YOLO26n-seg 训练

### 当前数据

- 原始导出：`labels/`，20 张 JPG + 20 份 YOLO 分割 TXT；`classes.txt` 为 `plug`、`socket`，类别编号为 0、1。
- `dataset_v1/` 是复制整理的数据集，原始导出和 X-AnyLabeling JSON 保留。
- 导出的 JPG 尾部带额外数据，Ultralytics 会将其判为需要修复；准备流程仅重存数据集副本，并分别保存原始文件和训练副本的 SHA-256 校验值，不修改原图。
- 按文件名中的时间顺序，前 16 张训练、最后 4 张验证。各集合均包含两类，已检查多边形格式、坐标范围、非零面积、图片可读性及完全相同图片。
- 这些数据主要来自同次拍摄，临近帧仍可能共享背景、物体和视角。这是跑通训练的首版划分，没有独立测试集；验证成绩不代表实机泛化能力。
- 补充其他拍摄批次、光照、背景、物体姿态、遮挡和无目标图片后，应按拍摄批次重新划分。当前数据没有覆盖所有实际操作状态。

### 开始训练

在 PowerShell 执行：

```powershell
Set-Location 'C:\Users\xlqyyds\Desktop\开题报告\YOLO'
.\start_training.ps1
```

默认使用已有项目的 CUDA Python 环境，不安装或升级依赖。模型为 COCO 预训练的 `yolo26n-seg.pt`；首次使用会下载到本目录 `weights/`。训练使用 RTX 3050、输入 640、batch 2、100 轮上限、25 轮早停、独立实例掩码 `overlap_mask=False` 和 `mask_ratio=2`。首版参数优先保证 4GB 显存可运行，不代表已找到最佳分辨率或超参数。

若 PowerShell 阻止脚本执行，可直接运行 Python：

```powershell
& 'C:\Users\xlqyyds\Desktop\开题报告\程序\dual_arm_peg_in_hole\.venv\Scripts\python.exe' -u 'C:\Users\xlqyyds\Desktop\开题报告\YOLO\train_segment.py'
```

自定义轮数或运行名：

```powershell
.\start_training.ps1 -Epochs 50 -Name 'plug_socket_v1_50epochs'
```

运行目录已存在时会拒绝覆盖。默认运行名包含启动时间。

只准备并检查数据、不训练：

```powershell
.\start_training.ps1 -PrepareOnly
```

如果以后修改或增加原始标签，默认会拒绝复用旧数据划分，避免新旧文件混淆。可显式准备新版本：

```powershell
& '..\程序\dual_arm_peg_in_hole\.venv\Scripts\python.exe' -u '.\train_segment.py' --dataset dataset_v2 --prepare-only
& '..\程序\dual_arm_peg_in_hole\.venv\Scripts\python.exe' -u '.\train_segment.py' --dataset dataset_v2
```

新数据仍需检查是否适合按时间划分，正式实验应按独立拍摄批次设计划分。

### 输出和查看

- `runs/<运行名>/weights/best.pt`：按验证集选择的最佳权重。
- `runs/<运行名>/weights/last.pt`：最后一轮权重。
- `runs/<运行名>/results.csv`、`results.png`：训练记录和曲线。
- `runs/<运行名>/val_batch0_labels.jpg`：验证标签预览。
- `runs/<运行名>/val_batch0_pred.jpg`：验证预测预览。
- `runs/<运行名>/completion.json`：正常完成时的模型路径。
- `runs/smoke_20261031/`：仅 1 轮的流程试跑，不作为部署模型或效果结论。

需关注分割指标 `metrics/mAP50(M)`、`metrics/mAP50-95(M)`，并查看漏检及轮廓边界。当前仅 4 张验证图片，指标波动很大。正式效果应另拍未参与调参的测试图片评估。

### 对新图片预测

把下面的运行名和图片路径替换为实际路径：

```powershell
& '..\程序\dual_arm_peg_in_hole\.venv\Scripts\yolo.exe' segment predict model='runs/<运行名>/weights/best.pt' source='C:/新图片目录' imgsz=640 conf=0.25 retina_masks=True project='runs' name='new_images_prediction'
```

Ultralytics 官方训练说明：https://docs.ultralytics.com/modes/train/

分割模型说明：https://docs.ultralytics.com/tasks/segment/
