# 室内毫米波雷达人员检测与跟踪

**校级大创优秀结项 · 项目负责人**　我负责雷达信号处理、多目标跟踪程序和硬件联调，在室内单人、双人场景中检查轨迹。输入是两路天线的 IQ 回波，输出包括距离随时间的变化、逐帧观测点和带编号的轨迹。

## 从回波到轨迹

```mermaid
flowchart LR
 A[双通道 IQ] --> B[帧间差分]
 B --> C[OS-CFAR 检测]
 C --> D[相位差测角]
 D --> E[平面坐标聚类]
 E --> F[预测与跨帧匹配]
```

| 处理环节 | 关键选择 | 实现 |
| --- | --- | --- |
| 回波预处理 | 读取 R0、R2 的 I/Q 分量，对相邻帧做差以抑制静态杂波 | [数据解析](parse_IQ_data.m) · [主程序](mainfunNEW0729.m) |
| 检测与定位 | 在距离维做有序统计恒虚警检测，利用天线相位差估计方位角，转换为平面坐标 | [检测器](detectorOS.m) · [测角](phase_comparison_algorithm.m) |
| 人员位置估计 | 用 DBSCAN 聚合邻近回波，排除噪声点并计算簇中心 | [单帧处理](CLUSTER.m) |
| 跨帧跟踪 | 卡尔曼预测后用匈牙利算法匹配，剔除距离超限的关联，对漏检轨迹衰减速度并清理超时轨迹 | [主程序中的 updateTracker](mainfunNEW0729.m) |

### 如何检查一次误关联

先检查该帧是否仍有两个独立的簇中心，再核对预测位置与检测点的代价矩阵。如果聚类已将两个人合为一簇，单独调整匹配阈值无法恢复缺失的观测。静止或缓慢移动的目标也可能在帧间差分后减弱。

## 运行与数据

1. 在 MATLAB 中打开本仓库，确认可用 Statistics and Machine Learning Toolbox 与 Signal Processing Toolbox。
2. 按 [解析器](parse_IQ_data.m) 要求准备本地 IQ 文件，修改 `mainfunNEW0729.m` 中的 `fname`，再运行主程序。
3. 对照距离图、聚类中心与轨迹编号，检查漏检、重复轨迹和错误关联。

仓库未附原始 IQ 采集文件。下图展示应用的初始界面。单人和双人测试不代表已测定多人上限、定位精度或在线帧率。

[操作说明](说明书.docx) · [MATLAB App 安装包](<Indoor Personnel Millimeter-Wave Radar Monitoring System V1..mlappinstall>)

<img src="界面图片.png" alt="雷达人员监测应用等待加载数据的初始界面" width="520">

## 第三方实现

[DBSCAN.m](DBSCAN.m) 和 [PlotClusterinResult.m](PlotClusterinResult.m) 源自 [Yarpiz](https://www.yarpiz.com) 的 DBSCAN 实现，使用时遵循原始许可条款。
