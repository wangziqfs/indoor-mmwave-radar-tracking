# 室内人员毫米波雷达跟踪系统

基于毫米波雷达 IQ 回波数据的室内人员检测、聚类与跟踪 MATLAB 程序。

## 功能简介

- **数据解析**：读取雷达采集的原始 IQ 数据文本文件，提取 R0、R2 两天线通道的 I/Q 信号（`parse_IQ_data.m`）。
- **动目标检测**：相邻帧差分（MTI）抑制静态杂波。
- **目标检测**：利用 OS-CFAR（有序统计恒虚警）在距离维检测目标（`detectorOS.m`）。
- **聚类**：对检测点使用 DBSCAN 聚类划分目标簇（`DBSCAN.m`、`CLUSTER.m`、`PlotClusterinResult.m`）。
- **测角**：基于 R0、R2 两路天线相位差估计目标方位角（`phase_comparison_algorithm.m`）。
- **主流程**：`mainfunNEW0729.m` 串联上述步骤，输出距离-帧图像及各帧聚类中心位置。

## 文件说明

| 文件 | 说明 |
| --- | --- |
| `mainfunNEW0729.m` | 主程序：数据读取、MTI、检测、聚类与可视化 |
| `parse_IQ_data.m` | 解析 IQ 数据文件 |
| `detectorOS.m` | OS-CFAR 检测器 |
| `CLUSTER.m` | 单帧 OS 检测 + DBSCAN 聚类 |
| `DBSCAN.m` / `PlotClusterinResult.m` | DBSCAN 聚类算法及结果绘制（源自 Yarpiz） |
| `phase_comparison_algorithm.m` | 相位差测角 |
| `说明书.docx` | 项目说明书 |
| `界面图片.png` | 程序界面截图 |
| `Indoor Personnel Millimeter-Wave Radar Monitoring System V1..mlappinstall` | MATLAB App 安装包 |

## 运行方式

1. 使用 MATLAB 打开 `mainfunNEW0729.m`。
2. 将 `fname` 修改为实际的雷达数据文件路径（原始数据文件未包含在本仓库中）。
3. 运行主程序。

## 依赖

- MATLAB（用于 `pdist2`、`imagesc`、`db` 等函数）。
- `DBSCAN.m`、`PlotClusterinResult.m` 来自 [Yarpiz](https://www.yarpiz.com) 的 DBSCAN 实现，遵循其原始许可条款。
