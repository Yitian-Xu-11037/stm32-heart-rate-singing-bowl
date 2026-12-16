# 双钵结构与木质中控箱

![前置心率检测区域的结构模型](twin-bowl-front.png)

[下载 STEP 装配模型](twin-bowl-front.step) · [查看 CadQuery 源文件](twin-bowl-front.py) · [实物照片](../docs/images/prototype.png)

模型以毫米为单位。脚本开头的 LEFT、RIGHT 分别定义两侧钵的直径和高度，设计值为 80 × 32 和 35 × 16。实物与示意模型在钵的位置和传感器安装上有差异。电路板是占位件，开孔前需实测模块尺寸、接口高度和敲头运动范围。

在本目录使用 CadQuery 2.8 运行以下命令。脚本将重新生成同名 STEP 与 GLB 文件，已有修改请先另存。

```sh
python twin-bowl-front.py
```

调试时先移开钵体检查两侧回位，再从轻档逐步调节悬线长度与钵壁距离。静止时敲头应离开钵壁，避免压住钵壁使余音变短。
