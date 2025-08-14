#!/usr/bin/env python
#coding=utf-8
import pandas as pd
import matplotlib.pyplot as plt

# 创建数据字典
data = {
    "实际距离m": [1.46, 1.75, 1.87, 2.08, 2.17, 1.753, 1.44, 1.69, 1.445, 2.29, 2.385, 2.265, 2.79, 2.835],
    "检测距离": [1.4395, 1.7417, 1.8876205, 2.106288, 2.2126724, 1.746424, 1.4540568, 1.7014899, 1.43652844, 2.3326444, 2.4204766, 2.30429291, 2.8558, 2.88929],
    "实际角度（度）": [8, 3, 14, 3, 12, 11, 8, 28, 4, 2, 14, 26, 3, 7],
    "检测角度": [8.5678, -0.1097, 15.14223, 1.27266, 10.36466, 9.02557563, 5.7443854, 24.562826, 1.831256, -0.24773, 17.1688, 29.60780, 8.247566, -10.805731],
    "实际高度m": [0.53, 0.87, 1.655, 0.99, 0.37, 0,0,0,0,0,0,0,0,0],
    "检测高度": [0.51607, 0.83647, 1.645478, 0.98891, 0.35679, 0.0087,0,0,0,0,0,0,0,0]
}

# 创建DataFrame
df = pd.DataFrame(data)

# 绘制实际距离与检测距离的散点图
plt.figure(figsize=(14, 8))

plt.subplot(3, 1, 1)
plt.scatter(df["实际距离m"], df["检测距离"], label='detect', color='b')
plt.plot(df["实际距离m"], df["实际距离m"], label='real', color='r', linestyle='--')
plt.xlabel('time')
plt.ylabel('distance')
plt.legend()
plt.grid(True)

# 绘制实际角度与检测角度的散点图
plt.subplot(3, 1, 2)
plt.scatter(df["实际角度（度）"], df["检测角度"], label='detect', color='g')
plt.plot(df["实际角度（度）"], df["实际角度（度）"], label='real', color='r', linestyle='--')
plt.xlabel('time')
plt.ylabel('degree')
plt.legend()
plt.grid(True)

#绘制实际高度与检测高度的散点图
plt.subplot(3, 1, 3)
plt.scatter(df["实际高度m"], df["检测高度"], label='detect', color='m')
plt.plot(df["实际高度m"], df["实际高度m"], label='real', color='r', linestyle='--')
plt.xlabel('time')
plt.ylabel('distance')
plt.legend()
plt.grid(True)

plt.tight_layout()
plt.show()
