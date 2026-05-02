"""
system_models.py
一阶、二阶典型控制系统数学建模模块

包含：
- FirstOrderSystem  : 一阶惯性环节
- SecondOrderSystem : 二阶标准型环节
"""

import numpy as np
import control
import matplotlib.pyplot as plt
import matplotlib
matplotlib.rcParams['font.family'] = 'DejaVu Sans'


class FirstOrderSystem:
    """
    一阶惯性环节
    传递函数：G(s) = K / (T*s + 1)

    参数
    ----
    K : float  系统增益（稳态放大倍数），默认 1.0
    T : float  时间常数（系统响应快慢），默认 1.0
    """

    def __init__(self, K: float = 1.0, T: float = 1.0):
        if T <= 0:
            raise ValueError("时间常数 T 必须大于 0")
        self.K = K
        self.T = T
        # 用 python-control 建立传递函数对象
        self.tf = control.tf([K], [T, 1])

    def __repr__(self):
        return f"FirstOrderSystem(K={self.K}, T={self.T})\nG(s) = {self.K} / ({self.T}s + 1)"

    def step_response(self, t_end: float = 10.0, dt: float = 0.01):
        """计算单位阶跃响应，返回 (时间数组, 输出数组)"""
        t = np.arange(0, t_end, dt)
        t_out, y_out = control.step_response(self.tf, T=t)
        return t_out, y_out

    def performance_metrics(self, t_end: float = 10.0, dt: float = 0.01):
        """
        自动计算时域性能指标

        返回 dict：
          steady_state_value : 稳态值
          steady_state_error : 稳态误差（单位阶跃输入，期望输出=1）
          rise_time          : 上升时间（10%→90%）
          settling_time      : 调节时间（进入±2% 误差带）
        """
        t, y = self.step_response(t_end, dt)
        y_ss = y[-1]  # 稳态值

        # 上升时间（10% ~ 90%）
        y10 = 0.1 * y_ss
        y90 = 0.9 * y_ss
        try:
            t_rise = t[y >= y90][0] - t[y >= y10][0]
        except IndexError:
            t_rise = None

        # 调节时间（±2% 误差带）
        band = 0.02 * y_ss
        settled = np.where(np.abs(y - y_ss) > band)[0]
        t_settle = t[settled[-1]] if len(settled) > 0 else 0.0

        return {
            "steady_state_value": round(float(y_ss), 4),
            "steady_state_error": round(float(1.0 - y_ss), 4),
            "rise_time":          round(float(t_rise), 4) if t_rise else "N/A",
            "settling_time":      round(float(t_settle), 4),
        }


class SecondOrderSystem:
    """
    二阶标准型环节
    传递函数：G(s) = ωn² / (s² + 2ζωn·s + ωn²)

    参数
    ----
    zeta : float  阻尼比 ζ
                  0        → 无阻尼（等幅振荡）
                  0~1      → 欠阻尼（有超调）
                  1        → 临界阻尼（最快无超调）
                  >1       → 过阻尼（缓慢无超调）
    wn   : float  无阻尼自然频率 ωn（rad/s），默认 1.0
    """

    def __init__(self, zeta: float = 0.5, wn: float = 1.0):
        if wn <= 0:
            raise ValueError("自然频率 wn 必须大于 0")
        self.zeta = zeta
        self.wn = wn
        self.tf = control.tf([wn ** 2], [1, 2 * zeta * wn, wn ** 2])

    def __repr__(self):
        return (f"SecondOrderSystem(zeta={self.zeta}, wn={self.wn})\n"
                f"G(s) = {self.wn**2:.2f} / (s² + {2*self.zeta*self.wn:.2f}s + {self.wn**2:.2f})")

    def step_response(self, t_end: float = 20.0, dt: float = 0.01):
        """计算单位阶跃响应"""
        t = np.arange(0, t_end, dt)
        t_out, y_out = control.step_response(self.tf, T=t)
        return t_out, y_out

    def performance_metrics(self, t_end: float = 20.0, dt: float = 0.01):
        """
        自动计算时域性能指标

        返回 dict：
          overshoot       : 超调量 Mp（%）
          peak_time       : 峰值时间 tp（s）
          settling_time   : 调节时间 ts（s，±2% 误差带）
          steady_state_error : 稳态误差
        """
        t, y = self.step_response(t_end, dt)
        y_ss = y[-1]

        # 超调量
        y_peak = np.max(y)
        overshoot = max((y_peak - y_ss) / y_ss * 100, 0.0)

        # 峰值时间
        t_peak = t[np.argmax(y)]

        # 调节时间（±2% 误差带）
        band = 0.02 * y_ss
        settled = np.where(np.abs(y - y_ss) > band)[0]
        t_settle = t[settled[-1]] if len(settled) > 0 else 0.0

        return {
            "overshoot":           round(float(overshoot), 2),
            "peak_time":           round(float(t_peak), 4),
            "settling_time":       round(float(t_settle), 4),
            "steady_state_error":  round(float(1.0 - y_ss), 4),
        }

    def damping_category(self) -> str:
        """返回阻尼类型描述"""
        if self.zeta == 0:
            return "无阻尼"
        elif 0 < self.zeta < 1:
            return "欠阻尼（有超调）"
        elif self.zeta == 1:
            return "临界阻尼"
        else:
            return "过阻尼"
