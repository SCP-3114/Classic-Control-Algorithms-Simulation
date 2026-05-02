"""
closed_loop.py
开环 / 闭环系统搭建 + 频域分析 + 稳定性判定
"""

import numpy as np
import control
import matplotlib.pyplot as plt


def build_closed_loop(plant_tf, controller_tf=None):
    """
    搭建单位负反馈闭环系统

    参数
    ----
    plant_tf      : control.TransferFunction  被控对象传递函数
    controller_tf : control.TransferFunction  控制器传递函数（默认为比例增益 K=1）

    返回
    ----
    open_loop_tf  : 开环传递函数 L(s) = C(s)·G(s)
    closed_loop_tf: 闭环传递函数 T(s) = L(s) / (1 + L(s))
    """
    if controller_tf is None:
        controller_tf = control.tf([1], [1])  # 比例控制器 K=1

    open_loop_tf = controller_tf * plant_tf
    closed_loop_tf = control.feedback(open_loop_tf, 1, sign=-1)
    return open_loop_tf, closed_loop_tf


def stability_analysis(open_loop_tf):
    """
    稳定性分析（基于开环传递函数）

    返回
    ----
    dict 包含：
      is_stable       : 闭环系统是否稳定（True/False）
      gain_margin_db  : 幅值裕度（dB）
      phase_margin_deg: 相位裕度（deg）
      gain_crossover  : 增益穿越频率（rad/s）
      phase_crossover : 相位穿越频率（rad/s）
    """
    gm, pm, wg, wp = control.margin(open_loop_tf)

    # gm 可能为 inf（无穿越），统一处理
    gm_db = 20 * np.log10(gm) if (gm is not None and np.isfinite(gm)) else float('inf')

    # 稳定判据：幅值裕度 > 0 dB 且 相位裕度 > 0°
    is_stable = (gm_db > 0) and (pm is not None and pm > 0)

    return {
        "is_stable":          is_stable,
        "gain_margin_db":     round(gm_db, 2) if np.isfinite(gm_db) else "∞",
        "phase_margin_deg":   round(float(pm), 2) if pm is not None else "N/A",
        "gain_crossover_rad": round(float(wg), 4) if wg is not None else "N/A",
        "phase_crossover_rad":round(float(wp), 4) if wp is not None else "N/A",
    }


# ──────────────────────────────────────────────
#  绘图工具函数
# ──────────────────────────────────────────────

def plot_step_comparison(systems: dict, t_end: float = 15.0, dt: float = 0.01,
                         title: str = "阶跃响应对比", save_path: str = None):
    """
    绘制多个系统的阶跃响应对比曲线

    参数
    ----
    systems   : {标签: control.TransferFunction}
    t_end     : 仿真时长（秒）
    save_path : 若指定，保存图片到该路径
    """
    t = np.arange(0, t_end, dt)
    fig, ax = plt.subplots(figsize=(9, 5))

    colors = plt.cm.tab10.colors
    for i, (label, sys_tf) in enumerate(systems.items()):
        t_out, y_out = control.step_response(sys_tf, T=t)
        ax.plot(t_out, y_out, label=label, color=colors[i % 10], linewidth=2)

    ax.axhline(1.0, color='gray', linestyle='--', linewidth=1, label='目标值=1')
    ax.axhline(1.02, color='lightgray', linestyle=':', linewidth=1)
    ax.axhline(0.98, color='lightgray', linestyle=':', linewidth=1)
    ax.set_xlabel("时间 (s)", fontsize=12)
    ax.set_ylabel("输出", fontsize=12)
    ax.set_title(title, fontsize=14)
    ax.legend(fontsize=10)
    ax.grid(True, alpha=0.3)
    plt.tight_layout()

    if save_path:
        plt.savefig(save_path, dpi=150, bbox_inches='tight')
        print(f"图片已保存：{save_path}")
    plt.show()
    return fig


def plot_bode(open_loop_tf, title: str = "Bode 图", save_path: str = None):
    """绘制 Bode 图（幅频 + 相频）"""
    fig, axes = plt.subplots(2, 1, figsize=(9, 7))

    mag, phase, omega = control.bode(open_loop_tf, plot=False)
    mag_db = 20 * np.log10(mag)

    axes[0].semilogx(omega, mag_db, 'b', linewidth=2)
    axes[0].axhline(0, color='gray', linestyle='--', linewidth=1)
    axes[0].set_ylabel("幅值 (dB)", fontsize=11)
    axes[0].set_title(title, fontsize=13)
    axes[0].grid(True, which='both', alpha=0.3)

    axes[1].semilogx(omega, np.degrees(phase), 'r', linewidth=2)
    axes[1].axhline(-180, color='gray', linestyle='--', linewidth=1)
    axes[1].set_xlabel("频率 (rad/s)", fontsize=11)
    axes[1].set_ylabel("相位 (deg)", fontsize=11)
    axes[1].grid(True, which='both', alpha=0.3)

    plt.tight_layout()
    if save_path:
        plt.savefig(save_path, dpi=150, bbox_inches='tight')
        print(f"Bode图已保存：{save_path}")
    plt.show()
    return fig
