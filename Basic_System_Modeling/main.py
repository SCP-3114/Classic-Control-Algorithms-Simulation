"""
main.py
基础系统建模模块 - 完整演示脚本

运行方式：
    python main.py

依赖：
    pip install control numpy matplotlib
"""

import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'src'))

import control
import numpy as np
import matplotlib
matplotlib.use('Agg')  # 非交互模式（服务器/CI环境）

from system_models import FirstOrderSystem, SecondOrderSystem
from closed_loop import build_closed_loop, stability_analysis, plot_step_comparison, plot_bode

os.makedirs("results", exist_ok=True)

DIVIDER = "=" * 60


def demo_first_order():
    print(f"\n{DIVIDER}")
    print("  实验一：一阶惯性环节")
    print(DIVIDER)

    sys1 = FirstOrderSystem(K=1.0, T=1.0)
    sys2 = FirstOrderSystem(K=1.0, T=0.5)
    sys3 = FirstOrderSystem(K=2.0, T=1.0)

    for s, label in [(sys1, "K=1, T=1"), (sys2, "K=1, T=0.5"), (sys3, "K=2, T=1")]:
        metrics = s.performance_metrics()
        print(f"\n  [{label}]")
        for k, v in metrics.items():
            print(f"    {k:22s}: {v}")

    plot_step_comparison(
        {"K=1, T=1": sys1.tf, "K=1, T=0.5": sys2.tf, "K=2, T=1": sys3.tf},
        t_end=8,
        title="一阶系统阶跃响应对比",
        save_path="results/first_order_step.png"
    )


def demo_second_order():
    print(f"\n{DIVIDER}")
    print("  实验二：二阶系统（不同阻尼比对比）")
    print(DIVIDER)

    configs = [
        (0.2, 2.0, "欠阻尼 ζ=0.2"),
        (0.5, 2.0, "欠阻尼 ζ=0.5"),
        (0.707, 2.0, "最优阻尼 ζ=0.707"),
        (1.0, 2.0, "临界阻尼 ζ=1.0"),
        (2.0, 2.0, "过阻尼 ζ=2.0"),
    ]

    systems = {}
    for zeta, wn, label in configs:
        s = SecondOrderSystem(zeta=zeta, wn=wn)
        metrics = s.performance_metrics(t_end=15)
        print(f"\n  [{label}]  {s.damping_category()}")
        for k, v in metrics.items():
            print(f"    {k:22s}: {v}")
        systems[label] = s.tf

    plot_step_comparison(
        systems,
        t_end=15,
        title="二阶系统阶跃响应（不同阻尼比）",
        save_path="results/second_order_step.png"
    )


def demo_closed_loop():
    print(f"\n{DIVIDER}")
    print("  实验三：开环 vs 闭环系统对比")
    print(DIVIDER)

    # 被控对象：二阶系统（欠阻尼）
    plant = SecondOrderSystem(zeta=0.2, wn=1.0)

    # 开环（无控制器）
    open_tf = plant.tf

    # 闭环（单位负反馈，比例控制器 K=1）
    _, closed_tf = build_closed_loop(plant.tf)

    # 闭环（高增益控制器 K=5）
    controller_K5 = control.tf([5], [1])
    _, closed_tf_K5 = build_closed_loop(plant.tf, controller_K5)

    print("\n  开环系统阶跃响应指标：")
    t_ol, y_ol = control.step_response(open_tf, T=np.arange(0, 20, 0.01))
    y_ss_ol = y_ol[-1]
    print(f"    稳态值: {y_ss_ol:.4f}")

    print("\n  闭环系统（K=1）阶跃响应指标：")
    cl1 = closed_tf
    t_cl, y_cl = control.step_response(cl1, T=np.arange(0, 20, 0.01))
    print(f"    稳态值: {y_cl[-1]:.4f}  峰值: {max(y_cl):.4f}")

    plot_step_comparison(
        {"开环 (无控制)": open_tf, "闭环 K=1": closed_tf, "闭环 K=5": closed_tf_K5},
        t_end=20,
        title="开环 vs 闭环系统阶跃响应",
        save_path="results/open_vs_closed.png"
    )


def demo_frequency_domain():
    print(f"\n{DIVIDER}")
    print("  实验四：频域分析与稳定性判定")
    print(DIVIDER)

    # 典型三阶开环系统
    plant = control.tf([1], [1, 3, 2, 0])  # G(s) = 1/(s(s+1)(s+2))

    result = stability_analysis(plant)
    print("\n  开环系统：G(s) = 1 / [s(s+1)(s+2)]")
    print(f"  系统稳定性：{'✅ 稳定' if result['is_stable'] else '❌ 不稳定'}")
    for k, v in result.items():
        if k != 'is_stable':
            print(f"    {k:25s}: {v}")

    plot_bode(plant, title="Bode图：G(s) = 1/[s(s+1)(s+2)]",
              save_path="results/bode_plot.png")


def main():
    print("\n" + DIVIDER)
    print("  基础控制系统建模 - Python 仿真演示")
    print(DIVIDER)

    demo_first_order()
    demo_second_order()
    demo_closed_loop()
    demo_frequency_domain()

    print(f"\n{DIVIDER}")
    print("  ✅ 所有仿真完成！图片保存在 results/ 文件夹中")
    print(DIVIDER + "\n")


if __name__ == "__main__":
    main()
