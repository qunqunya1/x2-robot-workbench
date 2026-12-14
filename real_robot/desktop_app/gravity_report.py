"""Export the time-aligned shoulder torque data and accepted stationary windows."""

import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
import numpy as np


COLUMNS = ('time_s', 'source_ns', 'group', 'target_deg', 'position_rad', 'velocity_rad_s',
           'effort_Nm', 'model_gravity_Nm', 'applied_extra_Nm', 'feedback_minus_model_Nm',
           'feedback_minus_applied_Nm')


def export(folder, rows, complete, failure):
    start = int(rows[0]['source_ns']) if rows else 0
    for row in rows:
        row['time_s'] = (int(row['source_ns']) - start) / 1e9
        row['feedback_minus_model_Nm'] = row['effort_Nm'] - row['model_gravity_Nm']
        extra = row['applied_extra_Nm']
        row['feedback_minus_applied_Nm'] = row['effort_Nm'] - extra if extra is not None else None
    with (folder / 'left_shoulder_pitch_aligned.csv').open('w', newline='', encoding='utf-8-sig') as file:
        writer = csv.DictWriter(file, COLUMNS, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)

    intervals = []
    for group in complete:
        selected = [row for row in rows if row['group'] == group]
        residual = np.array([row['feedback_minus_model_Nm'] for row in selected])
        applied = np.array([row['feedback_minus_applied_Nm'] for row in selected
                            if row['feedback_minus_applied_Nm'] is not None])
        intervals.append(dict(group=group, n=len(selected), target_deg=selected[0]['target_deg'],
                              position_deg=float(np.rad2deg(np.mean([row['position_rad'] for row in selected]))),
                              start_s=selected[0]['time_s'], end_s=selected[-1]['time_s'],
                              mean_Nm=float(np.mean(residual)), rms_Nm=float(np.sqrt(np.mean(residual**2))),
                              applied_n=len(applied), applied_mean_Nm=float(np.mean(applied)) if len(applied) else None,
                              applied_rms_Nm=float(np.sqrt(np.mean(applied**2))) if len(applied) else None))
    if rows:
        plot(folder, rows, intervals)
    (folder / 'summary.json').write_text(json.dumps(dict(completed=len(complete), failure=failure, intervals=intervals,
        model='机载面板在线模型', torque_units='N·m（接口标称）', actual_joint_end_calibration_verified=False,
        limited_trace='机载面板已发送的附加力矩，同一反馈时间戳', sample_count=len(rows)), ensure_ascii=False, indent=2), encoding='utf-8')


def plot(folder, rows, intervals):
    font = Path('C:/Windows/Fonts/msyh.ttc')
    if font.is_file():
        font_manager.fontManager.addfont(font)
        plt.rcParams['font.family'] = font_manager.FontProperties(fname=font).get_name()
        labels = ('实机反馈', '机载模型重力', '反馈 − 模型重力', '反馈 − 已发送附加力矩', '时间（s）',
                  '左肩俯仰重力补偿残差', '单位为接口标称 N·m，关节端标定与反馈符号待核实。')
    else:
        labels = ('Joint feedback', 'Onboard gravity', 'Feedback − gravity', 'Feedback − sent feedforward', 'Time (s)',
                  'Left shoulder pitch gravity residual', 'N·m is the interface unit. Joint-side calibration and sign are unverified.')
    plt.rcParams['axes.unicode_minus'] = False
    fig, (top, bottom) = plt.subplots(2, 1, sharex=True, figsize=(11, 6.1))
    fig.subplots_adjust(left=.09, right=.985, top=.89, bottom=.14, hspace=.21)
    fig.suptitle(labels[5], x=.09, ha='left', fontsize=17, fontweight='bold')
    fig.text(.09, .034, labels[6], fontsize=9)
    t = [row['time_s'] for row in rows]
    for ax in (top, bottom):
        ax.grid(color='#d8e1eb', linewidth=.65)
        ax.spines[['top', 'right']].set_visible(False)
        ax.set_ylabel('N·m')
        for row in intervals:
            ax.axvspan(row['start_s'], row['end_s'], color='#acd8c6', alpha=.35, lw=0)
    top.plot(t, [row['effort_Nm'] for row in rows], color='#274d80', lw=1.1, label=labels[0])
    top.plot(t, [row['model_gravity_Nm'] for row in rows], color='#c9782f', lw=1.3, label=labels[1])
    bottom.axhline(0, color='#6e8194', ls='--', lw=.9)
    bottom.plot(t, [row['feedback_minus_model_Nm'] for row in rows], color='#087a69', lw=1.15, label=labels[2])
    if any(row['applied_extra_Nm'] is not None for row in rows):
        bottom.plot(t, [row['feedback_minus_applied_Nm'] for row in rows], color='#865890', lw=1., label=labels[3])
    for row in intervals:
        bottom.text((row['start_s']+row['end_s'])/2, .05, str(row['group']), ha='center',
                    transform=bottom.get_xaxis_transform(), color='#375e51')
    bottom.set_xlabel(labels[4])
    top.legend(loc='best', fontsize=9)
    bottom.legend(loc='best', fontsize=9)
    fig.savefig(folder / 'left_shoulder_pitch_gravity_residual.png', dpi=170, facecolor='white')
    plt.close(fig)
