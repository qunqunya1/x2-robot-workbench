"""Evidence for the actual Panda-method X2 transfer; old5/5 excluded."""
import sys,json,inspect,hashlib
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent))
import report_connector_grasp as display
ROOT=display.ROOT;DATA=ROOT/'reports/panda_method_transfer_pilot_v6';REPORT=DATA/'presentation';REPORT.mkdir(exist_ok=True)
display.DATA=DATA;display.REPORT=REPORT

def main():
    folder=DATA/'seed4301001';result=json.loads((folder/'result.json').read_text(encoding='utf8'));updates=json.loads((folder/'original_perception/updates.json').read_text(encoding='utf8'));protocol=json.loads((DATA/'protocol.json').read_text(encoding='utf8'));assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in protocol['source_sha256'].items())
    with np.load(folder/'rollout.npz') as z:states={k:z[k] for k in z.files}
    ix=states['phase']=='dual_hold';initial=states['object_position'][np.flatnonzero(states['phase']=='settle')[-1]];height=(states['object_position'][ix,:,2]-initial[:,2])*1000;contact=states['contacts'][ix];assert np.all(height>3) and np.all(contact>0)
    summary=dict(result=result,first_perception=updates[0],last_perception=updates[-1],final_dual_hold_min_center_lift_mm=height.min(0),final_dual_hold_min_contact_counts=contact.min(0),original_sources_unchanged=True,prior5of5_excluded=True)
    display.write(REPORT/'方法迁移核验.json',summary)
    lines=['# Panda当前方法迁移X2：纠正实现与首例验证','','此前`connector_grasp_validation_v2`的5/5使用另写的平面ICP和预设抓姿，只证明X2功能原型可运行，不属于Panda当前方法迁移；该数据保留，不并入本轮。','', '本轮已实际调用Panda当前方法的函数定义：六维配准`tabletop_registration_worker_v187`，可见性评分`visibility_geometry_v133`，观测点云夹持点`top_select`（v171），关节规划`joint_plan_move`和抓取执行`planned_top_grasp`（v190），以及原`CartesianImpedanceController`。各定义原文、完整源文件SHA256、执行版本差异存于`method_source_receipt.json`，未改Panda原文件。原Panda当前抓取阶段本身就是点云几何＋传统控制，SAC用于后续插装；本轮未运行SAC。','', '| 项目 | 保留的原机制 | X2适配 |','|---|---|---|','| 感知 | 完整六维FPFH/RANSAC、多尺度ICP、可见性候选评分及原fitness/RMSE门限 | 一台头部1920×1080相机；投影使用其K，单视图标志1 |','| 标准库 | 已知标准状态拍摄可见深度、换到固定工件标准坐标，不采样CAD表面 | 为X2单头视角重采标准模板；直接沿用Panda三视图库的失败保留 |','| 夹持点 | 当前点云变到估计工件系，1%/99%分位，轴向后四分之一夹持点 | 没有使用上一版名义TCP标签或CAD半高度生成目标 |','| 抓取朝向 | 结合机器人逆解选择可达候选、规划后再物理执行 | X2先垂直接近、再20/45°，转角候选扩为原v190的6个；不再强制v171初始45° |','| 接近 | 原关节路径采样、检查、执行与跟踪误差门限 | X2关节/TCP/FK/IK适配，15个逆解初值；悬停高度改为预抓上方15mm，去掉Panda绝对0.46m高度 |','| 抓起 | 原J转置阻抗公式、参数/限幅，5mm抬升与2s保持 | X2用软件关闭关节位置弹簧，J转置力矩经X2电机接口施加，Pinocchio重力仅补一次 |','', '## 实际首例结果','', '| 工件 | 原标准验收 | 保持末段最小抬升 | 双侧接触比例 | 最大相对滑移 |','|---|---|---:|---:|---:|']
    for role,name in [('plug','插头'),('socket','插座')]:
        r=result['parts'][role];lines.append(f"| {name} | {'通过' if r['success'] else '失败'} | {r['minimum_hold_height_gain_mm']:.3f}mm | {r['bilateral_contact_ratio']:.0%} | {r['max_relative_slip_mm']:.3f}mm |")
    lines+=['',f"同一预定开发种子4301001，两件先后抓取后仍完成额外双臂保持，末段中心抬升最小值{height.min(0).tolist()}mm、原生夹指双侧接触均持续存在，无关节力矩饱和。这里只是一例开发验证，不报告总体成功率。",'', '## 失败记录与尚未完成的问题','','- v3：跨进程相对路径错误，无有效物理抓取；修复记录保留。','- v4：复用Panda三视图标准库，单头观察下错误选中约58.5°/89.5°分支，抓姿不可达。','- v5：改为单头标准库后，同案例初始六维配准位置误差约0.042/0.020mm、姿态0.06/0.04°；但原v171初始45°候选仍未通过X2逆解。','- v6：在相同点云夹持点机制上适配本体接近候选，原抓取判据通过。','', '抓后左侧单头配准角误差逐步增至约9.6°，末次位置误差约4.0mm；右侧约0.16°/0.17mm。前端抓前准确不代表夹持遮挡后的六维跟踪可靠，当前不进入SAC插装。','', '## 仍保留的仿真假设','','同一X2桌面/原生夹指/60mm柔性线缆；机器人自碰撞及机器人对桌面碰撞暂关闭，夹指—工件等接触保留。工件仍沿用X2原型的包围盒夹持碰撞，尚未与Panda凸CAD碰撞统一。相机外参/理想深度与模型参数按仿真已知，视场60°为假设，TCP未实机标定。原Panda抓取函数使用真实双侧接触作为闭合继续门限，真实位姿/滑移用于保持验收；本轮照此保留，不能称无仿真特权信息。关节估力持续记录，未把接触真值输入估计器。','', '[实际方法迁移视频](./Panda原方法迁移X2_抓取验证.mp4)']
    (REPORT/'Panda原方法迁移X2报告.md').write_text('\n'.join(lines),encoding='utf8');print('TRANSFER_REPORT',REPORT,flush=True)

def video():
    source=inspect.getsource(display.video).replace('seed4202001','seed4301001').replace("z=np.load(DATA/'seed4301001/rollout.npz');ts=z['time']", "loaded=np.load(DATA/'seed4301001/rollout.npz');z={k:loaded[k] for k in loaded.files};loaded.close();ts=z['time']")
    source=source.replace('X2单相机双臂抓取_完整过程.mp4','Panda原方法迁移X2_抓取验证.mp4').replace('X2 Ultra｜单头部RGB-D定位｜接触抓取插头、插座｜未执行插装｜2倍速','Panda原方法迁移X2｜六维配准＋点云抓姿＋5mm阻抗抬升｜2倍速')
    source=source.replace("labels={'settle':", "labels={'approach':'原关节规划接近','descend':'原关节规划下降','close':'原夹爪闭合','lift':'原阻抗抬升5毫米','hold':'原抓取保持2秒','settle':")
    source=source.replace("def frame(t):", "switch=np.flatnonzero((z['phase'][1:]=='approach')&(z['phase'][:-1]=='hold'))+1;switch_time=float(ts[switch[0]]) if len(switch) else float('inf')\n    def frame(t):")
    source=source.replace("cams[1].lookat[1]=-.13 if str(z['phase'][i]).startswith('right') or str(z['phase'][i])=='dual_hold' else .13", "cams[1].lookat[1]=-.13 if t>=switch_time else .13")
    ns=dict(display.__dict__);exec(compile(source,str(Path(__file__)),'exec'),ns);ns['video']()

if __name__=='__main__':
    if '--video' in sys.argv:video()
    else:main()
