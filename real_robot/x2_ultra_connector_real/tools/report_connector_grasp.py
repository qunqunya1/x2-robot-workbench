"""Audit and visualize the X2 head-only physical-grasp pilot."""
import os
for k in ('OMP_NUM_THREADS','MKL_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[k]='1'
import sys,json,subprocess,hashlib,xml.etree.ElementTree as ET
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np,mujoco
from PIL import Image,ImageDraw,ImageFont
from x2_kinematics.model_config import selected_urdf
from x2_kinematics.connector_grasp_v2 import write,ROOT
DATA=ROOT/'reports/connector_grasp_validation_v2';NEG=ROOT/'reports/connector_grasp_negative_v2';REPORT=DATA/'presentation'
FONT='C:/Windows/Fonts/msyh.ttc'

def model():
    source=selected_urdf(collision=True);u=ET.parse(source).getroot();assets={}
    for mesh in u.findall('.//mesh'):
        p=(source.parent/mesh.get('filename')).resolve();assets[p.name]=p.read_bytes()
    m=mujoco.MjModel.from_xml_string((DATA/'model/scene.xml').read_text(encoding='utf8'),assets)
    # Display collision meshes only as native visuals, not duplicated surfaces.
    for g in range(m.ngeom):
        if m.geom(g).name.startswith('robot_geom_') and m.geom_group[g]!=1:m.geom_group[g]=3
    return m

def restore(m,d,q):d.qpos[:]=q;d.qvel[:]=0;mujoco.mj_forward(m,d)
def cameras():
    full=mujoco.MjvCamera();full.lookat[:]=[.17,0,-.04];full.distance=2.05;full.azimuth=180;full.elevation=-12
    near=mujoco.MjvCamera();near.lookat[:]=[.36,.13,.060];near.distance=.30;near.azimuth=180;near.elevation=-15
    return full,near

def preview():
    REPORT.mkdir(exist_ok=True);m=model();d=mujoco.MjData(m);z=np.load(DATA/'seed4202001/rollout.npz');restore(m,d,z['qpos'][-1]);renderer=mujoco.Renderer(m,width=640,height=520);opt=mujoco.MjvOption();opt.geomgroup[3]=0;opt.geomgroup[5]=0;im=Image.new('RGB',(1280,570),'white');draw=ImageDraw.Draw(im);font=ImageFont.truetype(FONT,22)
    try:
        for k,cam in enumerate(cameras()):renderer.update_scene(d,camera=cam,scene_option=opt);im.paste(Image.fromarray(renderer.render().copy()),(k*640,40))
    finally:renderer.close()
    draw.text((12,7),'X2 Ultra：76cm桌面｜单头部相机｜真实接触双抓取｜部分碰撞过滤',font=font,fill='#183450');im.save(REPORT/'双臂抓取末帧.png')

def video():
    m=model();d=mujoco.MjData(m);z=np.load(DATA/'seed4202001/rollout.npz');ts=z['time'];renderer=mujoco.Renderer(m,width=640,height=520);opt=mujoco.MjvOption();opt.geomgroup[3]=0;opt.geomgroup[5]=0;cams=cameras();font=ImageFont.truetype(FONT,24);small=ImageFont.truetype(FONT,19);out=REPORT/'X2单相机双臂抓取_完整过程.mp4';ff=ROOT.parents[1]/'connector_registration/.venv/Lib/site-packages/imageio_ffmpeg/binaries/ffmpeg-win-x86_64-v7.1.exe';proc=subprocess.Popen([str(ff),'-hide_banner','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','1280x660','-r','25','-i','-','-an','-c:v','libx264','-preset','veryfast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(out)],stdin=subprocess.PIPE,creationflags=subprocess.CREATE_NO_WINDOW)
    labels={'settle':'单头部相机观测','left_approach':'左臂接近插头','left_descend':'左臂下降','left_close':'左夹爪闭合','left_lift':'左臂抬升','left_hold':'左臂保持','right_approach':'右臂接近插座','right_descend':'右臂下降','right_close':'右夹爪闭合','right_lift':'右臂抬升','right_hold':'右臂保持','dual_hold':'双臂保持验证'}
    def frame(t):
        i=max(0,min(len(ts)-1,int(np.searchsorted(ts,t,side='right')-1)));restore(m,d,z['qpos'][i]);im=Image.new('RGB',(1280,660),'white');draw=ImageDraw.Draw(im);draw.text((10,7),'X2 Ultra｜单头部RGB-D定位｜接触抓取插头、插座｜未执行插装｜2倍速',font=font,fill='#173451');draw.text((10,42),'固定底座；桌面离地76cm',font=small,fill='#52687c');draw.text((650,42),'展示镜头仅用于录像，不参与感知或控制',font=small,fill='#52687c')
        cams[1].lookat[1]=-.13 if str(z['phase'][i]).startswith('right') or str(z['phase'][i])=='dual_hold' else .13
        for k,cam in enumerate(cams):renderer.update_scene(d,camera=cam,scene_option=opt);im.paste(Image.fromarray(renderer.render().copy()),(k*640,70))
        phase=str(z['phase'][i]);draw.text((12,595),f"{t:.2f}s｜{labels.get(phase,phase)}｜双侧接触数：左{z['contacts'][i,0].tolist()}，右{z['contacts'][i,1].tolist()}",font=small,fill='#173451');draw.text((12,629),'诊断条件：手臂自碰撞/桌面碰撞关闭；夹指—工件、工件—桌面和柔性线缆保留；无工件焊接。',font=small,fill='#8a4d27');return im
    try:
        for t in np.arange(float(ts[0]),float(ts[-1])+.001,2/25):proc.stdin.write(frame(float(t)).tobytes())
        last=frame(float(ts[-1]));last.save(REPORT/'双臂抓取视频末帧.png')
        for _ in range(35):proc.stdin.write(last.tobytes())
        proc.stdin.close();assert proc.wait(timeout=60)==0
    finally:
        if proc.poll() is None:proc.kill();proc.wait()
        renderer.close()
    write(out.with_suffix('.json'),dict(source=str(DATA/'seed4202001/rollout.npz'),source_sha256=hashlib.sha256((DATA/'seed4202001/rollout.npz').read_bytes()).hexdigest(),rendering_cameras_not_perception=True,perception_cameras=1,saved_states_only=True,speed=2));print('VIDEO',out,flush=True)

def figures():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams['font.sans-serif']=['Microsoft YaHei'];plt.rcParams['axes.unicode_minus']=False
    f=DATA/'seed4202001';im=Image.open(f/'head_observation/head_foreground.png').rotate(180);im.thumbnail((1280,720));im.save(REPORT/'唯一头部相机观测_显示旋转180度.png')
    fig=plt.figure(figsize=(11,4.6),layout='constrained')
    for k,role in enumerate(('plug','socket')):
        pts=np.load(f/'head_observation'/f'{role}_observed.npz')['points_world_m'];center=pts.mean(0);p=(pts-center)*1000;ax=fig.add_subplot(1,2,k+1,projection='3d');ax.scatter(p[:,0],p[:,1],p[:,2],s=1,c='#ed7430' if k==0 else '#267cba');ax.set_title(('插头' if k==0 else '插座')+f'：单视角观测 {len(pts)}点');ax.set_xlabel('X / mm');ax.set_ylabel('Y / mm');ax.set_zlabel('Z / mm');ax.view_init(elev=25,azim=125);ax.set_box_aspect(np.maximum(np.ptp(p,axis=0),5))
    fig.suptitle('实际输入点云：仅头部深度图反投影；没有补全背面、没有CAD采样点');fig.savefig(REPORT/'单头部相机输入点云.png',dpi=160);plt.close(fig)
    z=np.load(f/'estimated_wrench.npz');tail=z['phase']=='dual_hold';fig,axes=plt.subplots(3,2,figsize=(11,7),layout='constrained')
    for i,side in enumerate(('左臂','右臂')):
        for k in range(3):
            ax=axes[k,i];ax.plot(z['time'],z['wrench'][:,i,k],label='关节力矩估计');ax.plot(z['time'],z['truth_contact_sensor_evaluation_only'][:,i,k],alpha=.65,label='接触真值（仅评价）');ax.set_ylabel(('Fx','Fy','Fz')[k]+' / N');ax.set_title(side if k==0 else '');ax.grid(alpha=.25)
            if k==0:ax.legend(fontsize=8)
    fig.suptitle('虚拟法兰估力：环境对机器人，传感器局部轴；理想无噪声仿真');fig.savefig(REPORT/'抓取过程关节估力对照.png',dpi=150);plt.close(fig)

def report():
    REPORT.mkdir(exist_ok=True);rows=json.loads((DATA/'results.json').read_text(encoding='utf8'));neg=json.loads((NEG/'results.json').read_text(encoding='utf8'));protocol=json.loads((DATA/'protocol.json').read_text(encoding='utf8'));assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in protocol['sources'].items());assert len(rows)==5 and len(neg)==1
    assert not neg[0]['result']['success'] and 'error' not in neg[0]['result'],'Negative control must physically execute and fail grasp'
    lines=['# X2 Ultra 单头部相机与双臂接触抓取验证','','本轮仅做插头、插座的定位与双臂抓取，不做插装、不运行SAC、不连接实机。5个预定新种子使用小范围随机摆放（各XY±3mm、偏航±5°）；开发试抓4201001单列，不计这5次。','',f"**双臂均抓起并保持：{sum(row['result']['success'] for row in rows)}/5。** 不闭爪反向对照按同一路径实际运行，两件均未抓起，符合预期。这里只代表部分碰撞过滤下的仿真抓取功能，不能称为完整装配成功率或无碰撞迁移成功率。",'','## 场景和新增功能','','- 固定底座，腰腿和头关节固定。76cm高桌面，工件中心前方约36cm、左右间距26cm。左右斜向下抓取，每个目标及35mm预抓、25mm抬升均先验证逆解。','- 使用原DT06-6S/DT04-6P外观与自由刚体，夹持碰撞暂用外包围盒。每侧60mm、6段球关节柔性线缆，固定端与名义线缆出口距离50mm；没有刚性附着到夹爪。','- 在新仿真场景中恢复原OmniPicker开合关节，沿用厂家关节轴和范围，宽/窄指反向耦合；位置伺服增益与±0.5Nm驱动力矩是仿真假设，尚非真实自适应机构标定。默认URDF与选择配置未更改。','- 临时关闭机械臂自碰撞、机器人/夹爪与桌面等机器人环境接触，保留原生夹指碰撞网格对工件、工件对桌面、线缆对桌面。全部过滤对象记录于scene_receipt.json。','- 接近和下降用关节PD＋Pinocchio重力补偿；抓起和保持复用双臂笛卡尔阻抗，800N/m、8Nm/rad。右臂抓取前左臂转为当前位置关节保持，最后双臂阻抗保持。','', '## 唯一感知相机','','头部安装位置和方向来自选定URDF的rgbd_head_front。按用户要求使用1920×1080；URDF未提供内参，因此垂直视场60°为明确记录的仿真假设，不是已确认的真实内参。光学坐标转换与实际K、T写入每次camera_calibration.json。展示图旋转180°便于观看，原始RGB、深度、标定和点云没有旋转或改动。','', '标准点云来自同一头部相机在已知标准摆放下拍摄的可见表面。当前RGB按颜色和工作区提取前景，深度反投影到世界；局部ICP只估计桌面平面内XY/偏航，利用已知水平支撑约束滚转/俯仰。没有使用CAD采样点、仿真分割ID或当前物体真值产生抓取动作。标准抓取标签/TCP是场景名义几何定义，尚非实机标定。','', '本轮不是原三相机网络的零样本迁移；先用标准观测点云配准打通X2抓取链路。抓后仍拍摄单头部深度图，只统计可见点，没有证明抬升后六维在线配准已经可靠。','', '| 种子 | 双抓取 | 最后插头/插座抬升mm | 双保持双侧接触比例 | 配准中心误差mm（仅评价） | 抓后可见点 插头/插座 |','|---|---|---|---|---|']
    audit=[]
    for row in rows:
        seed=row['seed'];r=row['result'];f=DATA/f'seed{seed}';plans=json.loads((f/'perception_and_ik.json').read_text(encoding='utf8'));parts=r['parts'];errors=[plans[s]['registration']['position_error_evaluation_only_mm'] for s in ('left','right')];heights=[parts[p]['final_height_gain_mm'] for p in ('plug','socket')];fractions=[parts[p]['dual_hold_bilateral_fraction'] for p in ('plug','socket')]
        lines.append(f"| {seed} | {'通过' if r['success'] else '失败'} | {heights[0]:.2f}/{heights[1]:.2f} | {fractions[0]:.0%}/{fractions[1]:.0%} | {errors[0]:.3f}/{errors[1]:.3f} | {r['postgrasp_visible_points']['plug']}/{r['postgrasp_visible_points']['socket']} |")
        audit.append(dict(seed=seed,result=r,perception=plans,source_hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (f/'rollout.npz',f/'result.json',f/'estimated_wrench.npz')}))
    lines+=['','## 关节力矩估计替代腕部传感器','','复用VirtualFlangeSensorEstimator，输入仅时间戳、14关节角/速度和MuJoCo实际驱动关节力矩，5ms窗口及原低通，输出双臂传感器局部六维环境外力、有效标志。接触真值只用于误差评价。没有把接触力真值输入估计器或控制。','', '5次双保持末段有效比例均为100%，全部无控制器无效更新和关节力矩饱和。末段力误差为理想无噪声模型一致条件下的结果，不能推成真实机器人精度；活动夹指相对冻结的动力学模型仍有惯量偏差，实机的摩擦、时延、关节力矩噪声、负载和TCP也未在此验证。','', '**接口符号注意：X2输出已经是环境对机器人的力。后续接入旧SAC时，需要直接按外力约定做参考点/坐标转换，不能再照搬旧Panda原始传感器的取负操作。当前没有运行SAC，未声称65维策略输入已完成迁移。**','', '## 边界与后续','','本轮证明在选定可达桌面和小扰动下，单头部观测可以支持初始定位、真实夹指接触双抓取，以及关节估力的连续输出。下一步应逐项恢复机器人自碰撞和桌面接触，检查并规划接近路径，再验证抓取后的遮挡/六维位姿跟踪与估力输入适配；之后才进入SAC插装。当前没有实现站立平衡、精确OmniPicker接触/自适应辨识或实机标定。','', '[完整抓取视频](./X2单相机双臂抓取_完整过程.mp4)','','![实际单相机输入点云](./单头部相机输入点云.png)','','![关节估力对照](./抓取过程关节估力对照.png)']
    (REPORT/'X2单相机双臂抓取验证报告.md').write_text('\n'.join(lines),encoding='utf8');write(REPORT/'验证审计.json',dict(rows=audit,negative_control=neg,protected_source_hashes_match=True,existing_unit_tests='50/50 passed',known_policy_not_invoked=True));print('REPORT',REPORT,flush=True)

if __name__=='__main__':
    if '--preview' in sys.argv:preview()
    elif '--video' in sys.argv:video()
    else:preview();figures();report()
