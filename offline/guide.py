"""Generate a searchable Chinese slide deck and an offline replay from the latest run."""
import os
import json
import csv
import math
from pathlib import Path
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from PyQt5.QtCore import Qt, QRectF, QSizeF, QMarginsF
from PyQt5.QtGui import (QGuiApplication,QPdfWriter,QPageSize,QPainter,QColor,QFont,
                         QPen,QImage,QFontMetricsF)

app = QGuiApplication([])
base = Path(__file__).resolve().parents[1]
out = base/'outputs'
learn = base/'learning'
vision = out/'vision'
def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))

def result(mode):
    return json.loads((out/mode/'result.json').read_text())

v = result('vision')
pick = result('pickup')
keyboard = result('keyboard')
metrics = json.loads((out/'metrics.json').read_text())
servo = read(vision/'servo.csv')
history = read(out/'training.csv')
best = min(history,key=lambda row:float(row['val_loss']))
joints = read(vision/'joints.csv')
seal = float(next(j['time'] for j in joints if j['sealed']=='True'))
frames = sorted((vision/'frames').glob('*.jpg'),key=lambda p:int(p.stem))
def shot(sec):
    return min(frames,key=lambda p:abs(int(p.stem)/1000-sec))

def cam(row):
    return vision/'camera'/f"{round(float(row['time'])*1000)}.jpg"

tracking = [row for row in servo if row['state']=='track' and row['x']]
start = tracking[0]
near = min(tracking,key=lambda r:abs(float(r['x'])-.7))
ink,green,soft,gold,body = '#102c37','#006e62','#e6f3f0','#b64e21','#354f5a'
pdf=QPdfWriter(str(learn/'guide.pdf'))
pdf.setTitle('从相机到吸盘 · 视觉方向项目图解')
pdf.setResolution(144)
pdf.setPageSize(QPageSize(QSizeF(800,500),QPageSize.Point))
pdf.setPageMargins(QMarginsF(0,0,0,0))
p=QPainter(pdf)
p.setRenderHint(QPainter.Antialiasing)
p.setRenderHint(QPainter.SmoothPixmapTransform)
p.setWindow(0,0,1600,1000)

def rect(x,y,w,h,color):
    p.fillRect(QRectF(x,y,w,h),QColor(color))

def txt(x,y,s,size=27,color=body,bold=False,w=1430,h=58,align=Qt.AlignLeft):
    font=QFont('Noto Sans CJK SC')
    font.setPixelSize(size)
    font.setBold(bold)
    p.setFont(font)
    p.setPen(QColor(color))
    flags=int(align|Qt.AlignTop|Qt.TextWordWrap)
    box=QRectF(x,y,w,h)
    actual=QFontMetricsF(font).boundingRect(box,flags,s)
    if actual.height()>h+1 or actual.width()>w+1:
        print('Check text',s,actual.width(),actual.height(),w,h)
    p.drawText(box,flags,s)

def image(x,y,w,h,path):
    im=QImage(str(path))
    assert not im.isNull(),path
    p.drawImage(QRectF(x,y,w,h),im)

def page(n,title,sub,src):
    if n>1:
        pdf.newPage()
    rect(0,0,1600,1000,'#ffffff')
    rect(72,56,52,7,green)
    txt(142,39,'算法组考核    /    视觉感知方向',22,green,True)
    txt(70,90,title,53,ink,True,h=85)
    txt(73,182,sub,28,body,w=1460,h=72)
    rect(72,913,1456,2,'#d4e3e5')
    txt(73,930,src,21,body,w=1320)
    txt(1360,926,f'{n:02d}   /   08',23,green,True,170,50,Qt.AlignRight)

def block(x,y,title,detail,width=680):
    txt(x,y,title,31,ink,True,width)
    txt(x,y+56,detail,26,body,False,width,133)

def banner(s):
    rect(72,791,1456,94,soft)
    txt(99,813,s,28,green,True,1400,62)

def flow(y,names):
    w=(1456-48*(len(names)-1))/len(names)
    for i,(name,desc) in enumerate(names):
        x=72+i*(w+48)
        rect(x,y,w,122,ink if i==0 else soft)
        txt(x+2,y+18,name,28,'white' if i==0 else ink,True,w-4,48,Qt.AlignHCenter)
        txt(x+2,y+68,desc,22,'#b3efe3' if i==0 else green,False,w-4,46,Qt.AlignHCenter)
        if i:
            txt(x-46,y+33,'→',34,gold,True,44,60,Qt.AlignHCenter)

page(1,'机器人怎样找到并吸起工具块','从默认入口出发，沿图像中的目标调整车速与方向，停稳后让机械臂接管。','学习顺序    先看 demo.mp4，再打开 index.html 逐帧检查，最后沿每页底部的文件定位代码。')
for i,(path,label,desc) in enumerate([(cam(start),'识别指定类别','相机检测到 tool'),(cam(servo[-1]),'对准抓取位置',f"相机估计前向 {100*v['detected_x']:.1f} cm"),(frames[-1],'密封后抬升',f"物资中心上升 {100*v['lift_m']:.1f} cm")]):
    x=72+i*494
    image(x,270,468,263,path)
    txt(x,551,label,31,ink,True,470)
    txt(x,608,desc,25,green,False,470)
txt(73,693,'本次实测使用 Gazebo Sim 8 进程内物理系统、OGRE2、ROS 2 Jazzy 和原题吸盘插件。',27,body)
banner('考核演示分三段    官方键盘遥控   →   固定工位抓取   →   默认入口视觉对准与抓取')
page(2,'从一条指令追到四个车轮','键盘和视觉节点都发布带时间戳的速度。每次只使用一个速度源，以免互相覆盖。','training_control/urdf/controlled.xacro    ·    config/controllers.yaml    ·    training_local/hardware.cpp')
flow(262,[('键盘或相机','TwistStamped'),('差速控制器','/base/cmd_vel'),('硬件接口','四轮速度命令'),('仿真关节','位置与速度反馈')])
block(73,441,'怎么把车速分给左右轮','轮半径 r = 0.07 m，轮距 b = 0.30 m。左轮角速度为 (v − ωb/2) / r，右轮为 (v + ωb/2) / r。同侧前后轮使用相同目标。')
block(840,441,'怎么知道车动了','/joint_states 提供真实关节反馈。差速控制器根据轮角变化积分得到 /base/odom。转向时车轮会侧滑，最后一段用相机继续校正。')
txt(73,670,'试算    直行 0.22 m/s 时，四个轮子的目标角速度都是 3.14 rad/s。左转时右轮转得更快。',27,body)
banner(f"断发验证    0.5 s 超时制动。本次进入断发阶段约 {keyboard['silent_wheel_stop_s']:.2f} s 后左前轮停转，末帧四轮均静止。")
page(3,'训练集是怎样从场地中得到的','四类物资共用同一套标签编号。采集器改变相机距离、横向偏移和偏航角，渲染真实题包贴图。','training_vision/training/collect.py    ·    training_local/scene.hpp    ·    outputs/data/train 和 val')
image(72,269,735,413,out/'validation.jpg')
txt(74,702,'验证样例    左上食品，右上工具，左下仪器，右下药品。',23,body,w=768)
block(854,259,'采集与标注','读取场地中各物资的位置及贴图，将边长 0.20 m 的立方体八个角点投影到图像，裁到画幅内，再取外接矩形。',657)
block(854,507,'一行标注怎么读','类别编号、框中心横纵坐标、宽、高。横向数值除以 640，纵向数值除以 360。过小的边缘片段会被跳过。',657)
banner('同一场地的不同相机位姿    训练 2,400 帧，验证 400 帧。在线视觉节点只读取图像、深度、内参、TF 和里程计。')
page(4,'YOLO 如何同时预测框和类别','自定义轻量卷积网络采用 YOLOv2 Region 检测头，每个网格位置预测一个锚框。','training_vision/training/train.py    ·    darknet.py    ·    scripts/detector.py    ·    model/cargo.cfg 和 cargo.weights')
flow(252,[('四个输入尺度','宽 32 / 48 / 72 / 104'),('共享卷积','16×16，步长 4'),('两层 1×1 卷积','48 通道 → 9 通道'),('Region 与 NMS','解码、还原、去重')])
block(73,428,'为什么有 9 个输出','框中心偏移和宽高共 4 个数，目标存在概率 1 个数，类别 4 个数。最终置信度结合目标概率与类别概率。多个尺度检测同一块时，按分数保留重叠框。')
block(835,428,'训练时怎样纠错','用二元交叉熵学习有无目标，平方误差拟合中心与对数宽高，交叉熵区分类别。Adam 更新权重，按验证损失挑选模型。',665)
txt(73,673,f"共训练 {len(history)} 轮，第 {best['epoch']} 轮验证损失最低。验证时置信度阈值 0.95，类别一致且 IoU ≥ 0.50 才计为命中。",26,body)
m=metrics['total']
banner(f"验证集    正确匹配 {m['tp']} 个，预测 {m['predicted']} 个，标注 {m['gt']} 个。精确率 {m['precision']:.1%}，召回率 {m['recall']:.1%}。")
page(5,'像素怎么变成底盘前方的米数','图像的右、下、前，对应相机光学坐标系的 X、Y、Z。底盘坐标采用前、左、上。','training_vision/scripts/servo.py  ·  locate()    /    scripts/align.py  ·  align()    /    training_description/urdf/sensors.xacro')
image(72,264,652,367,cam(near))
txt(75,650,f"相机时间 {float(near['time']):.2f} s    前向 {float(near['x']):.3f} m    左向 {float(near['y']):+.3f} m",24,body,w=685)
block(789,252,'从深度恢复相机坐标','同步 RGB 与深度，映射检测框回原图。过滤无效深度 Z，用内参计算 X = (u − cx)Z / fx，Y = (v − cy)Z / fy。',717)
block(789,485,'从相机坐标恢复方块中心','通过 TF 把点转到 base_footprint。筛出高度约 0.20 m 的顶面点，拟合旋转矩形。近端裁切时，从远侧边缘反推半个边长。',717)
banner('框中心可能落在侧面。远处只露出侧面时先做粗估，靠近后再用顶面几何修正。')
page(6,'什么时候前进，什么时候停','对准控制只使用当前测量和轮组反馈。先用里程计驶过入口，再搜索指定类别。','training_vision/scripts/servo.py  ·  command()    /    outputs/vision/servo.csv    /    outputs/vision/result.json')
flow(257,[('驶入视野','里程计 x ≥ 0.62 m'),('搜索 tool','按类别选择候选框'),('转向并靠近','连续更新 v 与 ω'),('停车','连续 6 帧达标')])
block(73,444,'目标偏左就左转','偏角 θ = atan2(y, x)，转速 ω = 2.65θ，限幅 ±0.95 rad/s。偏角达到 0.16 rad 时先原地转向。目标短时丢失就发零速。')
block(838,444,'距离越近速度越小','线速度 v = 0.86(x − 0.445)，限幅 −0.065 到 0.235 m/s。前向和横向估计误差都小于 14 mm 后停车计数，超出则清零。')
txt(73,674,f"本次在 {v['stop_s']:.3f} s 完成对准。传感器估计 x = {v['detected_x']:.4f} m，仿真位姿回算 x = {v['measured_x']:.4f} m。",26,body)
banner(f"验收复核    工具块中心与理想抓取点相距 {1000*v['offset_m']:.1f} mm。真值记录在任务结束后用于独立核查。")
page(7,'吸盘如何确认抓稳','视觉节点请求抓取。C++ 节点检查轨迹结果，开启吸盘并等待密封，抬升后再次确认。','training_control/src/pickup.cpp    ·    training_sim/src/suction_system.cpp  ·  can_seal()    ·    outputs/vision/joints.csv')
for i,(t,desc) in enumerate([(seal-3,'接近  ·  高度 0.300 m'),(seal,'下探  ·  高度 0.207 m'),(seal+3,'抬升  ·  密封保持')]):
    image(72+i*494,252,468,263,shot(t))
    txt(72+i*494,532,desc,25,ink,True,470)
txt(73,611,'下探角度    [0, 0.8261, −0.3062, 1.0509] rad。后三轴角度和约为 π/2，吸盘口沿竖直方向朝下。',26,body)
txt(73,675,'密封条件    间隙 1–13 mm，两个水平轴的偏差各自不超过 71 mm，吸盘与顶面的法向点积小于 −0.98。',26,body)
banner(f"固定工位抬升 {1000*pick['lift_m']:.1f} mm    /    视觉工位在 {seal:.2f} s 记录到密封，抬升 {1000*v['lift_m']:.1f} mm。")
page(8,'答辩时怎样用曲线定位问题','左上核对断发制动，右上找验证损失最低点，左下看横向误差，右下确认物资跟随吸盘抬升。','现场排查    话题类型和时间戳 → 控制器 active → 关节反馈 → 里程计或密封 → 仿真结果。更多问题见 README.md。')
image(66,235,1081,623,learn/'curves.png')
for i,(title,detail) in enumerate([('有指令，车不动','查 /clock、消息时间戳和轮速。核对硬件接口每个物理步是否写入命令。'),('有框，方向反了','查光学坐标到 base_footprint 的 TF。左侧目标应产生正角速度。'),('服务成功，块没动','先读 /suction/sealed，再看顶面间隙和吸盘朝向，最后检查物资高度。')]):
    txt(1165,255+i*211,title,26,green,True,363)
    txt(1165,304+i*211,detail,23,body,w=365,h=155)
p.end()
samples=[]
for row in servo:
    stamp=float(row['time'])
    samples.append([stamp,str(cam(row).relative_to(out)),str(shot(stamp).relative_to(out)),
                    row['state'],*[float(row[k]) if row[k] else None for k in ('x','y','confidence','v','w','stable')]])
payload=dict(samples=samples,result=v,metrics=metrics,seal=seal)
(learn/'run.js').write_text('const run = '+json.dumps(payload)+';\n')
