"""Create the Chinese assessment video and figures from recorded frames and ROS logs."""
import bisect
import csv
import json
from functools import lru_cache
from pathlib import Path
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties

root = Path(__file__).resolve().parents[1]
out = root/'outputs'
learn = root/'learning'
learn.mkdir(exist_ok=True)
font_dir = Path('/usr/share/fonts/opentype/noto')
ink = '#122735'
muted = '#526572'
green = '#007d72'
gold = '#cc642a'
blue = '#3853ae'
font = FontProperties(fname=font_dir/'NotoSansCJK-Regular.ttc')
metrics = json.loads((out/'metrics.json').read_text())


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def numbers(data,key):
    return [float(r[key]) if r[key] else np.nan for r in data]


def plots():
    history = rows(out/'training.csv')
    drive = rows(out/'keyboard/drive.csv')
    track = [r for r in rows(out/'vision/servo.csv') if r['state']=='track']
    poses = rows(out/'vision/truth.csv')
    fig,axes = plt.subplots(2,2,figsize=(13.6,7.8),facecolor='white')
    for ax,title,xlabel in zip(axes.ravel(),['键盘输入与轮组里程计  ·  m/s','训练与验证损失',
        '相机估计的工具块中心  ·  m','视觉抓取实测高度  ·  cm'],['仿真时间 / s','训练轮次','仿真时间 / s','仿真时间 / s']):
        ax.set_title(title,loc='left',fontproperties=font,fontsize=15,pad=14,color=ink)
        ax.set_xlabel(xlabel,fontproperties=font,color=muted)
        ax.grid(axis='y',color='#e2eaed')
        ax.spines[['top','right','left']].set_visible(False)
        ax.spines['bottom'].set_color('#cad6da')
        ax.tick_params(colors=muted,length=0,pad=6)
    ax=axes[0,0]
    t=numbers(drive,'time')
    stop=next(float(r['time']) for r in drive if r['key']=='silence')
    ax.axvspan(stop,t[-1],color='#ffedd4')
    ax.plot(t,numbers(drive,'v_cmd'),'--',color=gold,label='最近指令')
    ax.plot(t,numbers(drive,'v_odom'),color=green,label='轮组反馈')
    ax.text(stop+.04,-.16,'断发',color=gold,fontproperties=font)
    ax=axes[0,1]
    for key,color,label in [('loss',green,'训练'),('val_loss',gold,'验证')]:
        ax.plot(numbers(history,'epoch'),numbers(history,key),color=color,label=label,lw=2.4)
    ax=axes[1,0]
    ax.axhline(.445,ls='--',color=muted,lw=1)
    for key,color,label in [('x',green,'前向 x'),('y',blue,'左向 y')]:
        ax.plot(numbers(track,'time'),numbers(track,key),color=color,label=label,lw=2.2)
    ax=axes[1,1]
    for key,color,label in [('tip_z',blue,'吸盘口'),('tool_z',green,'工具块中心')]:
        ax.plot(numbers(poses,'time'),np.array(numbers(poses,key))*100,color=color,label=label,lw=2.2)
    ax.set_xlim(float(track[-1]['time']),float(poses[-1]['time']))
    for ax in axes.ravel():
        ax.legend(prop=font,frameon=False,ncol=2,loc='best')
    fig.tight_layout(pad=2.1)
    fig.savefig(learn/'curves.png',dpi=145)
    plt.close(fig)


@lru_cache(None)
def face(size,bold=False):
    file = 'NotoSansCJK-Bold.ttc' if bold else 'NotoSansCJK-Regular.ttc'
    return ImageFont.truetype(str(font_dir/file),size,index=2)


def text(d,x,y,string,size=24,color=ink,bold=False):
    d.text((x,y),string,fill=color,font=face(size,bold),anchor='lt')


def timeline(items):
    stamps = numbers(items,'time')
    return lambda t: items[max(0,bisect.bisect_right(stamps,t)-1)]


def photo(path,size):
    with Image.open(path) as image:
        return image.convert('RGB').resize(size,Image.Resampling.BILINEAR)


def header(section,title,clock):
    panel=Image.new('RGB',(1280,720),'#f3f6f5')
    d=ImageDraw.Draw(panel)
    d.rectangle((0,0,1280,98),fill=ink)
    text(d,36,20,section,18,'#72deca',True)
    text(d,35,47,title,32,'white',True)
    text(d,1018,39,clock,22,'white')
    return panel,d


def pair(d,y,name,value):
    text(d,865,y,name,21,muted)
    text(d,1053,y,value,22,ink,True)


def section(mode):
    folder=out/mode
    frames=sorted((folder/'frames').glob('*.jpg'),key=lambda f:int(f.stem))
    truth=timeline(rows(folder/'truth.csv'))
    if mode=='keyboard':
        get_drive=timeline(rows(folder/'drive.csv'))
    else:
        get_arm=timeline(rows(folder/'joints.csv'))
    if mode=='vision':
        servo=rows(folder/'servo.csv')
        get_vision=timeline(servo)
        track_start=float(servo[0]['time'])
        hold=float(servo[-1]['time'])
    for path in frames:
        t=int(path.stem)/1000
        p=truth(t)
        caption='Gazebo Sim 8  /  进程内物理系统与 OGRE2 渲染'
        timer=f'仿真时间    {t:05.2f} s'
        if mode=='keyboard':
            r=get_drive(t)
            action={'i':'前进',',':'后退','j':'左转','l':'右转','k':'按键停车','silence':'停止发布，等待超时制动'}
            key=r['key'] if t>=float(r['time']) else ''
            title=action.get(key,'等待键盘输入')
            panel,d=header('公共考核   /   A2     ·     teleop_twist_keyboard',title,timer)
            text(d,865,152,'键盘与里程计',26,ink,True)
            pair(d,216,'按键',{'silence':'断发','':'—'}.get(key,key))
            pair(d,272,'里程计线速度',f"{float(r['v_odom']):+.2f} m/s")
            pair(d,328,'里程计角速度',f"{float(r['w_odom']):+.2f} rad/s")
            for i,(label,k) in enumerate(zip(['左前轮','左后轮','右前轮','右后轮'],['fl','rl','fr','rr'])):
                pair(d,390+42*i,label,f"{float(r[k]):+.2f} rad/s")
            note='官方键盘节点接收终端按键序列，底盘按 0.5 秒的指令超时设置自动制动。'
        elif mode=='vision' and track_start<=t<=hold:
            r=get_vision(t)
            title={'enter':'沿入口前进','search':'旋转寻找指定物资','track':'根据 RGB-D 反馈调整底盘'}[r['state']]
            panel,d=header('视觉考核   /   B1.2     ·     默认入口',title,timer)
            cam=folder/'camera'/f"{round(float(r['time'])*1000)}.jpg"
            panel.paste(photo(cam,(384,216)),(852,133))
            if r['x']:
                pair(d,379,'工具块前向',f"{float(r['x']):.3f} m")
                pair(d,429,'工具块左向',f"{float(r['y']):+.3f} m")
            else:
                text(d,865,392,'等待有效检测与深度',23,muted)
            pair(d,482,'指令线速度',f"{float(r['v']):+.3f} m/s")
            pair(d,532,'指令角速度',f"{float(r['w']):+.3f} rad/s")
            note='目标位于底盘前方 0.445 米。前后和左右误差均小于 14 毫米，连续 6 帧后结束对准。'
        else:
            arm=get_arm(t)
            sealed=arm['sealed']=='True'
            title='吸盘密封，抬升工具块' if sealed else '机械臂接近工具块'
            if mode=='vision' and t<track_start:
                title='收臂，给 RGB-D 相机留出视野'
            elif mode=='vision' and hold<t<hold+3:
                title='对准完成，机械臂回正'
            section_name='公共考核   /   A3 · A4     ·     固定工位' if mode=='pickup' else '视觉考核   /   B1.2     ·     默认入口'
            panel,d=header(section_name,title,timer)
            text(d,865,150,'关节反馈与吸附状态',26,ink,True)
            for i in range(1,5):
                pair(d,214+49*(i-1),f'arm_{i}_joint',f"{float(arm['arm'+str(i)]):+.3f} rad")
            pair(d,435,'密封反馈','已密封' if sealed else '等待密封')
            pair(d,486,'吸盘口高度',f"{float(p['tip_z'])*100:.1f} cm")
            pair(d,537,'物资中心高度',f"{float(p['tool_z'])*100:.1f} cm")
            note='关节角来自 /joint_states，密封来自 /suction/sealed。高度由仿真位姿记录，用于验收。'
        panel.paste(photo(path,(784,441)),(36,132))
        text(d,36,605,note,22,ink,True)
        text(d,36,661,caption,18,muted)
        d.rectangle((0,712,int(1280*int(path.stem)/int(frames[-1].stem)),719),fill=green)
        yield panel


def make_video():
    video=learn/'demo.mp4'
    temporary=learn/'demo.part.mp4'
    writer=cv2.VideoWriter(str(temporary),cv2.VideoWriter_fourcc(*'avc1'),100/7,(1280,720))
    if not writer.isOpened():
        raise RuntimeError('OpenCV with H.264 encoding support is required')

    def send(im):
        writer.write(cv2.cvtColor(np.asarray(im),cv2.COLOR_RGB2BGR))

    for mode in ['keyboard','pickup','vision']:
        if mode=='vision':
            panel,d=header('视觉考核   /   B1.1     ·     YOLOv2 Region','四类物资检测','400 帧验证集')
            panel.paste(photo(out/'validation.jpg',(816,459)),(36,128))
            text(d,887,175,'食品、工具、仪器、药品',25,ink,True)
            text(d,887,249,'2,400 帧训练  ·  28 轮',23,muted)
            text(d,887,315,'精确率   {:.1%}'.format(metrics['total']['precision']),30,green,True)
            text(d,887,383,'召回率   {:.1%}'.format(metrics['total']['recall']),30,green,True)
            text(d,887,471,'置信度 ≥ 0.95    IoU ≥ 0.50',21,muted)
            text(d,36,636,'训练数据由题包场地与标签渲染生成。验证画面来自同一场地的另一组相机位姿。',22,ink)
            for _ in range(58):
                send(panel)
        for frame in section(mode):
            send(frame)
    writer.release()
    temporary.replace(video)
    print(video,flush=True)


if __name__=='__main__':
    plots()
    make_video()
