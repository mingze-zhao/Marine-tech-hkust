"""Render the cave double-outage example directly from the matched recorded trajectories."""
import base64
import io
import json
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[2]
BASE = PROJECT/'estimator/cave_comparison'
W,H,FPS=1280,720,24
START,END,SPEED=35.,95.,2.5
BG=(12,23,30); PANEL=(22,39,49); MUTE=(169,193,197); WHITE=(237,242,231)
GREEN=(97,205,168); RED=(255,155,98)
font_file=next((str(path) for path in (
    Path('/System/Library/Fonts/STHeiti Medium.ttc'),
    Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'),
) if path.is_file()),None)
if font_file is None:
    raise RuntimeError('A Chinese font is required to render the captions')
fonts={s:ImageFont.truetype(font_file,s) for s in (15,16,17,18,20,22,24,30,35,39)}
data=np.load(BASE/'cave_tracks.npz')
gt_t,gt_p=data['truth_t'],data['truth_p']
nom_t,nom_p=data['nominal_t'],data['nominal_p'][:,1]
bad_t,bad_p=data['camera_and_dvl_off_t'],data['camera_and_dvl_off_p'][:,1]
camera=json.loads((PROJECT/'results/cave_previews.json').read_text())['observer']
stamps=np.array([row[0] for row in camera])
pictures=[Image.open(io.BytesIO(base64.b64decode(row[1]))).convert('RGB').resize((429,241)) for row in camera]
with (BASE/'cave_survey_stations.json').open() as f:
    stations=np.array([m['xyz_m'] for m in json.load(f)['stations'][:6]])

def at(t,ts,p):
    return np.array([np.interp(t,ts,p[:,i]) for i in range(3)])

def steps(t,ts,p):
    stop=np.searchsorted(ts,t)
    return np.vstack((p[:stop:8],at(t,ts,p)))

def paint(t):
    img=Image.new('RGB',(W,H),BG); d=ImageDraw.Draw(img)
    def tx(x,y,msg,size=18,col=WHITE):d.text((x,y),msg,font=fonts[size],fill=col)
    def box(rect):d.rounded_rectangle(rect,radius=11,fill=PANEL)
    tx(32,19,'洞穴掉头时，相机与 DVL 同时中断',35)
    tx(33,67,'Veliko Okence  ·  同一趟 Gazebo 航行，课程融合估计器',18,MUTE)
    tx(1057,31,'仿真 %.1f s'%t,24,WHITE)
    box((26,113,778,592));box((795,113,1253,592))
    tx(45,129,'航迹俯视  XY',22)
    for x,c,label in [(234,WHITE,'仿真实际'),(397,GREEN,'正常估计'),(561,RED,'故障估计')]:
        d.line((x,148,x+25,148),fill=c,width=4);tx(x+32,135,label,16,c)
    left,top,right,bottom=69,181,750,550
    nominal=steps(t,nom_t,nom_p);bad=steps(t,bad_t,bad_p);truth=steps(t,gt_t,gt_p)
    ext=np.vstack([gt_p,nominal,bad]);lo=ext[:,:2].min(0);hi=ext[:,:2].max(0)
    mid=(lo+hi)/2;span=np.maximum(hi-lo,[15,10])
    sc=min((right-left-55)/span[0],(bottom-top-32)/span[1])
    def xy(p):return ((left+right)/2+(p[0]-mid[0])*sc,(top+bottom)/2-(p[1]-mid[1])*sc)
    gap=10**np.floor(np.log10(max(1,56/sc)));gap=next(v*gap for v in (1,2,5,10) if v*gap*sc>=45)
    grid=(39,59,69)
    for v in np.arange(-200,201,gap):
        x=xy([v,0])[0];y=xy([0,v])[1]
        if left<=x<=right:d.line((x,top,x,bottom),fill=grid);tx(x-10,bottom+3,'%g'%v,15,MUTE)
        if top<=y<=bottom:d.line((left,y,right,y),fill=grid);tx(33,y-9,'%g'%v,15,MUTE)
    def line(arr,c,w):d.line([xy(p) for p in arr],fill=c,width=w)
    line(stations,(117,136,143),2)
    for arr,c,w in [(truth,WHITE,6),(nominal,GREEN,3),(bad,RED,3)]:
        line(arr,c,w); x,y=xy(arr[-1]);d.ellipse((x-5,y-5,x+5,y+5),fill=c,outline=BG,width=1)
    tx(45,565,'单位 m  ·  横纵轴等比例  ·  灰线为洞潜测站导线',16,MUTE)
    tx(813,129,'外部观察相机',22)
    k=int(np.argmin(abs(stamps-t)));img.paste(pictures[k],(809,169))
    tx(814,420,'原始 ROS 画面  ·  采样 %.1f s'%stamps[k],16,MUTE)
    err=np.linalg.norm(at(t,bad_t,bad_p)-at(t,gt_t,gt_p));ref=np.linalg.norm(at(t,nom_t,nom_p)-at(t,gt_t,gt_p))
    state='双目、DVL 已中断，仅 IMU 输入' if 45<=t<85 else ('全部传感器已恢复' if t>=85 else '所有传感器正常')
    tx(814,455,state,20,RED if 45<=t<85 else GREEN)
    tx(814,492,'故障估计误差  %.1f m'%err,30,RED)
    tx(814,544,'同刻正常估计误差  %.1f m'%ref,18,GREEN)
    tx(33,611,'仿真时间',18);tx(1100,611,'2.5 倍速',18,MUTE)
    a,b=54,1224
    def timeline(v):return a+(v-START)/(END-START)*(b-a)
    d.rounded_rectangle((a,653,b,661),radius=4,fill=(61,83,94));d.rectangle((timeline(45),653,timeline(85),661),fill=(192,107,65))
    cur=timeline(t);d.ellipse((cur-7,650,cur+7,664),fill=WHITE)
    tx(a-10,671,'35 s',16,MUTE);tx(timeline(45)-27,671,'45 s  中断',16,RED);tx(timeline(85)-36,671,'85 s  恢复',16,GREEN);tx(b-30,671,'95 s',16,MUTE)
    return img
def main():
    output=HERE/'洞穴双传感器中断.mp4'
    temporary=output.with_suffix('.tmp.mp4')
    cmd=['ffmpeg','-y','-hide_banner','-loglevel','error','-f','rawvideo','-pixel_format','rgb24','-video_size',f'{W}x{H}','-framerate',str(FPS),'-i','pipe:0','-an','-vcodec','libx264','-preset','fast','-crf','19','-threads','3','-pix_fmt','yuv420p','-movflags','+faststart',str(temporary)]
    with subprocess.Popen(cmd,stdin=subprocess.PIPE) as enc:
        for t in np.linspace(START,END,round((END-START)/SPEED*FPS)):enc.stdin.write(paint(t).tobytes())
        enc.stdin.close()
        if enc.wait():raise RuntimeError('ffmpeg failed')
    temporary.replace(output)
    paint(65).save(HERE/'洞穴双传感器中断.jpg',quality=90)
if __name__=='__main__':main()
