"""Render publication figures from the numerical ROS bag replay outputs."""
import csv,sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

OUT=Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).parent/'comparison'
read=lambda f:list(csv.DictReader((OUT/f).open()))
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False,
                     'axes.labelcolor':'#233443','axes.edgecolor':'#bac6c7','axes.titlelocation':'left','text.color':'#172f3a'})
colors=['#555f67','#087e7b','#bf5b37']
configured=[('fore_aft','discard','Discard both'),('fore_aft','partial','Retain fore–aft'),('port_starboard','partial','Retain port–starboard')]
scores=read('paired_scores.csv')
fig,axs=plt.subplots(1,2,figsize=(10.6,4.7),layout='constrained',sharey=True)
for scene,ax,title in zip(('reference','degraded'),axs,('Original Gazebo imagery','Attenuated and blurred imagery')):
    positions=np.arange(3)
    for m,(pair,mode,label) in enumerate(configured):
        row=next(r for r in scores if r['scene']==scene and r['pair']==pair and r['method']==mode)
        vals=[float(row[k+'_rmse_m_s'])*100 for k in ('forward','left','up')]
        x=positions+(m-1)*.16
        ax.vlines(x,.32,vals,color=colors[m],lw=2,alpha=.52)
        ax.scatter(x,vals,s=50,c=colors[m],label=label,zorder=4)
    ax.set(yscale='log',xticks=positions,xticklabels=['Forward','Left','Up'],title=title,ylim=(.32,140))
    ax.set_yticks([.5,1,2,5,10,20,50,100],['0.5','1','2','5','10','20','50','100'])
    ax.grid(axis='y',alpha=.24);ax.tick_params(length=0,pad=7);ax.margins(x=.2)
axs[0].set_ylabel('Body-axis velocity RMSE (cm/s) · log scale')
axs[0].legend(frameon=False,loc='upper left',fontsize=9)
fig.suptitle('Which velocity component do two retained DVL beams constrain?',fontsize=15,fontweight='bold')
fig.savefig(OUT/'directional_results.png',dpi=190);plt.close(fig)
labels={
    'nominal':'Nominal sensors','camera_off':'Both cameras off','dvl_off':'DVL off','imu_bias':'IMU constant bias','imu_off':'IMU off',
    'camera_and_dvl_off':'Both cameras + DVL off','dvl_off_and_imu_bias':'DVL off + IMU bias',
    'degraded_camera_and_two_lateral_beams':'Degraded cameras + two lateral beams','dvl_radial_noise':'DVL radial white noise','imu_white_noise':'IMU white noise'}
order=['nominal','camera_off','dvl_radial_noise','dvl_off','imu_white_noise','imu_bias','imu_off','camera_and_dvl_off','dvl_off_and_imu_bias','degraded_camera_and_two_lateral_beams']
rs=read('fault_scores.csv')
fig,ax=plt.subplots(figsize=(10.8,5.3),layout='constrained')
for i,name in enumerate(order):
    r=next(r for r in rs if r['fault']==name and r['method']=='partial')
    if r['position_rmse_m']:
        value=float(r['position_rmse_m']);ax.hlines(i,.30,value,color='#7eb9b1',lw=3);ax.scatter(value,i,s=40,color='#087e7b',zorder=4)
        ax.annotate(f'{value:.2f} m',(value,i),xytext=(6,0),textcoords='offset points',va='center',fontsize=9)
    else:
        ax.text(.42,i,'0 / 2,000 poses · 40 s gap',ha='left',va='center',fontsize=10,color='#ab513a')
ax.set(yticks=range(len(order)),yticklabels=[labels[k] for k in order],xscale='log',xlim=(.3,100),
       xlabel='3D position RMSE (m) · log scale',title='One Gazebo survey, ten sensor conditions  |  45–85 s')
ax.invert_yaxis();ax.set_xticks([.3,.5,1,2,5,10,20,50,100],['0.3','0.5','1','2','5','10','20','50','100'])
ax.grid(axis='x',alpha=.24);ax.tick_params(length=0,pad=7)
fig.savefig(OUT/'fault_matrix.png',dpi=190);plt.close(fig)
