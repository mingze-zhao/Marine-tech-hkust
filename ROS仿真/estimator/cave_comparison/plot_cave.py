"""Export map and longitudinal profile comparisons; missing estimates stay missing."""
import csv
import sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np
D=Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).resolve().parent
a=np.load(D/'cave_tracks.npz')
truth=a['truth_p'];gt=a['truth_t'];fault=(gt>=45)&(gt<85)
rows=list(csv.DictReader((D/'fault_scores.csv').open()))
scores={(r['case'],r['method']):r for r in rows}
wall=list(csv.DictReader((D/'cave_footprint.csv').open())) if (D/'cave_footprint.csv').exists() else []
def column(k):return np.asarray([float(r[k]) for r in wall])
TRUE='#182f43'; EST='#d26c25'; BASE='#6657a2'; FOOT='#e6f0ef'; ACCENT='#43aaac'; WARM='#fff0d7'
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.titlelocation':'left','axes.spines.top':False,
                     'axes.spines.right':False,'axes.edgecolor':'#b7cbd0','axes.labelcolor':'#254250','text.color':TRUE})
labels={'nominal':'Nominal observations','camera_degraded':'Camera · attenuated + blurred','camera_off':'Camera · no stereo frames',
        'dvl_radial_noise':'DVL · radial white noise','dvl_off':'DVL · no beam messages','imu_white_noise':'IMU · white noise',
        'imu_bias':'IMU · constant bias','imu_off':'IMU · no messages','camera_and_dvl_off':'Camera + DVL outage',
        'dvl_off_and_imu_bias':'DVL outage + IMU bias','clear_fore_aft':'Clear · fore–aft beams','clear_port_starboard':'Clear · port–starboard beams',
        'degraded_fore_aft':'Degraded · fore–aft beams','degraded_port_starboard':'Degraded · port–starboard beams'}
PDF=PdfPages(D/'cave_trajectory_atlas.pdf')
def save(fig,name):
    fig.savefig(D/name,dpi=170,bbox_inches='tight',pad_inches=.18,facecolor='white')
    PDF.savefig(fig,bbox_inches='tight',pad_inches=.18)
    plt.close(fig)
def plot_segments(ax,t,p,axes,col,dash=False):
    segments=np.split(np.arange(len(t)),np.flatnonzero(np.diff(t)>.12)+1)
    for seg in segments:
        if not len(seg):continue
        seg=seg[np.unique(np.r_[np.arange(0,len(seg),5),len(seg)-1])]
        ax.plot(p[seg,axes[0]],p[seg,axes[1]],color=col,lw=1.5,ls='--' if dash else '-',solid_capstyle='round')
def base(ax,axes):
    if wall and axes==(0,1):
        x=np.r_[column('left_x'),column('right_x')[::-1]];y=np.r_[column('left_y'),column('right_y')[::-1]]
        ax.fill(x,y,facecolor=FOOT,edgecolor='#b6cdca',lw=.6,zorder=-3)
    # The broad line marks the true spatial section occupied during the injected condition.
    ax.plot(truth[fault,axes[0]],truth[fault,axes[1]],lw=5,alpha=.45,color=ACCENT,solid_capstyle='round')
    ax.plot(truth[:,axes[0]],truth[:,axes[1]],lw=1.6,color=TRUE)
    for time,m in ((45,'^'),(85,'s')):
        i=np.argmin(abs(gt-time));ax.plot(truth[i,axes[0]],truth[i,axes[1]],m,ms=4.5,color=TRUE)
    ax.grid(alpha=.16,zorder=-5);ax.set_aspect('equal',adjustable='box')
def limits(cases,axes,include_discard=False):
    arrays=[truth[:,axes]]
    if wall and axes==(0,1):
        arrays+= [np.column_stack([column(k+'_x'),column(k+'_y')]) for k in ('left','right')]
    for k in cases:
        arrays.append(a[k+'_p'][:,1,:][:,axes])
        if include_discard:arrays.append(a[k+'_p'][:,0,:][:,axes])
    p=np.vstack(arrays);lo=p.min(0);hi=p.max(0);padding=np.maximum((hi-lo)*.07,.45)
    # Keep long transects legible; apply equal geometry scaling inside each subplot.
    return (lo[0]-padding[0],hi[0]+padding[0]),(lo[1]-padding[1],hi[1]+padding[1])
def scene(ax,k,axes,bounds,compare=False):
    base(ax,axes);p=a[k+'_p'];t=a[k+'_t']
    if compare:plot_segments(ax,t,p[:,0],axes,BASE,True)
    plot_segments(ax,t,p[:,1],axes,EST,not compare)
    xm,ym=bounds;ax.set(xlim=xm,ylim=ym,xlabel='XYZ'[axes[0]]+' (m)',ylabel='XYZ'[axes[1]]+' (m)')
    s=scores[k,'partial']
    subtitle='No pose output for 40 s' if not s['position_rmse_m'] else f"3D RMSE {float(s['position_rmse_m']):.2f} m"
    ax.set_title(labels[k]+'\n'+subtitle,fontsize=10)
def legend(fig,compar=False):
    h=[Patch(color=FOOT,label='Modeled cave footprint'),Line2D([],[],c=TRUE,lw=2,label='Gazebo truth'),
       Line2D([],[],c=ACCENT,lw=5,alpha=.55,label='True path during fault'),
       Line2D([],[],c=EST,lw=2,ls='-' if compar else '--',label='Retain available beams')]
    if compar:h.append(Line2D([],[],c=BASE,ls='--',label='Discard partial beams'))
    fig.legend(handles=h,loc='lower center',ncols=len(h),frameon=False,fontsize=8)

def singles():
    keys=['camera_degraded','dvl_radial_noise','imu_white_noise','camera_off','dvl_off','imu_off']
    bounds=limits(keys,(0,1))
    fig,axs=plt.subplots(2,3,figsize=(13.5,7))
    for k,ax in zip(keys,axs.flat):scene(ax,k,(0,1),bounds)
    fig.suptitle('Underwater cave survey  |  single-sensor changes',fontsize=16,fontweight='bold')
    fig.subplots_adjust(left=.07,right=.99,bottom=.12,top=.85,hspace=.7,wspace=.25)
    legend(fig);save(fig,'01_single_sensor_xy.png')

def direction():
    keys=['clear_fore_aft','clear_port_starboard','degraded_fore_aft','degraded_port_starboard']
    fig,axs=plt.subplots(2,2,figsize=(11,7.4))
    bounds=limits(keys,(0,1),True)
    for k,ax in zip(keys,axs.flat):scene(ax,k,(0,1),bounds,True)
    fig.suptitle('Two-beam intervention  |  same measured optical and inertial inputs',fontsize=15,fontweight='bold')
    fig.subplots_adjust(left=.08,right=.99,bottom=.11,top=.86,wspace=.27,hspace=.7)
    legend(fig,True);save(fig,'02_two_beam_xy.png')

def compound():
    keys=['nominal','imu_bias','dvl_off_and_imu_bias','camera_and_dvl_off']
    fig,axs=plt.subplots(2,4,figsize=(16,7))
    for k,panels in zip(keys,axs.T):
        for ax,axes in zip(panels,((0,1),(0,2))):
            scene(ax,k,axes,limits([k],axes))
    fig.suptitle('Top view and vertical profile  |  axis limits fit each condition',fontsize=16,fontweight='bold')
    fig.subplots_adjust(left=.055,right=.99,bottom=.12,top=.84,hspace=.6,wspace=.33)
    legend(fig);save(fig,'03_compound_xy_xz.png')

def dropout():
    fig,axs=plt.subplots(3,1,figsize=(10.8,6.4),sharex=True)
    for j,ax in enumerate(axs):
        ax.axvspan(45,85,color=WARM)
        ax.plot(gt,truth[:,j],c=TRUE,label='Truth',lw=2)
        for k,col,style,title in [('nominal','#328b89','--','Nominal estimate'),('imu_off',EST,'-','IMU outage estimate')]:
            t=a[k+'_t'];p=a[k+'_p'][:,1,j]
            for seg in np.split(np.arange(len(t)),np.flatnonzero(np.diff(t)>.12)+1):
                ax.plot(t[seg],p[seg],c=col,ls=style,lw=1.6,label=title if seg[0]==0 else None)
        ax.grid(alpha=.18);ax.set_ylabel('XYZ'[j]+' (m)')
    axs[0].legend(ncols=3,frameon=False,loc='best')
    axs[-1].set_xlabel('Mission time (s)')
    fig.suptitle('IMU outage  |  no estimated poses from 45 to 85 s',fontsize=15,fontweight='bold')
    fig.tight_layout();save(fig,'04_imu_gap_xyz_time.png')

if __name__=='__main__':
    singles();direction();compound();dropout();PDF.close()
