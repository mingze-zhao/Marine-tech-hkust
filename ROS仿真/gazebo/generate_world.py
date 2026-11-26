"""Write the Gazebo 11 survey SDF and sediment material into the writable build tree."""
import math
import os
from pathlib import Path
import sys
import cv2
import numpy as np
from wreck_materials import prepare
from sdf_parts import mesh,static_mesh,camera

ROOT=Path(__file__).resolve().parents[1]
OUT=Path(sys.argv[1]).resolve()
OUT.mkdir(exist_ok=True,parents=True)
UUV=ROOT/'vendor/uuv_simulator/uuv_gazebo_worlds/models'
BLUE=ROOT/'vendor/AQUA-SLAM/urdf/bluerov2_noprop.dae'
sea=UUV/'herkules_seabed/meshes/herkules_seabed.dae'
wreck=UUV/'herkules_ship_wreck/meshes/herkules.dae'
for p in (BLUE,sea,wreck):
    if not p.is_file(): raise FileNotFoundError(p)
rng=np.random.default_rng(5220)
side=512
grit=np.zeros((side,side),np.float32)
for scale,amp in [(12,28),(32,14),(90,15),(256,12),(512,8)]:
    grit+=cv2.resize(rng.normal(0,1,(scale,scale)).astype('float32'),(side,side),interpolation=cv2.INTER_CUBIC)*amp
grit+=125
for _ in range(1000):
    x,y=rng.integers(0,side,2);r=int(rng.integers(1,5))
    cv2.ellipse(grit,(int(x),int(y)),(r,r//2+1),float(rng.integers(180)),0,360,int(rng.integers(55,200)),-1)
tex=np.stack([grit*.73,grit*.94,grit*.90],axis=-1)
cv2.imwrite(str(OUT/'sediment.png'),np.uint8(np.clip(tex,0,255)))
(OUT/'survey.material').write_text('''material ISDN/Sediment
{
 technique
 {
  pass
  {
   ambient 0.65 0.68 0.66
   diffuse 0.95 0.95 0.95
   texture_unit
   {
    texture sediment.png
    scale 0.012 0.012
   }
  }
 }
}
''')

floor_material=f'<material><script><uri>{OUT.as_uri()}</uri><name>ISDN/Sediment</name></script></material>'
# Keep native wreck geometry at its original scale and angle. Set local survey origin close to the seafloor.
site=static_mesh('MS_Herkules','4 9.5 0 0 0 1.57079632679',wreck)
if os.getenv('GAZEBO_WEATHERING','1')!='0':
    site=site.replace(mesh(wreck),mesh(prepare(wreck,OUT)),1)
site+=static_mesh('Munkholmen_seabed','4 9.5 -0.1 0 0 0',sea,'4 4 1',floor_material)
scenario=os.getenv('DVL_SCENARIO','nominal')
if scenario not in ('nominal','gap40','fore_aft','port_starboard'):raise ValueError(scenario)
water=os.getenv('GAZEBO_WATER','clear')
if water not in ('clear','murky'): raise ValueError(water)
fog_start,fog_end=(4.0,33.0) if water=='clear' else (0.3,5.0)
cameras=''.join([camera('left','camera/left','.33 .08 0 0 0 0',8,640,360,math.pi/2),
                 camera('right','camera/right','.33 -.08 0 0 0 0',8,640,360,math.pi/2,.16),
                 camera('observer','observer','-1.65 -.72 .48 0 .16 .40',4,640,360,1.60)])
world=f'''<?xml version="1.0"?><sdf version="1.6"><world name="herkules_survey">
<gravity>0 0 -9.81</gravity>
<physics type="ode" name="survey_ode"><max_step_size>0.005</max_step_size><real_time_update_rate>200</real_time_update_rate></physics>
<scene><ambient>0.54 0.62 0.62 1</ambient><background>0.075 0.21 0.24 1</background><shadows>false</shadows>
<fog><type>linear</type><color>0.075 0.21 0.24 1</color><start>{fog_start}</start><end>{fog_end}</end><density>0.028</density></fog></scene>
<light type="directional" name="daylight"><diffuse>0.78 0.87 0.86 1</diffuse><specular>0.08 0.10 0.11 1</specular><direction>-0.45 0.25 -1</direction><cast_shadows>false</cast_shadows></light>
{site}
<model name="survey_overview"><static>true</static><pose>21 -12 12 0 0.38 2.28</pose><link name="site_camera">{camera("site_overview","site_overview","0 0 0 0 0 0",2,960,540,1.25)}</link></model>
<model name="BlueROV2_survey"><pose>0 0 2 0 0 0</pose><allow_auto_disable>false</allow_auto_disable>
<link name="base_link"><gravity>false</gravity><inertial><mass>12</mass><inertia><ixx>0.22</ixx><iyy>0.32</iyy><izz>0.40</izz></inertia></inertial>
<collision name="envelope"><geometry><box><size>.48 .34 .24</size></box></geometry></collision>
<visual name="authors_BlueROV2">{mesh(BLUE)}</visual>
{cameras}</link><plugin name="survey_controller_and_beams" filename="libsurvey_sensors.so"><scenario>{scenario}</scenario></plugin></model>
</world></sdf>'''
(OUT/'survey.world').write_text(world)
