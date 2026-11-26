def mesh(path,scale='1 1 1'):
    return f'<geometry><mesh><uri>{path.as_uri()}</uri><scale>{scale}</scale></mesh></geometry>'

def static_mesh(name,pose,path,scale='1 1 1',material=''):
    geo=mesh(path,scale)
    return f'<model name="{name}"><static>true</static><pose>{pose}</pose><link name="site"><visual name="appearance">{geo}{material}</visual><collision name="surface">{geo}</collision></link></model>'

def camera(name,prefix,pose,rate,w,h,fov,baseline=0):
    return f'''<sensor name="{name}" type="camera"><pose>{pose}</pose><always_on>true</always_on>
      <update_rate>{rate}</update_rate><visualize>false</visualize><camera><horizontal_fov>{fov}</horizontal_fov>
      <image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>
      <clip><near>0.035</near><far>70</far></clip></camera>
      <plugin name="{name}_ros" filename="libgazebo_ros_camera.so">
      <robotNamespace>/</robotNamespace><cameraName>{prefix}</cameraName>
      <imageTopicName>image_raw</imageTopicName><cameraInfoTopicName>camera_info</cameraInfoTopicName>
      <frameName>{name}_optical_frame</frameName><hackBaseline>{baseline}</hackBaseline><updateRate>0</updateRate>
      </plugin></sensor>'''

