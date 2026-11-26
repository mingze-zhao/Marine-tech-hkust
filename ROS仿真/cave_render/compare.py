"""Assemble the original and illustration at equal size for direct inspection."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

folder=Path(__file__).resolve().parent
canvas=Image.new('RGB',(1488,500),'#12232b')
draw=ImageDraw.Draw(canvas)
def font(size):
    for path in ['/System/Library/Fonts/STHeiti Medium.ttc','/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc']:
        if Path(path).is_file():return ImageFont.truetype(path,size)
    return ImageFont.load_default(size)
for i,(name,label) in enumerate([('gazebo_left','Gazebo  ·  实验输入'),('blender_left','Blender  ·  同机位展示')]):
    left=16+i*736
    draw.text((left,11),label,font=font(25),fill='#eef2ef')
    with Image.open(folder/(name+'.jpg')) as img:
        canvas.paste(img.resize((720,405),Image.Resampling.LANCZOS),(left,52))
draw.text((16,468),'Veliko Okence   /   65.145 s   /   左目相机',font=font(17),fill='#c4d3d5')
canvas.save(folder/'same_camera_comparison.jpg',quality=94,subsampling=0)
