"""Render the frozen nominal task scenes, without stepping physics."""
import json
from pathlib import Path
import mujoco
from PIL import Image, ImageDraw, ImageFont
from perception_mpc.simulation.experiment import create_episode
root=Path(__file__).resolve().parent
f=json.loads((root/'frozen.json').read_text())
canvas=Image.new('RGB',(1920,520),'white');draw=ImageDraw.Draw(canvas)
font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',20)
for i,(name,e) in enumerate(f['effective'].items()):
    m,d,_,_,_=create_episode(e['task'],scene_config=e['scene'])
    camera=mujoco.MjvCamera()
    camera.lookat[:]=[.22,.04,1.03]
    camera.distance=1.65
    camera.azimuth=135
    camera.elevation=-25
    with mujoco.Renderer(m,height=480,width=640) as renderer:
        renderer.update_scene(d,camera=camera)
        canvas.paste(Image.fromarray(renderer.render()),(640*i,40))
    draw.text((640*i+20,10),name.upper()+' | nominal scene, initial pose',font=font,fill='black')
canvas.save(root/'task_scenes.png')
