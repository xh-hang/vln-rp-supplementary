"""Two scales from one causal node-map view. No reference route or future geometry."""
import math
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scene_node_store import render_base, projection
from inspect_scene_nodes import draw_trails

LOCAL_M, LOCAL_PX, OVER_PX = 16., 1280, 352
FONT='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'

def font(n): return ImageFont.truetype(FONT,n)

def render_pair(scene,h,snap,q):
    local_snap=dict(snap,view_width_m=LOCAL_M)
    local=render_base(scene,h,local_snap,LOCAL_PX); d=ImageDraw.Draw(local)
    project=projection(h,local_snap,LOCAL_PX); draw_trails(d,project,q)
    body=np.asarray(q['walked_xyz'][-1])[[0,2]]; origin=np.asarray(h['origin_xyz'])[[0,2]]
    rotation=np.array(snap['camera_to_world']);right=rotation[[0,2],0];fw=-rotation[[0,2],2];right/=np.linalg.norm(right);fw/=np.linalg.norm(fw)
    bounds=[body+8*(i*right+j*fw) for i,j in ((-1,-1),(1,-1),(1,1),(-1,1))]; corners=np.array(bounds)
    for rid in snap['region_ids']:
        tile=np.array(scene['regions'][rid]['tile_xz']);bounds.extend([tile,tile+1])
    bounds.extend(np.array(q['walked_xyz'])[:,[0,2]])
    known=q['known_waypoints']; current={c['node'] for c in snap['candidates']}; marks=[]
    for c in known:
        pt=np.array(c['world_xyz'])[[0,2]];bounds.append(pt)
        if c['node'] not in current:
            x,y=project(pt);d.rectangle((x-3,y-3,x+3,y+3),fill='#506975');d.text((x+4,y),c['node'],font=font(14),fill='#506975',stroke_width=1,stroke_fill='white')
    for i,c in enumerate(snap['candidates'],1):
        route=c['simulation_route'];pt=np.array(c['world_xyz'])[[0,2]]
        if not route['planned']:continue
        path=np.array(route['path'])[:,:2]+origin;bounds.extend(path)
        if len(path)>1:d.line(list(map(tuple,project(path))),fill='#34879c',width=4)
        marks.append((pt,f'{i} / {c["node"]}',False));bounds.append(pt)
    doors=[(np.array(o['estimated_xz']),f'D{i}',True) for i,o in enumerate(q['doors'],1) if o['estimated_xz'] is not None];marks.extend(doors);bounds.extend(p for p,_,_ in doors)
    boxes=[]; big=font(23)
    for pt,text,isdoor in marks:
        x,y=project(pt)
        if not (0<=x<LOCAL_PX and 0<=y<LOCAL_PX):continue
        ink='#821d79' if isdoor else '#00366d'; offsets=[(9,-28),(9,7),(-98,-28),(-98,8),(10,-56),(10,37),(-95,-58),(-95,38)]
        for dx,dy in offsets:
            at=(max(2,min(LOCAL_PX-105,x+dx)),max(2,min(LOCAL_PX-32,y+dy)));box=d.textbbox(at,text,font=big,stroke_width=2)
            if not any(box[0]<r[2]+4 and box[2]+4>r[0] and box[1]<r[3]+4 and box[3]+4>r[1] for r in boxes):break
        boxes.append(box);d.line((x,y,*at),fill=ink,width=2)
        if isdoor:d.polygon([(x,y-7),(x+7,y),(x,y+7),(x-7,y)],fill=ink,outline='white')
        else:d.ellipse((x-5,y-5,x+5,y+5),fill='white',outline=ink,width=3)
        d.text(at,text,font=big,fill=ink,stroke_width=2,stroke_fill='white')
    x,y=project(body);d.polygon([(x,y-9),(x-6,y+5),(x+6,y+5)],fill='#9c3814')
    low=np.min(bounds,axis=0);high=np.max(bounds,axis=0);center=(low+high)/2; width=math.ceil(max(high-low)+2)
    overview_snap=dict(snap,camera_to_world=np.eye(3).tolist(),view_width_m=width,trajectory_end=0)
    overview_h=dict(trajectory=[dict(xyz=[center[0],0,center[1]])]);overview=render_base(scene,overview_h,overview_snap,OVER_PX);od=ImageDraw.Draw(overview);world_px=projection(overview_h,overview_snap,OVER_PX)
    draw_trails(od,world_px,q);boxpts=list(map(tuple,world_px(corners)));od.line(boxpts+[boxpts[0]],fill='#26849b',width=2)
    for pt,_,_ in doors:
        x,y=world_px(pt);od.polygon([(x,y-3),(x+3,y),(x,y+3),(x-3,y)],fill='#821d79')
    od.polygon(list(map(tuple,world_px([body+.5*fw,body-.25*fw-.2*right,body-.25*fw+.2*right]))),fill='#9c3814')
    img=Image.new('RGB',(1664,1328),'#f4f5f5');img.paste(overview,(8,40));img.paste(local,(376,40));d=ImageDraw.Draw(img)
    def note(x,y,text,n=18):d.text((x,y),text,fill='#16212b',font=font(n))
    note(8,8,'GLOBAL  /  this instruction',22);note(376,8,'LOCAL  /  up = forward     |     16 m x 16 m',23)
    note(8,410,f'Current floor  |  width {width} m');note(8,438,'World -Z up. Box = local extent.');note(8,496,'Reading the local map',21)
    for i,line in enumerate(['Circle: action / node ID','Square: earlier waypoint','Diamond: estimated door','Triangle: robot facing forward','Brown: walked trajectory','Teal: candidate route','Gray: ground; black: obstacle']):note(8,536+32*i,line)
    note(8,800,'1 metre',17);d.line((8,836,88,836),fill='black',width=3);note(8,845,'Local scale only',16)
    return img,dict(local_box_px=[376,40,1656,1320],local_width_m=LOCAL_M,local_pixel_m=LOCAL_M/LOCAL_PX,overview_box_px=[8,40,360,392],overview_width_m=width,overview_center_xz=center.tolist())
