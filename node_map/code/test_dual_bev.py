import unittest
import numpy as np
from pathlib import Path
from tempfile import TemporaryDirectory
from PIL import Image
from scene_node_store import new_scene, add_geometry


class DualMap(unittest.TestCase):
    def test_request_attaches_full_png_not_preview(self):
        import importlib.util,base64
        self.assertIsNotNone(importlib.util.find_spec('node_model_input'), 'missing request builder')
        from node_model_input import messages
        with TemporaryDirectory() as tmp:
            root=Path(tmp); im=Image.new('RGB',(1664,1328));im.save(root/'bev.png')
            content=messages(root,dict(model_images=['bev.png'], instruction='test', options=[]))[0]['content']
            blob=content[-1]['image_url'];self.assertEqual(blob['detail'],'high');self.assertEqual(base64.b64decode(blob['url'].split(',')[1]),(root/'bev.png').read_bytes())

    def test_remote_obstacles_visible_only_in_overview_and_fixed_local_scale(self):
        import importlib.util
        self.assertIsNotNone(importlib.util.find_spec('dual_bev'), 'missing dual map renderer')
        from dual_bev import render_pair
        scene=new_scene('house'); hist=dict(origin_xyz=[0,0,0],trajectory=[dict(xyz=[0,0,0])]); snap=dict(frame='1/0000',camera_to_world=np.eye(3).tolist(),trajectory_end=0,candidates=[])
        add_geometry(scene,snap,[0,0,0],{'obstacle':[[1.05,-1.05,0],[40.05,0,0]]})
        q=dict(walked_xyz=[[0,0,0]],known_waypoints=[],doors=[],prior_walked_xyz={})
        pair,meta=render_pair(scene,hist,snap,q)
        local=pair.crop(meta['local_box_px']); self.assertEqual(local.size,(1280,1280));self.assertEqual(local.getpixel((724,556)),(40,40,40));self.assertEqual(meta['local_width_m'],16)
        self.assertGreater(meta['overview_width_m'],40); self.assertLess(meta['overview_box_px'][2]-meta['overview_box_px'][0],local.width)
        x,z=meta['overview_center_xz']; left,top,right,bottom=meta['overview_box_px'];k=(right-left)/meta['overview_width_m'];at=(round((left+right)/2+(40.05-x)*k),round((top+bottom)/2+(.05-z)*k));self.assertEqual(pair.getpixel(at),(40,40,40))
