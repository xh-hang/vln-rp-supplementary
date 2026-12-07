import importlib.util
import unittest
import numpy as np


class SceneStorage(unittest.TestCase):
    def test_query_filters_later_reobservations_and_other_episodes(self):
        import scene_node_store as store
        self.assertTrue(hasattr(store, 'query_frame'), 'missing causal scene query')
        scene = store.new_scene('test')
        def snapshot(fid, step, node, doors):
            return dict(frame=fid, trajectory_end=step, region_ids=[], candidates=[dict(node=node, id=fid+'/wp1', nearby_door_observations=['other/0000/door0'])], doors=doors)
        a = snapshot('a/0000', 0, 'N3', ['a/0000/door0'])
        b = snapshot('a/0001', 1, 'N3', [])
        scene['episodes']['a'] = dict(trajectory=[dict(xyz=[1,2,3]), dict(xyz=[4,5,6])], snapshots=[a,b])
        scene['door_observations']['a/0000/door0'] = dict(frame=a['frame'], estimated_xz=None)
        result = store.query_frame(scene, a['frame'], node='N3')
        self.assertEqual(result['walked_xyz'], [[1,2,3]])
        self.assertEqual([x['id'] for x in result['node_observations']], ['a/0000/wp1'])
        self.assertEqual(result['candidates'][0]['nearby_door_observations'], [])
        self.assertEqual(result['doors'][0]['observed_from_xz'], [1,3])
        self.assertIsNone(result['doors'][0]['estimated_xz'])

    def test_render_world_right_and_forward_from_scene_data_alone(self):
        import scene_node_store as store
        self.assertTrue(hasattr(store, 'render_base'), 'missing independent map renderer')
        scene = store.new_scene('test')
        snap = dict(frame='1/0000', trajectory_end=0, view_width_m=4, camera_to_world=np.eye(3).tolist())
        history = dict(trajectory=[dict(xyz=[0,0,0])], snapshots=[snap])
        store.add_geometry(scene, snap, np.zeros(3), {'obstacle': [[.51,-.51,0]], 'navigable': [[-.51,-.51,0]]})
        im = store.render_base(scene, history, snap, size=400)
        self.assertLess(im.getpixel((255,145))[0], 100)
        self.assertTrue(130 < im.getpixel((145,145))[0] < 230)
        self.assertEqual(im.getpixel((145,255)), (255,255,255))

    def test_remote_and_stacked_cells_survive_without_waypoints_or_future_layers(self):
        self.assertIsNotNone(importlib.util.find_spec('scene_node_store'), 'missing single-file geometry reader/writer')
        import scene_node_store as store
        scene = store.new_scene('test')
        first, later = ({'frame': f'7/{n:04d}'} for n in (2, 4))
        origin = [-2., 3., 1.]
        # World X=-2.03, Z=5.03, world Y=4.23 or 5.23; one overlapping floor return.
        first_cloud = np.array([[-.03, 4.03, .03], [-.03, 4.03, 1.03]])
        store.add_geometry(scene, first, origin, {'obstacle': first_cloud, 'navigable': first_cloud[:1]})
        store.add_geometry(scene, later, origin, {'stair': np.array([[.25, 4.03, .03]])})
        self.assertEqual(set(store.voxels(scene, first, 'obstacle')), {(-21,42,50), (-21,52,50)})
        self.assertEqual(set(store.voxels(scene, first, 'navigable')), {(-21,42,50)})
        self.assertFalse(list(store.voxels(scene, first, 'stair')))
        self.assertFalse(list(store.voxels(scene, later, 'obstacle')))
        self.assertEqual(set(store.voxels(scene, later, 'stair')), {(-18,42,50)})
