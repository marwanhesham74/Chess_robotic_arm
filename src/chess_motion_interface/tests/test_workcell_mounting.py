"""Integration of unmodified robot foot geometry with measured CAD seats."""
from pathlib import Path
import numpy as np
import pytest
import yaml
from chess_workcell_description.assembly import Assembly,read_stl,transform
ROOT=Path(__file__).parents[2]/'chess_workcell_description'
def config():return yaml.safe_load((ROOT/'config/workcell_sim.yaml').read_text())


def test_measured_mount_centers_and_faces_match_unscaled_cad():
 from chess_workcell_description.mounting import measure_seats,measure_base,mount_for_seat
 box=Assembly(ROOT).components(config())[0]
 seats=measure_seats(ROOT/'meshes/controle_box.STL',box[2]);base=measure_base(ROOT.parent/'dual_chess_description/meshes/scara_v2/base_link.STL')
 assert [s['center'] for s in seats]==pytest.approx(np.array([[-.4,0,-.033],[.4,0,-.033]]),abs=1e-7)
 assert base['center_native']==pytest.approx([.0031,.43752130866,.0981],abs=1e-7)
 assert base['radius']==pytest.approx(.1397,abs=1e-7)
 for seat,arm in zip(seats,['robot1','robot2']):
  mount=config()['mounts'][arm];derived=mount_for_seat(seat,base,mount['rpy'][2])
  assert mount['position']==pytest.approx(derived['position'],abs=1e-9)
  world_base=transform(mount['position'],mount['rpy']) @ transform([0,0,0],[-np.pi/2,0,0])
  assert (world_base @ [*base['center_native'],1])[:3]==pytest.approx(seat['center'],abs=1e-9)
  assert world_base[:3,:3] @ base['normal_native']==pytest.approx([0,0,-1],abs=1e-9)
  assert seat['fit_max_error']<1e-7 and base['fit_max_error']<1e-7


def test_refined_pockets_remove_only_coarse_polygon_interference():
 from scipy.spatial import ConvexHull
 from chess_workcell_description.mounting import measure_seats
 raw=config();box=Assembly(ROOT).components(raw)[0]
 seats=measure_seats(ROOT/'meshes/controle_box.STL',box[2])
 original=read_stl(ROOT/'meshes/controle_box.STL');refined=read_stl(ROOT/'meshes/controle_box_refined.STL')
 assert refined.min((0,1))==pytest.approx(original.min((0,1)),abs=2e-7)
 assert refined.max((0,1))==pytest.approx(original.max((0,1)),abs=2e-7)
 base=read_stl(ROOT.parent/'dual_chess_description/meshes/scara_v2/base_link.STL').reshape(-1,3)
 base=base[abs(base[:,1]-base[:,1].max())<3e-7]
 for seat,arm in zip(seats,['robot1','robot2']):
  mount=raw['mounts'][arm];tb=transform(mount['position'],mount['rpy']) @ transform([0,0,0],[-np.pi/2,0,0])
  foot=(tb @ np.column_stack([base,np.ones(len(base))]).T).T[:,:2]
  clearances=[]
  for triangles in [original,refined]:
   v=triangles.reshape(-1,3);v=(box[2] @ np.column_stack([v,np.ones(len(v))]).T).T[:,:3]
   rim=v[(abs(v[:,2]-seat['center'][2])<3e-7)&(abs(np.linalg.norm(v[:,:2]-seat['center'][:2],axis=1)-.14)<3e-7),:2]
   hull=rim[ConvexHull(rim).vertices];following=np.roll(hull,-1,axis=0);edge=following-hull
   relative=foot[:,None,:]-hull
   signed=(edge[None,:,0]*relative[:,:,1]-edge[None,:,1]*relative[:,:,0])/np.linalg.norm(edge,axis=1)
   clearances.append(signed.min())
  assert clearances[0]<-.0009  # Reproduces the original ~1.05mm false overlap.
  assert clearances[1]>.00028  # Same 140mm circle; 139.7mm foot now fits.


def test_refined_visual_and_collision_mesh_agree():
 import xml.etree.ElementTree as ET
 import xacro
 path=ROOT.parent/'dual_chess_description/urdf/dual_chess.urdf.xacro'
 root=ET.fromstring(xacro.process_file(str(path),mappings={'geometry_file':str(ROOT/'config/workcell_sim.yaml')}).toxml())
 link=root.find("link[@name='workcell_controle_box']")
 assert ET.tostring(link.find('visual/geometry'))==ET.tostring(link.find('collision/geometry'))
 assert link.find('collision/geometry/mesh').get('filename').endswith('/controle_box_refined.STL')


def test_bench_profile_keeps_seats_and_shared_board_dimensions():
    import xml.etree.ElementTree as ET
    import xacro
    from chess_motion_interface.geometry import Geometry
    from chess_workcell_description.mounting import measure_base, measure_seats

    profile = ROOT / 'config/workcell_bench_preview.yaml'
    geometry = Geometry.load(profile)
    components = Assembly(ROOT).components(geometry.raw)
    assert [name for name, _, _ in components] == ['workcell_controle_box']
    seats = measure_seats(ROOT / 'meshes/controle_box.STL', components[0][2])
    description = ROOT.parent / 'dual_chess_description'
    source = description / 'urdf/dual_chess.urdf.xacro'
    model = ET.fromstring(xacro.process_file(str(source), mappings={'geometry_file': str(profile)}).toxml())
    board = model.find("link[@name='board_link']")
    assert board.find('collision/geometry/box').get('size') == '0.296 0.296 0.01'
    assert geometry.raw['board']['square_size_x'] == pytest.approx(0.035)
    assert geometry.raw['board']['square_size_y'] == pytest.approx(0.035)
    assert geometry.square('a8')[0] > geometry.square('a1')[0]

    mesh = description / 'meshes/scara_v2/base_link_bench_500.STL'
    vertices = read_stl(mesh).reshape(-1, 3)
    guide = vertices[np.isclose(np.abs(vertices[:, 0]), 0.02) & np.isclose(vertices[:, 2], 0.041)]
    assert np.ptp(guide[:, 1]) == pytest.approx(.5, abs=1e-7)
    base = measure_base(mesh)
    for index, seat in enumerate(seats, 1):
        arm = f'robot{index}'
        mount = geometry.raw['mounts'][arm]
        world_base = transform(mount['position'], mount['rpy']) @ transform([0, 0, 0], [-np.pi/2, 0, 0])
        assert (world_base @ [*base['center_native'], 1])[:3] == pytest.approx(seat['center'], abs=1e-9)
        joint = model.find(f"joint[@name='{arm}_joint1']")
        assert float(joint.find('limit').get('upper')) == pytest.approx(.1)
        bracket_direction = world_base[:2, :3] @ [0, 0, -1]
        assert bracket_direction == pytest.approx([1 if index == 1 else -1, 0], abs=1e-9)
