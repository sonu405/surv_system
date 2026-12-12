import math
from pathlib import Path
import runpy
import shutil
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image
import yaml


SIM = Path(__file__).resolve().parents[1]


def test_navigation_map_matches_gazebo_collision_boxes(tmp_path):
    scripts = tmp_path / 'scripts'
    scripts.mkdir()
    generator = scripts / 'generate_world.py'
    shutil.copyfile(SIM / 'scripts' / generator.name, generator)
    runpy.run_path(str(generator), run_name='__main__')
    worlds = tmp_path / 'worlds'

    for asset in ('arena_nav.yaml', 'arena_nav.png'):
        assert (worlds / asset).read_bytes() == (SIM / 'worlds' / asset).read_bytes()

    meta = yaml.safe_load((worlds / 'arena_nav.yaml').read_text())
    with Image.open(worlds / meta['image']) as map_image:
        resolution = meta['resolution']
        ox, oy, _ = meta['origin']

        def world_pixel(x, y):
            col = math.floor((x + 8.0 - ox) / resolution)
            row = math.floor((y + 3.0 - oy) / resolution)
            return map_image.getpixel((col, map_image.height - 1 - row))

        world = ET.parse(worlds / 'surveillance_arena.world')
        for link in world.findall(".//model[@name='arena_structures']/link"):
            x, y, z, _, _, yaw = map(float, link.findtext('pose').split())
            dx, dy, dz = map(float, link.findtext('collision/geometry/box/size').split())
            if z - dz / 2.0 > 0.42:
                continue
            # Check both ends as well as the center of rotated walls and buildings.
            for longitudinal in (-0.49 * dx, 0.0, 0.49 * dx):
                for lateral in (-0.49 * dy, 0.0, 0.49 * dy):
                    px = x + longitudinal * math.cos(yaw) - lateral * math.sin(yaw)
                    py = y + longitudinal * math.sin(yaw) + lateral * math.cos(yaw)
                    assert world_pixel(px, py) == 0, link.attrib['name']

        assert world_pixel(-8.0, -3.0) == 254  # robot spawn
        assert world_pixel(-2.0, 2.0) == 254  # floor beneath the raised canopy
        assert world_pixel(-19.5, -14.5) == 205  # outside the arena


def test_automatic_approaches_clear_the_standing_person():
    from path_planning.planner_node import AStarPlanner, GridMap, WaypointPruner
    from path_planning.smoother_node import BSplineTrajectoryGenerator
    from robot_nav.simple_map_publisher import load_map
    from surveillance_sim.navigation_cycle import approach_point

    world = ET.parse(SIM / 'worlds' / 'surveillance_arena.world')
    motion = world.find(".//actor/plugin[module_name='surveillance_sim.actor_motion']")
    grid = GridMap(load_map(SIM / 'worlds' / 'arena_nav.yaml'), min_clearance=0.52)
    generator = BSplineTrajectoryGenerator(num_samples=200)
    start = (0.0, 0.0)
    for stop in ('first', 'second'):
        person = (float(motion.findtext(f'{stop}_x')) + 8.0,
                  float(motion.findtext(f'{stop}_y')) + 3.0)
        estimate = (person[0] + 0.10, person[1] + 0.30)
        goal = approach_point(estimate, person)
        raw = AStarPlanner(grid).plan(grid.world_to_cell(*start), grid.world_to_cell(*goal))
        assert raw
        planned = np.array([grid.cell_to_world(*cell) for cell in WaypointPruner(grid).prune(raw)])
        smooth = generator.generate(planned, smoothing=0.0)[:, :2]
        assert all(grid.segment_is_free(a, b) for a, b in zip(smooth[:-1], smooth[1:]))
        assert np.min(np.linalg.norm(smooth - person, axis=1)) >= 1.25
        start = goal
