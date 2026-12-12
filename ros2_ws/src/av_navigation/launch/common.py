"""런치 파일 공통: 월드별 출발 위치"""
# av_sim/launch/sim.launch.py 의 DEFAULT_SPAWN 과 같은 값
DEFAULT_SPAWN = {
    'test_arena.sdf': (0.0, -1.2, 0.0),
    'lane_track.sdf': (0.0, -0.7, 0.0),
    'house.sdf': (-0.25, -2.2, 0.0),
}


def spawn_pose(world, x='', y='', yaw=''):
    dx, dy, dyaw = DEFAULT_SPAWN.get(world, (0.0, 0.0, 0.0))
    return (float(x) if x else dx, float(y) if y else dy, float(yaw) if yaw else dyaw)
