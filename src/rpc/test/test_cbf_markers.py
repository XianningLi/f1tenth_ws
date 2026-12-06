"""Execute actual marker methods using message doubles (no ROS installation)."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from rpc.cbf import CBFConfig, SafetyFilter, unsafe_polygon
from rpc.dynamics import VehicleLimits


class Marker:
    ADD, DELETE, CUBE, TEXT_VIEW_FACING, TRIANGLE_LIST, LINE_STRIP = range(6)

    def __init__(self):
        self.header = NS()
        self.pose = NS(position=NS(), orientation=NS(x=0., y=0., z=0., w=1.))
        self.scale, self.color, self.points = NS(), NS(), []


class MarkerArray:
    def __init__(self):
        self.markers = []


def test_rotated_road_markers_match_filter_and_delete_released_lc():
    source = Path(__file__).parents[1]/"scripts"/"hfrpc_cbf_node.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    cls = next(item for item in tree.body if isinstance(item, ast.ClassDef))
    cls.bases = []
    cls.body = [item for item in cls.body if isinstance(item, ast.FunctionDef)
                and item.name in {"marker", "point", "vehicle_marker", "publish_cbf_scene"}]
    scope = dict(Marker=Marker, MarkerArray=MarkerArray, Point=NS, math=math,
                 unsafe_polygon=unsafe_polygon)
    exec(compile(ast.Module(body=[cls], type_ignores=[]), str(source), "exec"), scope)
    node = scope["HFRPCCBF"]()
    node.cbf_config = CBFConfig()
    node.visualization_frame, node.virtual_yaw, node.display_extent = "map", math.pi/2, 20.
    node.get_clock = lambda: NS(now=lambda: NS(to_msg=lambda: 123))
    node.virtual_point = lambda x, y: (10.-y, 20.+x)
    published = {}
    node.traffic_publisher = NS(publish=lambda m: published.update(vehicles=m.markers))
    node.unsafe_publisher = NS(publish=lambda m: published.update(regions=m.markers))
    node.safety_filter = SafetyFilter(node.cbf_config, VehicleLimits(.33, 0, 6, 3, .4189), .05, .6)
    state, traffic = [0, 0, 2, 0], [[3, 0, 1.6], [3.6, .6, 1.8]]
    node.safety_filter.apply(state, [0, 0], traffic)
    node.publish_cbf_scene(state, traffic)
    lc = next(m for m in published["vehicles"] if m.ns == "vehicles" and m.id == 0)
    assert lc.pose.position.x == pytest.approx(10.)
    assert lc.pose.position.y == pytest.approx(23.135)
    assert lc.pose.orientation.z == pytest.approx(math.sin(math.pi/4))
    fill, edge = published["regions"][:2]
    assert len(fill.points) == 96*3
    assert len(edge.points) == 97
    assert edge.points[0].x == pytest.approx(10.)
    assert edge.points[0].y == pytest.approx(25.5)
    assert fill.color.a == .12
    state[1] = .46
    node.safety_filter.apply(state, [0, 0], traffic)
    node.publish_cbf_scene(state, traffic)
    assert all(m.action == Marker.DELETE for m in published["regions"][:2])
    assert all(m.action == Marker.ADD for m in published["regions"][2:])
    assert any(m.ns == "vehicles" and m.id == 0 for m in published["vehicles"])
