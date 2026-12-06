#!/usr/bin/env python3
"""HFRPC with kinematic CBF projection, virtual traffic and RViz markers."""
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, TransformStamped
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from rpc_node import RPC
from rpc.cbf import CBFConfig, SafetyFilter, unsafe_polygon


class HFRPCCBF(RPC):
    def __init__(self):
        super().__init__("hfrpc_cbf_node")
        defaults = dict(cbf_mode="M", cbf_tau=1.0, cbf_buffer=0.5,
                        cbf_lateral_radius=0.45, cbf_gamma=0.5, cbf_rho=0.0,
                        cbf_steering_weight=100.0, body_rear=-0.12,
                        body_front=0.39, body_half_width=0.15,
                        body_clearance=0.001, lc_distance=3.0, lt_distance=3.6,
                        lc_speed=1.6, lt_speed=1.8, unsafe_display_extent=20.0)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        p = {key: self.get_parameter(key).value for key in defaults}
        self.cbf_config = CBFConfig(
            mode=p["cbf_mode"], tau=p["cbf_tau"], buffer=p["cbf_buffer"],
            lateral_radius=p["cbf_lateral_radius"], gamma=p["cbf_gamma"],
            rho=p["cbf_rho"], steering_weight=p["cbf_steering_weight"],
            body_rear=p["body_rear"], body_front=p["body_front"],
            body_half_width=p["body_half_width"], clearance=p["body_clearance"])
        self.traffic_initial = np.array([[p["lc_distance"], 0., p["lc_speed"]],
                                        [p["lt_distance"], self.virtual_lane_width, p["lt_speed"]]])
        self.display_extent = float(p["unsafe_display_extent"])
        if (not np.isfinite(self.traffic_initial).all()
                or np.any(self.traffic_initial[:, [0, 2]] < 0)
                or not math.isfinite(self.display_extent) or self.display_extent <= 0):
            raise ValueError("Invalid virtual traffic or display extent")
        if not self.virtual_road_mode or self.virtual_lane_width <= 0:
            raise ValueError("HFRPC-CBF requires a positive-width straight virtual road")
        self.traffic_publisher = self.create_publisher(MarkerArray, "cbf/vehicles", 1)
        self.unsafe_publisher = self.create_publisher(MarkerArray, "cbf/unsafe_regions", 1)
        self.diagnostics_publisher = self.create_publisher(String, "cbf/diagnostics", 10)
        self._experiment_array_publishers.extend([self.traffic_publisher, self.unsafe_publisher])
        self._experiment_prefix = "HFRPC_CBF_" + self.cbf_config.mode
        self.cbf_log = None
        self.follow_broadcaster = TransformBroadcaster(self)
        self.clear_experiment_markers()

    def pose_callback(self, message):
        super().pose_callback(message)
        # A dedicated translation-only frame follows even during startup/manual driving.
        if message.header.frame_id.lstrip("/") != self.visualization_frame.lstrip("/"):
            return
        position = message.pose.pose.position
        if not np.isfinite([position.x, position.y, position.z]).all():
            return
        transform = TransformStamped()
        transform.header.stamp = message.header.stamp
        transform.header.frame_id = self.visualization_frame
        transform.child_frame_id = "hfrpc_cbf_follow"
        transform.transform.translation.x = position.x
        transform.transform.translation.y = position.y
        transform.transform.translation.z = position.z
        transform.transform.rotation.w = 1.0
        self.follow_broadcaster.sendTransform(transform)

    def command_period(self):
        return self.control_period

    def start_experiment_scenario(self, state):
        super().start_experiment_scenario(state)
        self.safety_filter = SafetyFilter(self.cbf_config, self.controller.vehicle,
                                         self.control_period, self.virtual_lane_width)
        if self.get_parameter("save_run_data").value:
            directory = Path(self.get_parameter("log_directory").value).expanduser()
            directory.mkdir(parents=True, exist_ok=True)
            self.cbf_log = (directory / ("HFRPC_CBF_%d.jsonl" % time.time_ns())).open("w", encoding="utf-8")

    def finish_experiment(self, reason):
        if getattr(self, "cbf_log", None) is not None:
            self.cbf_log.close()
            self.cbf_log = None
        super().finish_experiment(reason)

    def filter_control(self, state, nominal):
        # The road is anchored to the first qualified experiment pose.
        delta = state[:2] - self.virtual_origin
        local = np.array([delta @ self.virtual_forward, delta @ self.virtual_left,
                          state[2], state[3]-self.virtual_yaw])
        traffic = self.traffic_initial.copy()
        traffic[:, 0] += traffic[:, 2]*self.experiment_reference_time
        started = time.perf_counter_ns()
        try:
            result = self.safety_filter.apply(local, nominal, traffic)
        except Exception as exc:
            self.safety_filter.last["error"] = str(exc)
            raise
        finally:
            diagnostic = dict(self.safety_filter.last,
                              reference_time=self.experiment_reference_time,
                              state=local.tolist(), traffic=traffic.tolist(),
                              compute_ms=(time.perf_counter_ns()-started)/1e6)
            # A diagnostic describes a filter evaluation, not proof of command publication.
            payload = json.dumps(diagnostic, allow_nan=False)
            self.diagnostics_publisher.publish(String(data=payload))
            if self.cbf_log is not None:
                self.cbf_log.write(payload + "\n")
                self.cbf_log.flush()
        self.publish_cbf_scene(local, traffic)
        return result

    def marker(self, namespace, ident, kind):
        m = Marker()
        m.header.frame_id = self.visualization_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = namespace, ident, kind, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 1.0
        return m

    def point(self, xy, z=0.02):
        x, y = self.virtual_point(*xy)
        return Point(x=x, y=y, z=z)

    def vehicle_marker(self, ident, x, y, yaw, ego=False):
        c = self.cbf_config
        m = self.marker("vehicles", ident, Marker.CUBE)
        middle = (c.body_front+c.body_rear)/2
        m.pose.position = self.point((x+middle*math.cos(yaw), y+middle*math.sin(yaw)), 0.1)
        m.pose.orientation.z = math.sin((yaw+self.virtual_yaw)/2)
        m.pose.orientation.w = math.cos((yaw+self.virtual_yaw)/2)
        m.scale.x, m.scale.y, m.scale.z = c.body_front-c.body_rear, 2*c.body_half_width, 0.2
        m.color.r, m.color.g, m.color.b, m.color.a = (0.1, 0.8, 0.3, 1.) if ego else (1., 0.1, 0.1, 1.)
        return m

    def publish_cbf_scene(self, state, traffic):
        vehicles, regions = MarkerArray(), MarkerArray()
        vehicles.markers.append(self.vehicle_marker(2, state[0], state[1], state[3], True))
        for i, (other, info) in enumerate(zip(traffic, self.safety_filter.last["barriers"])):
            vehicles.markers.append(self.vehicle_marker(i, other[0], other[1], 0.))
            label = self.marker("vehicle_labels", i, Marker.TEXT_VIEW_FACING)
            label.pose.position = self.point(other[:2], 0.45)
            label.scale.z = 0.18
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = "%s %s h=%.3f%s" % (info["name"], info["kind"], info["h"],
                                            "" if info["active"] else " (inactive)")
            vehicles.markers.append(label)
            fill = self.marker("unsafe_fill", i, Marker.TRIANGLE_LIST)
            edge = self.marker("unsafe_boundary", i, Marker.LINE_STRIP)
            if not info["active"]:
                fill.action = edge.action = Marker.DELETE
            else:
                polygon = unsafe_polygon(state, other, info["kind"], self.cbf_config, self.display_extent)
                center = polygon.mean(axis=0)
                for j in range(len(polygon)):
                    fill.points.extend([self.point(center), self.point(polygon[j]),
                                        self.point(polygon[(j+1) % len(polygon)])])
                edge.points = [self.point(p, 0.035) for p in [*polygon, polygon[0]]]
                color = {"R": (1., .5, .05), "E": (.1, .4, 1.), "M": (.1, .9, .3)}[self.cbf_config.mode]
                for m in (fill, edge):
                    m.color.r, m.color.g, m.color.b = color
                fill.color.a, edge.color.a = 0.12, 0.95
                edge.scale.x = 0.025
            regions.markers.extend([fill, edge])
        self.traffic_publisher.publish(vehicles)
        self.unsafe_publisher.publish(regions)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HFRPCCBF()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
