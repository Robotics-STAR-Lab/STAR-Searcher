#!/usr/bin/env python3
"""Headless monitor for the Star-Searcher demo.

Waits for the UAV odometry, sends the start trigger (the "2D Nav Goal" of the
upstream README), lets the planner search for DEMO_DURATION seconds and then
reports:
  * the FSM states visited,
  * flight distance,
  * the explored-voxel ratio published by the planner (/result/voxel_ratio),
  * the share of occupied surface voxels inspected closer than belief_dist
    (/cam_lidar/min_observed_dist, the paper's search-completeness notion),
  * how many of the AprilTag targets placed in the world lie on an inspected
    surface (proxy for "target found": the release has no tag detector).
Writes a JSON summary to $DEMO_OUTPUT_DIR (default: a tempfile directory).
"""
import json
import math
import os
import struct
import tempfile

import rospy
import sensor_msgs.point_cloud2 as pc2
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32, Int32

FSM_NAMES = ["INIT", "WAIT_TRIGGER", "PLAN_TRAJ", "PUB_TRAJ", "EXEC_TRAJ",
             "FINISH", "SPIRAL"]


class Monitor:
    def __init__(self):
        self.duration = float(os.environ.get("DEMO_DURATION", "180"))
        self.belief_dist = float(os.environ.get("DEMO_BELIEF_DIST", "3.5"))
        self.observe_dist = float(os.environ.get("DEMO_OBSERVE_DIST", "8.0"))
        self.odom = None
        self.path_len = 0.0
        self.last_pos = None
        self.ratio = None
        self.ratio_at_start = None
        self.states = []
        self.cloud = None
        self.tags = {}
        rospy.Subscriber("/ardrone/ground_truth/odometry", Odometry, self.on_odom)
        rospy.Subscriber("/result/voxel_ratio", Float32, self.on_ratio)
        rospy.Subscriber("/start_flag", Int32, self.on_state)
        rospy.Subscriber("/cam_lidar/min_observed_dist", PointCloud2, self.on_cloud,
                         queue_size=1, buff_size=2 ** 26)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.on_models)
        self.goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped,
                                        queue_size=1, latch=True)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        pos = (p.x, p.y, p.z)
        if self.last_pos is not None and self.ratio_at_start is not None:
            self.path_len += math.dist(pos, self.last_pos)
        self.last_pos = pos
        self.odom = msg

    def on_ratio(self, msg):
        self.ratio = msg.data

    def on_state(self, msg):
        name = FSM_NAMES[msg.data] if 0 <= msg.data < len(FSM_NAMES) else str(msg.data)
        if not self.states or self.states[-1] != name:
            self.states.append(name)

    def on_cloud(self, msg):
        self.cloud = msg

    def on_models(self, msg):
        for name, pose in zip(msg.name, msg.pose):
            if "apriltag" in name:
                self.tags[name] = (pose.position.x, pose.position.y, pose.position.z)

    def surface_stats(self):
        """Inspected share of occupied voxels and inspected AprilTags."""
        if self.cloud is None:
            return 0, 0, {}
        # colour encodes min observed distance: d = colour / 510 * observe_dist
        thresh = self.belief_dist / self.observe_dist * 510.0
        total = inspected = 0
        pts = []
        for x, y, z, rgb in pc2.read_points(self.cloud, ("x", "y", "z", "rgb"),
                                            skip_nans=True):
            raw = struct.unpack("I", struct.pack("f", rgb))[0]
            r, g = (raw >> 16) & 0xFF, (raw >> 8) & 0xFF
            colour = r if g == 255 else 510 - g
            total += 1
            if colour < thresh:
                inspected += 1
                pts.append((x, y, z))
        found = {}
        for name, t in self.tags.items():
            found[name] = any(abs(px - t[0]) < 0.3 and abs(py - t[1]) < 0.3
                              and abs(pz - t[2]) < 0.5 for px, py, pz in pts)
        return total, inspected, found

    def run(self):
        rospy.loginfo("[demo] waiting for odometry and map ...")
        while not rospy.is_shutdown() and (self.odom is None or self.ratio is None):
            rospy.sleep(1.0)
        rospy.sleep(5.0)
        self.ratio_at_start = self.ratio
        rospy.loginfo("[demo] initial explored-voxel ratio %.4f, sending start trigger",
                      self.ratio_at_start)
        goal = PoseStamped()
        goal.header.frame_id = "world"
        goal.header.stamp = rospy.Time.now()
        goal.pose = self.odom.pose.pose
        for _ in range(3):
            self.goal_pub.publish(goal)
            rospy.sleep(1.0)
            if any(s not in ("INIT", "WAIT_TRIGGER") for s in self.states):
                break
        t0 = rospy.Time.now()
        wall0 = rospy.get_time()
        while not rospy.is_shutdown():
            elapsed = rospy.get_time() - wall0
            if elapsed >= self.duration or (self.states and self.states[-1] == "FINISH"):
                break
            rospy.loginfo("[demo] t=%5.0fs state=%s explored=%.4f flown=%.1fm",
                          elapsed, self.states[-1] if self.states else "?",
                          self.ratio or 0.0, self.path_len)
            rospy.sleep(10.0)
        sim_elapsed = (rospy.Time.now() - t0).to_sec()
        rospy.sleep(1.0)  # let the latest observed-distance cloud arrive
        total, inspected, found = self.surface_stats()
        n_found = sum(found.values())
        summary = {
            "sim_seconds": sim_elapsed,
            "planning_cycles": self.states.count("PLAN_TRAJ"),
            "fsm_states": self.states,
            "flight_distance_m": self.path_len,
            "explored_ratio_start": self.ratio_at_start,
            "explored_ratio_end": self.ratio,
            "occupied_voxels": total,
            "inspected_voxels": inspected,
            "targets": found,
        }
        out_dir = os.environ.get("DEMO_OUTPUT_DIR") or tempfile.mkdtemp(prefix="star_searcher_")
        os.makedirs(out_dir, exist_ok=True)
        out_file = os.path.join(out_dir, "summary.json")
        with open(out_file, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2)
        n_plans = self.states.count("PLAN_TRAJ")
        print("[demo] FSM: %d planning cycles, states seen %s, last state %s"
              % (n_plans, sorted(set(self.states)), self.states[-1] if self.states else "-"),
              flush=True)
        print("[demo] search time %.1f s (sim), flight distance %.1f m"
              % (sim_elapsed, self.path_len), flush=True)
        print("[demo] explored-voxel ratio %.4f -> %.4f"
              % (self.ratio_at_start, self.ratio or 0.0), flush=True)
        print("[demo] occupied voxels inspected within %.1f m: %d / %d (%.1f %%)"
              % (self.belief_dist, inspected, total,
                 100.0 * inspected / total if total else 0.0), flush=True)
        print("[demo] AprilTag targets on inspected surface: %d / %d %s"
              % (n_found, len(found), sorted(k for k, v in found.items() if v)), flush=True)
        print("[demo] summary written to %s" % out_file, flush=True)
        ok = (self.ratio is not None and self.ratio >= 2.0 * self.ratio_at_start
              and self.ratio - self.ratio_at_start > 0.02
              and self.path_len > 20.0 and n_plans >= 3)
        print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"), flush=True)
        return ok


def main():
    rospy.init_node("demo_monitor", disable_signals=True)
    ok = Monitor().run()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
