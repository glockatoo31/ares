#!/usr/bin/env python3
"""Sim-side "world actor" for the delivery video. Part of the SIMULATED WORLD, not flight code.

It listens to the mission segment names (/mission/segment, bridged ROS -> Gazebo by sim/delivery_bridge.yaml) and, on sim time:
  'alert'    Parth starts having a medical emergency: a growing tremor (jerky twitches, stagger, hops) made with set_pose on his kinematic model
  'grab'     the medpack on the depot pedestal is removed and a KINEMATIC copy (`medpack_carried`) is spawned at exactly the same world pose; from then
             on it is moved with set_pose (30 Hz sim time) to keep its pose RELATIVE TO THE DRONE exactly as it was at the grab
  'release'  the carried copy is replaced by a normal dynamic `medpack_dropped` at its last pose, so it really falls and lands; Parth calms down
Why kinematic and not a physical weld: Gazebo's DetachableJoint did not keep the relative pose here (pack ended up metres away) and destabilised
PX4 in three full flights (SETUP_LOG.md "Delivery video"). The kinematic carry never loads the drone.
The drone pose comes from the simulator's own world pose (/sim/ground_truth/odom, as a GAZEBO topic, not ROS): this actor is part of the world, it
feeds nothing back to the vehicle or to any estimator or controller.
Needs the system Python (python3-gz-transport13) WITHOUT ROS in the environment: sim/tools/delivery_support.sh starts it that way.

  PYTHONNOUSERSITE=1 /usr/bin/python3 sim/tools/payload_actor.py [--world ares_mars]
"""
import argparse
import json
import math
import os
import random
import subprocess
import sys
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.transport13 import Node

MODEL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'models', 'medpack', 'model.sdf')
DRONE_ODOM = '/sim/ground_truth/odom'


def quat_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2), math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)  # x, y, z, w


def qmul(a, b):                     # quaternions as (x, y, z, w)
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def qinv(q):
    return (-q[0], -q[1], -q[2], q[3])          # unit quaternions


def qrot(q, v):                     # rotate vector v by unit quaternion q
    x, y, z = v
    t = qmul(qmul(q, (x, y, z, 0.0)), qinv(q))
    return (t[0], t[1], t[2])


class ServiceWorker:
    """Runs in its OWN process and does nothing but world service calls, one JSON command per stdin line.

    Why a separate process: gz-transport's Python `request()` holds the GIL while it waits, and the transport thread that must deliver the reply is
    stuck waiting for the GIL inside our Python subscriber callbacks (clock, poses), so every request ran into its timeout (found 2026-11-18).
    This process has no subscriptions, so its requests return in milliseconds.
    """

    def __init__(self, world):
        self.world = world
        self.node = Node()

    def run(self):
        for line in sys.stdin:
            try:
                c = json.loads(line)
                t0 = time.time()
                ok = getattr(self, 'op_' + c['op'])(c)
                if c['op'] != 'set_pose':
                    print(f"[worker] {c['op']} {c.get('name', '')}: reply {ok} in {time.time() - t0:.2f} s", flush=True)
            except Exception as e:      # keep going: a bad command must not kill the tremor loop
                print(f'[worker] error: {e!r}', flush=True)

    def _call(self, service, req, req_cls, timeout=10000):
        ok, rep = self.node.request(service, req, req_cls, Boolean, timeout)
        return bool(ok and rep.data)

    def op_set_pose(self, c):
        p = Pose(name=c['name'])
        p.position.x, p.position.y, p.position.z = c['pos']
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = c['q']
        return self._call(f'/world/{self.world}/set_pose', p, Pose, 1000)

    def op_remove(self, c):
        return self._call(f'/world/{self.world}/remove', Entity(name=c['name'], type=Entity.MODEL), Entity)

    def op_create(self, c):
        f = EntityFactory(sdf=c['sdf'], name=c['name'], allow_renaming=False)
        f.pose.position.x, f.pose.position.y, f.pose.position.z = c['pos']
        f.pose.orientation.x, f.pose.orientation.y, f.pose.orientation.z, f.pose.orientation.w = c['q']
        return self._call(f'/world/{self.world}/create', f, EntityFactory)


class Actor:
    def __init__(self, a):
        self.a = a
        self.node = Node()
        self.t = 0.0                      # sim time [s]
        self.poses = {}                   # model name -> (pos xyz, quat xyzw), from the world pose stream
        self.drone = None                 # (pos, quat) from the simulator's odometry of the drone
        self.segment = ''
        self.events = []                  # 'grab' / 'release', queued by the callback, handled by run()
        self._last_pose_cb = 0.0
        self.em_start = None              # sim time the emergency began
        self.em_end = None                # sim time the pack was released
        self.carrying = False
        self.rel = None                   # pack pose in the drone frame (pos, quat), frozen at the grab
        self.pack_pose = None             # last pose commanded to the carried pack
        self.worker = subprocess.Popen([sys.executable, '-u', os.path.abspath(__file__), '--worker', '--world', a.world],
                                       stdin=subprocess.PIPE, text=True, bufsize=1)
        w = a.world
        self.node.subscribe(Clock, f'/world/{w}/clock', self._on_clock)
        self.node.subscribe(Pose_V, f'/world/{w}/pose/info', self._on_poses)
        self.node.subscribe(Odometry, DRONE_ODOM, self._on_odom)
        self.node.subscribe(StringMsg, '/mission/segment', self._on_segment)

    def log(self, msg):
        print(f'[payload_actor t={self.t:7.2f}] {msg}', flush=True)

    def _on_clock(self, m):
        self.t = m.sim.sec + m.sim.nsec * 1e-9

    def _on_odom(self, m):
        p, q = m.pose.position, m.pose.orientation
        self.drone = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))

    def _on_poses(self, m):
        now = time.time()
        if now - self._last_pose_cb < 0.25:        # hundreds of poses per message at the physics rate: parsing them all starved the clock callback
            return
        self._last_pose_cb = now
        for p in m.pose:
            if p.name in ('medpack_depot', 'parth'):
                o, q = p.position, p.orientation
                self.poses[p.name] = ((o.x, o.y, o.z), (q.x, q.y, q.z, q.w))

    def _on_segment(self, m):
        if m.data == self.segment:
            return
        self.segment = m.data
        self.log(f'segment: {m.data}')
        # Callbacks run on the transport thread, which also delivers replies: never call a service from here. Only record the event; run() handles it.
        if m.data == 'alert' and self.em_start is None:
            self.em_start = self.t
            self.log('emergency: Parth starts convulsing')
        elif m.data in ('grab', 'release'):
            self.events.append(m.data)

    # ---- world services (done by the worker process, see ServiceWorker) ----
    def _send(self, **cmd):
        try:
            self.worker.stdin.write(json.dumps(cmd) + '\n')
            self.worker.stdin.flush()
        except (BrokenPipeError, ValueError):
            self.log('ERROR: service worker is gone')

    def _pack_sdf(self, name, kinematic):
        sdf = open(MODEL_FILE).read().replace('<model name="medpack">', f'<model name="{name}">')
        if kinematic:
            sdf = sdf.replace('<link name="pack">', '<link name="pack">\n      <kinematic>true</kinematic>', 1)
        return sdf

    def pickup(self):
        if 'medpack_depot' not in self.poses or self.drone is None:
            self.log(f'ERROR: no pickup (depot pose known: {"medpack_depot" in self.poses}, drone pose known: {self.drone is not None})')
            return
        pp, pq = self.poses['medpack_depot']
        dp, dq = self.drone
        # pack pose in the drone frame, frozen now: the pack then moves rigidly with the drone
        self.rel = (qrot(qinv(dq), tuple(a - b for a, b in zip(pp, dp))), qmul(qinv(dq), pq))
        self.pack_pose = (pp, pq)
        self._send(op='remove', name='medpack_depot')
        self._send(op='create', name='medpack_carried', sdf=self._pack_sdf('medpack_carried', True), pos=list(pp), q=list(pq))
        self.carrying = True
        self.log(f'pickup: kinematic pack at {tuple(round(x, 3) for x in pp)}, {tuple(round(x, 3) for x in self.rel[0])} m from the drone (drone frame)')

    def carry_tick(self):
        dp, dq = self.drone
        off = qrot(dq, self.rel[0])
        pos = tuple(a + b for a, b in zip(dp, off))
        q = qmul(dq, self.rel[1])
        self.pack_pose = (pos, q)
        self._send(op='set_pose', name='medpack_carried', pos=list(pos), q=list(q))

    def release(self):
        self.carrying = False
        pos, q = self.pack_pose
        self._send(op='remove', name='medpack_carried')
        self._send(op='create', name='medpack_dropped', sdf=self._pack_sdf('medpack_dropped', False), pos=list(pos), q=list(q))
        self.em_end = self.t
        self.log(f'release: pack dropped from {tuple(round(x, 3) for x in pos)}; Parth calms down')

    # ---- Parth's emergency ----
    def intensity(self):
        if self.em_start is None:
            return 0.0
        up = min(1.0, (self.t - self.em_start) / 2.0)
        down = 1.0 if self.em_end is None else max(0.0, 1.0 - (self.t - self.em_end - 1.0) / 3.0)   # calms from 1 s to 4 s after the release
        return max(0.0, min(up, down))

    def tremor_pose(self, base, inten):
        key = int(self.t * 12.0)                                      # new twitch target 12x per sim second (sample and hold: jerky)
        rng = random.Random(key)
        u = lambda s: rng.uniform(-s, s) * inten
        (x, y, z), yaw = base
        hop = rng.uniform(0.0, 0.035) * inten if rng.random() < 0.35 else 0.0
        q = quat_rpy(u(0.14), u(0.14), yaw + u(0.40) + 0.15 * inten * math.sin(2 * math.pi * 1.3 * self.t))   # twitch + slow stagger
        return (x + u(0.05), y + u(0.05), z + hop), q

    def set_parth(self, pos, q):
        self._send(op='set_pose', name='parth', pos=list(pos), q=list(q))

    def run(self):
        w = self.a.world
        self.log(f'waiting for the world services of {w} ...')
        while f'/world/{w}/create' not in self.node.service_list() or 'parth' not in self.poses:
            time.sleep(0.5)
        pos, q = self.poses['parth']
        yaw = math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))
        base = (pos, yaw)
        self.log(f'ready; Parth at {tuple(round(v, 2) for v in pos)}, yaw {yaw:.2f}')
        last = last_carry = -1.0
        resting = True
        while True:
            time.sleep(0.004)
            while self.events:
                ev = self.events.pop(0)
                if ev == 'grab' and not self.carrying:
                    self.pickup()
                elif ev == 'release' and self.carrying:
                    self.release()
            if self.carrying and self.drone is not None and self.t - last_carry >= 1.0 / self.a.rate:
                last_carry = self.t
                self.carry_tick()
            inten = self.intensity()
            if inten > 0.0 and self.t - last >= 1.0 / self.a.rate:
                last = self.t
                self.set_parth(*self.tremor_pose(base, inten))
                resting = False
            elif inten == 0.0 and not resting and self.em_end is not None:
                self.set_parth(base[0], quat_rpy(0, 0, base[1]))       # back to standing exactly where he was
                resting = True
                self.log('Parth is steady again')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--world', default='ares_mars')
    ap.add_argument('--rate', type=float, default=30.0, help='pose updates per SIM second (Parth and the carried pack)')
    ap.add_argument('--worker', action='store_true', help='internal: run the service worker (commands on stdin)')
    args = ap.parse_args()
    try:
        ServiceWorker(args.world).run() if args.worker else Actor(args).run()
    except KeyboardInterrupt:
        sys.exit(0)
