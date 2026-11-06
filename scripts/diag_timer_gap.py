import time
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node

class T(Node):
    def __init__(self):
        super().__init__('timer_gap')
        self.last = {'system': None, 'steady': None}
        self.big = {'system': [], 'steady': []}
        self.mx = {'system': 0.0, 'steady': 0.0}
        self.create_timer(0.05, lambda: self.tick('system'))
        self.create_timer(0.05, lambda: self.tick('steady'), clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.t0 = time.monotonic()
    def tick(self, k):
        n = time.monotonic()
        if self.last[k] is not None:
            g = n - self.last[k]
            self.mx[k] = max(self.mx[k], g)
            if g > 0.3:
                self.big[k].append((round(n - self.t0, 1), round(g, 2)))
        self.last[k] = n

rclpy.init()
nd = T()
end = time.monotonic() + 100
while time.monotonic() < end:
    rclpy.spin_once(nd, timeout_sec=0.05)
for k in ('system', 'steady'):
    print(f"{k:7s} timer: max gap {nd.mx[k]:.2f} s ; gaps > 0.3 s (at_s, gap_s): {nd.big[k]}")
rclpy.shutdown()
