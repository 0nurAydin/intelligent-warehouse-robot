"""Webots gerektirmeyen kinematik regresyon testi. Kayma tek katsayıyla temsil edilir."""
import math
import unittest
from webots.controllers.amr_feedback.amr_feedback import ROUTE, Feedback, R, TRACK, wrap, TOL


def run_case(mode, gain):
    dt = .008
    left = right = x = y = yaw = 0.
    ctrl = Feedback(mode, dt, (0, 0, 0))
    for k in range(7600):
        l, r = ctrl.step(k*dt, (left, right, wrap(yaw)))
        assert max(abs(l), abs(r)) <= 15
        if ctrl.done:
            assert ctrl.event != 'TIMEOUT' and l == r == 0
            return x, y, yaw, k*dt
        left += dt*l
        right += dt*r
        ds = dt*R*(l+r)/2
        dyaw = gain*dt*R*(r-l)/TRACK
        x += ds*math.cos(yaw+dyaw/2)
        y += ds*math.sin(yaw+dyaw/2)
        yaw += dyaw
    raise AssertionError('timeout')


class TestFeedback(unittest.TestCase):
    def test_turn(self):
        for gain in [1, 81.9/90]:
            x,y,yaw,t = run_case('turn', gain)
            print(gain, x,y,math.degrees(yaw),t)
            self.assertLess(abs(yaw-math.pi/2), TOL)
            self.assertLess(abs(x-.5),.001)

    def test_route(self):
        for gain in [1, 81.9/90]:
            x,y,yaw,t = run_case('route', gain)
            print(gain, x,y,math.degrees(yaw),t)
            goal_x, goal_y = ROUTE[-1]

            self.assertLess(
                math.hypot(x - goal_x, y - goal_y),
                0.051
            )

    def test_overshoot_and_wrap(self):
        c = Feedback('turn', .008, (0,0,0))
        self.assertLess(c.turn(4, math.radians(92))[1], 0)
        self.assertAlmostEqual(wrap(math.radians(-358)), math.radians(2))

    def test_stalled(self):
        c = Feedback('turn', .008, (0,0,0))
        self.assertEqual(c.step(16,(0,0,0)), (0,0))
        self.assertEqual(c.event, 'TIMEOUT')
