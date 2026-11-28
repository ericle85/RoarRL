import json
import time
import unittest
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import numpy as np

from monza_env import MonzaEnv
from monza_env.renderer import Renderer


class RendererTest(unittest.TestCase):
    def test_environment_lifecycle(self):
        renderer = Renderer(port=0, realtime=False)
        env = MonzaEnv(renderer=renderer)
        self.addCleanup(env.close)
        _, info = env.reset()
        with urlopen(renderer.url + '/state') as response:
            self.assertEqual(json.load(response)['tick'], info['state'].tick_count)
        _, reward, terminated, truncated, info = env.step([0, 0.5, 0, 0, 0])
        with urlopen(renderer.url + '/state') as response:
            data = json.load(response)
            self.assertEqual((data['tick'], data['reward'], data['terminated'], data['truncated']),
                             (1, reward, terminated, truncated))
            self.assertEqual(data['reasons'], info['termination'])
        self.assertEqual(data['action'], [0, 0.5, 0])

    def test_server_and_controls(self):
        renderer = Renderer(port=0, realtime=False)
        self.addCleanup(renderer.close)
        track = SimpleNamespace(waypoints=np.array([[0., 0., 0.], [1., 0., 0.]]), half_widths=np.array([5., 5.]))
        car = SimpleNamespace(position=np.array([1., 2., 3.]), yaw=0., linear_velocity=np.array([3., 4., 0.]), impulse=2.)
        state = SimpleNamespace(track=track, car=car, tick_count=0)
        renderer.reset(state)
        with urlopen(renderer.url + '/car') as response:
            self.assertGreater(len(response.read()), 0)
        with urlopen(renderer.url + '/track') as response:
            self.assertEqual(json.load(response)['widths'], [5., 5.])
        renderer.publish(state, 7., True, False, ['collision'], [0.25, 0.75, 0.1])
        with urlopen(renderer.url + '/state') as response:
            data = json.load(response)
            self.assertEqual((data['speed'], data['reward'], data['reasons']), (5., 7., ['collision']))
        self.assertEqual(data['action'], [0.25, 0.75, 0.1])
        def send(origin):
            return urlopen(Request(renderer.url + '/controls', data=b'[true,false,true,false]',
                                   headers={'Origin': origin, 'Content-Type': 'application/json'}))
        with self.assertRaises(HTTPError):
            send('http://example.com')
        with send(renderer.url) as response:
            self.assertEqual(response.status, 204)
        self.assertEqual(renderer.action(), [-1, 1, 0, 0, 0])
        renderer.control_time = time.monotonic() - 1
        self.assertEqual(renderer.action(), [0, 0, 0, 0, 0])


if __name__ == '__main__':
    unittest.main()
