import argparse
import time

from monza_env import MonzaEnv
from monza_env.renderer import Renderer


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8765)
    args = parser.parse_args()
    renderer = Renderer(host=args.host, port=args.port)
    env = MonzaEnv(renderer=renderer)
    print(f'Open {renderer.url}', flush=True)
    try:
        env.reset()
        while True:
            _, _, terminated, truncated, _ = env.step(renderer.action())
            if terminated or truncated:
                time.sleep(2)
                env.reset()
    except KeyboardInterrupt:
        pass
    finally:
        env.close()


if __name__ == '__main__':
    main()
