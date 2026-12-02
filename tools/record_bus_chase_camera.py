"""Record a passive CARLA chase camera with a video frame to simulation frame index."""
import argparse
from pathlib import Path
import queue
import signal
import subprocess
import time

import carla


def record(directory):
    client = carla.Client('localhost', 2000)
    client.set_timeout(10)
    world = client.get_world()
    deadline = time.monotonic() + 15.
    while True:
        world.wait_for_tick(10)
        buses = [v for v in world.get_actors().filter('vehicle.*')
                 if v.attributes.get('role_name') == 'ego_vehicle']
        if len(buses) > 1:
            raise RuntimeError('Multiple ego vehicles in camera world')
        if buses:
            bus = buses[0]
            break
        if time.monotonic() >= deadline:
            raise RuntimeError('No ego vehicle appeared before camera startup deadline')
    blueprint = world.get_blueprint_library().find('sensor.camera.rgb')
    for key, value in {'image_size_x': '960', 'image_size_y': '540', 'sensor_tick': '0.1',
                       'fov': '88', 'motion_blur_intensity': '0'}.items():
        blueprint.set_attribute(key, value)
    pose = carla.Transform(carla.Location(x=-12, z=11), carla.Rotation(pitch=-26))
    frames = queue.Queue(maxsize=6)
    stopping = False

    def receive(frame):
        try:
            frames.put_nowait(frame)
        except queue.Full:
            pass  # Native frame numbers in the index expose any skipped frames.

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    camera = world.spawn_actor(blueprint, pose, attach_to=bus)
    try:
        with subprocess.Popen([
            'ffmpeg', '-loglevel', 'error', '-n', '-f', 'rawvideo', '-pix_fmt', 'bgra',
            '-s', '960x540', '-r', '10', '-i', '-', '-an', '-c:v', 'libx264', '-threads',
            '2', '-preset', 'veryfast', '-crf', '24', '-pix_fmt', 'yuv420p', '-movflags',
            '+faststart', str(directory/'drive.mp4')], stdin=subprocess.PIPE) as encoder:
            camera.listen(receive)
            with (directory/'drive.mp4.frames.csv').open('x', buffering=1) as index:
                video_frame = 0
                while not stopping:
                    try:
                        frame = frames.get(timeout=10)
                    except queue.Empty:
                        if stopping:
                            break
                        raise RuntimeError('No camera frame received for ten seconds')
                    encoder.stdin.write(frame.raw_data)
                    index.write(f'{video_frame},{frame.frame},{frame.timestamp}\n')
                    video_frame += 1
            encoder.stdin.close()
            if encoder.wait():
                raise RuntimeError('Video encoding failed')
    finally:
        if camera.is_listening:
            camera.stop()
        camera.destroy()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    record(parser.parse_args().directory)
