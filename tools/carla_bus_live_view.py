import os
import queue
import time
import carla
import pygame

os.environ["SDL_VIDEO_WINDOW_POS"] = "16,70"
client = carla.Client("localhost", 2000)
client.set_timeout(10)
world = client.get_world()
world.wait_for_tick(10)
bus, = [a for a in world.get_actors().filter("vehicle.*") if a.attributes.get("role_name") == "ego_vehicle"]
bp = world.get_blueprint_library().find("sensor.camera.rgb")
size = (1258, 1394)
for key, value in {"image_size_x":size[0], "image_size_y":size[1], "fov":88, "sensor_tick":0.0667, "motion_blur_intensity":0}.items():
    bp.set_attribute(key, str(value))
frames = queue.Queue(maxsize=1)
def receive(frame):
    try:
        frames.put_nowait(frame)
    except queue.Full:
        pass
pygame.display.init()
pygame.display.set_caption("CARLA Town05 | S01 - S06 | Live bus camera")
screen = pygame.display.set_mode((1887, 2091), pygame.RESIZABLE)
camera = world.spawn_actor(bp, carla.Transform(carla.Location(x=-12,z=11), carla.Rotation(pitch=-26)), attach_to=bus)
try:
    camera.listen(receive)
    first = True
    while not any(e.type == pygame.QUIT for e in pygame.event.get()):
        try:
            frame = frames.get(timeout=.2)
        except queue.Empty:
            if not bus.is_alive: break
            continue
        image = pygame.image.frombuffer(frame.raw_data, size, "BGRA")
        screen.blit(pygame.transform.smoothscale(image, screen.get_size()), (0,0))
        pygame.display.flip()
        if first:
            print("Live frame", frame.frame, "bus", bus.id, flush=True)
            first = False
finally:
    if camera.is_alive:
        camera.stop()
        camera.destroy()
    pygame.quit()
