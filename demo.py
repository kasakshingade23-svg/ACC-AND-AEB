"""Start a dedicated CARLA server before running this script."""
import csv
import argparse
from controller import Controller
import queue
from datetime import datetime
from pathlib import Path

import carla
import cv2
import numpy as np
from ultralytics import YOLO
from fusion import WIDTH, HEIGHT, project, associate, WarningMonitor


def same_frame(stream, frame):
    while True:
        item = stream.get(timeout=15)
        if item.frame >= frame:
            if item.frame != frame:
                raise RuntimeError(f'Missing sensor frame {frame}')
            return item


def straight_site(world):
    road = world.get_map()
    for spawn in road.get_spawn_points():
        start = road.get_waypoint(spawn.location)
        if start.is_junction:
            continue
        points = [start]
        for _ in range(45):
            following = points[-1].next(1)
            if len(following) != 1 or following[0].is_junction:
                break
            point = following[0]
            angle = (point.transform.rotation.yaw-start.transform.rotation.yaw+180)%360-180
            if abs(angle) > 2:
                break
            points.append(point)
        if len(points) == 46:
            return points
    raise RuntimeError('Need 45 m of straight road. Try Town10HD_Opt.')


def pose(wp):
    transform = wp.transform
    transform.location.z += 0.45
    return transform


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('scenario', choices=['cruise', 'follow', 'aeb'])
    scenario = parser.parse_args().scenario
    detector = YOLO('yolov8n.pt')
    client = carla.Client('localhost', 2000)
    client.set_timeout(20)
    world = client.get_world()
    before = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.1
    actors = []
    sensors = []
    out = Path('runs') / scenario / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    out.mkdir(parents=True)
    try:
        world.apply_settings(settings)
        route = straight_site(world)
        library = world.get_blueprint_library()
        vehicle = library.find('vehicle.tesla.model3')
        def spawn(wp):
            actor = world.spawn_actor(vehicle, pose(wp))
            actors.append(actor)
            actor.set_simulate_physics(False)
            return actor
        ego = spawn(route[0])
        ego.set_simulate_physics(True)
        lead = None if scenario == 'cruise' else spawn(route[16 if scenario == 'aeb' else 14])
        contact_frames = []
        collision = world.spawn_actor(library.find('sensor.other.collision'), carla.Transform(), attach_to=ego)
        sensors.append(collision)
        collision.listen(lambda event: contact_frames.append(event.frame))
        for _ in range(15):
            ego.apply_control(carla.VehicleControl(brake=1.0))
            world.tick()
        if scenario == 'aeb':
            direction = ego.get_transform().get_forward_vector()
            ego.set_target_velocity(carla.Vector3D(direction.x*9, direction.y*9, 0))
        ego.apply_control(carla.VehicleControl())
        mount = carla.Transform(carla.Location(x=1.7, z=1.4))
        def sensor(name, attributes):
            bp = library.find(name)
            for key, value in attributes.items():
                bp.set_attribute(key, str(value))
            actor = world.spawn_actor(bp, mount, attach_to=ego)
            sensors.append(actor)
            stream = queue.Queue()
            actor.listen(stream.put)
            return stream
        camera = sensor('sensor.camera.rgb', dict(image_size_x=WIDTH, image_size_y=HEIGHT, fov=90))
        radar = sensor('sensor.other.radar', dict(horizontal_fov=55, vertical_fov=12, points_per_second=12000, range=65))
        monitor = WarningMonitor()
        controller = Controller()
        first_aeb = None
        clearance = None
        stopped = False
        start = ego.get_location()
        with (out/'frames.csv').open('w', newline='') as file:
            log = csv.writer(file)
            log.writerow(['frame','time_s','mode','speed_mps','estimated_range_m','target_sensor_gap_m','ttc_s','throttle','brake','reference_bumper_gap_m'])
            for step in range(135):
                if scenario == 'follow':
                    # Repeatable slower lead moving at 2 m/s along the sampled road.
                    index = 14 + step // 5
                    lead_pose = pose(route[index])
                    next_pose = pose(route[index+1])
                    lead_pose.location += (next_pose.location-lead_pose.location)*(step % 5 / 5)
                    lead.set_transform(lead_pose)
                frame = world.tick()
                rgb = same_frame(camera, frame)
                scan = same_frame(radar, frame)
                image = np.frombuffer(rgb.raw_data, np.uint8).reshape(HEIGHT,WIDTH,4)[:,:,:3].copy()
                result = detector.predict(image, classes=[2,5,7], verbose=False)[0]
                boxes = result.boxes.xyxy.cpu().tolist()
                hits = [p for d in scan if (p := project(d.depth,d.azimuth,d.altitude)) is not None]
                estimates = associate(boxes,hits)
                distance, ttc, alarm = monitor.update(rgb.timestamp, estimates)
                speed = ego.get_velocity().length()
                mode, throttle, brake, target_gap = controller.update(speed, distance, ttc)
                ego.apply_control(carla.VehicleControl(throttle=throttle, brake=brake))
                if mode == 'AEB' and first_aeb is None:
                    first_aeb = speed
                if lead:
                    inverse = np.array(rgb.transform.get_inverse_matrix())
                    def longitudinal_vertices(actor):
                        return [(inverse @ [p.x,p.y,p.z,1])[0] for p in
                                actor.bounding_box.get_world_vertices(actor.get_transform())]
                    clearance = min(longitudinal_vertices(lead))-max(longitudinal_vertices(ego))
                log.writerow([frame,step/10,mode,speed,distance,target_gap,ttc,throttle,brake,clearance])
                for u,v,_,_ in hits:
                    if 0 <= u < WIDTH and 0 <= v < HEIGHT:
                        cv2.circle(image,(int(u),int(v)),2,(0,200,255),-1)
                for box, est in zip(boxes,estimates):
                    l,t,r,b = map(int,box)
                    cv2.rectangle(image,(l,t),(r,b),(0,220,100),2)
                    if est:
                        cv2.putText(image,f'{est[0]:.1f} m',(l,max(20,t-4)),0,.65,(0,220,100),2)
                label = f'{mode}   {speed*3.6:.1f} km/h   brake {brake:.2f}'
                cv2.putText(image,label,(20,38),0,1,(40,40,255) if alarm else (255,255,255),2)
                if not cv2.imwrite(str(out/f'{step:03}.jpg'), image):
                    raise IOError('Could not save demo frame')
                stopped = mode == 'AEB' and speed < 0.1
                if stopped or contact_frames or ego.get_location().distance(start) >= 40:
                    break
        # Advance once to receive any collision callback from the final logged tick.
        ego.apply_control(carla.VehicleControl(brake=1.0))
        world.tick()
        summary = (f'Scenario: {scenario}\nFrames logged: {step+1}\n'
                   f'First AEB speed (m/s): {first_aeb}\nStopped under AEB: {stopped}\n'
                   f'Final longitudinal bumper clearance (m): {clearance}\n'
                   f'Collision events received: {len(contact_frames)}\n')
        (out/'summary.txt').write_text(summary)
        print(out, summary, sep='\n')
    finally:
        try:
            for s in reversed(sensors):
                s.stop()
                s.destroy()
            for a in reversed(actors):
                a.destroy()
        finally:
            world.apply_settings(before)
if __name__ == '__main__':
    main()
