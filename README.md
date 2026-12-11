# Adaptive Cruise Control and AEB
Independent CARLA portfolio project. Extract all files into one directory. In the Python 3.10 environment from the radar-camera project, run python check.py. This checks controller logic and a synthetic stop. Start a dedicated empty CARLA server in Town10HD_Opt on localhost:2000. Close other synchronous tick clients. The live script uses the same carla, ultralytics, numpy and opencv-python packages as the previous demo. Copy yolov8n.pt here to reuse downloaded weights.

Run each scenario separately:
    py -3.10 demo.py cruise
    py -3.10 demo.py follow
    py -3.10 demo.py aeb

Cruise accelerates toward 7 m/s. Follow introduces a scripted 2 m/s vehicle. The target sensor range is 3 m plus 1.5 seconds times ego speed. AEB starts the physics-enabled ego at 9 m/s toward a stationary vehicle. TTC below 1.9 seconds or range below 3 m triggers full braking above 1 m/s. AEB remains latched for the run. Settings are experimental simulation values. Other than the initial AEB speed, ego motion follows CARLA physics and control inputs. Once a prior target disappears the controller brakes until detection resumes. A straight segment and clear spawn points are required.

Outputs are stored in runs/scenario/timestamp. Watch the numbered images, inspect frames.csv, and read summary.txt. Commands logged on each row affect the following simulation tick. For cruise, report final speed and setpoint error. For follow, compare estimated_range_m with target_sensor_gap_m on FOLLOW rows and report tracking coverage. For AEB, verify full brake, speed falling below 0.1 m/s, positive final bumper clearance and zero collision events. Sensor range and bumper clearance use different reference points. A run ending at its time or road limit may be incomplete. Only quote live metrics after inspecting the recorded run. These short straight-road scenarios do not establish real-road performance.
