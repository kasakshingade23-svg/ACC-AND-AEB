from controller import Controller
from fusion import WarningMonitor

c = Controller()
assert c.update(0,None,None)[:3] == ('CRUISE',.75,0)
assert c.update(8,None,None)[2] > 0
assert c.update(5,8,5)[2] > 0
assert c.update(5,None,None)[0] == 'TARGET LOST'
assert c.update(7,10,1.4)[:3] == ('AEB',0,1)
assert c.update(0,None,None)[:3] == ('AEB',0,1)
# Close the loop with an idealized one-dimensional plant and a fixed obstacle.
c, monitor = Controller(), WarningMonitor()
speed, gap = 9., 13.
for tick in range(100):
    distance, ttc, _ = monitor.update(tick/10, [(gap,0)])
    mode, throttle, brake, _ = c.update(speed,distance,ttc)
    new_speed = max(0,speed + (3*throttle-8*brake)*0.1)
    gap -= (speed+new_speed)*0.05
    speed = new_speed
assert c.emergency and speed == 0 and gap > 0
print('PASS: cruise, follow, target loss, emergency override, hold and synthetic stop.')
