import pybullet as p
import time
import pybullet_data
import math
physicsClient = p.connect(p.GUI)#or p.DIRECT for non-graphical version
p.setAdditionalSearchPath(pybullet_data.getDataPath()) #optionally
p.setGravity(0,0,-10)

p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
p.configureDebugVisualizer(p.COV_ENABLE_TINY_RENDERER, 0)
p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 0)

def get_ray(mouse_x, mouse_y):
    width, height, _, _, _, camForward, horizon, vertical, _, _, dist, camTarget = \
        p.getDebugVisualizerCamera()
    cam_pos = [camTarget[i] - dist * camForward[i] for i in range(3)]
    far = 10000
    ray_fwd = [camTarget[i] - cam_pos[i] for i in range(3)]
    inv_len = far / math.sqrt(sum(v**2 for v in ray_fwd))
    ray_fwd = [v * inv_len for v in ray_fwd]
    dHor = [v / width  for v in horizon]
    dVer = [v / height for v in vertical]
    ray_to = [
        cam_pos[0] + ray_fwd[0] - 0.5*horizon[0] + 0.5*vertical[0]
            + mouse_x*dHor[0] - mouse_y*dVer[0],
        cam_pos[1] + ray_fwd[1] - 0.5*horizon[1] + 0.5*vertical[1]
            + mouse_x*dHor[1] - mouse_y*dVer[1],
        cam_pos[2] + ray_fwd[2] - 0.5*horizon[2] + 0.5*vertical[2]
            + mouse_x*dHor[2] - mouse_y*dVer[2],
    ]
    return cam_pos, ray_to


planeId = p.loadURDF("plane.urdf")
startPos = [0,0,1]
startOrientation = p.getQuaternionFromEuler([0,0,0])
boxId = p.loadURDF("r2d2.urdf",startPos, startOrientation)
#set the center of mass frame (loadURDF sets base link frame) startPos/Ornp.resetBasePositionAndOrientation(boxId, startPos, startOrientation)
# p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0)
# p.configureDebugVisualizer(p.COV_ENABLE_PLANAR_REFLECTION, 1)
p.setTimeStep(1. / 240.)
p.setRealTimeSimulation(1)

for i in range (10000):
    
    time.sleep(1. / 240.) 
cubePos, cubeOrn = p.getBasePositionAndOrientation(boxId)
print(cubePos,cubeOrn)
p.disconnect()
