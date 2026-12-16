from controller import Supervisor

supervisor = Supervisor()

print('SUPERVISOR CREATED', flush=True)

robot = supervisor.getFromDef('TURTLEBOT')
obstacle_10 = supervisor.getFromDef('OBSTACLE_10')
obstacle_01 = supervisor.getFromDef('OBSTACLE_01')

print('TURTLEBOT:', robot is not None, flush=True)
print('OBSTACLE_10:', obstacle_10 is not None, flush=True)
print('OBSTACLE_01:', obstacle_01 is not None, flush=True)

if robot is None:
    raise RuntimeError('TURTLEBOT not found')

if obstacle_10 is None or obstacle_01 is None:
    raise RuntimeError('Obstacles not found')

print('OBJECTS FOUND', flush=True)

while supervisor.step(32) != -1:
    print('SUPERVISOR STEP OK', flush=True)
    break