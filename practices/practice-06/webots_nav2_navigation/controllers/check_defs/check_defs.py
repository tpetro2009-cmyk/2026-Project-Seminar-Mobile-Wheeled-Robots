from controller import Supervisor

supervisor = Supervisor()

for name in ['OBSTACLE_10', 'OBSTACLE_01', 'TURTLEBOT']:
    node = supervisor.getFromDef(name)
    print(name, 'FOUND' if node else 'NOT FOUND')
    if node:
        print('  ID:', node.getId())
        print('  TYPE:', node.getTypeName())
