import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/alex/f1tenth_workspace/src/f1tenth_gym_ros/install/f1tenth_gym_ros'
