import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/tsn0w/Documents/robotics/robotics-course-HW/assignments/hw02/my_solution/route_planner/install/route_planner'
