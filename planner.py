
from mapUtilities import *
from a_star import *

POINT_PLANNER=0; TRAJECTORY_PLANNER=1

class planner:
    def __init__(self, type_, mapName="room", heuristic="euclidean", loggerName="astarWaypoints.csv"):

        self.type=type_
        self.mapName=mapName
        self.heuristic=heuristic
        self.path_logger = Logger(loggerName, ["x", "y"])

    
    def plan(self, startPose, endPose):
        
        if self.type==POINT_PLANNER:
            return self.point_planner(endPose)
        
        elif self.type==TRAJECTORY_PLANNER:
            self.costMap=None
            self.initTrajectoryPlanner()
            return self.trajectory_planner(startPose, endPose)


    def point_planner(self, endPose):
        return endPose

    def initTrajectoryPlanner(self):


        # TODO PART 5 Create the cost-map, the laser_sig is 
        # the standard deviation for the gausiian for which
        # the mean is located on the occupant grid. 

        # this is the buffer distance around walls
        # d_buffer = 0.668 laser_sig
        # d_buffer = 0.35 m
        self.m_utilites=mapManipulator(self.mapName, laser_sig=0.35)
            
        self.costMap=self.m_utilites.make_likelihood_field()
        

    def trajectory_planner(self, startPoseCart, endPoseCart):


        # This is to convert the cartesian coordinates into the 
        # the pixel coordinates of the map image, remmember,
        # the cost-map is in pixels. You can by the way, convert the pixels
        # to the cartesian coordinates and work by that index, the a_star finds
        # the path regardless. 
        startPose=self.m_utilites.position_2_cell(startPoseCart)
        endPose=self.m_utilites.position_2_cell(endPoseCart)
        
        # TODO PART 5 convert the cell pixels into the cartesian coordinates
        cell_path = search(self.costMap, startPose, endPose, heuristic=self.heuristic)

        # Translate every (row, col) pixel index back into continuous [x, y] world
        # coordinates in meters:
        # 1. cell_2_position(cell) scales by map resolution, un-flips the vertical
        #    image axis, and adds the map origin from room.yaml.
        # 2. Inner list(...) converts each returned (x, y) tuple into an [x, y] list.
        # 3. Outer list(map(...)) evaluates the lazy map iterator into a concrete
        #    list of waypoints [[x0, y0], [x1, y1], ...] so decisions.py can index it.
        Path = list(map(lambda cell: list(self.m_utilites.cell_2_position(cell)), cell_path))

        if Path:
            for wp in Path:
                self.path_logger.log_values([wp[0], wp[1]])


        # TODO PART 5 return the path as list of [x,y]
        return Path

if __name__=="__main__":

    m_utilites=mapManipulator()
    
    map_likelihood=m_utilites.make_likelihood_field()

    # you can use this part of the code to test your 
    # search algorithm regardless of the ros2 hassles
    
