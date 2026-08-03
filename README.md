This project is for vacuum robot navigation with vision-semantic goal.In this folder,this system is running with ROS system
/robot_sim are files about the simulation environment and robot model with shape,collision,sensing.
under /robot_sim dictionary :
/src is where the source codes are.
/src/robot_sim/launch is the launch file and to start the function nodes,/robot.launch is to start robot model,/env_robot.launch is to start robot with a sim-environment,/sensor.launch is to start robot sensors with rviz.
TO using this model,
make sure you has ros-noetic and start with inputing 
roslaunch robot_sim env_robot.launch

/seg_ws is the folder with the semantic images segmenting.
/seg_ws/src is where source codes are,
/seg_ws/src/deeplabv3_segmentation are the codes for semantic images segment and navigation-goal publishing.
IN /scripts are the codes ,
the deeplabv3_segementation_adk.py is the codes for dividing the images robot get into semantic labels and combining the cloudpoint with the colourful semantic cloudpoints
the pubulishnavgoal.py is the codes for a divided pointcloud to finding the clustering labeld points with inputing class label number and output a goal coordinates.
the subgoal.py is the codes to processing the goal from the pubulishnavgoal.py to 2-dimension coord and pass it to the navigation-system to movebase mode in /robot_sim

/seg_ws/src/navigation are the codes for robot navigation and moving control.
/seg_ws/src/navigation/launch are the files to launch the moving and slamming node.
movebase_node.launch is the file to get the  goal and planning the path for robot and getting to the goal

TO run this part
inputing these codes in your terminal:
roslaunch deeplabv3_segmentation pmapmake.launch
#this is launch the node for segmentaion
#and run the robot a roll to get all semantic information
rosrun deeplabv3_segmentation pubulishnavgoal.py
#and there will be a chatting win ,input the class number you want,there will be a coord output
rosrun deeplabv3_segmentation subgoal.py
#pass the goal to moving node

roslaunch navigation nav_final.launch 
#get the robot to the goal with path-planning

more details and technique routes,please referring to the EE5003-Exploring Embodied Intelligence in Advancing Interaction and Adaptive.pptx
