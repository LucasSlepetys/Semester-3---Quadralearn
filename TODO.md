1. Integration test with a mock camera interface
- create a mock camera interface which will mimic
the real camera's functionality: it detects boundaries and the goal(s) in a given distance range, and outputs the corresponding 
PointCloud and GoalObservation data at a certain rate.
- create a configurable 2D testing area inside MatPlotLib, which
will be of a certain xy size
    - the size should be configurable by the user
    - the area should be bounded by the red boundary on the edges
    - it should contain one (or more) goals; each goal should be described by a real ArUco ID, and the position inside the area, the user can configure the number of goals/markers, which marker has which ID, and where it will be located in the area
    - it should be able to contain a number of obstacles (slim, rectangular walls), which have configurable sizes, positon and orientation inside the area
    - it should visualize the robot inside the 2D area, but in this case, the window will be in world frame, and the robot will move around inside it, but the points (obstacles, boundaries, goals) the robot sees will be shown with respect to the robot's frame, since the pointCloud and GoalObservation are with respect to the robot's frame
    - the robot should have configurable size, position and orientation that it gets placed at, at the start of the test
- the user should be able to configure the robot's motion limits
- the user should be able to test all tasks (including teleoperation) inside the digital 2D test area.
- the 2D plot HUD should contain debugging varibles/messages while the robot is operating
- the user should be able to change stop/start/change the task of the robot through a terminal/or using buttons in the HUD/GUI

- create a mock lidar interface which will act as the lidar in real life
    - configured position relative to the robot
    - rotating at a certain angular rate
    - taking and reporting measurements at a certain rate
    - valid measurement distances (min, max detectable)
    - the interface should have an internal buffer that gets drained each time those points are read, and passed to obstacle memory (this mimicks the actual lidar interface)
    - since there is no lidar interface yet (and it's going to be placed on the esp32, in c code either way)

- the user can configure whether odometry shifting is used, as well as other parameters regarding obstacle memory
- all configuration classes that will be used/edited should be withing the main file, which the user runs, that way the user has complete view of what parameters are currently being used in each module, when the program starts
- the program should not import any modules/libraries that are only available on the RPi, the aim is to create an integration test that will test the combination of all other modules, and that can be run locally on the PC