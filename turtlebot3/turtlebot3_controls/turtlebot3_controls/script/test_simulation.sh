
conda activate odp &> /dev/null
python3 reach_avoid.py


SCRIPTS_DIR=$(pwd)

cd ../../../ &> /dev/null
export TURTLEBOT3_MODEL=burger &> /dev/null
source install/setup.bash &> /dev/null
ros2 run turtlebot3_controls controls_keyboard 

cd $SCRIPTS_DIR 
ls
python3 plot_trajectories.py







