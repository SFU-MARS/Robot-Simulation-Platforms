import imp
from turtle import position
import sys
import numpy as np

from odp.Grid import Grid
from odp.Shapes import ShapeRectangle, Union

from odp.dynamics import DubinsCar

from odp.Plots import PlotOptions
from odp.Plots import visualize_plots

from odp.solver import HJSolver, computeSpatDerivArray

from odp.compute_trajectory import find_sign_change, compute_opt_traj, spa_deriv

import math
import os
import json


def hj_reach_avoid():

        config = {}
        with open('robot_config.json', 'r') as f:
                config = json.load(f)
                velocity = config["velocity"]
                lookback_length = config["lookback_length"]
                t_step = config["t_step"]

        if os.path.exists("plots") == False:
                os.mkdir("plots")
        
        # Step 1: Define grid
        grid_min = np.array([-1.0, -1.0, -np.pi])
        grid_max = np.array([1.0, 1.0, np.pi])
        dims = 3
        N = np.array([40, 40, 40])
        pd = [2]
        g = Grid(grid_min, grid_max, dims, N, pd)

        # Step 2: Generate initial values for grid using shape functions
        goal_min = [0.6, 0.1, -np.pi]
        goal_max = [0.8, 0.3, np.pi]
        goal = ShapeRectangle(g, goal_min, goal_max)

        obstacles  = ShapeRectangle(g, [-0.1, 0.1, -math.pi], [0.3, 0.6, math.pi])
        obstacles  = Union(obstacles, ShapeRectangle( g, [-1.0, -0.3, -math.pi], [-0.1, 0.1, math.pi]))


        # Step 3: Time length for computations
        lookback_length = lookback_length 
        t_step = t_step 
        velocity = velocity 

        small_number = 1e-5
        tau = np.arange(start=0, stop=lookback_length + small_number, step=t_step)

        # Step 4: System dynamics for computation
        # uMode set to min for reaching the target, trying to minimize the value function
        # Stick to DubinsCar 1D and use constant velocity
        car = DubinsCar(uMode="min", dMode="max", speed=velocity, wMax=config["wMax"])  # Define system

        # Step 5: Call HJSolver function
        compMethod = {"TargetSetMode": "minVOverTime"}
        result = HJSolver(car, g, [goal, obstacles], tau, compMethod, saveAllTimeSteps=True)

        # # Visualization of 3D value function
        # po = PlotOptions(do_plot=True, plot_type="set", plotDims=[0,1,2], slicesCut=[50],colorscale="Bluered", 
        #                  save_fig=False, filename="plots/3D_0_sublevel_set.png", interactive_html=True)
        # visualize_plots(result, g, po)

        # Step 6: Compute spatial derivatives of the value function
        position = np.array(config["initial_pose"])  # Initial position of the agent

        def goal_reached(position):
                in_boundsx = (np.float64(goal_min[0]) < position[0] < np.float64(goal_max[0])) or np.isclose(position[0], np.float64(goal_min[0])) or np.isclose(position[0], np.float64(goal_max[0]))
                in_boundsy = (np.float64(goal_min[1]) < position[1] < np.float64(goal_max[1])) or np.isclose(position[1], np.float64(goal_min[1])) or np.isclose(position[1], np.float64(goal_max[1]))

                return in_boundsx and in_boundsy

        optimal_controls = []
        trajectories = {}
        trajectories[0] = tuple(position)
        index = 1
        while not goal_reached(position):

                neg2pos, pos2neg = find_sign_change(g, result, position, tau)
                assert result.shape[-1] == len(tau)  # check the shape of value function

                # check the current state is in the reach-avoid set
                current_value = g.get_values(result[..., 0], list(position))
                if current_value > 0:
                        result = result - current_value

                # calculate the derivatives
                v = result[..., neg2pos] # Minh: v = result[..., neg2pos[0]]
                # print(f"The shape of the input value function v of attacker is {v.shape}. \n")
                spat_deriv_vector = spa_deriv(g.get_indices(position), v, g)      

                ctrl = car.optCtrl_inPython(spat_deriv_vector)
                print(f"Optimal control at position {position} is {ctrl}.")
                optimal_controls.append(ctrl)

                # update the position of the agent using the dynamics
                position = car.forward(ctrl_freq=1/t_step, current_state=position, u=optimal_controls[-1])
                trajectories[index] = position
                index += 1


        # Step 7: Export trajectories to a file
        with open(f"hj_trajectories_{velocity}.json", "w") as f:
                f.write(json.dumps(trajectories, indent=4))


        padding = len(trajectories) - len(optimal_controls)
        print(f"Padding optimal controls with {padding} zeros to match the length of trajectories.")
        if padding > 0:
                optimal_controls.extend([optimal_controls[-1]] * padding)
        # Step 8: Export optimal control values to a file
        with open(f"dubins_control_{velocity}.txt", "w") as f:
                for control in optimal_controls:
                        f.write(f"{control}\n")


if __name__ == "__main__":

        hj_reach_avoid()