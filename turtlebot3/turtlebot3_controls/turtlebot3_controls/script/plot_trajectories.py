import os
import json
import math
# Plot both recorded trajectories in the XY plane. The slider selects the
# integer timestep stored as each JSON key and reveals each path up to it.
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
from matplotlib.widgets import Slider


def load_trajectory(filename):
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), filename)
    print(path)
    with open(path, 'r') as trajectory_file:
        raw_trajectory = json.load(trajectory_file)
    return {
        int(step): point
        for step, point in raw_trajectory.items()
    }


def load_controls(velocity):
    path = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        f'dubins_control_{velocity}.txt',
    )
    with open(path, 'r') as control_file:
        return [float(line.strip()) for line in control_file if line.strip()]


def plot_trajectories_with_slider(velocity):
    hj_trajectory = load_trajectory(f'hj_trajectories_{velocity}.json')
    robot_trajectory = load_trajectory(f'robot_gz_trajectory_{velocity}.json')
    angular_controls = load_controls(velocity)
    
    all_steps = sorted(set(hj_trajectory) | set(robot_trajectory))
    if not all_steps:
        raise ValueError('No trajectory samples were found.')

    fig = plt.figure(figsize=(14, 7))
    ax = fig.add_subplot(1, 2, 1)
    heading_ax = fig.add_subplot(1, 2, 2, projection='polar')
    fig.subplots_adjust(bottom=0.18)
    ax.set_xlabel('x position (m)')
    ax.set_ylabel('y position (m)')
    ax.set_title('HJ and Gazebo trajectories — timestep 0')
    ax.grid(True, alpha=0.3)
    ax.set_aspect('equal', adjustable='box')

    # set_data() does not autoscale the axes, so establish limits from both
    # full trajectories and the fixed start/goal annotations.
    # all_points = list(hj_trajectory.values()) + list(robot_trajectory.values())
    start_position = (-0.8, -0.8)
    start_radius = 0.2
    goal_min = (0.6, 0.1)
    goal_max = (0.8, 0.3)
    obstacles = [
        # Normalize the listed endpoint pairs so each patch uses lower bounds.
        {'name': 'Obstacle', 'x_bounds': (-0.1, 0.3), 'y_bounds': (0.1, 0.6)},
        {'name': 'Wall', 'x_bounds': (-1.0, -0.1), 'y_bounds': (-0.3, 0.1)},
    ]
    ax.set_xlim(-1, 1)
    ax.set_ylim(-1, 1)

    heading_ax.set_title('Robot headings on unit circle', pad=20)
    heading_ax.set_ylim(0, 1.1)
    heading_ax.set_xticks([
        0,
        math.pi / 2,
        math.pi,
        3 * math.pi / 2,
    ])
    heading_ax.set_xticklabels(['0', r'$\pi/2$', r'$\pi$', r'$-\pi/2$'])
    heading_ax.set_yticks([1])
    heading_ax.set_yticklabels(['1'])
    heading_ax.set_rlabel_position(135)

    hj_line, = ax.plot([], [], '-o', color='tab:blue', label='HJ trajectory', markersize=4)
    robot_line, = ax.plot([], [], '-s', color='tab:orange', label='Gazebo robot trajectory', markersize=4)
    hj_point, = ax.plot([], [], 'o', color='navy', markersize=10, label='HJ current position')
    robot_point, = ax.plot([], [], 's', color='darkred', markersize=10, label='Gazebo current position')
    heading_length = 0.18
    hj_heading = ax.annotate(
        '', xy=(0, 0), xytext=(0, 0),
        arrowprops={'arrowstyle': '-|>', 'color': 'navy', 'lw': 2},
    )
    robot_heading = ax.annotate(
        '', xy=(0, 0), xytext=(0, 0),
        arrowprops={'arrowstyle': '-|>', 'color': 'darkred', 'lw': 2},
    )
    hj_heading.set_visible(False)
    robot_heading.set_visible(False)
    hj_heading_ray, = heading_ax.plot([], [], color='navy', linewidth=2, label='HJ yaw')
    robot_heading_ray, = heading_ax.plot([], [], color='darkred', linewidth=2, label='Gazebo yaw')
    hj_heading_dot, = heading_ax.plot([], [], 'o', color='navy', markersize=8)
    robot_heading_dot, = heading_ax.plot([], [], 'o', color='darkred', markersize=8)
    heading_ax.plot([], [], color='darkorange', linewidth=2.5,
                    label='Angular velocity direction')
    control_tangent = heading_ax.annotate(
        '', xy=(0, 1), xytext=(0, 1),
        arrowprops={'arrowstyle': '-|>', 'color': 'darkorange', 'lw': 2.5},
        annotation_clip=False,
    )
    hj_control_tangent = heading_ax.annotate(
        '', xy=(0, 1), xytext=(0, 1),
        arrowprops={'arrowstyle': '-|>', 'color': 'darkorange', 'lw': 2.5},
        annotation_clip=False,
    )
    control_tangent.set_visible(False)
    hj_control_tangent.set_visible(False)
    heading_ax.legend(loc='center', bbox_to_anchor=(0.5, -0.2))
    ax.add_patch(Circle(
        start_position,
        start_radius,
        facecolor='blue',
        edgecolor='blue',
        alpha=0.35,
        linewidth=2,
        label='Start (radius 0.2)',
    ))
    ax.add_patch(Rectangle(
        goal_min,
        goal_max[0] - goal_min[0],
        goal_max[1] - goal_min[1],
        facecolor='green',
        edgecolor='green',
        alpha=0.2,
        linewidth=2,
        label='Goal region',
    ))
    for obstacle in obstacles:
        x_min, x_max = obstacle['x_bounds']
        y_min, y_max = obstacle['y_bounds']
        ax.add_patch(Rectangle(
            (x_min, y_min),
            x_max - x_min,
            y_max - y_min,
            facecolor='red',
            edgecolor='red',
            alpha=0.35,
            linewidth=2,
            label=obstacle['name'],
        ))
    ax.legend(
        handles=[hj_point, robot_point],
        labels=['HJ current position', 'Gazebo current position'],
        loc='upper left',
    )

    slider_ax = fig.add_axes([0.16, 0.06, 0.68, 0.04])
    timestep_slider = Slider(
        slider_ax,
        'Timestep',
        valmin=all_steps[0],
        valmax=all_steps[-1],
        valinit=all_steps[0],
        valstep=1,
    )

    def update_plot(selected_step):
        step = int(selected_step)

        def update_heading(arrow, state, yaw_index):
            if len(state) <= yaw_index:
                arrow.set_visible(False)
                return
            x, y = state[:2]
            yaw = state[yaw_index]
            arrow.xy = (
                x + heading_length * math.cos(yaw),
                y + heading_length * math.sin(yaw),
            )
            arrow.set_position((x, y))
            arrow.set_visible(True)

        def update_unit_heading(ray, dot, state, yaw_index):
            if len(state) <= yaw_index:
                ray.set_data([], [])
                dot.set_data([], [])
                return
            yaw = state[yaw_index]
            ray.set_data([yaw, yaw], [0, 1])
            dot.set_data([yaw], [1])

        def update_control_tangent(arrow, state, step):
            if len(state) <= 2 or not angular_controls:
                arrow.set_visible(False)
                return

            yaw = state[2]
            control_index = min(step, len(angular_controls) - 1)
            angular_velocity = angular_controls[control_index]
            if math.isclose(angular_velocity, 0.0, abs_tol=1e-12):
                arrow.set_visible(False)
                return

            # A positive angular velocity points counter-clockwise; negative
            # points clockwise. Place the vector tail on the unit-circle tip.
            direction = 1.0 if angular_velocity > 0 else -1.0
            tangent_length = 0.2
            tip_x = math.cos(yaw)
            tip_y = math.sin(yaw)
            end_x = tip_x - direction * tangent_length * math.sin(yaw)
            end_y = tip_y + direction * tangent_length * math.cos(yaw)
            end_angle = math.atan2(end_y, end_x)
            end_radius = math.hypot(end_x, end_y)
            arrow.xy = (end_angle, end_radius)
            arrow.set_position((yaw, 1.0))
            arrow.set_visible(True)

        hj_history = [hj_trajectory[key] for key in sorted(hj_trajectory) if key <= step]
        robot_history = [robot_trajectory[key] for key in sorted(robot_trajectory) if key <= step]
        hj_line.set_data([point[0] for point in hj_history], [point[1] for point in hj_history])
        robot_line.set_data([point[0] for point in robot_history], [point[1] for point in robot_history])

        if step in hj_trajectory:
            hj_state = hj_trajectory[step]
            x, y = hj_state[:2]
            hj_point.set_data([x], [y])
            update_heading(hj_heading, hj_state, 2)
            update_unit_heading(hj_heading_ray, hj_heading_dot, hj_state, 2)
            update_control_tangent(hj_control_tangent, hj_state, step)
            
        else:
            hj_point.set_data([], [])
            hj_heading.set_visible(False)
            update_unit_heading(hj_heading_ray, hj_heading_dot, [], 2)
            hj_control_tangent.set_visible(False)

        if step in robot_trajectory:
            robot_state = robot_trajectory[step]
            x, y = robot_state[:2]
            robot_point.set_data([x], [y])
            update_heading(robot_heading, robot_state, 2)
            update_unit_heading(robot_heading_ray, robot_heading_dot, robot_state, 2)
            update_control_tangent(control_tangent, robot_state, step)
        else:
            robot_point.set_data([], [])
            robot_heading.set_visible(False)
            update_unit_heading(robot_heading_ray, robot_heading_dot, [], 2)
            control_tangent.set_visible(False)

        ax.set_title(f'Robot Simulation @ {velocity}m/s — timestep {step}')
        fig.canvas.draw_idle()

    timestep_slider.on_changed(update_plot)
    update_plot(all_steps[0])

    # Save the initial view as a static preview; use the interactive window
    # to move the slider through the recorded timesteps.
    output_path = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        'trajectory_comparison.png',
    )
    fig.savefig(output_path, dpi=150)
    print(f'Saved static preview to {output_path}')
    plt.show()

if __name__ == '__main__':

    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'robot_config.json'), 'r') as config_file:
        config = json.load(config_file)

    plot_trajectories_with_slider(config.get('velocity'))

