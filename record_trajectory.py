import time
import panda_py
from panda_py import controllers
import python_tools_utils
import numpy as np
import roboticstoolbox as rtb # roboticstoolbox-python
import pandas as pd

hostname = '172.16.0.2'
to_replay = True
to_save = False
output_path = ''

if __name__ == '__main__':

    panda = panda_py.Panda(hostname)

    panda.move_to_start()

    try:
        user_input = input("Please enter a number of seconds to record for: ")
        user_integer = int(user_input)
    except ValueError:
        print("Error: Please enter a valid integer number. Defaulting to 10 seconds.")
        user_integer = 10

    input(f'Next, teach a trajectory for {user_integer} seconds. Press enter to begin.')
    time.sleep(5)
    panda.teaching_mode(True)
    panda.enable_logging(user_integer * 1000)
    time.sleep(user_integer)
    panda.teaching_mode(False)

    if to_replay:
        q = panda.get_log()['q']
        dq = panda.get_log()['dq']

        input('Press enter to go back to first position')
        time.sleep(1)
        panda.move_to_joint_position(q[0])
        input('Press enter to replay trajectory')
        time.sleep(1)

        i = 0
        ctrl = controllers.JointPosition()
        panda.start_controller(ctrl)
        with panda.create_context(frequency=1000, max_runtime=user_integer) as ctx:
            while ctx.ok():
                ctrl.set_control(q[i], dq[i])
                i += 1

    if to_save:

        # Convert the list to a NumPy array
        positions = panda.get_log()['q']
        joint_positions_array = np.array(positions)
        print(f'Waypoints: {len(joint_positions_array)}')

        # Filter stuck positions, change threshold if desired
        joint_positions_array = python_tools_utils.filter_stuck_positions(joint_positions_array, threshold=0.0001)
        print(f'Waypoints filtered: {len(joint_positions_array)}')

        # Create roboticstoolbox model
        robot = rtb.models.Panda()

        # Initialize empty numpy arrays
        cartesian_positions = np.empty((len(joint_positions_array), 3))
        normals = np.empty((len(joint_positions_array), 3))
        quaternions = np.empty((len(joint_positions_array), 4))

        for i in range(len(joint_positions_array)):
            if i % 100 == 0:
                print(i)
            # Perform forward kinematics
            q_vec = joint_positions_array[i, :]
            fkine_res = robot.fkine(q_vec)

            # Extract data, fix roboticstoolbox gripper dislocation
            cartesian_positions[i] = fkine_res.t
            cartesian_positions[i] = - fkine_res.R[:, 2] * 0.1034 + cartesian_positions[i]

            # Calculate quaternion
            quaternions[i] = python_tools_utils.rotation_matrix_to_quaternion(fkine_res.R)

        # Save data into .csv file in format: [cartesian positions,  quaternions]
        header = ['x', 'y', 'z', 'qx', 'qy', 'qz', 'qw']
        pos_norms = np.concatenate((cartesian_positions, quaternions), 1)
        positions_normals_df = pd.DataFrame(pos_norms, columns=header)
        positions_normals_df.to_csv(output_path, index=False)
