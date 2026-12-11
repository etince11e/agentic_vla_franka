import sys
import time
import numpy as np
import roboticstoolbox as rtb # roboticstoolbox-python
import threading
import panda_py
from panda_py import controllers, libfranka
import pyspacemouse

spacemouse_state = None
nav_mode = None
grasp = False
release = False
home = False

def get_spacemouse_state():
    global spacemouse_state, nav_mode, grasp, release, home
    
    success = pyspacemouse.open()
    if not success:
        raise RuntimeError("Failed to open SpaceMouse")
    
    last_t = None
    while True:
        # Empty the device queue on every wake-up and keep only the newest report, so that queued
        # reports are never replayed one by one (that makes the command lag behind the hand).
        for _ in range(256):
            state = pyspacemouse.read()
            if state is None:
                break
            spacemouse_state = state
            
            if spacemouse_state.buttons[7] == 1:
                grasp = True
            if spacemouse_state.buttons[8] == 1:
                release = True
            
            if spacemouse_state.buttons[5] == 1:
                home = True
            
            if state.t == last_t:
                break                  # no new report: the queue is empty
            last_t = state.t
        time.sleep(0.001)

def gripper_thread(gripper):
    global grasp, release
    
    while True:
        if grasp:
          gripper.grasp(0.00, 0.08, 60.0, 0.05, 0.05)
          grasp = False
        elif release:
          gripper.move(0.08, 0.12)
          release = False
        time.sleep(0.01)
          
def home_thread(panda):
    global home
    while True:
        if home:
            panda.move_to_start()
            panda.start_controller(ctrl)
            home = False
        time.sleep(0.01)
    
if __name__ == '__main__':
  if len(sys.argv) < 2:
    raise RuntimeError(f'Usage: python {sys.argv[0]} <robot-hostname>')

  # Initialize robot hardware and controller
  ctrl = controllers.IntegratedVelocity(stiffness=np.array([600., 600., 600., 600., 250., 150., 50.]), damping=np.array([50., 50., 50., 20., 20., 20., 10.]))
  panda = panda_py.Panda(sys.argv[1])
  
  panda.move_to_start()
  panda.start_controller(ctrl)
  gripper = libfranka.Gripper(sys.argv[1])

  # let the SpaceMouse thread take over from the busy control loop within 0.5 ms instead of 5 ms
  sys.setswitchinterval(0.0005)
  
  # start the spacemouse thread
  spacemouse_thread = threading.Thread(target=get_spacemouse_state)
  spacemouse_thread.daemon = True
  spacemouse_thread.start()
  
  # start the gripper thread
  gripper_thread = threading.Thread(target=gripper_thread, args=(gripper,))
  gripper_thread.daemon = True
  gripper_thread.start()
  
  home_thread = threading.Thread(target=home_thread, args=(panda,))
  home_thread.daemon = True
  home_thread.start()
  
  panda_rtb = rtb.models.Panda()
  
  velocity_scaling = 0.10

    
  with panda.create_context(frequency=1000) as ctx:
    while ctx.ok():
      
      J = panda_rtb.jacob0(panda.q)
  
      cartesian_velocity = np.zeros(6)
      cartesian_velocity[1] = -spacemouse_state.x * velocity_scaling
      cartesian_velocity[0] = spacemouse_state.y * velocity_scaling
      cartesian_velocity[2] = spacemouse_state.z * velocity_scaling
      
      cartesian_velocity[3] = spacemouse_state.roll * 0.3
      cartesian_velocity[4] = spacemouse_state.pitch * 0.3
      cartesian_velocity[-1] = -spacemouse_state.yaw * 0.5
      
      #print(f"Cartesian velocity: {cartesian_velocity}")
      vel = np.linalg.pinv(J) @ cartesian_velocity

      # print(panda.get_state().q)
    
      ctrl.set_control(vel)
      