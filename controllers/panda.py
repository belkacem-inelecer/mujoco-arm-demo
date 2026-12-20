"""Eight-second inspection cycle with smooth approach, dwell and retreat."""
import mujoco

DWELL = 3.5
PERIOD = 8.0


def initialize(model, data):
    """
    - Reset the Panda to its saved home pose.
    - Update body and camera positions before the first step.
    """
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)


def control(data):
    """
    - Use simulation time to approach, pause, and retreat.
    - Set three joint targets to keep the wrist camera pointing down.
    """
    phase = data.time % PERIOD
    u = min(1., phase / 3, (PERIOD - phase) / 3)
    blend = u**3 * (10 - 15*u + 6*u*u)
    # Keep the optical axis vertical while lowering the hand.
    data.actuator("actuator2").ctrl[0] = .15 * blend
    data.actuator("actuator4").ctrl[0] = -1.57079 - .36 * blend
    data.actuator("actuator6").ctrl[0] = 1.57079 + .51 * blend
