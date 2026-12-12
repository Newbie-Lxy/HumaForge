"""Interface example, not a task-solving controller."""
import numpy as np
def act(observation):
    return np.zeros(len(observation['joint_names']), dtype=np.float32)
