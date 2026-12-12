"""Minimal controller interface example. Replace with your own controller.

This damping controller demonstrates the API; it does not balance or solve tasks.
The action is a native joint-effort vector in observation['joint_names'] order.
"""
import numpy as np

def act(observation):
    return -0.2 * np.asarray(observation['joint_velocities'])
