"""Live-to-sim identification of the SpiRob MuJoCo model.

Reads recorded Lab campaigns (never the robot), replays the measured cable lengths in
batched MuJoCo-Warp rollouts and adjusts the XML parameters with CMA-ES until the
simulated landmarks match the measured ones. See README.md in this folder.
"""
__version__ = '0.1.0'
