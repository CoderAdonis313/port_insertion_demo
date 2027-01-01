# Arm positions

## Safe start

Set the sliders to this before each run of `port_demo.launch.py`.

| Joint | Angle (degrees) |
|---|---|
| `shoulder_pan_joint` | 0 |
| `shoulder_lift_joint` | -90 |
| `elbow_joint` | 90 |
| `wrist_1_joint` | -90 |
| `wrist_2_joint` | -90 |
| `wrist_3_joint` | 0 |

As a list: `[0, -90, 90, -90, -90, 0]`

1. Press Play in Isaac Sim.
2. Move `shoulder_lift` first to raise the arm, then `elbow`, then the wrists.
3. Wait until the arm stops, then launch the demo.

## Avoid

Starting with the wrist folded back: in the scene's folded pose, `wrist_2` from -136 to 180 degrees
puts the gripper into the forearm. The demo then stops with `Raise the arm with the sliders first,
touching: {'forearm_link and gripper'}`. Move to the safe start and launch again.
