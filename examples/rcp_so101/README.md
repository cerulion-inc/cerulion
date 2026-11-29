# rcp_so101

Experimental: not in any release; build from source.

One SO-101 arm on a kitchen table, simulated by MuJoCo 4.0.1, as a Cerulion
workspace. The setup, run and replay steps follow.

## SO-101 driver

The driver holds the first measured pose. A `move_joints` command ramps each
named joint from its measured position at the requested speed, using the
simulation timestamps in `/so101/world/joint_state`. Other joints keep their
setpoints. Once every ramp reaches its target, the driver reports completion
if the commanded joints are within 0.02 rad of their targets, or every joint
is below 0.02 rad/s for five consecutive samples. The second rule lets a
gripper finish closing against an object. The outcome reports the measured
final position for each commanded joint.

`hold` and `estop` freeze the joints at the latest measured pose and preempt
the active move, even if the command names an older generation. An e-stop
rejects further moves until a clear names its current generation. If either
input loses a frame or a command cannot be read, the driver freezes, latches
a new generation, and requires a clear from a later input batch. An
unreadable command with a recoverable call ID gets a `command_unreadable`
rejection. Malformed joint state is ignored; every sample must include one
position, velocity and effort per joint.
Observations carry the measured joints and latch state every fifth sample
and on state changes.

With the World set up, build both nodes and start a local run:

```bash
cerulion node build mujoco_world
cerulion node build so101_driver
cerulion graph run sim --local
```

With no Endpoint publishing commands, start
`cerulion topic echo --local /so101/rcp/outcome` in another terminal. Then send
one move:

```bash
cerulion topic pub --local /so101/rcp/command std_msgs/String \
  '{"data":"{\"call_id\":1,\"tool\":\"move_joints\",\"args\":{\"targets\":{\"shoulder_pan\":{\"position\":0.35,\"speed\":0.5}},\"stop_generation\":0}}"}'
```

For replay, start `cerulion graph run sim --local --record` with a command
publisher present when the recorder opens the bag, so the bag includes
`/so101/rcp/command`. If the publisher creates that service before the graph,
set its iceoryx2 `subscriber-max-borrowed-samples` to at least 3. Send the move
after the first observation. Stop the graph and verify the printed bag path
with `cerulion bag play <bag> --resim all --verify`. The comparison checks
the driver's outcome, observation and joint target frames.
