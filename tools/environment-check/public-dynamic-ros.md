# Public dynamic ROS / Gazebo bridge check

Run in the sourced DUK Jazzy/Harmonic simulation image. Use a **fresh**
output filename; the tool refuses to overwrite a previous run.

```sh
source /opt/ros/jazzy/setup.bash
mkdir -p .local/simulation
python tools/environment-check/smoke-public-dynamic-ros.py --out .local/simulation/public-dynamic-ros.json
```

This starts the existing public MIT four-bar unanchored under gravity, with
the native detach/attach and bounded internal joint command from the public
floating test. A one-way `ros_gz_bridge` in the same local Gazebo partition
publishes `/tf` and `/clock` into a separate localhost ROS domain. The
observer independently subscribes to both world-specific native topics
and both ROS outputs. Simulation starts only after live zero clocks and
unique, typed publisher discovery on **both** sides, and both native readers
(the bridge and independent observer) on each input topic before driving. The check revalidates
discovery during sampling and after the original native control finishes.
It does not authenticate sender identity for every packet.

For each of 40 source instants (10–400 ms at 10 ms spacing), require both
clock readings, one complete native pose packet and one complete ROS TF
message. Require all 8 named edges (world→model plus model→7 links), and
compare all seven numerical translation/quaternion components directly.
The bridge copies doubles; there is no nearest-time or sign/equaternion
normalization in this pass condition. The ROS state must independently
exhibit a sustained world-frame base drop and relative hinge motion.
The benchmark checks what arrived on the bridge, **not** two independent
physical measurements. Host/transport latency, real sensors, robot balance,
ground contact, private robot geometry, and hardware accuracy are not tested.

Jazzy's [TF converter](https://github.com/gazebosim/ros_gz/blob/018ed089f94383b03c5de13913ab133a927e7796/ros_gz_bridge/src/convert/tf2_msgs.cpp)
iterates over individual Gazebo poses. [TransformStamped](https://github.com/gazebosim/ros_gz/blob/018ed089f94383b03c5de13913ab133a927e7796/ros_gz_bridge/src/convert/geometry_msgs.cpp)
uses each pose’s own metadata; the [frame-name converter](https://github.com/gazebosim/ros_gz/blob/018ed089f94383b03c5de13913ab133a927e7796/ros_gz_bridge/src/convert/utils.cpp)
maps `::` to `/`. [Clock](https://github.com/gazebosim/ros_gz/blob/018ed089f94383b03c5de13913ab133a927e7796/ros_gz_bridge/src/convert/rosgraph_msgs.cpp)
copies the native `sim` field, not real or system time.
