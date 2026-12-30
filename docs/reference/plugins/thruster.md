# Thruster

## Thruster command

What a vehicle's Thruster plugins expect, with `gz-maritime-thruster-system`
in normalized mode (`<use_normalized_cmd>true</use_normalized_cmd>`).

| Topic | Type | Meaning |
|---|---|---|
| `/<name>/motor_<side>/cmd` | `gz.msgs.Double` (`std_msgs/msg/Float64` over the bridge) | A fraction of full thrust in [-1, 1]: 1 is `<max_thrust_cmd>` ahead, -1 is `<min_thrust_cmd>` astern, 0 stops. Latches. |
| `/<name>/motor_<side>/cmd/ang_vel` | `gz.msgs.Double` | Propeller speed [rad/s]. |

## Thruster parameters

A vehicle loads the plugin once per propeller:

```xml
<plugin filename="gz-maritime-thruster-system"
        name="gz::sim::maritime::Thruster">
  <joint_name>motor_port_joint</joint_name>
  <namespace></namespace>
  <topic>custom_usv/motor_port/cmd</topic>
  <use_normalized_cmd>true</use_normalized_cmd>
  <velocity_control>true</velocity_control>
  <max_thrust_cmd>20.0</max_thrust_cmd>
  <min_thrust_cmd>-15.0</min_thrust_cmd>
</plugin>
```

- `<joint_name>` is the joint the propeller turns on.
- `<namespace>` is put in front of `<topic>`, and defaults to the model's name. It is empty here because the topic already has the name.
- `<use_normalized_cmd>` takes the command as a fraction of full thrust instead of a force.
- `<max_thrust_cmd>` and `<min_thrust_cmd>` are full thrust ahead and astern.
- `<thrust_coefficient>`, `<propeller_diameter>` and `<fluid_density>` relate the thrust to the propeller's speed. Set them for your propeller, as the [custom USV's model](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/kai_custom_vehicle/models/custom_usv/model.sdf.xacro) does.

Every parameter, with its unit and default, and the topics in each mode, are documented in the source, in [`Thruster.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_thruster/src/Thruster.hh).
