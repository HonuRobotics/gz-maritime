# Thruster

## Thruster command

What a vehicle's Thruster plugins expect, with `gz-maritime-thruster-system`
in normalized mode (`<use_normalized_cmd>true</use_normalized_cmd>`).

| Topic | Type | Meaning |
|---|---|---|
| `/<name>/motor_<side>/cmd` | `gz.msgs.Double` (`std_msgs/msg/Float64` over the bridge) | A fraction of full thrust in [-1, 1]: 1 is `<max_thrust_cmd>` ahead, -1 is `<min_thrust_cmd>` astern, 0 stops. Latches. |
| `/<name>/motor_<side>/cmd/ang_vel` | `gz.msgs.Double` | Propeller speed [rad/s]. |
