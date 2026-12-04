# gz_water_pressure

A water pressure sensor for Gazebo Sim: the depth sensor of an underwater
vehicle, such as a Blue Robotics Bar30.

The sensor reads the absolute pressure of still water at its depth, in
pascals:

```
pressure = surface_pressure + density * g * depth
```

`depth` is how far the sensor is below the water surface, and never less
than zero, so a sensor above the water reads the surface pressure. `g` is
the magnitude of the world's gravity. The surface is flat, at the still
water level: waves are ignored.

One library, `gz-maritime-water-pressure-system`, holds both parts:

| Part | Kind | What |
|---|---|---|
| `gz::sim::maritime::WaterPressure` | world system | Finds the sensors and works out what each reads. |
| `<sensor type="custom" gz:type="water_pressure">` | custom sensor | Publishes the readings, on any link. |

## The world

```xml
<plugin filename="gz-maritime-water-pressure-system"
        name="gz::sim::maritime::WaterPressure">
  <density>1000</density>                    <!-- kg/m^3, default 1000 -->
  <surface_z>0</surface_z>                   <!-- m, world z, default 0 -->
  <surface_pressure>101325</surface_pressure>  <!-- Pa, default 101325 -->
</plugin>
```

Every parameter is optional. Sea water is about 1025 kg/m^3. A value that
is not a finite number, or a density that is not above zero, is an error
that names the parameter, and its default stays. Load the system once per
world: a second copy publishes every reading again, on the same topic, and
is warned about.

## The sensor

```xml
<sensor name="bar30" type="custom" gz:type="water_pressure">
  <pose>0 0 0 0 0 0</pose>
  <topic>my_rov/pressure</topic>
  <frame_id>my_rov/bar30_link</frame_id>
  <update_rate>20</update_rate>
  <always_on>true</always_on>
  <gz:water_pressure>
    <noise type="gaussian">
      <mean>0</mean>
      <stddev>20</stddev>
    </noise>
  </gz:water_pressure>
</sensor>
```

The file that holds the sensor declares the `gz` namespace on its root,
`<sdf version="1.9" xmlns:gz="http://gazebosim.org/schema">`.

The world system finds the sensor on any link of any model, nested models
and models spawned while the world runs included. Each reading is a
`gz.msgs.FluidPressure` with the pressure, the variance (the standard
deviation of the noise squared, 0 without noise) and a header with the
simulation time and the frame id.

* `<topic>` defaults to the scoped name of the sensor with `/water_pressure`
  after it, and `<frame_id>` to `model::link::sensor`.
* `<update_rate>` is in Hz of simulation time; 0, the default, is a reading
  every step.
* `<noise>` is the same block every Gazebo sensor takes, applied to the
  pressure in pascals. It draws from the generator `gz sim --seed` seeds.
* A sensor publishes only while somebody listens to its topic, in Gazebo
  or through a bridge; with nobody listening it publishes nothing and costs
  nothing. A new subscriber gets a reading at the next step, then at the
  sensor's rate. `<always_on>` changes nothing.

For ROS, bridge the topic from `gz.msgs.FluidPressure` to
`sensor_msgs/msg/FluidPressure`:

```bash
ros2 run ros_gz_bridge parameter_bridge \
  /my_rov/pressure@sensor_msgs/msg/FluidPressure[gz.msgs.FluidPressure
```

Depth from a reading is `(pressure - surface_pressure) / (density * g)`.

## Upstream

gazebosim/gz-sim#3497, open at the time of writing, proposes a sensor for
the same reading, as a model plugin in gz-sim, with the Fofonoff and Millard
formula for sea water. At the depths a vehicle here works, the two formulas
differ little: about 0.3 % at 10 m in sea water. This package stays until
that sensor is in a Gazebo release that ROS ships. Then, if it covers what
this package does (any vehicle, spawned at any time, with the world's
water), the worlds and vehicles switch to it and this package goes.
