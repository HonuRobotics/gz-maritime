# Bring your own vehicle

You have a boat or an underwater vehicle that isn't a BlueBoat or a BlueROV2,
and you want it on the gz-maritime ocean, driven from ROS 2. This series
shows how. The [custom USV](../../reference/vehicles/custom-usv.md) was built exactly
this way, so each step points at a real file you can copy.

## Who does what

The world and the vehicle split the work:

| The world (`open_water.sdf`) provides | Your vehicle brings |
|---|---|
| Seawater (1025 kg/m³) below z = 0, air above | Collision shapes **marked** as the volume that displaces water |
| Gravity and physics | Links, joints, mass and inertia |
| A moving sea to look at, changeable at runtime | Thrusters and hydrodynamic damping |
| The systems that simulate IMU, magnetometer and GPS, and a GPS origin | The sensors themselves, placed on its frames |
| A service to spawn models, `/clock` bridged once, and a spawn launch for any vehicle | A model xacro, a bridge template and a URDF, which the spawn launch renders for each instance |

The world never names a vehicle, so the same world serves every vehicle,
including ones spawned while it runs, and several copies of the same one.

## The path

```{mermaid}
flowchart LR
  A["<b>1. Describe</b><br/>URDF / xacro<br/><i>what the vehicle is</i>"]
  B["<b>2. Compose</b><br/>model.sdf.xacro<br/><i>how it is simulated</i>"]
  C["<b>3. Spawn</b><br/>spawn_vehicle.launch.xml<br/><i>how an instance is started</i>"]
  G["Gazebo<br/>open_water world"]
  R["ROS 2<br/>topics and TF"]
  A --> B --> C
  C --> G
  C --> R
  G <-->|ros_gz_bridge| R
```

1. **Describe** the vehicle in URDF: links, joints, mass, contact shapes and
   frames, with nothing Gazebo-specific and no instance name.
   [Describe the vehicle](vehicle-description.md)
2. **Compose** the simulation model: a short SDF file that merges your URDF
   and adds what Gazebo needs, starting with the marked displacement volume.
   [Compose the Gazebo model](gazebo-composition.md)
3. **Spawn** it with gz-maritime's spawn launch, once per instance, from
   those files: it puts the model in under a name, with its bridge and its
   TF. [Spawn and drive](spawn-and-drive.md)

## Already have a model?

You don't need the custom USV's layout to try your vehicle out. Mark the
collision that should float it
([how that works](../../explanation/world-and-vehicle.md#floating-vehicles-the-world-doesnt-know)):

```xml
<collision name="pontoon_port" gz:buoyancy="true">
  <pose>0 0.25 0.036 0 0 0</pose>
  <geometry><box><size>1.0 0.15 0.15</size></box></geometry>
  <surface><contact><collide_bitmask>0x00</collide_bitmask></contact></surface>
</collision>
```

The `gz:` prefix needs
`xmlns:gz="http://gazebosim.org/schema"` declared on the file's root
element. Then start the ocean in one terminal:

```bash
ros2 launch kai_bringup simulation.launch.xml
```

and spawn the file into it from another:

```bash
ros2 run ros_gz_sim create -name my_boat -file /path/to/model.sdf -z 0
```

That works for an SDF model as it is; the spawn launch takes a plain file
too (`spawn_vehicle.launch.xml name:=my_boat xacro:=/path/to/model.sdf`)
and adds the bridge and the TF only when you give it a bridge template and
a URDF. For a URDF, the mark has to sit in a model-level `<gazebo>` block,
because the conversion drops attributes on URDF collisions
([Marking from a URDF](gazebo-composition.md#marking-from-a-urdf)). [Why
the URDF comes first](../../explanation/world-and-vehicle.md#why-the-urdf-comes-first)
explains why keeping the description apart from the simulation model
is still worth it once you go further.

## The steps

Every step uses the [custom USV](../../reference/vehicles/custom-usv.md) as the worked example, so there is always a real file to look at, and the snippets on these pages are taken from its files.

1. [Describe the vehicle](vehicle-description.md): the URDF, with its frames, mass, collision shapes and waterline.
2. [Compose the Gazebo model](gazebo-composition.md): buoyancy registration, thrusters, damping and sensors on top of the URDF.
3. [Spawn and drive](spawn-and-drive.md): the spawn launch, the bridge, and driving.
4. [Add sensors](sensors.md): IMU, GPS, magnetometer and cameras.
5. [Mount an accessory on a vehicle](accessories.md)

## What the Gazebo maritime tutorials cover

The Gazebo Jetty documentation has a good maritime series, worth reading
alongside this one. It explains the physics plugins used here:

- Theory: [buoyancy](https://gazebosim.org/api/sim/10/theory_buoyancy.html)
  and [hydrodynamics](https://gazebosim.org/api/sim/10/theory_hydrodynamics.html).
- Building a vehicle:
  [create a maritime vehicle](https://gazebosim.org/api/sim/10/create_vehicle.html),
  [adding visuals](https://gazebosim.org/api/sim/10/adding_visuals.html),
  [frame of reference](https://gazebosim.org/api/sim/10/frame_reference.html),
  [adding system plugins](https://gazebosim.org/api/sim/10/adding_system_plugins.html).
- Worked vehicles: [a lander](https://gazebosim.org/api/sim/10/lander.html),
  [an underwater vehicle](https://gazebosim.org/api/sim/10/underwater_vehicles.html),
  [a surface vehicle](https://gazebosim.org/api/sim/10/surface_vehicles.html).

What those tutorials don't cover, and this series does:

- **This world.** Vehicles mark their own floating volume instead of being
  listed in the world, and the water is seawater (1025 kg/m³), where the
  buoyancy tutorial's example uses fresh water (1000 kg/m³).
- **The ROS 2 side.** The URDF as the source of truth, spawning through
  `ros_gz_sim`, the bridge, `robot_state_publisher`, and several vehicles in
  one simulation, each with its own name, namespace and TF prefix.
- **The waves.** A moving sea you can change while the simulation runs.

```{warning}
The *surface vehicle* tutorial uses the `maritime::Surface` and
`maritime::PublisherPlugin` plugins from the old VRX wave field. **They don't
exist in gz-maritime.** Take the thruster and hydrodynamics parts from that
tutorial, and buoyancy and waves from this series.
```

Next: [Describe the vehicle](vehicle-description.md).

```{toctree}
:hidden:
:maxdepth: 1

vehicle-description
gazebo-composition
spawn-and-drive
sensors
accessories
```
