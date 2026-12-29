# Services and topics

## Services

All take and return Gazebo messages; call them with `gz service`.

| Service | Request | Reply | What it does |
|---|---|---|---|
| `/world/default/wave/set_parameters` | `gz.msgs.Param` | `gz.msgs.Boolean` | Change wave parameters while running. |
| `/world/default/create` | `gz.msgs.EntityFactory` | `gz.msgs.Boolean` | Spawn a model. |
| `/world/default/set_pose` | `gz.msgs.Pose` | `gz.msgs.Boolean` | Move a model. |

### Examples

Change the sea state, from 0 (glassy) to 9:

```bash
gz service -s /world/default/wave/set_parameters --reqtype gz.msgs.Param \
  --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'params {key: "sea_state" value {type: INT32 int_value: 3}}'
```

The other wave parameters are documented in the source, in [`FftWavesSystem.cc`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_waves_provider_fft/src/FftWavesSystem.cc).

Spawn a model, and move it:

```bash
gz service -s /world/default/create --reqtype gz.msgs.EntityFactory \
  --reptype gz.msgs.Boolean --timeout 5000 \
  --req 'sdf_filename: "/path/to/model.sdf", name: "my_boat", pose: {position: {z: 0}}'
gz service -s /world/default/set_pose --reqtype gz.msgs.Pose \
  --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'name: "my_boat", position: {x: 5, y: 0, z: 0}, orientation: {w: 1}'
```


## Topics

The custom USV's topics are listed on its
[vehicle page](vehicles/custom-usv.md#topics).
