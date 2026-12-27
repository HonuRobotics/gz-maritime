# Lens drops

## Lens drops parameters

What the lens drops plugin, `gz-maritime-lens-drops-system`, takes. It goes
inside a `camera` sensor.

| Element | Default | What |
|---|---|---|
| `<rain_rate>` | 0 | Rain, in mm/h: 2 is light rain, 10 moderate, 50 a downpour. |
| `<exposure>` | 1 | How open the lens is to the rain, from 0 behind a deep hood to 1. |
| `<focus>` | 0.5 | 0 for drops on the lens itself, out of focus; 1 for drops on a window some way ahead, sharp. |
| `<dry_time>` | 20 | Seconds a drop lasts. |
| `<contact_angle>` | 0.96 | How water sits on the lens, in radians, up to pi/2; raise it for a water-repellent coating, which beads water. |
| `<slide_radius>` | 0.03 | How big a drop must be, in image heights, before gravity alone moves it; lower it for a water-repellent coating, which sheds water sooner. |
| `<wind>` | true | Use the world's wind for the rain's drift and the push on the drops. |
| `<mask>` | false | Publish a mask of where the drops are. |
| `<enabled>` | true | Draw the drops; false keeps them but leaves the image clear. |
| `<seed>` | 1 | The same seed gives the same drops on every run; 0 draws a new one and logs it. |

The package README lists one more element, `<map_scale>`, and the ranges
of every value.

## Changing the drops while the simulation runs

The topic is `.../lens_drops/set`, a `gz.msgs.Param`, under the sensor's
scoped name.

- **Keys:** `enabled`, `rain_rate`, `exposure`, `focus`, `dry_time`,
  `contact_angle`, `slide_radius` and `clear`. A non-zero `clear` wipes the lens, as a wiper
  would.
- **One drop:** `add_x`, `add_y` and `add_radius` together put one drop on
  the lens, which is handy for testing a perception pipeline.

## State

Five times a second of simulation time, the plugin reports the lens on
`.../lens_drops/state`:

- the values;
- `count` and `sliding`, the drops on the lens and how many slide;
- `covered`, the share of the drop map with water;
- `flux` and the gravity along the lens;
- `draws`, how many times the drops were drawn;
- `attached`, which turns true once the render pass is on the camera (a
  shader that fails is in the log), and `drawing`, whether it drew the
  drops in the last frame.

If `attached` stays false while the camera publishes images, the server's
log says why, under `[LensDrops]`.

## Mask

With `<mask>true</mask>`, the plugin also publishes `.../lens_drops/mask`.
It is a gray image at the drop map's size (half the camera's resolution
with the default `<map_scale>`), 255 where a drop is,
published with each camera frame while someone subscribes and stamped as
that frame.
