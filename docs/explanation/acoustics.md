# Acoustics

gz-maritime simulates the behavior of acoustic pingers and receivers, not the acoustics: pingers ping on a schedule at a frequency, and a receiver on a vehicle
reports the direction each ping it hears came from, after the delay of the
speed of sound, within a band and a reach, with noise. There is no
propagation model: no bending, no reverberation, no waveform.

The code is in [gz_acoustics](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_acoustics/README.md), and the settings are in [Acoustics](../reference/plugins/acoustics.md) in the Reference.

## Pingers in the world, receivers on vehicles

`gz_acoustics` puts the pinger in the world and the receiver on the vehicle, the way the
buoyancy and wind marks do:

- **A pinger is a thing in the world.** A model plugin writes it as a
  component on a link, so it moves with whatever carries it, every vehicle
  hears the same one, and the world can list them all.
- **A receiver is a sensor.** A gz-sensors custom sensor on any link, found
  by the world's acoustics system on any model, spawned at any time; its
  reading is in its own frame.
- **Behavior, not acoustics.** A ping is an event on a schedule, carried at
  the speed of sound to each receiver, and heard or not by a few rules
  (water, reach, band, field of view, dropout, overlap), each of which can
  be switched off.
  Nothing models how sound bends, echoes or fades beyond spherical
  spreading; a team testing its own signal processing will need more than
  this, which is left for later (time differences per hydrophone).
- **The world owns the switch.** A pinger changes on its own `set` topic;
  choosing which one pings in a task belongs to whoever runs the task, such
  as a competition server, which only has to send `set` messages.

The plan, the survey of other simulators it draws on and what is left are
in [ACOUSTIC_PINGER_PLAN.md](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/ACOUSTIC_PINGER_PLAN.md).

## What gives a range away

A passive receiver hears a direction, not a distance, but four things give
the distance away:

- **`range` and `emit_time`.** Both are off unless asked for.
- **The stamp.** It is the exact arrival, and a pinger pings on a known
  schedule, so the stamp less the time the ping was sent is the distance
  over the speed of sound. A real receiver in step with the pinger can do
  the same, so this one stays.
- **The amplitude.** Without noise, 10^(-amplitude / 20) is the distance
  exactly. Noise around zero only blurs it, since it averages out over a few
  pings. What hides the range is a bias, which stands for a source level the
  receiver does not know: a `<bias_stddev>` in its `<amplitude_noise>`, with
  some `<stddev>`. A receiver with `<range>` off and neither spread nor bias
  on its amplitude warns when it loads.

The custom USV's receiver has 1 dB of amplitude noise and no bias, on
purpose. `pinger_homing.py` stops when the median of the last three
amplitudes is louder than -16 dB, which is a distance only with a known
source level. A receiver that must hide its range needs the bias and
another way to tell it is close, such as the elevation, which steepens as
the boat closes on a pinger that hangs deeper than the hydrophone.

## Coming from VRX

VRX's `AcousticPingerPlugin` lived on the receiving boat and held the pinger
as a position of its own: each boat had its own copy of the pinger, a
scoring plugin kept the copies in step over a topic, and a pinger hung under
a buoy did not move with it. It published range, bearing and elevation at a fixed rate. Here:

- the pinger is a model, or a plugin on any link, and moves with it; there
  can be any number, and every vehicle hears the same ones;
- a reading comes per ping, with the ping's frequency, after the travel
  time;
- `bearing` and `elevation` keep their names and meaning, measured from the
  sensor's own frame; `range` is there only when the receiver asks for it,
  since a passive receiver cannot measure it;
- a pinger is switched on or off, and its frequency, period, offset, reach
  and pulse length changed, through its `set` topic. It has no position to
  publish: it moves with its model.
