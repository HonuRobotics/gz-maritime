# Acoustic locator pingers

An acoustic locator pinger, also called a beacon, marks a place or a piece of equipment under water with regular pings, and a vehicle finds it by listening. An example is the [Teledyne Benthos ALP-365](https://robonation.org/app/uploads/sites/2/2021/06/Teledyne-Benthos-Locator-RobotX2022.pdf), used in RobotX. Sonar has [a page of its own](sonar-sensors.md).

gz-maritime simulates these pingers and their receivers with a simple ray model: pingers ping on a schedule at a frequency, and a receiver on a vehicle reports the direction each ping it hears came from, after the delay of the speed of sound, within a frequency band and a max range, with noise.

The code is in [gz_locator_pinger](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_locator_pinger/README.md), and the settings are in [Acoustic locator pingers](../reference/plugins/locator-pinger.md) in the Reference.

## What the model assumes

The propagation model is a very simple one. Each ping travels along one straight ray from the pinger to the receiver, in an infinite, anechoic field:

- **Straight rays.** The speed of sound is the same everywhere, so sound does not bend.
- **No echoes.** Nothing reflects from the surface, the seabed, hulls or walls, and nothing blocks the direct ray. The water level only decides whether a pinger or a receiver is under water.
- **Spherical spreading only.** The amplitude falls with distance, with no absorption and no background noise. The pinger's max range, its `<max_range>` setting, is a fixed cutoff, not calculated from the source level or the noise.
- **No waveform.** A ping is an event with a time, a frequency and a length.

This suits the short ranges of the VRX scenarios, and is enough to exercise a vehicle's autonomy: listening on a frequency, turning toward a bearing, homing on a pinger. The receiver's noise, wrong bearings and dropouts stand in for the errors of a real one. On a real course, echoes from the surface, the bottom and nearby walls can make a receiver do worse than this.

It is not an acoustician's model, for work such as predicting transmission loss or detection range, or testing the signal processing of a hydrophone array.

## Noise and errors

The receiver starts from the true direction and adds errors to each ping, in its own frame. Each random error is off unless the receiver's settings turn it on. The last column is what the [custom USV](../reference/vehicles/custom-usv.md) uses, from [its model](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/kai_custom_vehicle/models/custom_usv/model.sdf.xacro).

| Error | Model | Custom USV |
|---|---|---|
| Bearing and elevation | Gaussian noise, drawn separately for each | 0.03 rad (about 1.7°), no bias |
| Amplitude | Gaussian noise in dB, on top of the spherical spreading | 1 dB, no bias |
| Range, when it is reported | Gaussian noise in meters | Not reported |
| Wrong bearings | With a set probability, the bearing is a random one, standing in for multipath | 2 % of pings |
| Missed pings | The probability of losing a ping rises linearly, from none at a set fraction of the max range to certain at the max range | From 80 % of the max range |
| Overlapping pings | Not random: when a ping arrives while another still sounds, both readings are marked invalid | Always on |

The Gaussian noise is Gazebo's own sensor noise, so it can also have a bias, fixed or drifting. The settings are documented in [`AcousticReceiver.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_locator_pinger/src/systems/AcousticReceiver.hh).

Two simplifications matter when tuning against it:

- **The noise does not depend on distance.** The bearing is as good near the max range as close to the pinger, where a real receiver gets worse as the signal fades.
- **Wrong bearings are independent.** Each is a new random direction, where real echoes tend to repeat from the same one. A filter that rejects the simulated ones easily may not do as well on a real course.

## Pingers in the world, receivers on vehicles

`gz_locator_pinger` puts the pinger in the world and the receiver on the vehicle, the way the
buoyancy and wind marks do:

- **A pinger is a thing in the world.** A model plugin writes it as a
  component on a link, so it moves with whatever carries it, every vehicle
  hears the same one, and the world can list them all.
- **A receiver is a sensor.** A gz-sensors custom sensor on any link, found
  by the world's locator pinger system on any model, spawned at any time; its
  reading is in its own frame.
- **A few rules decide what is heard.** They are the water, the max range, the
  band, the field of view, the dropout and the overlap, and each can be
  switched off.
- **The world owns the switch.** A pinger changes on its own `set` topic;
  choosing which one pings in a task belongs to whoever runs the task, such
  as a competition server, which only has to send `set` messages.

## Modeled on the competition pingers

The pingers used in RobotX, RoboSub and RoboBoat ping at 25 to 40 kHz, 0.5 to 2 times a second, and only one is active on a course. Their frequencies come in 0.5 kHz steps, active pingers are at least 2 kHz apart, and the frequency and the rate change from day to day. The ALP-365 fits this: 25 to 40 kHz in 0.5 kHz steps, a ping every 0.5, 1 or 2 seconds, and a pulse of 4 ms, which is also the simulated pinger's default.

That is why the simulation works in pings:

- **One reading per ping.** A receiver has no update rate of its own. Each reading carries the frequency of its ping, so a team can practice listening on one frequency and ignoring the pinger of the next course.
- **Turns.** Two pingers with the same period and different offsets ping in turn.
- **Direction first.** A passive receiver on a freely running pinger measures a direction, not a distance. A team that tunes against a simulated range would arrive with hardware that cannot give one.

A reading is a `gz.msgs.Param` with VRX's keys, so code written for VRX still works and `ros_gz_bridge` carries it as it is.

Left out for now: sound blocked by hulls or terrain, since gz-sim gives a system no cheap ray query; time differences per hydrophone; and transponders that answer, such as USBL. Acoustic data links are not part of it: Gazebo has its own system for those, `AcousticComms`.

## What other simulators do

A survey of the sources in November 2026, except HoloOcean, taken from its documentation. No code comes from the GPL-3 projects.

| Project | License | What it gives | Taken from it |
|---|---|---|---|
| VRX, `AcousticPingerPlugin` | Apache-2.0 | Range, bearing and elevation to a point held in the receiver's plugin, at a fixed rate, with noise | The baseline, the noise blocks and the key names |
| gz-sim, `AcousticComms` | Apache-2.0 | Packets with a travel time, a maximum range and loss with range | Delivery when the sound has covered the distance |
| UF-MIL, `mil_passive_sonar_gazebo` and NaviGator's `pinger_plugin` | MIT | The pinger as a model; bearing only, with frequency and amplitude | The pinger as a thing in the world, direction first |
| LRAUV, `RangeBearingPlugin` | Apache-2.0 | Two-way ranging, with a turnaround delay | Of use for transponders |
| DAVE, USBL | Apache-2.0 | A transceiver and transponders | The vocabulary only |
| RWTH, `usbl-simulator` | BSD-3-Clause | Noise on the travel times, then a solved position | Of use for time differences per hydrophone |
| Stonefish, USBL and modem | GPL-3.0 | Travel time, maximum range, field of view, blocked sound | Ideas only |
| MOOS, `uFldBeaconRangeSensor` | GPL-3.0 | Many beacons, at fixed or random intervals | Ideas only |
| HoloOcean, `AcousticBeaconSensor` | MIT, on Unreal | Delay, maximum distance, line of sight | The idea of a soft range limit |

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
- a pinger is switched on or off, and its frequency, period, offset, max range
  and pulse length changed, through its `set` topic. It has no position to
  publish: it moves with its model.
