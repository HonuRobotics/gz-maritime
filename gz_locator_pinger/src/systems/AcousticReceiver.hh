/*
 * Copyright (C) 2026 Honu Robotics
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */
#ifndef GZ_MARITIME_ACOUSTICRECEIVER_HH_
#define GZ_MARITIME_ACOUSTICRECEIVER_HH_

#include <array>
#include <chrono>
#include <mutex>
#include <optional>

#include <gz/msgs/param.pb.h>

#include <gz/math/Helpers.hh>
#include <gz/sensors/Noise.hh>
#include <gz/sensors/Sensor.hh>
#include <gz/transport/Node.hh>
#include <sdf/Sensor.hh>


namespace gz::sim::maritime
{
  /// \brief What a receiver can be tuned to while the world runs, and the
  /// rules it hears by.
  struct ReceiverSettings
  {
    /// \brief Hz, the centre of the band it listens to; 0 hears every
    /// frequency.
    public: double frequency{0.0};

    /// \brief Hz, the full width of the band.
    public: double bandwidth{1000.0};

    /// \brief Whether a reading carries the slant range.
    public: bool range{false};

    /// \brief Whether a reading carries the time the ping was sent, which
    /// with the stamp gives the range.
    public: bool emitTime{false};

    /// \brief rad, the lowest elevation it hears from.
    public: double minElevation{-0.5 * GZ_PI};

    /// \brief rad, the highest elevation it hears from.
    public: double maxElevation{0.5 * GZ_PI};

    /// \brief Chance that a reading's bearing is anything at all, a stand in
    /// for multipath.
    public: double outlierProbability{0.0};

    /// \brief Fraction of a pinger's max range where pings start to drop; 1 is
    /// no dropout.
    public: double dropoutStart{1.0};
  };

  /// \brief One ping, as a receiver reports it.
  struct ReceiverReading
  {
    /// \brief rad, counter clockwise from the sensor's x.
    public: double bearing{0.0};

    /// \brief rad, positive up.
    public: double elevation{0.0};

    /// \brief m, straight line.
    public: double range{0.0};

    /// \brief Hz of the ping.
    public: double frequency{0.0};

    /// \brief dB relative to 1 m.
    public: double amplitude{0.0};

    /// \brief False when another ping in band arrived on top of it.
    public: bool valid{true};

    /// \brief When the pinger sent it.
    public: std::chrono::steady_clock::duration emitted{0};

    /// \brief When it reached the receiver.
    public: std::chrono::steady_clock::duration arrived{0};
  };

  /// \brief An acoustic receiver: a gz-sensors custom sensor,
  /// `<sensor type="custom" gz:type="acoustic_receiver">`, that reports
  /// every ping it hears as a gz.msgs.Param on its `<topic>`, with its
  /// `<frame_id>` in the header.
  ///
  /// The locator pinger system decides what it hears and hands each ping over
  /// with Publish; this class owns the tuning, the noise and the message.
  /// It has no rate of its own: one reading per ping heard, so its
  /// `<update_rate>` is ignored.
  ///
  /// This comment is the reference for the parameters: the docs and the
  /// package README link here.
  ///
  /// The message's keys, doubles but for `valid`:
  ///
  /// * `bearing`: rad, counter clockwise from the sensor's x, in (-pi, pi].
  /// * `elevation`: rad, positive up; a pinger below gives a negative value.
  /// * `frequency`: Hz of the ping.
  /// * `amplitude`: dB relative to 1 m, -20 log10 of the distance, with its
  ///   noise; a distance under 1 m counts as 1 m.
  /// * `valid`: boolean, false when another ping in band arrived while an
  ///   earlier one still sounded, for both.
  /// * `range`: m, only with `<range>` on.
  /// * `emit_time`: s of simulation time the pinger sent it, only with
  ///   `<emit_time>` on.
  ///
  /// The header stamp is when the ping arrived: when it was sent plus the
  /// distance over the speed of sound, not the step it was noticed in.
  ///
  /// The sensor's `<topic>` defaults to its scoped name with
  /// `/acoustic_receiver` after it, and its `<frame_id>` to its scoped name.
  ///
  /// Its `<gz:acoustic_receiver>` block:
  ///
  /// * `<frequency>`: Hz, the centre of its band; 0 (default) hears all.
  /// * `<bandwidth>`: Hz, the band's full width, default 1000.
  /// * `<range>`: report the slant range too, default false; a passive
  ///   receiver hears a direction, not a distance.
  /// * `<emit_time>`: report when the ping was sent too, default false;
  ///   the stamp less that time is the range over the speed of sound.
  /// * `<min_elevation>`, `<max_elevation>`: rad, its field of view; a ping
  ///   from below the first or above the second is not heard. Default
  ///   -pi/2 and pi/2, which hear every direction. A minimum above the
  ///   maximum hears nothing, and is an error.
  /// * `<bearing_noise>`, `<elevation_noise>`, `<range_noise>`,
  ///   `<amplitude_noise>`: each a `<noise>` block, gz-sensors' noise model
  ///   as on any Gazebo sensor, drawn from gz-math's generator, so it repeats
  ///   with `gz sim --seed`. The types are gaussian and gaussian_quantized,
  ///   with `mean`, `stddev`, `bias_mean`, `bias_stddev` and `precision`, and
  ///   the dynamic bias, `dynamic_bias_stddev` and
  ///   `dynamic_bias_correlation_time`, which steps with the time between
  ///   readings. As on gz-sensors' IMU, `dynamic_bias_stddev` is a density:
  ///   the bias wanders to about
  ///   dynamic_bias_stddev * sqrt(dynamic_bias_correlation_time / 2).
  ///   A block that is not valid is an error and the receiver is not created.
  ///   The bearing is wrapped into (-pi, pi], the elevation
  ///   clamped to [-pi/2, pi/2] and the range kept positive. Without noise
  ///   the amplitude gives the range away exactly, and noise around zero
  ///   averages out over a few pings: a receiver with `<range>` off and no
  ///   `<stddev>`, `<bias_stddev>` or dynamic bias on its amplitude warns of
  ///   it when it loads; a fixed `<bias_mean>` does not count, since it can
  ///   be read in the SDF. One with no `<gz:acoustic_receiver>` block at all
  ///   loads quietly. A `<bias_stddev>` stands for the source level it does
  ///   not know.
  /// * `<outlier_probability>`: chance a reading's bearing is uniformly
  ///   random, default 0.
  /// * `<dropout_start>`: fraction of a pinger's max range where its pings
  ///   start to drop, the chance rising in a straight line to certain at the
  ///   max range; 1 (default) is no dropout. A pinger with no limit on its max
  ///   range has none either.
  ///
  /// `<outlier_probability>` and `<dropout_start>` are clamped to [0, 1].
  ///
  /// It is retuned on `<topic>/set`, a gz.msgs.Param with `frequency` and
  /// `bandwidth`, each a double or an integer. Any other key, or a value that
  /// is negative or not finite, is ignored with a warning.
  class AcousticReceiver : public sensors::Sensor
  {
    /// \brief The measured channels, for noise.
    public: enum class Channel
    {
      kBearing = 0, kElevation = 1, kRange = 2, kAmplitude = 3
    };

    // Documentation inherited.
    public: bool Load(const sdf::Sensor &_sdf) override;

    /// \brief The base class's rate check, unused.
    public: using sensors::Sensor::Update;

    /// \brief Does nothing: the receiver publishes when a ping arrives.
    /// \param[in] _now Unused.
    /// \return True.
    public: bool Update(const std::chrono::steady_clock::duration &_now)
        override;

    // Documentation inherited.
    public: bool HasConnections() const override;

    /// \brief The settings as they are now.
    /// \return A copy.
    public: ReceiverSettings Settings() const;

    /// \brief The time since the last reading, for the noise's dynamic
    /// bias, and remember this one. Call once per reading.
    /// \param[in] _arrived When this reading arrived.
    /// \return Seconds since the last reading; 0 for the first, and for a
    /// reading that arrived before the last.
    public: double SinceLastReading(
        const std::chrono::steady_clock::duration &_arrived);

    /// \brief Apply a channel's noise. On the ECM thread only: the models
    /// keep their dynamic bias.
    /// \param[in] _channel The channel.
    /// \param[in] _value The true value.
    /// \param[in] _dt Seconds since the last reading, from
    /// SinceLastReading.
    /// \return The value with noise, unchanged without a noise block.
    public: double ApplyNoise(Channel _channel, double _value, double _dt);

    /// \brief Publish one reading.
    /// \param[in] _reading The reading.
    /// \return True if published.
    public: bool Publish(const ReceiverReading &_reading);

    /// \brief Handler of the set topic, on a transport thread.
    /// \param[in] _msg Parameter names and values.
    private: void OnSet(const msgs::Param &_msg);

    /// \brief The settings.
    private: ReceiverSettings settings;

    /// \brief Guards the settings across the transport and ECM threads.
    private: mutable std::mutex mutex;

    /// \brief gz-sensors' noise model per channel; null without a noise
    /// block.
    private: std::array<sensors::NoisePtr, 4> noise;

    /// \brief When the last reading arrived, for the dynamic bias.
    private: std::optional<std::chrono::steady_clock::duration> lastArrival;

    /// \brief Transport node.
    private: transport::Node node;

    /// \brief Publisher of the readings.
    private: transport::Node::Publisher pub;
  };
}

#endif
