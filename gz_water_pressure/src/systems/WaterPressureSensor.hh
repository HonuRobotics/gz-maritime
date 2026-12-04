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
#ifndef GZ_MARITIME_WATERPRESSURESENSOR_HH_
#define GZ_MARITIME_WATERPRESSURESENSOR_HH_

#include <chrono>

#include <gz/sensors/Noise.hh>
#include <gz/sensors/Sensor.hh>
#include <gz/transport/Node.hh>
#include <sdf/Sensor.hh>

namespace gz::sim::maritime
{
  /// \brief A water pressure sensor: a gz-sensors custom sensor,
  /// `<sensor type="custom" gz:type="water_pressure">`, that publishes the
  /// absolute pressure at its depth, in pascals, at its rate as a
  /// gz.msgs.FluidPressure.
  ///
  /// The water pressure system works out the pressure and hands it over with
  /// SetPressure; the sensor base class does the rest: topic, frame id,
  /// update rate and header sequence. An optional
  /// `<gz:water_pressure><noise>` block, the same `<noise>` every Gazebo
  /// sensor takes, is applied to the pressure, and its standard deviation
  /// squared is the variance of each reading.
  class WaterPressureSensor : public sensors::Sensor
  {
    // Documentation inherited.
    public: bool Load(const sdf::Sensor &_sdf) override;

    /// \brief Publish, if due, through the base class's rate check.
    public: using sensors::Sensor::Update;

    // Documentation inherited.
    public: bool Update(const std::chrono::steady_clock::duration &_now)
        override;

    // Documentation inherited.
    public: bool HasConnections() const override;

    /// \brief Set the pressure the next reading reports.
    /// \param[in] _pressure The absolute pressure at the sensor, Pa.
    public: void SetPressure(double _pressure);

    /// \brief The pressure of the next reading, before noise, Pa.
    private: double pressure{0.0};

    /// \brief Noise on the pressure; null without noise.
    private: sensors::NoisePtr noise;

    /// \brief Variance of a reading, Pa^2; 0 without noise, which the
    /// message reads as unknown.
    private: double variance{0.0};

    /// \brief Transport node.
    private: transport::Node node;

    /// \brief Publisher of the readings.
    private: transport::Node::Publisher pub;
  };
}

#endif
