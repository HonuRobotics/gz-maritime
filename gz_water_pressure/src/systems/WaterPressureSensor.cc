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
#include "WaterPressureSensor.hh"

#include <gz/msgs/fluid_pressure.pb.h>

#include <gz/common/Console.hh>
#include <gz/msgs/Utility.hh>
#include <sdf/Noise.hh>

using namespace gz;
using namespace sim;
using namespace maritime;

//////////////////////////////////////////////////
bool WaterPressureSensor::Load(const sdf::Sensor &_sdf)
{
  if (!sensors::Sensor::Load(_sdf))
    return false;
  this->pub = this->node.Advertise<msgs::FluidPressure>(this->Topic());
  if (!this->pub)
  {
    gzerr << "Water pressure sensor [" << this->Name()
          << "]: cannot advertise [" << this->Topic() << "]\n";
    return false;
  }

  // The same <noise> as any Gazebo sensor, under the sensor's own element,
  // as gz-sensors' custom sensors keep it. It draws from gz-math's
  // generator, so `gz sim --seed` repeats it.
  const auto elem = _sdf.Element();
  if (!elem || !elem->HasElement("gz:water_pressure"))
    return true;
  const auto custom = elem->FindElement("gz:water_pressure");
  if (!custom->HasElement("noise"))
    return true;
  sdf::Noise noiseSdf;
  if (!noiseSdf.Load(custom->FindElement("noise")).empty())
  {
    gzerr << "Water pressure sensor [" << this->Name()
          << "]: its <noise> is not valid\n";
    return false;
  }
  this->noise = sensors::NoiseFactory::NewNoiseModel(noiseSdf);
  if (nullptr == this->noise)
  {
    gzerr << "Water pressure sensor [" << this->Name()
          << "]: cannot load its noise\n";
    return false;
  }
  if (noiseSdf.Type() != sdf::NoiseType::NONE)
    this->variance = noiseSdf.StdDev() * noiseSdf.StdDev();
  return true;
}

//////////////////////////////////////////////////
bool WaterPressureSensor::Update(
    const std::chrono::steady_clock::duration &_now)
{
  msgs::FluidPressure msg;
  *msg.mutable_header()->mutable_stamp() = msgs::Convert(_now);
  auto *frame = msg.mutable_header()->add_data();
  frame->set_key("frame_id");
  frame->add_value(this->FrameId());
  this->AddSequence(msg.mutable_header());
  msg.set_pressure(
      this->noise ? this->noise->Apply(this->pressure) : this->pressure);
  msg.set_variance(this->variance);
  return this->pub.Publish(msg);
}

//////////////////////////////////////////////////
bool WaterPressureSensor::HasConnections() const
{
  return this->pub && this->pub.HasConnections();
}

//////////////////////////////////////////////////
void WaterPressureSensor::SetPressure(double _pressure)
{
  this->pressure = _pressure;
}
