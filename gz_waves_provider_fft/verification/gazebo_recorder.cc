/*
 * Copyright (C) 2026 Honu Robotics
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 */

// Runs a world headless and records the water height at fixed points, read
// from the world's wave field as vehicles read it:
//
//   gazebo_recorder WORLD SECONDS GAUGES OUT
//
// The file holds, per step, the time, the elevation at every gauge, then the
// height of the drawn surface at every gauge.

#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/components/World.hh>

#include "gz/sim/components/Wavefield.hh"
#include "gz/sim/waves/Eval.hh"

int main(int _argc, char **_argv)
{
  if (_argc != 5)
  {
    std::cerr << "usage: gazebo_recorder WORLD SECONDS GAUGES OUT\n";
    return 1;
  }
  std::vector<double> at;
  std::ifstream in(_argv[3]);
  for (double v; in >> v;)
    at.push_back(v);
  const std::size_t count = at.size() / 2;
  std::ofstream out(_argv[4], std::ios::binary);

  std::size_t steps = 0;
  bool engine = true;
  gz::sim::TestFixture fixture(_argv[1]);
  fixture.OnPostUpdate(
      [&](const gz::sim::UpdateInfo &_info,
          const gz::sim::EntityComponentManager &_ecm)
      {
        const auto world =
            _ecm.EntityByComponents(gz::sim::components::World());
        const auto *field =
            _ecm.Component<gz::sim::components::Wavefield>(world);
        if (!field || !field->Data().simulation)
        {
          engine = false;
          return;
        }
        const double t =
            std::chrono::duration<double>(_info.simTime).count();
        std::vector<double> row{t};
        for (std::size_t i = 0; i < count; ++i)
        {
          row.push_back(gz::sim::waves::SurfaceElevation(
              field->Data(), at[2 * i], at[2 * i + 1], t));
        }
        for (std::size_t i = 0; i < count; ++i)
        {
          row.push_back(gz::sim::waves::SurfaceHeight(
              field->Data(), at[2 * i], at[2 * i + 1], t));
        }
        out.write(reinterpret_cast<const char *>(row.data()),
                  static_cast<std::streamsize>(row.size() * sizeof(double)));
        ++steps;
      });
  fixture.Finalize();

  // The step of verification.sdf.in, s.
  constexpr double kStep = 0.002;
  fixture.Server()->Run(
      true, static_cast<std::size_t>(std::lround(std::stod(_argv[2]) / kStep)),
      false);
  if (!engine || steps == 0)
  {
    std::cerr << "The world has no wave field.\n";
    return 1;
  }
  return out ? 0 : 1;
}
