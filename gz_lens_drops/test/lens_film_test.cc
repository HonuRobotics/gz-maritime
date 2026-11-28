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
// The films on a camera's port, without a world or a renderer:
// condensation that forms and clears with its time constant, growth that
// builds up and stays, the parameters made safe, and the same films
// whatever the step size.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "gz/sim/lens_drops/Film.hh"

using namespace gz::sim::lens_drops;

//////////////////////////////////////////////////
// The parameters made safe.
TEST(LensFilm, ParametersMadeSafe)
{
  FilmParams p;
  p.fog = 3.0;
  p.fogTime = 0.0;
  p.foulingRate = -2.0;
  FilmParams safe = Sanitize(p);
  EXPECT_DOUBLE_EQ(safe.fog, 1.0);
  EXPECT_DOUBLE_EQ(safe.fogTime, 0.1);
  EXPECT_DOUBLE_EQ(safe.foulingRate, 0.0);
  p.fog = std::nan("");
  p.fogTime = std::numeric_limits<double>::infinity();
  p.foulingRate = std::nan("");
  const FilmParams defaults;
  safe = Sanitize(p);
  EXPECT_DOUBLE_EQ(safe.fog, defaults.fog);
  EXPECT_DOUBLE_EQ(safe.fogTime, defaults.fogTime);
  EXPECT_DOUBLE_EQ(safe.foulingRate, defaults.foulingRate);
}

//////////////////////////////////////////////////
// A port starts clear and clean and stays so with nothing asked of it.
TEST(LensFilm, NothingByDefault)
{
  LensFilm film;
  EXPECT_TRUE(film.Clear());
  for (int i = 0; i < 1000; ++i)
    film.Step(1.0);
  EXPECT_TRUE(film.Clear());
  EXPECT_DOUBLE_EQ(film.Fog(), 0.0);
  EXPECT_DOUBLE_EQ(film.Fouling(), 0.0);
}

//////////////////////////////////////////////////
// Fog forms towards where it ends up by 1 - 1/e in a fog time, and clears
// the same way, all the way: a port asked to clear ends up clear.
TEST(LensFilm, FogFormsAndClears)
{
  FilmParams p;
  p.fog = 0.8;
  p.fogTime = 10.0;
  LensFilm film(p);
  film.Step(10.0);
  EXPECT_NEAR(film.Fog(), 0.8 * (1.0 - std::exp(-1.0)), 1e-12);
  EXPECT_FALSE(film.Clear());
  for (int i = 0; i < 20; ++i)
    film.Step(10.0);
  EXPECT_DOUBLE_EQ(film.Fog(), 0.8) << "never got there";

  p.fog = 0.0;
  film.SetParams(p);
  EXPECT_DOUBLE_EQ(film.Fog(), 0.8) << "new parameters moved the fog";
  film.Step(10.0);
  EXPECT_NEAR(film.Fog(), 0.8 * std::exp(-1.0), 1e-12);
  for (int i = 0; i < 20; ++i)
    film.Step(10.0);
  EXPECT_DOUBLE_EQ(film.Fog(), 0.0);
  EXPECT_TRUE(film.Clear());
}

//////////////////////////////////////////////////
// Growth builds up at its rate, to all of the port and no more, stays when
// the rate goes, and goes when the port is cleaned.
TEST(LensFilm, GrowthBuildsUpAndStays)
{
  FilmParams p;
  p.foulingRate = 0.5;   // Half the port an hour
  LensFilm film(p);
  film.Step(3600.0);
  EXPECT_NEAR(film.Fouling(), 0.5, 1e-12);
  for (int i = 0; i < 5; ++i)
    film.Step(3600.0);
  EXPECT_DOUBLE_EQ(film.Fouling(), 1.0);

  film.SetFouling(0.3);
  p.foulingRate = 0.0;
  film.SetParams(p);
  for (int i = 0; i < 100; ++i)
    film.Step(3600.0);
  EXPECT_DOUBLE_EQ(film.Fouling(), 0.3) << "growth went or came by itself";
  EXPECT_FALSE(film.Clear());

  film.SetFouling(5.0);
  EXPECT_DOUBLE_EQ(film.Fouling(), 1.0);
  film.SetFouling(std::nan(""));
  EXPECT_DOUBLE_EQ(film.Fouling(), 1.0);
  film.SetFouling(-1.0);
  EXPECT_DOUBLE_EQ(film.Fouling(), 0.0);
  film.SetFouling(0.4);
  film.Reset();
  EXPECT_TRUE(film.Clear());
}

//////////////////////////////////////////////////
// The same minute in steps from 0.1 ms to 10 s, and time that is not time
// changing nothing.
TEST(LensFilm, TheStepSizeDoesNotMatter)
{
  FilmParams p;
  p.fog = 1.0;
  p.fogTime = 25.0;
  p.foulingRate = 12.0;
  double fog = -1.0;
  double fouling = -1.0;
  for (const double dt : {10.0, 1.0, 1.0 / 60.0, 4e-3, 1e-3, 1e-4})
  {
    LensFilm film(p);
    const long steps = std::lround(60.0 / dt);
    for (long i = 0; i < steps; ++i)
      film.Step(dt);
    if (fog < 0.0)
    {
      fog = film.Fog();
      fouling = film.Fouling();
      EXPECT_NEAR(fog, 1.0 - std::exp(-60.0 / 25.0), 1e-12);
      EXPECT_NEAR(fouling, 0.2, 1e-12);
    }
    EXPECT_NEAR(film.Fog(), fog, 1e-9) << dt;
    EXPECT_NEAR(film.Fouling(), fouling, 1e-9) << dt;
  }
  LensFilm film(p);
  film.Step(0.0);
  film.Step(-3.0);
  film.Step(std::nan(""));
  EXPECT_DOUBLE_EQ(film.Fog(), 0.0);
  EXPECT_DOUBLE_EQ(film.Fouling(), 0.0);
}
