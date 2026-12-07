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

// The height texture the water visual uploads the waves to, and the Ogre
// bridge behind it, driven without Gazebo: what they take, what they refuse
// and what they report. That the texture reaches the shader as uploaded is
// drawn_surface_test's to check. The texture's source is compiled in; the
// bridge is loaded as the plugin loads it.
#include <dlfcn.h>
#include <gtest/gtest.h>

#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <gz/common/Filesystem.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>

#include "../src/systems/HeightMapTexture.hh"
#include "../src/systems/Ogre2HeightMapBridge.hh"

#include "ServerLog.hh"

namespace common = gz::common;
namespace rendering = gz::rendering;
using gz::sim::systems::HeightMapTexture;
using gz::sim::waves_rendering_test::ServerLog;

namespace
{
/// \brief What the process logs, kept from main on.
std::shared_ptr<ServerLog> gLog;

/// \brief A scene of the ogre2 engine, shared by the tests; none on a
/// machine that cannot render.
rendering::ScenePtr Scene()
{
  static rendering::ScenePtr scene = []
  {
    const std::map<std::string, std::string> params{{"headless", "1"}};
    rendering::RenderEngine *engine = rendering::engine("ogre2", params);
    return engine ? engine->CreateScene("heightmap") : rendering::ScenePtr();
  }();
  return scene;
}

/// \brief A material with the water's shaders, as the visual makes it.
/// \param[in] _scene The scene.
/// \return The material.
rendering::MaterialPtr WaterMaterial(const rendering::ScenePtr &_scene)
{
  rendering::MaterialPtr material = _scene->CreateMaterial();
  material->SetVertexShader(
      common::joinPaths(WATER_SHADER_DIR, "fft_water_vs_330.glsl"));
  material->SetFragmentShader(
      common::joinPaths(WATER_SHADER_DIR, "water_fs_330.glsl"));
  return material;
}

/// \brief The bridge's functions, found as the plugin finds them.
struct Bridge
{
  /// \brief Load the bridge.
  public: Bridge()
  {
    this->library = dlopen("libwaves-ogre2-bridge.so", RTLD_NOW | RTLD_LOCAL);
    if (!this->library)
      return;
    this->create = reinterpret_cast<decltype(this->create)>(
        dlsym(this->library, "waves_ogre2_heightmap_create"));
    this->upload = reinterpret_cast<decltype(this->upload)>(
        dlsym(this->library, "waves_ogre2_heightmap_upload"));
    this->ready = reinterpret_cast<decltype(this->ready)>(
        dlsym(this->library, "waves_ogre2_heightmap_ready"));
    this->setTexFiltering = reinterpret_cast<decltype(this->setTexFiltering)>(
        dlsym(this->library, "waves_ogre2_heightmap_set_tex_filtering"));
    this->destroy = reinterpret_cast<decltype(this->destroy)>(
        dlsym(this->library, "waves_ogre2_heightmap_destroy"));
  }

  /// \brief Whether the bridge and all its functions were found.
  /// \return True if they were.
  public: bool Loaded() const
  {
    return this->create && this->upload && this->ready &&
           this->setTexFiltering && this->destroy;
  }

  /// \brief The library.
  public: void *library{nullptr};

  /// \brief Its functions, as Ogre2HeightMapBridge.hh declares them.
  public: decltype(&waves_ogre2_heightmap_create) create{nullptr};
  public: decltype(&waves_ogre2_heightmap_upload) upload{nullptr};
  public: decltype(&waves_ogre2_heightmap_ready) ready{nullptr};
  public: decltype(&waves_ogre2_heightmap_set_tex_filtering)
      setTexFiltering{nullptr};
  public: decltype(&waves_ogre2_heightmap_destroy) destroy{nullptr};
};

/// \brief Why a test is skipped when the engine does not start.
constexpr char kNoEngine[] = "ogre2 could not start: no GPU?";
}  // namespace

//////////////////////////////////////////////////
/// The texture takes grids of its own size, with or without the sideways
/// displacement and the foam, and refuses a grid of another size or no
/// heights at all, saying why.
TEST(HeightMapTexture, TakesGridsOfItsSizeOnly)
{
  const rendering::ScenePtr scene = Scene();
  if (!scene)
    GTEST_SKIP() << kNoEngine;
  const rendering::MaterialPtr material = WaterMaterial(scene);
  HeightMapTexture texture(scene, material, 8, "takes_grids_of_its_size");
  ASSERT_TRUE(texture.Ready());
  EXPECT_EQ(8u, texture.GridSize());

  const std::vector<double> grid(8 * 8, 0.25);
  EXPECT_TRUE(texture.Upload(grid.data(), grid.data(), grid.data(),
      grid.data(), 8));
  EXPECT_TRUE(texture.Upload(grid.data(), nullptr, nullptr, nullptr, 8));

  const std::vector<double> larger(16 * 16, 0.25);
  const std::size_t mismatches = gLog->Count("grid size mismatch");
  EXPECT_FALSE(texture.Upload(larger.data(), nullptr, nullptr, nullptr, 16));
  EXPECT_EQ(mismatches + 1, gLog->Count("grid size mismatch"));

  const std::size_t nulls = gLog->Count("null elevation grid");
  EXPECT_FALSE(texture.Upload(nullptr, grid.data(), grid.data(), nullptr, 8));
  EXPECT_EQ(nulls + 1, gLog->Count("null elevation grid"));

  // Still good after what it refused
  EXPECT_TRUE(texture.Upload(grid.data(), nullptr, nullptr, nullptr, 8));
}

//////////////////////////////////////////////////
/// The texture's own unit of the material can be given the filtering of
/// the bump and cube maps; a unit the material does not have cannot.
TEST(HeightMapTexture, FiltersTheUnitsTheMaterialHas)
{
  const rendering::ScenePtr scene = Scene();
  if (!scene)
    GTEST_SKIP() << kNoEngine;
  const rendering::MaterialPtr material = WaterMaterial(scene);
  HeightMapTexture texture(scene, material, 8, "filters_the_units");
  ASSERT_TRUE(texture.Ready());
  EXPECT_TRUE(texture.SetTexFiltering("heightMap"));
  EXPECT_FALSE(texture.SetTexFiltering("no_such_unit"));
}

//////////////////////////////////////////////////
/// A texture that could not be made, here for want of a scene or of a size,
/// is not ready and refuses everything, and is destroyed without harm.
TEST(HeightMapTexture, NotReadyWithoutASceneOrASize)
{
  const rendering::ScenePtr scene = Scene();
  if (!scene)
    GTEST_SKIP() << kNoEngine;
  const rendering::MaterialPtr material = WaterMaterial(scene);
  const std::vector<double> grid(8 * 8, 0.25);
  {
    HeightMapTexture texture(rendering::ScenePtr(), material, 8, "no_scene");
    EXPECT_FALSE(texture.Ready());
    EXPECT_FALSE(texture.Upload(grid.data(), nullptr, nullptr, nullptr, 8));
    EXPECT_FALSE(texture.SetTexFiltering("heightMap"));
  }
  {
    HeightMapTexture texture(scene, material, 0, "no_size");
    EXPECT_FALSE(texture.Ready());
    EXPECT_FALSE(texture.Upload(grid.data(), nullptr, nullptr, nullptr, 0));
  }
}

//////////////////////////////////////////////////
/// The bridge's C interface, as its header has it: no handle without a
/// scene, a name or a size; a handle without a material, which then has no
/// units to filter; uploads of the handle's own size only; and every
/// function safe on no handle.
TEST(HeightMapBridge, RefusesWhatItsHeaderSaysItRefuses)
{
  const rendering::ScenePtr scene = Scene();
  if (!scene)
    GTEST_SKIP() << kNoEngine;
  const Bridge bridge;
  ASSERT_NE(nullptr, bridge.library) << dlerror();
  ASSERT_TRUE(bridge.Loaded());
  const rendering::MaterialPtr material = WaterMaterial(scene);
  const std::vector<double> grid(8 * 8, 0.25);

  EXPECT_EQ(nullptr, bridge.create(nullptr, material.get(), 8, "no_scene"));
  EXPECT_EQ(nullptr, bridge.create(scene.get(), material.get(), 8, nullptr));
  EXPECT_EQ(nullptr, bridge.create(scene.get(), material.get(), 0, "no_size"));

  waves_heightmap_t bound =
      bridge.create(scene.get(), material.get(), 8, "bridge_bound");
  ASSERT_NE(nullptr, bound);
  EXPECT_EQ(1, bridge.ready(bound));
  EXPECT_EQ(1, bridge.upload(bound, grid.data(), grid.data(), grid.data(),
      grid.data(), 8, 8));
  EXPECT_EQ(0, bridge.upload(bound, nullptr, nullptr, nullptr, nullptr, 8, 8));
  const std::size_t mismatches = gLog->Count("grid size mismatch (4x8");
  EXPECT_EQ(0, bridge.upload(bound, grid.data(), nullptr, nullptr, nullptr,
      4, 8));
  EXPECT_EQ(mismatches + 1, gLog->Count("grid size mismatch (4x8"));
  EXPECT_EQ(1, bridge.setTexFiltering(bound, "heightMap"));
  EXPECT_EQ(0, bridge.setTexFiltering(bound, "no_such_unit"));
  EXPECT_EQ(0, bridge.setTexFiltering(bound, nullptr));
  bridge.destroy(bound);

  waves_heightmap_t unbound =
      bridge.create(scene.get(), nullptr, 8, "bridge_unbound");
  ASSERT_NE(nullptr, unbound);
  EXPECT_EQ(1, bridge.ready(unbound));
  EXPECT_EQ(1, bridge.upload(unbound, grid.data(), nullptr, nullptr, nullptr,
      8, 8));
  EXPECT_EQ(0, bridge.setTexFiltering(unbound, "heightMap"));
  bridge.destroy(unbound);

  EXPECT_EQ(0, bridge.ready(nullptr));
  EXPECT_EQ(0, bridge.upload(nullptr, grid.data(), nullptr, nullptr, nullptr,
      8, 8));
  EXPECT_EQ(0, bridge.setTexFiltering(nullptr, "heightMap"));
  bridge.destroy(nullptr);
}

//////////////////////////////////////////////////
/// What the texture and the bridge report is kept for the tests to read.
int main(int _argc, char **_argv)
{
  ::testing::InitGoogleTest(&_argc, _argv);
  gLog = ServerLog::Keep();
  return RUN_ALL_TESTS();
}
