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
#include "Ogre2CameraPassBridge.hh"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Angle.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/ogre2/Ogre2RenderEngine.hh>
#include <gz/rendering/ogre2/Ogre2RenderPass.hh>

#include <Compositor/OgreCompositorManager2.h>
#include <Compositor/OgreCompositorNodeDef.h>
#include <Compositor/Pass/PassQuad/OgreCompositorPassQuadDef.h>
#include <OgreGpuProgramParams.h>
#include <OgreHighLevelGpuProgram.h>
#include <OgreHighLevelGpuProgramManager.h>
#include <OgreHlmsDatablock.h>
#include <OgreHlmsSamplerblock.h>
#include <OgreMaterial.h>
#include <OgreMaterialManager.h>
#include <OgrePass.h>
#include <OgreResourceGroupManager.h>
#include <OgreRoot.h>
#include <OgreTechnique.h>
#include <OgreTextureUnitState.h>

namespace
{
/// \brief What a handle and its pass share: the calls back into the
/// system, cut when the handle goes.
struct Link
{
  /// \brief Held across a call, and when the calls are cut.
  std::mutex mutex;

  /// \brief The system's functions; null once the handle went.
  camera_pass_pull_t pull{nullptr};
  camera_pass_wanted_t wanted{nullptr};

  /// \brief Their context.
  void *context{nullptr};
};

/// \brief A full screen pass over the image the passes before it left.
class CameraPass : public gz::rendering::Ogre2RenderPass
{
  /// \brief Constructor.
  /// \param[in] _vs GLSL source of the vertex shader.
  /// \param[in] _fs GLSL source of the fragment shader.
  /// \param[in] _label A short name, for the log and Ogre's resources.
  /// \param[in] _link The calls back into the system.
  public: CameraPass(const std::string &_vs, const std::string &_fs,
                     const std::string &_label, std::shared_ptr<Link> _link);

  /// \brief Destructor: frees what it made in Ogre. Render thread, as the
  /// camera that owns it goes.
  public: ~CameraPass() override;

  // Documentation inherited
  public: bool IsEnabled() const override;

  // Documentation inherited
  public: void PreRender(const gz::rendering::CameraPtr &_camera) override;

  // Documentation inherited
  public: void CreateRenderPass() override;

  /// \brief Give up: log once, draw nothing from now on.
  /// \param[in] _why What went wrong.
  private: void Fail(const std::string &_why);

  /// \brief Whether Ogre found a shader not to compile when it first drew
  /// it.
  /// \return True if one did not.
  private: bool CompileError() const;

  /// \brief GLSL sources, and the name.
  private: std::string vs;
  private: std::string fs;
  private: std::string label;

  /// \brief The calls back into the system.
  private: std::shared_ptr<Link> link;

  /// \brief This pass's material and programs. Null until created.
  private: Ogre::MaterialPtr material;
  private: Ogre::HighLevelGpuProgramPtr vsProgram;
  private: Ogre::HighLevelGpuProgramPtr fsProgram;

  /// \brief The shader's block of numbers, as the last pull left it.
  private: float fx[CAMERA_PASS_VEC4 * 4]{};

  /// \brief Set once the pass gave up.
  private: bool failed{false};
};

/// \brief What a handle holds: the pass until a camera owns it, and the
/// link to cut.
struct Handle
{
  /// \brief The pass, until it is attached.
  std::shared_ptr<CameraPass> pass;

  /// \brief The calls back into the system.
  std::shared_ptr<Link> link;
};

//////////////////////////////////////////////////
CameraPass::CameraPass(const std::string &_vs, const std::string &_fs,
    const std::string &_label, std::shared_ptr<Link> _link)
  : vs(_vs), fs(_fs), label(_label), link(std::move(_link))
{
  // Off until the system says it is wanted
  this->enabled = false;
}

//////////////////////////////////////////////////
CameraPass::~CameraPass()
{
  if (!Ogre::Root::getSingletonPtr())
    return;
  try
  {
    // The node definition this pass added, as gz-rendering's own render
    // targets remove theirs: the camera's workspace that used it is gone
    // with the camera that owned this pass
    auto *compositorManager = Ogre::Root::getSingleton().getCompositorManager2();
    if (compositorManager && !this->ogreCompositorNodeDefName.empty() &&
        compositorManager->hasNodeDefinition(this->ogreCompositorNodeDefName))
    {
      compositorManager->removeNodeDefinition(this->ogreCompositorNodeDefName);
    }
    if (this->material)
      Ogre::MaterialManager::getSingleton().remove(this->material);
    auto &programs = Ogre::HighLevelGpuProgramManager::getSingleton();
    if (this->vsProgram)
      programs.remove(this->vsProgram);
    if (this->fsProgram)
      programs.remove(this->fsProgram);
  }
  catch (...)
  {
    // Ogre may have shut its managers down first, on exit.
  }
}

//////////////////////////////////////////////////
void CameraPass::Fail(const std::string &_why)
{
  if (!this->failed)
  {
    gzerr << "[" << this->label << "] " << _why << "; the pass draws "
          << "nothing\n";
  }
  this->failed = true;
}

//////////////////////////////////////////////////
bool CameraPass::CompileError() const
{
  return (this->vsProgram && this->vsProgram->hasCompileError()) ||
      (this->fsProgram && this->fsProgram->hasCompileError());
}

//////////////////////////////////////////////////
bool CameraPass::IsEnabled() const
{
  // Asked before the passes are chained for a frame, so asked of the
  // system now. A shader that did not compile in the frame before takes
  // the pass out of the next one.
  if (this->failed || this->CompileError())
    return false;
  const std::lock_guard<std::mutex> lock(this->link->mutex);
  return this->link->wanted && this->link->wanted(this->link->context) != 0;
}

//////////////////////////////////////////////////
void CameraPass::PreRender(const gz::rendering::CameraPtr &_camera)
{
  if (this->failed || !_camera)
    return;
  try
  {
    if (this->CompileError())
      throw std::runtime_error("its shaders do not compile");
    {
      const std::lock_guard<std::mutex> lock(this->link->mutex);
      if (!this->link->pull)
        return;
      const double stamp = std::chrono::duration<double>(
          _camera->Scene()->Time()).count();
      this->link->pull(this->link->context, stamp, this->fx);
    }
    if (!this->material)
      return;
    Ogre::GpuProgramParametersSharedPtr params =
        this->material->getTechnique(0)->getPass(0)
        ->getFragmentProgramParameters();
    const double w = std::max(1u, _camera->ImageWidth());
    const double h = std::max(1u, _camera->ImageHeight());
    params->setNamedConstant("fx", this->fx, CAMERA_PASS_VEC4, 4);
    params->setNamedConstant("aspect", static_cast<Ogre::Real>(w / h));
    params->setNamedConstant("tanHalfH",
        static_cast<Ogre::Real>(std::tan(_camera->HFOV().Radian() / 2.0)));
    params->setNamedConstant("pixel", Ogre::Vector2(
        static_cast<float>(1.0 / w), static_cast<float>(1.0 / h)));
  }
  catch (const std::exception &_e)
  {
    this->Fail(_e.what());
  }
}

//////////////////////////////////////////////////
void CameraPass::CreateRenderPass()
{
  if (!this->ogreCompositorNodeDefName.empty() || this->failed)
    return;
  try
  {
    // One material and node definition per pass, so two cameras never
    // share numbers.
    static int counter = 0;
    const std::string id = this->label + "_" + std::to_string(counter++);
    const std::string group =
        Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME;

    auto &programs = Ogre::HighLevelGpuProgramManager::getSingleton();
    this->vsProgram = programs.createProgram(
        "CameraPassVS_" + id, group, "glsl", Ogre::GPT_VERTEX_PROGRAM);
    this->vsProgram->setSource(this->vs);
    this->vsProgram->load();
    this->fsProgram = programs.createProgram(
        "CameraPassFS_" + id, group, "glsl", Ogre::GPT_FRAGMENT_PROGRAM);
    this->fsProgram->setSource(this->fs);
    this->fsProgram->load();
    if (this->CompileError())
      throw std::runtime_error("its shaders do not compile");

    const std::string materialName = "CameraPass_" + id;
    this->material = Ogre::MaterialManager::getSingleton().create(
        materialName, group);
    Ogre::Pass *pass = this->material->getTechnique(0)->getPass(0);
    Ogre::HlmsMacroblock macroblock;
    macroblock.mDepthCheck = false;
    macroblock.mDepthWrite = false;
    macroblock.mCullMode = Ogre::CULL_NONE;
    pass->setMacroblock(macroblock);
    pass->setVertexProgram(this->vsProgram->getName());
    pass->setFragmentProgram(this->fsProgram->getName());
    pass->getVertexProgramParameters()->setNamedAutoConstant("worldViewProj",
        Ogre::GpuProgramParameters::ACT_WORLDVIEWPROJ_MATRIX);

    Ogre::HlmsSamplerblock samplerblock;
    samplerblock.setAddressingMode(Ogre::TAM_CLAMP);
    samplerblock.setFiltering(Ogre::TFO_BILINEAR);
    // Unit 0: the image so far, set by the compositor.
    pass->createTextureUnitState()->setSamplerblock(samplerblock);

    Ogre::GpuProgramParametersSharedPtr fsParams =
        pass->getFragmentProgramParameters();
    // A shader need not use every number the pass offers
    fsParams->setIgnoreMissingParams(true);
    fsParams->setNamedConstant("RT", 0);
    this->material->load();

    // The node gz-rendering's render target chains between the scene pass
    // and the final pass, as Ogre2GaussianNoisePass builds it: a quad of
    // this material from rt_input into rt_output, then the two swapped.
    Ogre::CompositorManager2 *compositorManager =
        gz::rendering::Ogre2RenderEngine::Instance()->OgreRoot()
        ->getCompositorManager2();
    const std::string nodeName = "CameraPassNode_" + id;
    Ogre::CompositorNodeDef *nodeDef =
        compositorManager->addNodeDefinition(nodeName);
    nodeDef->addTextureSourceName("rt_input", 0,
        Ogre::TextureDefinitionBase::TEXTURE_INPUT);
    nodeDef->addTextureSourceName("rt_output", 1,
        Ogre::TextureDefinitionBase::TEXTURE_INPUT);
    nodeDef->setNumTargetPass(1);
    Ogre::CompositorTargetDef *targetDef =
        nodeDef->addTargetPass("rt_output");
    targetDef->setNumPasses(1);
    auto *quad = static_cast<Ogre::CompositorPassQuadDef *>(
        targetDef->addPass(Ogre::PASS_QUAD));
    quad->mMaterialName = materialName;
    quad->addQuadTextureSource(0, "rt_input");
    nodeDef->mapOutputChannel(0, "rt_output");
    nodeDef->mapOutputChannel(1, "rt_input");

    // Last, so a throw above leaves the pass uncreated.
    this->ogreCompositorNodeDefName = nodeName;
  }
  catch (const std::exception &_e)
  {
    this->Fail(_e.what());
  }
}
}  // namespace

extern "C"
{
//////////////////////////////////////////////////
int camera_pass_ogre2_abi_version(void)
{
  return CAMERA_PASS_OGRE2_ABI;
}

//////////////////////////////////////////////////
camera_pass_t camera_pass_ogre2_create(const char *_vs, const char *_fs,
    const char *_label, camera_pass_pull_t _pull,
    camera_pass_wanted_t _wanted, void *_context)
{
  if (!_vs || !_fs || !_label || !*_vs || !*_fs || !*_label || !_pull ||
      !_wanted)
  {
    return nullptr;
  }
  try
  {
    auto handle = std::make_unique<Handle>();
    handle->link = std::make_shared<Link>();
    handle->link->pull = _pull;
    handle->link->wanted = _wanted;
    handle->link->context = _context;
    handle->pass = std::make_shared<CameraPass>(_vs, _fs, _label,
                                                handle->link);
    return handle.release();
  }
  catch (...)
  {
    return nullptr;
  }
}

//////////////////////////////////////////////////
int camera_pass_ogre2_attach(camera_pass_t _pass, void *_camera, int _last)
{
  if (!_pass || !_camera)
    return 0;
  auto *handle = static_cast<Handle *>(_pass);
  if (!handle->pass)
    return 0;
  try
  {
    auto *camera = static_cast<gz::rendering::Camera *>(_camera);
    if (_last)
    {
      camera->AddRenderPass(handle->pass);
    }
    else
    {
      // First in the chain: taken out and put back after this one
      std::vector<gz::rendering::RenderPassPtr> after;
      for (unsigned int i = 0; i < camera->RenderPassCount(); ++i)
        after.push_back(camera->RenderPassByIndex(i));
      for (const auto &pass : after)
        camera->RemoveRenderPass(pass);
      camera->AddRenderPass(handle->pass);
      for (const auto &pass : after)
        camera->AddRenderPass(pass);
    }
    // The camera owns it now; the handle keeps only the link
    handle->pass.reset();
    return 1;
  }
  catch (const std::exception &_e)
  {
    gzerr << "[CameraPass] the camera did not take the pass: " << _e.what()
          << "\n";
  }
  catch (...)
  {
    gzerr << "[CameraPass] the camera did not take the pass\n";
  }
  return 0;
}

//////////////////////////////////////////////////
void camera_pass_ogre2_destroy(camera_pass_t _pass)
{
  if (!_pass)
    return;
  auto *handle = static_cast<Handle *>(_pass);
  {
    // Waits for a call in progress, then cuts the rest
    const std::lock_guard<std::mutex> lock(handle->link->mutex);
    handle->link->pull = nullptr;
    handle->link->wanted = nullptr;
    handle->link->context = nullptr;
  }
  delete handle;
}
}
