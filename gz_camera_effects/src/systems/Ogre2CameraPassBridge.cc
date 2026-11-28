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

// The renderer's own OpenGL, for the one thing Ogre does not offer:
// whether a shader compiles, before it is drawn
#define GL_GLEXT_PROTOTYPES
#include <GL/gl.h>
#include <GL/glext.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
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
#include <OgreBitwise.h>
#include <OgreGpuProgramParams.h>
#include <OgreHighLevelGpuProgram.h>
#include <OgreHighLevelGpuProgramManager.h>
#include <OgreHlmsDatablock.h>
#include <OgreHlmsSamplerblock.h>
#include <OgreMaterial.h>
#include <OgreMaterialManager.h>
#include <OgrePass.h>
#include <OgrePixelFormatGpu.h>
#include <OgreRenderSystem.h>
#include <OgreResourceGroupManager.h>
#include <OgreRoot.h>
#include <OgreStagingTexture.h>
#include <OgreTechnique.h>
#include <OgreTextureBox.h>
#include <OgreTextureGpu.h>
#include <OgreTextureGpuManager.h>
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

//////////////////////////////////////////////////
/// \brief Whether a shader compiles. Ogre compiles a shader when it first
/// draws with it, and throws from the middle of the frame if it does not,
/// where nothing catches it: so it is tried here first. Render thread,
/// with the renderer's context current.
/// \param[in] _type GL_VERTEX_SHADER or GL_FRAGMENT_SHADER.
/// \param[in] _source The GLSL source.
/// \param[out] _log What the compiler said, if it does not.
/// \return False if it does not compile.
bool Compiles(GLenum _type, const std::string &_source, std::string &_log)
{
  const GLuint shader = glCreateShader(_type);
  // No context to ask
  if (shader == 0u)
    return true;
  const char *text = _source.c_str();
  glShaderSource(shader, 1, &text, nullptr);
  glCompileShader(shader);
  GLint compiled = GL_FALSE;
  glGetShaderiv(shader, GL_COMPILE_STATUS, &compiled);
  if (compiled != GL_TRUE)
  {
    GLint length = 0;
    glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &length);
    std::vector<char> log(static_cast<std::size_t>(std::max(length, 1)), 0);
    glGetShaderInfoLog(shader, static_cast<GLsizei>(log.size()), nullptr,
                       log.data());
    _log = log.data();
    // Without the compiler's last line ends
    while (!_log.empty() && (_log.back() == '\n' || _log.back() == '\r'))
      _log.pop_back();
  }
  glDeleteShader(shader);
  return compiled == GL_TRUE;
}

/// \brief A full screen pass over the image the passes before it left,
/// with a map of the system's if it asked for one.
class CameraPass : public gz::rendering::Ogre2RenderPass
{
  /// \brief Constructor.
  /// \param[in] _vs GLSL source of the vertex shader.
  /// \param[in] _fs GLSL source of the fragment shader.
  /// \param[in] _label A short name, for the log and Ogre's resources.
  /// \param[in] _mapWidth Texels across the map; 0 for none.
  /// \param[in] _mapHeight Texels down the map; 0 for none.
  /// \param[in] _byteMap Whether a byte map of the map's size comes too.
  /// \param[in] _link The calls back into the system.
  public: CameraPass(const std::string &_vs, const std::string &_fs,
                     const std::string &_label, unsigned int _mapWidth,
                     unsigned int _mapHeight, bool _byteMap,
                     std::shared_ptr<Link> _link);

  /// \brief Destructor: frees what it made in Ogre. Render thread, as the
  /// camera that owns it goes.
  public: ~CameraPass() override;

  // Documentation inherited
  public: bool IsEnabled() const override;

  // Documentation inherited
  public: void PreRender(const gz::rendering::CameraPtr &_camera) override;

  // Documentation inherited
  public: void CreateRenderPass() override;

  /// \brief Where the pass goes among its camera's: see
  /// camera_pass_ogre2_attach. Set as it is attached.
  public: int order{0};

  /// \brief Give up: log once, draw nothing from now on.
  /// \param[in] _why What went wrong.
  private: void Fail(const std::string &_why);

  /// \brief Copy a map into the texture, as half floats.
  /// \param[in] _map mapWidth * mapHeight * 2 floats.
  private: void Upload(const float *_map);

  /// \brief Copy a byte map into its texture.
  /// \param[in] _bytes mapWidth * mapHeight bytes.
  private: void UploadBytes(const uint8_t *_bytes);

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

  /// \brief Texels across and down the map; 0 for a pass with none.
  private: const unsigned int mapWidth;
  private: const unsigned int mapHeight;

  /// \brief The map's texture. Null with no map, and until created.
  private: Ogre::TextureGpu *texture{nullptr};

  /// \brief Whether a byte map comes with the map, and its texture: null
  /// without one, and until created.
  private: const bool byteMap;
  private: Ogre::TextureGpu *byteTexture{nullptr};

  /// \brief The texture manager, which owns the texture.
  private: Ogre::TextureGpuManager *manager{nullptr};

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
    const std::string &_label, unsigned int _mapWidth,
    unsigned int _mapHeight, bool _byteMap, std::shared_ptr<Link> _link)
  : vs(_vs), fs(_fs), label(_label), link(std::move(_link)),
    mapWidth(_mapWidth), mapHeight(_mapHeight), byteMap(_byteMap)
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
    // The material, which samples the texture, first
    if (this->material)
      Ogre::MaterialManager::getSingleton().remove(this->material);
    if (this->manager && this->texture)
      this->manager->destroyTexture(this->texture);
    if (this->manager && this->byteTexture)
      this->manager->destroyTexture(this->byteTexture);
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
      const uint8_t *bytes{nullptr};
      const float *map =
          this->link->pull(this->link->context, stamp, this->fx, &bytes);
      // The maps are the system's until its next pull, which this lock
      // keeps from coming: upload them now
      if (map && this->texture)
        this->Upload(map);
      if (bytes && this->byteTexture)
        this->UploadBytes(bytes);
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
    if (this->texture)
    {
      params->setNamedConstant("texel", Ogre::Vector2(
          1.0f / static_cast<float>(this->mapWidth),
          1.0f / static_cast<float>(this->mapHeight)));
    }
  }
  catch (const std::exception &_e)
  {
    this->Fail(_e.what());
  }
}

//////////////////////////////////////////////////
void CameraPass::Upload(const float *_map)
{
  // Two half floats a texel: what the shader reads, a quarter of four
  // floats, converted in the one copy into the staging texture
  this->texture->scheduleTransitionTo(Ogre::GpuResidency::Resident);
  Ogre::StagingTexture *staging = this->manager->getStagingTexture(
      this->mapWidth, this->mapHeight, 1u, 1u, Ogre::PFG_RG16_FLOAT);
  if (!staging)
    throw std::runtime_error("no staging texture for its map");
  staging->startMapRegion();
  Ogre::TextureBox box = staging->mapRegion(this->mapWidth, this->mapHeight,
      1u, 1u, Ogre::PFG_RG16_FLOAT);
  for (unsigned int row = 0; row < this->mapHeight; ++row)
  {
    auto *dst = reinterpret_cast<std::uint16_t *>(box.at(0, row, 0));
    const float *src =
        _map + static_cast<std::size_t>(row) * this->mapWidth * 2;
    for (unsigned int k = 0; k < this->mapWidth * 2; ++k)
      dst[k] = Ogre::Bitwise::floatToHalf(src[k]);
  }
  staging->stopMapRegion();
  staging->upload(box, this->texture, 0u);
  this->manager->removeStagingTexture(staging);
  if (!this->texture->isDataReady())
    this->texture->notifyDataIsReady();
}

//////////////////////////////////////////////////
void CameraPass::UploadBytes(const uint8_t *_bytes)
{
  this->byteTexture->scheduleTransitionTo(Ogre::GpuResidency::Resident);
  Ogre::StagingTexture *staging = this->manager->getStagingTexture(
      this->mapWidth, this->mapHeight, 1u, 1u, Ogre::PFG_R8_UNORM);
  if (!staging)
    throw std::runtime_error("no staging texture for its byte map");
  staging->startMapRegion();
  Ogre::TextureBox box = staging->mapRegion(this->mapWidth, this->mapHeight,
      1u, 1u, Ogre::PFG_R8_UNORM);
  for (unsigned int row = 0; row < this->mapHeight; ++row)
  {
    std::memcpy(box.at(0, row, 0),
                _bytes + static_cast<std::size_t>(row) * this->mapWidth,
                this->mapWidth);
  }
  staging->stopMapRegion();
  staging->upload(box, this->byteTexture, 0u);
  this->manager->removeStagingTexture(staging);
  if (!this->byteTexture->isDataReady())
    this->byteTexture->notifyDataIsReady();
}

//////////////////////////////////////////////////
void CameraPass::CreateRenderPass()
{
  if (!this->ogreCompositorNodeDefName.empty() || this->failed)
    return;
  try
  {
    // One material, map and node definition per pass, so two cameras
    // never share numbers.
    static int counter = 0;
    const std::string id = this->label + "_" + std::to_string(counter++);
    const std::string group =
        Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME;

    std::string log;
    if (!Compiles(GL_VERTEX_SHADER, this->vs, log) ||
        !Compiles(GL_FRAGMENT_SHADER, this->fs, log))
    {
      throw std::runtime_error("its shaders do not compile: " + log);
    }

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

    // Unit 1: the map, all zeros until the first pull that brings one.
    if (this->mapWidth > 0u && this->mapHeight > 0u)
    {
      this->manager = gz::rendering::Ogre2RenderEngine::Instance()
          ->OgreRoot()->getRenderSystem()->getTextureGpuManager();
      this->texture = this->manager->createOrRetrieveTexture(
          "CameraPassMap_" + id, Ogre::GpuPageOutStrategy::SaveToSystemRam,
          Ogre::TextureFlags::ManualTexture, Ogre::TextureTypes::Type2D);
      this->texture->setResolution(this->mapWidth, this->mapHeight);
      this->texture->setNumMipmaps(1u);
      this->texture->setPixelFormat(Ogre::PFG_RG16_FLOAT);
      Ogre::TextureUnitState *unit = pass->createTextureUnitState();
      unit->setTexture(this->texture);
      unit->setSamplerblock(samplerblock);
      const std::vector<float> zeros(
          static_cast<std::size_t>(this->mapWidth) * this->mapHeight * 2,
          0.0f);
      this->Upload(zeros.data());
    }

    // Unit 2: the byte map, all zeros until the first pull that brings one.
    if (this->texture && this->byteMap)
    {
      this->byteTexture = this->manager->createOrRetrieveTexture(
          "CameraPassBytes_" + id, Ogre::GpuPageOutStrategy::SaveToSystemRam,
          Ogre::TextureFlags::ManualTexture, Ogre::TextureTypes::Type2D);
      this->byteTexture->setResolution(this->mapWidth, this->mapHeight);
      this->byteTexture->setNumMipmaps(1u);
      this->byteTexture->setPixelFormat(Ogre::PFG_R8_UNORM);
      Ogre::TextureUnitState *unit = pass->createTextureUnitState();
      unit->setTexture(this->byteTexture);
      unit->setSamplerblock(samplerblock);
      const std::vector<uint8_t> zeros(
          static_cast<std::size_t>(this->mapWidth) * this->mapHeight, 0u);
      this->UploadBytes(zeros.data());
    }

    Ogre::GpuProgramParametersSharedPtr fsParams =
        pass->getFragmentProgramParameters();
    // A shader need not use every number the pass offers
    fsParams->setIgnoreMissingParams(true);
    fsParams->setNamedConstant("RT", 0);
    if (this->texture)
      fsParams->setNamedConstant("map", 1);
    if (this->byteTexture)
      fsParams->setNamedConstant("byteMap", 2);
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
    const char *_label, int _mapWidth, int _mapHeight, int _byteMap,
    camera_pass_pull_t _pull, camera_pass_wanted_t _wanted, void *_context)
{
  if (!_vs || !_fs || !_label || !*_vs || !*_fs || !*_label || !_pull ||
      !_wanted)
  {
    return nullptr;
  }
  // No map, or one with both sides in range
  const bool noMap = _mapWidth == 0 && _mapHeight == 0;
  if (!noMap && (_mapWidth < 1 || _mapHeight < 1 ||
      _mapWidth > CAMERA_PASS_MAP_MAX || _mapHeight > CAMERA_PASS_MAP_MAX))
  {
    return nullptr;
  }
  // A byte map only beside a map
  if (_byteMap && noMap)
    return nullptr;
  try
  {
    auto handle = std::make_unique<Handle>();
    handle->link = std::make_shared<Link>();
    handle->link->pull = _pull;
    handle->link->wanted = _wanted;
    handle->link->context = _context;
    handle->pass = std::make_shared<CameraPass>(_vs, _fs, _label,
        static_cast<unsigned int>(_mapWidth),
        static_cast<unsigned int>(_mapHeight), _byteMap != 0, handle->link);
    return handle.release();
  }
  catch (...)
  {
    return nullptr;
  }
}

//////////////////////////////////////////////////
int camera_pass_ogre2_attach(camera_pass_t _pass, void *_camera, int _order)
{
  if (!_pass || !_camera)
    return 0;
  auto *handle = static_cast<Handle *>(_pass);
  if (!handle->pass)
    return 0;
  try
  {
    auto *camera = static_cast<gz::rendering::Camera *>(_camera);
    handle->pass->order = _order;
    // Where each pass stands: this bridge's with a negative order, the
    // camera's own, then this bridge's others; by order within a side
    const auto rank = [](const gz::rendering::RenderPassPtr &_p)
    {
      const auto ours = std::dynamic_pointer_cast<CameraPass>(_p);
      if (!ours)
        return std::make_pair(0, 0);
      return std::make_pair(ours->order < 0 ? -1 : 1, ours->order);
    };
    std::vector<gz::rendering::RenderPassPtr> before;
    for (unsigned int i = 0; i < camera->RenderPassCount(); ++i)
      before.push_back(camera->RenderPassByIndex(i));
    std::vector<gz::rendering::RenderPassPtr> sorted = before;
    sorted.push_back(handle->pass);
    // Stable: equal passes stay as they were attached
    std::stable_sort(sorted.begin(), sorted.end(),
        [&rank](const gz::rendering::RenderPassPtr &_a,
                const gz::rendering::RenderPassPtr &_b)
        {
          return rank(_a) < rank(_b);
        });
    if (sorted.back() == handle->pass &&
        std::equal(before.begin(), before.end(), sorted.begin()))
    {
      // Already in order with this one last
      camera->AddRenderPass(handle->pass);
    }
    else
    {
      // The camera only adds at the end: all out, and back in order
      for (const auto &pass : before)
        camera->RemoveRenderPass(pass);
      for (const auto &pass : sorted)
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
