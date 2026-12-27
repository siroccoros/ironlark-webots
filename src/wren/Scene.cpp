// Copyright 1996-2024 Cyberbotics Ltd.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "Scene.hpp"

#include "Camera.hpp"
#include "ColorUtils.hpp"
#include "Config.hpp"
#include "Constants.hpp"
#include "ContainerUtils.hpp"
#include "Debug.hpp"
#include "DirectionalLight.hpp"
#include "DynamicMesh.hpp"
#include "GlState.hpp"
#include "GlUser.hpp"
#include "Id.hpp"
#include "Material.hpp"
#include "Node.hpp"
#include "Overlay.hpp"
#include "PbrMaterial.hpp"
#include "PhongMaterial.hpp"
#include "PointLight.hpp"
#include "Renderable.hpp"
#include "ShaderProgram.hpp"
#include "SpotLight.hpp"
#include "StaticMesh.hpp"
#include "Transform.hpp"
#include "UniformBuffer.hpp"
#include "Viewport.hpp"

#include <wren/renderable.h>
#include <wren/scene.h>

#ifdef __EMSCRIPTEN__
#include <GL/gl.h>
#include <GLES3/gl3.h>
#else
#include <glad/glad.h>
#endif

#include <algorithm>
#include <deque>
#include <memory>

#define INVERSE_LOG2 1.442695

namespace wren {

  Scene *Scene::cInstance = NULL;

  Scene *Scene::instance() {
    if (!Scene::cInstance)
      Scene::cInstance = new Scene();

    return Scene::cInstance;
  }

  void Scene::init() {
    if (glstate::isInitialized())
      return;

    glstate::init();
  }

  void Scene::applyPendingUpdates() {
    // Apply OpenGL state changes
    GlUser::applyGl();
  }

  void Scene::reset() {
    IdPhongMaterial::resetCounter();
    IdPbrMaterial::resetCounter();
    IdMesh::resetCounter();

    mDirectionalLightsActive.clear();
    mPointLightsActive.clear();
    mSpotLightsActive.clear();

    mDirectionalLightsInactive.clear();
    mPointLightsInactive.clear();
    mSpotLightsInactive.clear();
    mLidarRaycaster.resetStatic();

    // Apply modifications before reset
    GlUser::applyGl();

    debug::printCacheContents();

    // Check for leaks
    assert(!PhongMaterial::cachedItemCount());
    assert(!PbrMaterial::cachedItemCount());
    assert(!StaticMesh::cachedItemCount());
    assert(!Texture2d::cachedItemCount());
  }

  void Scene::getMainBuffer(int width, int height, unsigned int format, unsigned int data_type, void *buffer) {
    glstate::bindFrameBuffer(instance()->mMainViewport->frameBuffer()->glName());
    glReadBuffer(GL_COLOR_ATTACHMENT0);
    glFinish();
    glReadPixels(0, 0, width, height, format, data_type, buffer);
  }

  void Scene::initFrameCapture(int pixelBufferCount, unsigned int *pixelBufferIds, int frameSize) {
    mPixelBufferCount = pixelBufferCount;
    mPixelBufferIds = pixelBufferIds;
    glGenBuffers(mPixelBufferCount, mPixelBufferIds);
    for (int i = 0; i < mPixelBufferCount; ++i) {
      glBindBuffer(GL_PIXEL_PACK_BUFFER, mPixelBufferIds[i]);
      glBufferData(GL_PIXEL_PACK_BUFFER, frameSize, NULL, GL_STREAM_READ);
    }
  }

  void Scene::bindPixelBuffer(int buffer) {
    glBindBuffer(GL_PIXEL_PACK_BUFFER, buffer);
  }

  void *Scene::mapPixelBuffer(unsigned int accessMode) {
#ifdef __EMSCRIPTEN__
    return NULL;
#else
    return glMapBuffer(GL_PIXEL_PACK_BUFFER, accessMode);
#endif
  }
  void Scene::unMapPixelBuffer() {
    glUnmapBuffer(GL_PIXEL_PACK_BUFFER);
  }

  void Scene::terminateFrameCapture() {
    glDeleteBuffers(mPixelBufferCount, mPixelBufferIds);
    glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
    mPixelBufferCount = 0;
    mPixelBufferIds = NULL;
  }

  void Scene::addLight(LightNode *light) {
    switch (light->type()) {
      case LightNode::TYPE_DIRECTIONAL:
        if (light->on())
          mDirectionalLightsActive.push_back(reinterpret_cast<DirectionalLight *>(light));
        else
          mDirectionalLightsInactive.push_back(reinterpret_cast<DirectionalLight *>(light));
        break;
      case LightNode::TYPE_POINT:
        if (light->on())
          mPointLightsActive.push_back(reinterpret_cast<PointLight *>(light));
        else
          mPointLightsInactive.push_back(reinterpret_cast<PointLight *>(light));
        break;
      case LightNode::TYPE_SPOT:
        if (light->on())
          mSpotLightsActive.push_back(reinterpret_cast<SpotLight *>(light));
        else
          mSpotLightsInactive.push_back(reinterpret_cast<SpotLight *>(light));
        break;
      default:
        assert(false);
    }
  }

  void Scene::removeLight(LightNode *light) {
    switch (light->type()) {
      case LightNode::TYPE_DIRECTIONAL:
        if (light->on())
          containerutils::removeElementFromVector(mDirectionalLightsActive, reinterpret_cast<DirectionalLight *>(light));
        else
          containerutils::removeElementFromVector(mDirectionalLightsInactive, reinterpret_cast<DirectionalLight *>(light));
        break;
      case LightNode::TYPE_POINT:
        if (light->on())
          containerutils::removeElementFromVector(mPointLightsActive, reinterpret_cast<PointLight *>(light));
        else
          containerutils::removeElementFromVector(mPointLightsInactive, reinterpret_cast<PointLight *>(light));
        break;
      case LightNode::TYPE_SPOT:
        if (light->on())
          containerutils::removeElementFromVector(mSpotLightsActive, reinterpret_cast<SpotLight *>(light));
        else
          containerutils::removeElementFromVector(mSpotLightsInactive, reinterpret_cast<SpotLight *>(light));
        break;
      default:
        assert(false);
    }
  }

  void Scene::setFog(WrSceneFogType fogType, WrSceneFogDepthType depthType, const glm::vec4 &color, float density, float start,
                     float end) {
    mIsFogDirty = true;
    mFog.mMode = glm::vec2(fogType, depthType);
    mFog.mColor = colorutils::srgbToLinear(color);
    // To speed up computation of a floating point exponent, we use the fact that e^(x) = 2^(x/log_e(2))
    // The operation is faster under the assumption that exp2() is faster than exp()
    mFog.mParams = glm::vec4(density * INVERSE_LOG2, density * density * INVERSE_LOG2, end, 1.0f / glm::abs(end - start));
  }

  void Scene::setSkybox(Renderable *renderable) {
    mSkybox = renderable;
    if (mSkybox) {
      mSkybox->defaultMaterial()->setEffectiveProgram(Material::MATERIAL_PROGRAM_DEFAULT);
      mSkybox->setEffectiveMaterial(mSkybox->defaultMaterial());
    }
  }

  void Scene::setHdrClearQuad(Renderable *renderable) {
    mHdrClearQuad = renderable;
    if (mHdrClearQuad) {
      mHdrClearQuad->defaultMaterial()->setEffectiveProgram(Material::MATERIAL_PROGRAM_DEFAULT);
      mHdrClearQuad->setEffectiveMaterial(mHdrClearQuad->defaultMaterial());
    }
  }

  int Scene::computeNodeCount() const {
    return 1 + mRoot->computeChildCount();
  }
  void Scene::printSceneTree() {
    debug::printSceneTree();
  }

  void Scene::render(bool culling, bool offScreen) {
    assert(glstate::isInitialized());

    ++mFrameCounter;
    DEBUG("\nScene::render: total nodes=" << Scene::computeNodeCount() << ", frame=" << mFrameCounter);

    // debug::printCacheContents();
    // debug::printSceneTree();

    renderToViewports({mMainViewport}, culling, offScreen);
  }

  void Scene::renderToViewports(const std::vector<Viewport *> &viewports, bool culling, bool offScreen) {
    assert(glstate::isInitialized());

    DEBUG("Notify frame listeners...");

    for (auto listener : mListeners)
      listener();

    DEBUG("\nScene::renderToViewports: viewports.size()=" << viewports.size());

    prepareRender();

    for (Viewport *viewport : viewports) {
      mCurrentViewport = viewport;

      glstate::setDefaultState();
      mCurrentViewport->updateUniforms();
      mCurrentViewport->bind();
      mCurrentViewport->clear();

      // Simplified rendering in case use material is set (for example when picking)
      if (Renderable::useMaterial()) {
        DEBUG("Rendering using material \"" << Renderable::useMaterial() << "\"");
        for (int i = 0; i < WR_RENDERABLE_DRAWING_ORDER_COUNT; ++i) {
          if (!mRenderQueues[i].size())
            continue;

          RenderQueueIterator firstInvisibleRenderable =
            partitionByVisibility(mRenderQueues[i].begin(), mRenderQueues[i].end());
          RenderQueueIterator firstCulledRenderable =
            partitionByViewability(mRenderQueues[i].begin(), firstInvisibleRenderable);

          // Only render Renderables that have the optional material currently in use
          RenderQueueIterator firstWithoutUseMaterial = partitionByUseMaterial(mRenderQueues[i].begin(), firstCulledRenderable);
          if (firstWithoutUseMaterial == mRenderQueues[i].begin())
            continue;

          if (mClearDepth && i > 0)
            glClear(GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);

          // Single-material passes (e.g. LiDAR encodeDepth) share one program & zero textures; skip expensive PBR state sort.
          renderDefault(mRenderQueues[i].begin(), firstWithoutUseMaterial, i > 0);
          mCurrentViewport->applyPostProcessing();
        }
      } else {
        renderToViewport(culling);
        if (!offScreen && mCurrentViewport == mMainViewport && mCurrentViewport->frameBuffer()) {
          glstate::bindDrawFrameBuffer(0);
          mCurrentViewport->frameBuffer()->blit(0, true, false, false, 0, 0, 0, 0, 0, 0,
                                                mCurrentViewport->width() * mCurrentViewport->pixelRatio(),
                                                mCurrentViewport->height() * mCurrentViewport->pixelRatio());
        }
      }

      mCurrentViewport->finishRender();
    }

    glstate::checkError();
  }

  void Scene::raycastDepth(const Transform *sensorNode, int visibilityMask, const float *localDirX, const float *localDirY,
                           const float *localDirZ, int rayCount, float nearRange, float minRange, float maxRange,
                           float rangeResolution, float *outRanges) {
    if (!sensorNode || rayCount <= 0 || !outRanges)
      return;

    // Ensure any newly created StaticMeshes have run prepareGl() (which builds their BLAS).
    if (glstate::isInitialized() && glstate::isContextActive())
      GlUser::applyGl();

    Renderable::setUseMaterial("encodeDepth");
    for (RenderQueue &renderQueue : mRenderQueues)
      renderQueue.clear();
    mShadowCasters.clear();
    mRoot->updateFromParent();
    Renderable::setUseMaterial(NULL);

    const glm::mat4 &sensorMat = sensorNode->matrix();
    const float origin[3] = {sensorMat[3][0], sensorMat[3][1], sensorMat[3][2]};
    // Orthonormal FLU rotation columns from column-major glm::mat4 (normalize each column in case of scale).
    const glm::vec3 c0 = glm::normalize(glm::vec3(sensorMat[0]));
    const glm::vec3 c1 = glm::normalize(glm::vec3(sensorMat[1]));
    const glm::vec3 c2 = glm::normalize(glm::vec3(sensorMat[2]));
    const float rot3x3[9] = {c0.x, c1.x, c2.x, c0.y, c1.y, c2.y, c0.z, c1.z, c2.z};

    // Pre-mark the sensor's own top-level robot subtree as dynamic so scan #1 never bakes the robot into mStaticBvh.
    const Transform *sensorRoot = sensorNode;
    while (sensorRoot && sensorRoot->parent() && sensorRoot->parent() != mRoot)
      sensorRoot = sensorRoot->parent();

    auto isUnderSensorRoot = [sensorRoot](const Renderable *r) -> bool {
      if (!sensorRoot)
        return false;
      for (const Transform *p = r->parent(); p; p = p->parent())
        if (p == sensorRoot)
          return true;
      return false;
    };

    auto inRange = [&](const primitive::Aabb &wb) -> bool {
      float dx = 0.0f, dy = 0.0f, dz = 0.0f;
      if (origin[0] < wb.mBounds[0].x)
        dx = wb.mBounds[0].x - origin[0];
      else if (origin[0] > wb.mBounds[1].x)
        dx = origin[0] - wb.mBounds[1].x;
      if (origin[1] < wb.mBounds[0].y)
        dy = wb.mBounds[0].y - origin[1];
      else if (origin[1] > wb.mBounds[1].y)
        dy = origin[1] - wb.mBounds[1].y;
      if (origin[2] < wb.mBounds[0].z)
        dz = wb.mBounds[0].z - origin[2];
      else if (origin[2] > wb.mBounds[1].z)
        dz = origin[2] - wb.mBounds[1].z;
      return dx * dx + dy * dy + dz * dz <= maxRange * maxRange;
    };

    mLidarRaycaster.clearDynamic();
    std::deque<FlatBvh> dynBlases;
    std::vector<StaticRecord> curStatic;
    const RenderQueue &mainQ = mRenderQueues[WR_RENDERABLE_DRAWING_ORDER_MAIN];
    curStatic.reserve(mainQ.size());

    auto addStaticAsDynamic = [&](Renderable *r, const StaticMesh *sm) {
      const primitive::Aabb &wb = r->aabb();
      if (!inRange(wb))
        return;
      if (const FlatBvh *blas = sm->lazyBlas())
        mLidarRaycaster.addDynamic(blas, r->parentMatrix(), wb, r->faceCulling(), r->invertFrontFace());
    };

    for (Renderable *r : mainQ) {
      if (!(r->visibilityFlags() & visibilityMask))
        continue;
      if (!r->fastOptionalMaterial(Renderable::OPT_MAT_ENCODE_DEPTH))
        continue;
      if (r->drawingMode() != WR_RENDERABLE_DRAWING_MODE_TRIANGLES)
        continue;
      Mesh *mesh = r->mesh();
      if (!mesh)
        continue;

      if (mesh->isDynamic()) {
        DynamicMesh *dm = static_cast<DynamicMesh *>(mesh);
        dm->applySkeletonTransform();
        const primitive::Aabb &wb = r->aabb();
        const auto &coords = mesh->coords();
        const auto &indices = mesh->indices();
        if (!inRange(wb) || coords.size() < 3 || indices.size() < 3)
          continue;
        dynBlases.emplace_back();
        dynBlases.back().buildSingleMesh(coords.data(), coords.size(), indices.data(), indices.size());
        if (!dynBlases.back().empty())
          mLidarRaycaster.addDynamic(&dynBlases.back(), r->parentMatrix(), wb, r->faceCulling(), r->invertFrontFace());
        continue;
      }

      const StaticMesh *sm = static_cast<const StaticMesh *>(mesh);
      if (sm->rayIndices().size() < 3)
        continue;

      if (isUnderSensorRoot(r)) {
        // Persist sensor-robot meshes as dynamic so multi-LiDAR scenes never thrash mStaticBvh.
        mLidarRaycaster.markDynamic(r);
        addStaticAsDynamic(r, sm);
        continue;
      }
      if (mLidarRaycaster.isMarkedDynamic(r)) {
        addStaticAsDynamic(r, sm);
        continue;
      }
      const uint8_t flags = static_cast<uint8_t>((r->faceCulling() ? 1 : 0) | (r->invertFrontFace() ? 2 : 0));
      curStatic.push_back({r, sm->rayCoords().data(), r->parentMatrix(), flags});
    }

    std::sort(curStatic.begin(), curStatic.end(),
              [](const StaticRecord &a, const StaticRecord &b) { return a.renderable < b.renderable; });

    if (!mLidarRaycaster.checkStaticValid(curStatic)) {
      std::vector<StaticRecord> finalStatic;
      std::vector<FlatBvh::InputTri> worldTris;
      finalStatic.reserve(curStatic.size());
      worldTris.reserve(curStatic.size() * 12);
      for (const StaticRecord &rec : curStatic) {
        Renderable *r = static_cast<Renderable *>(const_cast<void *>(rec.renderable));
        const StaticMesh *sm = static_cast<const StaticMesh *>(r->mesh());
        if (mLidarRaycaster.isMarkedDynamic(r)) {
          addStaticAsDynamic(r, sm);
          continue;
        }
        finalStatic.push_back(rec);
        FlatBvh::appendMesh(worldTris, sm->rayCoords().data(), sm->rayCoords().size(), sm->rayIndices().data(),
                            sm->rayIndices().size(), &r->parentMatrix(), r->faceCulling(), r->invertFrontFace());
      }
      mLidarRaycaster.setStaticBvh(std::move(finalStatic), worldTris);
    }

    mLidarRaycaster.traceBatch(origin, rot3x3, localDirX, localDirY, localDirZ, rayCount, nearRange, minRange, maxRange,
                               rangeResolution, outRanges);
  }

  void Scene::enqueueRenderable(Renderable *renderable) {
    mRenderQueues[renderable->drawingOrder()].push_back(renderable);

    if (!renderable->isTranslucent() && renderable->castShadows() &&
        renderable->drawingOrder() == WR_RENDERABLE_DRAWING_ORDER_MAIN &&
        renderable->drawingMode() == WR_RENDERABLE_DRAWING_MODE_TRIANGLES) {
      mShadowCasters.push_back(renderable);
    }
  }

  void Scene::removeFrameListener(void (*listener)()) {
    mListeners.erase(std::remove(mListeners.begin(), mListeners.end(), listener), mListeners.end());
  }

  Scene::Scene() :
    mFrameCounter(0),
    mRoot(NULL),
    mMainViewport(NULL),
    mCurrentViewport(NULL),
    mRenderQueues(WR_RENDERABLE_DRAWING_ORDER_COUNT),
    mSkybox(NULL),
    mHdrClearQuad(NULL),
    mFogProgram(NULL),
    mShadowMapFbo(0),
    mShadowMapTex(0),
    mShadowDepthProgram(0),
    mShadowLightMvpLoc(-1),
    mShadowMapData{},
    mRenderSkybox(true),
    mHdrClear(true),
    mTranslucence(true),
    mClearDepth(true),
    mPixelBufferCount(0),
    mPixelBufferIds(NULL) {
    mRoot = Transform::createTransform();
    mMainViewport = Viewport::createViewport();
    mMainViewport->setCamera(Camera::createCamera());
    setFog(WR_SCENE_FOG_TYPE_NONE);
  }

  Scene::~Scene() {
    cleanupShadowMap();
    // Cleanup static meshes used for AABBs & bounding spheres draw
    config::cleanup();

    reset();

    if (mMainViewport) {
      Node::deleteNode(mMainViewport->camera());
      Viewport::deleteViewport(mMainViewport);
    }

    if (mRoot)
      Node::deleteNode(mRoot);
  }

  void Scene::prepareRender() {
    // Perform accumulated OpenGL state changes
    GlUser::applyGl();

    // Update the scene tree and enqueue Renderables
    for (RenderQueue &renderQueue : mRenderQueues)
      renderQueue.clear();

    mShadowCasters.clear();

    mRoot->updateFromParent();

    DEBUG("Number of shadow-casting Renderables: " << mShadowCasters.size());

    // Update fog uniform buffer
    updateFogUniformBuffer();
  }

  void Scene::renderToViewport(bool culling) {
    DEBUG("Scene::renderToViewport, viewport = " << mCurrentViewport);

    LightNode::updateUniforms();

    // hdr-clear first, irrespective of winding order
    if (mHdrClear && mHdrClearQuad && mCurrentViewport->isSkyboxEnabled()) {
      DEBUG("performing HDR clear!");

      glstate::setBlend(false);
      glstate::setDepthClamp(false);
      glstate::setDepthMask(false);
      glstate::setDepthTest(false);
      glstate::setStencilTest(false);
      glstate::setColorMask(true, true, true, true);
      glstate::setFrontFace(GL_CCW);

      mHdrClearQuad->render();

      if (mCurrentViewport->camera()->flipY())
        glstate::setFrontFace(GL_CW);
    }

    // Render skybox first
    if (mSkybox && mRenderSkybox && mCurrentViewport->isSkyboxEnabled()) {
      DEBUG("Rendering skybox");

      glstate::setBlend(false);

// GL_DEPTH_CLAMP is not available in webgl, so it is a way to work around
// It must be here and not in glstate::setDepthClamp because we need to access the camera
#ifdef __EMSCRIPTEN__
      float near = mCurrentViewport->camera()->nearDistance();
      mCurrentViewport->camera()->setNear(0.05);
      float far = mCurrentViewport->camera()->farDistance();
      mCurrentViewport->camera()->setFar(1000000.0f);
      mCurrentViewport->camera()->updateUniforms();
#endif
      glstate::setDepthClamp(true);
      glstate::setDepthMask(false);
      glstate::setDepthTest(true);
      glstate::setDepthFunc(GL_LESS);
      glstate::setStencilTest(false);
      glstate::setColorMask(true, true, true, true);

      mSkybox->render();

#ifdef __EMSCRIPTEN__
      mCurrentViewport->camera()->setNear(near);
      mCurrentViewport->camera()->setFar(far);
      mCurrentViewport->camera()->updateUniforms();
#endif
    }

    RenderQueue *renderQueue = &mRenderQueues[WR_RENDERABLE_DRAWING_ORDER_MAIN];
    DEBUG("Rendering queue 0, number of Renderables: " << renderQueue->size());

    RenderQueueIterator firstInvisibleRenderable = partitionByVisibility(renderQueue->begin(), renderQueue->end());
    DEBUG("Number of visible Renderables: " << firstInvisibleRenderable - renderQueue->begin());

    RenderQueueIterator firstCulledRenderable =
      culling ? partitionByViewability(renderQueue->begin(), firstInvisibleRenderable) : renderQueue->end();
    DEBUG("Number of non-culled Renderables: " << firstCulledRenderable - renderQueue->begin());

    RenderQueueIterator firstOpaqueRenderable = renderQueue->begin();
    if (mTranslucence)
      firstOpaqueRenderable = partitionByTranslucency(renderQueue->begin(), firstCulledRenderable);

    DEBUG("Number of opaque Renderables: " << firstCulledRenderable - firstOpaqueRenderable);
    DEBUG("Number of translucent & z-sorted Renderables: " << firstOpaqueRenderable - renderQueue->begin());

    sortRenderQueueByState(firstOpaqueRenderable, firstCulledRenderable);
    sortRenderQueueByDistance(renderQueue->begin(), firstOpaqueRenderable);

    DEBUG("Rendering opaque renderables");
    const int shadowDirLightIdx =
      (config::areShadowsEnabled() && mCurrentViewport->areShadowsEnabled()) ? findShadowDirectionalLight() : -1;
    const bool shadowsActive = (shadowDirLightIdx >= 0) && renderShadowMaps(shadowDirLightIdx);
    if (shadowsActive) {
      RenderQueueIterator firstShadowReceiver = partitionByShadowReceiving(firstOpaqueRenderable, firstCulledRenderable);
      if (firstOpaqueRenderable != firstShadowReceiver) {
        mShadowMapData.mCascadeSplits.z = 0.0f;
        glstate::uniformBuffer(WR_GLSL_LAYOUT_UNIFORM_BUFFER_SHADOW_MAP)->writeValue(&mShadowMapData);
        renderDefault(firstOpaqueRenderable, firstShadowReceiver);
      }
      if (firstShadowReceiver != firstCulledRenderable) {
        mShadowMapData.mCascadeSplits.z = 1.0f;
        glstate::uniformBuffer(WR_GLSL_LAYOUT_UNIFORM_BUFFER_SHADOW_MAP)->writeValue(&mShadowMapData);
        renderDefault(firstShadowReceiver, firstCulledRenderable);
      }
      mCurrentViewport->applyAmbientOcclusion();
    } else {
      mShadowMapData.mCascadeSplits.z = 0.0f;
      glstate::uniformBuffer(WR_GLSL_LAYOUT_UNIFORM_BUFFER_SHADOW_MAP)->writeValue(&mShadowMapData);
      renderDefault(firstOpaqueRenderable, firstCulledRenderable);
      mCurrentViewport->applyAmbientOcclusion();
    }

    if (firstOpaqueRenderable - renderQueue->begin()) {
      DEBUG("Rendering translucent renderables");
      renderTranslucent(renderQueue->begin(), firstOpaqueRenderable, false, shadowsActive);
    }

    if (mShadowMapData.mCascadeSplits.z != 0.0f) {
      mShadowMapData.mCascadeSplits.z = 0.0f;
      glstate::uniformBuffer(WR_GLSL_LAYOUT_UNIFORM_BUFFER_SHADOW_MAP)->writeValue(&mShadowMapData);
    }

    // Draw bounding volumes if enabled
    if (config::showBoundingSpheres()) {
      DEBUG("Drawing bounding spheres");
      for (auto it = renderQueue->begin(); it < renderQueue->end(); ++it)
        config::drawBoundingSphere((*it)->boundingSphere());
    }

    if (config::showAabbs()) {
      DEBUG("Drawing AABBs");
      for (auto it = renderQueue->begin(); it < renderQueue->end(); ++it)
        config::drawAabb((*it)->aabb());
    }

    // we want multiple effects to overwrite the viewport's post-processing effect framebuffer so we can't use GL_LESS or from
    // the second effect onwards the effects won't get written to the viewport's framebuffer
    glstate::setDepthFunc(GL_LEQUAL);

    // Render post-processing queue (preserving depth)
    mCurrentViewport->applyPostProcessing();

    // Draw Renderables not part of main queue
    for (int i = WR_RENDERABLE_DRAWING_ORDER_MAIN + 1; i < WR_RENDERABLE_DRAWING_ORDER_COUNT; ++i) {
      if (!mRenderQueues[i].size())
        continue;

      if (mClearDepth)
        glClear(GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);

      renderQueue = &mRenderQueues[i];
      DEBUG("Rendering queue " << i << ", number of Renderables: " << renderQueue->size());

      firstInvisibleRenderable = partitionByVisibility(renderQueue->begin(), renderQueue->end());
      firstCulledRenderable =
        culling ? partitionByViewability(renderQueue->begin(), firstInvisibleRenderable) : renderQueue->end();
      firstOpaqueRenderable = renderQueue->begin();

      if (mTranslucence)
        firstOpaqueRenderable = partitionByTranslucency(renderQueue->begin(), firstCulledRenderable);

      sortRenderQueueByState(firstOpaqueRenderable, firstCulledRenderable);
      sortRenderQueueByDistance(renderQueue->begin(), firstOpaqueRenderable);

      if (firstCulledRenderable - firstOpaqueRenderable) {
        DEBUG("Rendering opaque renderables");
        renderDefault(firstOpaqueRenderable, firstCulledRenderable, true);
      }

      if (firstOpaqueRenderable - renderQueue->begin()) {
        DEBUG("Rendering translucent renderables");
        renderTranslucent(renderQueue->begin(), firstOpaqueRenderable, true);
      }
    }
    mCurrentViewport->applyAntiAliasing();
    mCurrentViewport->drawOverlays();
  }

  void Scene::initShadowMap() {
    if (mShadowMapFbo)
      return;

    constexpr int kShadowRes = 2048;
    constexpr int kNumCascades = 2;

    glGenTextures(1, &mShadowMapTex);
    glstate::activateTextureUnit(15);
    glBindTexture(GL_TEXTURE_2D_ARRAY, mShadowMapTex);
    glTexImage3D(GL_TEXTURE_2D_ARRAY, 0, GL_DEPTH_COMPONENT24, kShadowRes, kShadowRes, kNumCascades, 0, GL_DEPTH_COMPONENT,
                 GL_FLOAT, NULL);
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
    const float border[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    glTexParameterfv(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_BORDER_COLOR, border);
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    glstate::activateTextureUnit(0);

    glGenFramebuffers(1, &mShadowMapFbo);
    glstate::bindFrameBuffer(mShadowMapFbo);
    glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, mShadowMapTex, 0, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    glstate::bindFrameBuffer(0);

    static const char *kDepthVert = "#version 330 core\n"
                                    "layout(location = 0) in vec3 vCoord;\n"
                                    "uniform mat4 lightMVP;\n"
                                    "void main() { gl_Position = lightMVP * vec4(vCoord, 1.0); }\n";
    static const char *kDepthFrag = "#version 330 core\n"
                                    "void main() {}\n";

    GLuint vs = glCreateShader(GL_VERTEX_SHADER);
    glShaderSource(vs, 1, &kDepthVert, NULL);
    glCompileShader(vs);
    GLint ok = 0;
    glGetShaderiv(vs, GL_COMPILE_STATUS, &ok);
    GLuint fs = glCreateShader(GL_FRAGMENT_SHADER);
    glShaderSource(fs, 1, &kDepthFrag, NULL);
    glCompileShader(fs);
    GLint fsOk = 0;
    glGetShaderiv(fs, GL_COMPILE_STATUS, &fsOk);
    mShadowDepthProgram = glCreateProgram();
    glAttachShader(mShadowDepthProgram, vs);
    glAttachShader(mShadowDepthProgram, fs);
    glLinkProgram(mShadowDepthProgram);
    GLint linkOk = 0;
    glGetProgramiv(mShadowDepthProgram, GL_LINK_STATUS, &linkOk);
    glDeleteShader(vs);
    glDeleteShader(fs);
    if (!ok || !fsOk || !linkOk) {
      cleanupShadowMap();
      return;
    }
    mShadowLightMvpLoc = glGetUniformLocation(mShadowDepthProgram, "lightMVP");
  }

  void Scene::cleanupShadowMap() {
    if (!glstate::isInitialized() || !glstate::isContextActive()) {
      mShadowMapFbo = 0;
      mShadowMapTex = 0;
      mShadowDepthProgram = 0;
      mShadowLightMvpLoc = -1;
      return;
    }
    if (mShadowDepthProgram) {
      glDeleteProgram(mShadowDepthProgram);
      mShadowDepthProgram = 0;
    }
    if (mShadowMapFbo) {
      glDeleteFramebuffers(1, &mShadowMapFbo);
      mShadowMapFbo = 0;
    }
    if (mShadowMapTex) {
      glDeleteTextures(1, &mShadowMapTex);
      mShadowMapTex = 0;
    }
    mShadowLightMvpLoc = -1;
  }

  int Scene::findShadowDirectionalLight() const {
    for (size_t i = 0; i < mDirectionalLightsActive.size(); ++i) {
      if (mDirectionalLightsActive[i]->castShadows())
        return static_cast<int>(i);
    }
    return -1;
  }

  bool Scene::renderShadowMaps(int dirLightIdx) {
    initShadowMap();
    if (!mShadowMapFbo || !mShadowDepthProgram)
      return false;

    constexpr int kShadowRes = 2048;
    constexpr float kSplit0 = 22.0f;
    constexpr float kSplit1 = 140.0f;

    Camera *camera = mCurrentViewport->camera();
    const DirectionalLight *dirLight = mDirectionalLightsActive[dirLightIdx];
    const glm::vec3 lightDir = glm::normalize(dirLight->direction());
    const glm::vec3 lightUp = (std::abs(lightDir.z) > 0.99f) ? glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 1.0f);

    // Anchor lightView at world origin so light-space axes and texel grid never drift with camera motion.
    const glm::mat4 lightViewBase = glm::lookAt(glm::vec3(0.0f), lightDir, lightUp);

    // Camera view is orthonormal rigid [R|t] (even with flipY): R^T recovers camPos & camForward without 4x4 inverse.
    const glm::mat4 &camView = camera->view();
    const glm::vec3 camTx(camView[3]);
    const glm::vec3 camPos(-glm::dot(glm::vec3(camView[0]), camTx), -glm::dot(glm::vec3(camView[1]), camTx),
                           -glm::dot(glm::vec3(camView[2]), camTx));
    const glm::vec3 camForward(-camView[0][2], -camView[1][2], -camView[2][2]);
    const float camNear = std::max(0.05f, camera->nearDistance());
    const float camFar = std::min(kSplit1, std::max(kSplit0 + 1.0f, camera->farDistance()));
    const float split0 = std::min(kSplit0, camFar * 0.45f);
    const float sliceNear[2] = {camNear, split0 * 0.82f};
    const float sliceFar[2] = {split0, camFar};

    const bool isPerspective = (camera->projectionMode() == WR_CAMERA_PROJECTION_MODE_PERSPECTIVE);
    const float tanHalfY = isPerspective ? std::tan(0.5f * camera->fovy()) : 0.0f;
    const float aspect = camera->aspectRatio();
    const float orthoHalfH = 0.5f * camera->height();
    const float orthoHalfW = orthoHalfH * aspect;
    const float cornerScale2 = tanHalfY * tanHalfY * (1.0f + aspect * aspect);
    const float orthoR2 = orthoHalfW * orthoHalfW + orthoHalfH * orthoHalfH;

    // Depth clip-space convention: WREN sets GL_ZERO_TO_ONE via glClipControl when ARB_clip_control is available.
#ifndef __EMSCRIPTEN__
    const bool zeroToOne = (GLAD_GL_ARB_clip_control != 0);
#else
    const bool zeroToOne = false;
#endif
    const glm::mat4 biasMatrix(0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, zeroToOne ? 1.0f : 0.5f, 0.0f, 0.5f,
                               0.5f, zeroToOne ? 0.0f : 0.5f, 1.0f);

    glstate::bindFrameBuffer(mShadowMapFbo);
    glViewport(0, 0, kShadowRes, kShadowRes);
    glstate::setBlend(false);
    glstate::setDepthTest(true);
    glstate::setDepthFunc(GL_LESS);
    glstate::setDepthMask(true);
    glstate::setDepthClamp(true);
    glstate::setStencilTest(false);
    glstate::setColorMask(false, false, false, false);
    glstate::setCullFace(true);
    glstate::setFrontFace(GL_CCW);
    glstate::setPolygonOffset(true, 1.5f, 4.0f);
    glstate::bindProgram(mShadowDepthProgram);

    float cascadeTexel[2] = {0.02f, 0.08f};
    for (int c = 0; c < 2; ++c) {
      const float zn = sliceNear[c];
      const float zf = sliceFar[c];
      const float len = zf - zn;

      // Analytic minimal bounding sphere in view space: strictly invariant to camera position & rotation.
      float zc;
      float radius;
      if (isPerspective) {
        const float r2n = zn * zn * cornerScale2;
        const float r2f = zf * zf * cornerScale2;
        zc = 0.5f * (zn + zf) + (r2f - r2n) / (2.0f * len);
        if (zc > zf) {
          zc = zf;
          radius = std::sqrt(r2f);
        } else {
          const float dz = zf - zc;
          radius = std::sqrt(dz * dz + r2f);
        }
      } else {
        zc = 0.5f * (zn + zf);
        const float halfLen = 0.5f * len;
        radius = std::sqrt(halfLen * halfLen + orthoR2);
      }
      radius += 0.05f;

      const glm::vec3 center = camPos + camForward * zc;
      const glm::vec3 lsCenter = glm::vec3(lightViewBase * glm::vec4(center, 1.0f));

      // Snap cascade XY to exact integer multiples of texelSize in world-anchored light space, and quantize Z.
      const float texelSize = (2.0f * radius) / static_cast<float>(kShadowRes);
      cascadeTexel[c] = texelSize;
      const float snapX = std::round(lsCenter.x / texelSize) * texelSize;
      const float snapY = std::round(lsCenter.y / texelSize) * texelSize;
      const float snapZ = std::round(lsCenter.z * 0.25f) * 4.0f;

      // Keep ortho bounds symmetric [-radius, +radius] so projection scale 1/(2*radius) never suffers subtraction drift.
      glm::mat4 lightView = lightViewBase;
      lightView[3].x -= snapX;
      lightView[3].y -= snapY;
      lightView[3].z -= snapZ;

      const float zBack = std::max(radius + 10.0f, 120.0f);
      const float zFarL = radius + 54.0f;
      const glm::mat4 lightProj = glm::ortho(-radius, radius, -radius, radius, -zBack, zFarL);
      const glm::mat4 lightVP = lightProj * lightView;
      mShadowMapData.mLightSpaceMatrix[c] = biasMatrix * lightVP;

      glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, mShadowMapTex, 0, c);
      glClear(GL_DEPTH_BUFFER_BIT);

      for (Renderable *r : mShadowCasters) {
        if (!(mCurrentViewport->visibilityMask() & r->visibilityFlags()))
          continue;
        // Fast bounding-sphere vs ortho box cull in snapped light space (never cull upstream casters)
        const primitive::Sphere &bs = r->boundingSphere();
        const glm::vec3 lsPos = glm::vec3(lightView * glm::vec4(bs.mCenter, 1.0f));
        if (std::abs(lsPos.x) > radius + bs.mRadius || std::abs(lsPos.y) > radius + bs.mRadius || -lsPos.z - bs.mRadius > zFarL)
          continue;

        glstate::setCullFace(r->faceCulling());
        glstate::setFrontFace(r->invertFrontFace() ? GL_CW : GL_CCW);
        const glm::mat4 mvp = lightVP * r->parentMatrix();
        glUniformMatrix4fv(mShadowLightMvpLoc, 1, GL_FALSE, glm::value_ptr(mvp));
        r->mesh()->render(r->drawingMode());
      }
    }

    mShadowMapData.mCascadeSplits = glm::vec4(split0, camFar, 1.0f, static_cast<float>(dirLightIdx));
    mShadowMapData.mTexelSizeAndBias =
      glm::vec4(1.0f / static_cast<float>(kShadowRes), cascadeTexel[0], cascadeTexel[1], 0.0004f);

    glstate::setCullFace(true);
    glstate::setFrontFace(GL_CCW);
    glstate::setPolygonOffset(false, 0.0f, 0.0f);
    glstate::setDepthClamp(false);
    glstate::setColorMask(true, true, true, true);
    glstate::activateTextureUnit(15);
    glBindTexture(GL_TEXTURE_2D_ARRAY, mShadowMapTex);
    glstate::activateTextureUnit(0);

    // Restore viewport framebuffer, glViewport, frontFace, and polygonMode
    mCurrentViewport->bind();
    return true;
  }

  void Scene::updateFogUniformBuffer() {
    if (!mIsFogDirty)
      return;

    glstate::uniformBuffer(WR_GLSL_LAYOUT_UNIFORM_BUFFER_FOG)->writeValue(&mFog);

    mIsFogDirty = false;
  }

  Scene::RenderQueueIterator Scene::partitionByVisibility(RenderQueueIterator first, RenderQueueIterator last) {
    return std::partition(
      first, last, [this](const Renderable *r) -> bool { return mCurrentViewport->visibilityMask() & r->visibilityFlags(); });
  }

  Scene::RenderQueueIterator Scene::partitionByViewability(RenderQueueIterator first, RenderQueueIterator last) {
    return std::partition(first, last, [this](Renderable *r) -> bool {
      return !r->sceneCulling() || mCurrentViewport->camera()->isAabbVisible(r->aabb());
    });
  }

  Scene::RenderQueueIterator Scene::partitionByTranslucency(RenderQueueIterator first, RenderQueueIterator last) {
    return std::partition(first, last, [](const Renderable *r) -> bool { return r->isTranslucent(); });
  }

  Scene::RenderQueueIterator Scene::partitionByUseMaterial(RenderQueueIterator first, RenderQueueIterator last) {
    const int slot = Renderable::useMaterialSlot();
    if (slot >= 0) {
      return std::partition(first, last, [slot](const Renderable *r) -> bool { return r->fastOptionalMaterial(slot) != NULL; });
    }
    std::string useMaterial(Renderable::useMaterial());
    return std::partition(first, last,
                          [&useMaterial](const Renderable *r) -> bool { return r->optionalMaterial(useMaterial); });
  }

  Scene::RenderQueueIterator Scene::partitionByShadowReceiving(RenderQueueIterator first, RenderQueueIterator last) {
    return std::partition(first, last, [](const Renderable *r) -> bool { return !r->receiveShadows(); });
  }

  void Scene::sortRenderQueueByState(RenderQueueIterator first, RenderQueueIterator last) {
    std::sort(first, last, [](const Renderable *a, const Renderable *b) -> bool { return a->sortingId() > b->sortingId(); });
  }

  void Scene::sortRenderQueueByDistance(RenderQueueIterator first, RenderQueueIterator last) const {
    for (auto it = first; it < last; ++it)
      (*it)->recomputeBoundingSphereInViewSpace(mCurrentViewport->camera()->view());

    std::sort(first, last, [](const Renderable *a, const Renderable *b) -> bool {
      const float aDistance =
        a->isInViewSpace() ? fabs(a->parent()->position()[2]) : glm::length2(a->boundingSphereInViewSpace().mCenter);
      const float bDistance =
        b->isInViewSpace() ? fabs(b->parent()->position()[2]) : glm::length2(b->boundingSphereInViewSpace().mCenter);
      return aDistance > bDistance;
    });
  }

  void Scene::renderDefault(RenderQueueIterator first, RenderQueueIterator last, bool disableDepthTest) {
    glstate::setBlend(false);
    glstate::setDepthClamp(false);
    glstate::setDepthMask(true);
    glstate::setDepthTest(!disableDepthTest);
    glstate::setDepthFunc(GL_LESS);
    glstate::setStencilTest(false);
    glstate::setCullFace(true);
    glstate::setColorMask(true, true, true, true);

    for (auto it = first; it < last; ++it) {
      assert((*it)->defaultMaterial());

      (*it)->effectiveMaterial()->setEffectiveProgram(Material::MATERIAL_PROGRAM_DEFAULT);
      (*it)->render();
    }
  }

  void Scene::renderTranslucent(RenderQueueIterator first, RenderQueueIterator last, bool disableDepthTest, bool shadowsActive) {
    glstate::setBlend(true);
    glstate::setBlendEquation(GL_FUNC_ADD);
    glstate::setBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glstate::setDepthClamp(false);
    glstate::setDepthMask(false);
    glstate::setDepthTest(!disableDepthTest);
    glstate::setDepthFunc(GL_LESS);
    glstate::setStencilTest(false);
    glstate::setCullFace(true);
    glstate::setColorMask(true, true, true, true);

    for (auto it = first; it < last; ++it) {
      if (!(*it)->effectiveMaterial())
        continue;

      const float wantShadow = (shadowsActive && (*it)->receiveShadows()) ? 1.0f : 0.0f;
      if (mShadowMapData.mCascadeSplits.z != wantShadow) {
        mShadowMapData.mCascadeSplits.z = wantShadow;
        glstate::uniformBuffer(WR_GLSL_LAYOUT_UNIFORM_BUFFER_SHADOW_MAP)->writeValue(&mShadowMapData);
      }

      (*it)->effectiveMaterial()->setEffectiveProgram(Material::MATERIAL_PROGRAM_DEFAULT);
      (*it)->render();
    }
  }

}  // namespace wren

// C interface implementation
WrScene *wr_scene_get_instance() {
  return reinterpret_cast<WrScene *>(wren::Scene::instance());
}

void wr_scene_destroy() {
  wren::Scene::destroy();
}

void wr_scene_init(WrScene *scene) {
  reinterpret_cast<wren::Scene *>(scene)->init();
}

void wr_scene_apply_pending_updates(WrScene *scene) {
  reinterpret_cast<wren::Scene *>(scene)->applyPendingUpdates();
}

void wr_scene_get_main_buffer(int width, int height, unsigned int format, unsigned int data_type, void *buffer) {
  wren::Scene::getMainBuffer(width, height, format, data_type, buffer);
}

void wr_scene_init_frame_capture(WrScene *scene, int pixel_buffer_count, unsigned int *pixel_buffer_ids, int frame_size) {
  reinterpret_cast<wren::Scene *>(scene)->initFrameCapture(pixel_buffer_count, pixel_buffer_ids, frame_size);
}

void wr_scene_bind_pixel_buffer(WrScene *scene, int buffer) {
  reinterpret_cast<wren::Scene *>(scene)->bindPixelBuffer(buffer);
}

void *wr_scene_map_pixel_buffer(WrScene *scene, unsigned int access_mode) {
  return reinterpret_cast<wren::Scene *>(scene)->mapPixelBuffer(access_mode);
}

void wr_scene_unmap_pixel_buffer(WrScene *scene) {
  reinterpret_cast<wren::Scene *>(scene)->unMapPixelBuffer();
}

void wr_scene_terminate_frame_capture(WrScene *scene) {
  reinterpret_cast<wren::Scene *>(scene)->terminateFrameCapture();
}

void wr_scene_render(WrScene *scene, const char *material_name, bool culling, bool offScreen) {
  if (material_name)
    wren::Renderable::setUseMaterial(material_name);

  reinterpret_cast<wren::Scene *>(scene)->render(culling, offScreen);

  wren::Renderable::setUseMaterial(NULL);
}

void wr_scene_render_to_viewports(WrScene *scene, int count, WrViewport **viewports, const char *material_name, bool culling,
                                  bool offScreen) {
  if (material_name)
    wren::Renderable::setUseMaterial(material_name);

  wren::Viewport **start = reinterpret_cast<wren::Viewport **>(viewports);
  std::vector<wren::Viewport *> viewportsVector(start, start + count);
  reinterpret_cast<wren::Scene *>(scene)->renderToViewports(viewportsVector, culling, offScreen);

  wren::Renderable::setUseMaterial(NULL);
}

void wr_scene_raycast_depth(WrScene *scene, const WrTransform *sensor_node, int visibility_mask, const float *local_dir_x,
                            const float *local_dir_y, const float *local_dir_z, int ray_count, float near_range,
                            float min_range, float max_range, float range_resolution, float *out_ranges) {
  reinterpret_cast<wren::Scene *>(scene)->raycastDepth(reinterpret_cast<const wren::Transform *>(sensor_node), visibility_mask,
                                                       local_dir_x, local_dir_y, local_dir_z, ray_count, near_range, min_range,
                                                       max_range, range_resolution, out_ranges);
}

void wr_scene_reset(WrScene *scene) {
  reinterpret_cast<wren::Scene *>(scene)->reset();
}

void wr_scene_set_ambient_light(const float *ambient_light) {
  wren::LightNode::setAmbientLight(glm::make_vec3(ambient_light));
}

int wr_scene_get_active_spot_light_count(WrScene *scene) {
  return reinterpret_cast<wren::Scene *>(scene)->spotLights().size();
}

int wr_scene_get_active_point_light_count(WrScene *scene) {
  return reinterpret_cast<wren::Scene *>(scene)->pointLights().size();
}

int wr_scene_get_active_directional_light_count(WrScene *scene) {
  return reinterpret_cast<wren::Scene *>(scene)->directionalLights().size();
}

void wr_scene_set_fog(WrScene *scene, WrSceneFogType fogType, WrSceneFogDepthType depthType, const float *color, float density,
                      float start, float end) {
  reinterpret_cast<wren::Scene *>(scene)->setFog(
    fogType, depthType, color != NULL ? glm::vec4(color[0], color[1], color[2], 1.0f) : wren::gVec4Ones, density, start, end);
}

void wr_scene_set_skybox(WrScene *scene, WrRenderable *renderable) {
  reinterpret_cast<wren::Scene *>(scene)->setSkybox(reinterpret_cast<wren::Renderable *>(renderable));
}

void wr_scene_set_hdr_clear_quad(WrScene *scene, WrRenderable *renderable) {
  reinterpret_cast<wren::Scene *>(scene)->setHdrClearQuad(reinterpret_cast<wren::Renderable *>(renderable));
}

void wr_scene_set_fog_program(WrScene *scene, WrShaderProgram *program) {
  reinterpret_cast<wren::Scene *>(scene)->setFogProgram(reinterpret_cast<wren::ShaderProgram *>(program));
}

void wr_scene_enable_depth_reset(WrScene *scene, bool enable) {
  reinterpret_cast<wren::Scene *>(scene)->enableDepthReset(enable);
}

void wr_scene_enable_skybox(WrScene *scene, bool enable) {
  reinterpret_cast<wren::Scene *>(scene)->enableSkybox(enable);
}

void wr_scene_enable_hdr_clear(WrScene *scene, bool enable) {
  reinterpret_cast<wren::Scene *>(scene)->enableHdrClear(enable);
}

void wr_scene_enable_translucence(WrScene *scene, bool enable) {
  reinterpret_cast<wren::Scene *>(scene)->enableTranslucence(enable);
}

int wr_scene_compute_node_count(WrScene *scene) {
  return reinterpret_cast<wren::Scene *>(scene)->computeNodeCount();
}

WrTransform *wr_scene_get_root(WrScene *scene) {
  return reinterpret_cast<WrTransform *>(reinterpret_cast<wren::Scene *>(scene)->root());
}

WrViewport *wr_scene_get_viewport(WrScene *scene) {
  return reinterpret_cast<WrViewport *>(reinterpret_cast<wren::Scene *>(scene)->mainViewport());
}

void wr_scene_add_frame_listener(WrScene *scene, void (*listener)()) {
  reinterpret_cast<wren::Scene *>(scene)->addFrameListener(listener);
}

void wr_scene_remove_frame_listener(WrScene *scene, void (*listener)()) {
  reinterpret_cast<wren::Scene *>(scene)->removeFrameListener(listener);
}
