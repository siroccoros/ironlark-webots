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

#ifndef SCENE_HPP
#define SCENE_HPP

#include "GlslLayout.hpp"
#include "LidarRaycaster.hpp"
#include "Primitive.hpp"

#include <deque>
#include <vector>

#include <wren/scene.h>

namespace wren {

  class Camera;
  class DirectionalLight;
  class LightNode;
  class PointLight;
  class Renderable;
  class SpotLight;
  class Transform;
  class Viewport;
  class ShaderProgram;

  // Contains all elements making up a Scene.
  // The same Scene may be rendered through different viewports at different points in time.
  class Scene {
  public:
    // The corresponding enum in scene.h needs to be kept up to date
    enum FogType { FOG_TYPE_NONE, FOG_TYPE_EXPONENTIAL, FOG_TYPE_EXPONENTIAL2, FOG_TYPE_LINEAR };

    // Defines the basis for the fog distance computation
    // The The corresponding enum in scene.h needs to be kept up to date
    enum FogDepthType { FOG_DEPTH_TYPE_PLANE, FOG_DEPTH_TYPE_POINT };

    static Scene *instance();
    static void destroy() {
      Scene *inst = cInstance;
      cInstance = NULL;
      delete inst;
    }
    static void notifyRenderableDestroyed(const Renderable *r) {
      if (cInstance)
        cInstance->mLidarRaycaster.forgetRenderable(r);
    }

    static void init();
    void reset();
    static void applyPendingUpdates();

    static void getMainBuffer(int width, int height, unsigned int format, unsigned int data_type, void *buffer);
    void initFrameCapture(int pixelBufferCount, unsigned int *pixelBufferIds, int frameSize);
    static void bindPixelBuffer(int buffer);
    void *mapPixelBuffer(unsigned int accessMode);
    static void unMapPixelBuffer();
    void terminateFrameCapture();

    void addLight(LightNode *light);
    void removeLight(LightNode *light);

    void setFog(WrSceneFogType fogType = WR_SCENE_FOG_TYPE_LINEAR,
                WrSceneFogDepthType depthType = WR_SCENE_FOG_DEPTH_TYPE_PLANE, const glm::vec4 &color = gVec4Ones,
                float density = 1.0f, float start = 0.0f, float end = 1.0f);
    void setSkybox(Renderable *renderable);
    void setHdrClearQuad(Renderable *renderable);

    void setFogProgram(ShaderProgram *program) { mFogProgram = program; }

    void enableDepthReset(bool enabled) { mClearDepth = enabled; }
    void enableSkybox(bool enabled) { mRenderSkybox = enabled; }
    void enableHdrClear(bool enabled) { mHdrClear = enabled; }
    void enableTranslucence(bool enabled) { mTranslucence = enabled; }

    Transform *root() { return mRoot; }
    Viewport *mainViewport() { return mMainViewport; }
    Viewport *currentViewport() { return mCurrentViewport; }

    const std::vector<DirectionalLight *> &directionalLights() const { return mDirectionalLightsActive; }
    const std::vector<PointLight *> &pointLights() const { return mPointLightsActive; }
    const std::vector<SpotLight *> &spotLights() const { return mSpotLightsActive; }

    void enqueueRenderable(Renderable *renderable);

    int computeNodeCount() const;
    static void printSceneTree();
    void render(bool culling, bool offScreen = false);
    void renderToViewports(const std::vector<Viewport *> &viewports, bool culling, bool offScreen = false);
    void raycastDepth(const Transform *sensorNode, int visibilityMask, const float *localDirX, const float *localDirY,
                      const float *localDirZ, int rayCount, float nearRange, float minRange, float maxRange,
                      float rangeResolution, float *outRanges);

    void addFrameListener(void (*listener)()) { mListeners.push_back(listener); }
    void removeFrameListener(void (*listener)());

  private:
    typedef std::vector<Renderable *>::iterator RenderQueueIterator;
    typedef std::vector<Renderable *> RenderQueue;

    Scene();
    ~Scene();

    void prepareRender();
    void renderToViewport(bool culling);
    void updateFogUniformBuffer();
    void initShadowMap();
    void cleanupShadowMap();
    int findShadowDirectionalLight() const;
    bool renderShadowMaps(int dirLightIdx);

    RenderQueueIterator partitionByVisibility(RenderQueueIterator first, RenderQueueIterator last);
    RenderQueueIterator partitionByViewability(RenderQueueIterator first, RenderQueueIterator last);
    static RenderQueueIterator partitionByTranslucency(RenderQueueIterator first, RenderQueueIterator last);
    static RenderQueueIterator partitionByUseMaterial(RenderQueueIterator first, RenderQueueIterator last);
    static RenderQueueIterator partitionByShadowReceiving(RenderQueueIterator first, RenderQueueIterator last);

    static void sortRenderQueueByState(RenderQueueIterator first, RenderQueueIterator last);
    void sortRenderQueueByDistance(RenderQueueIterator first, RenderQueueIterator last) const;

    static void renderDefault(RenderQueueIterator first, RenderQueueIterator last, bool disableDepthTest = false);
    void renderTranslucent(RenderQueueIterator first, RenderQueueIterator last, bool disableDepthTest = false,
                           bool shadowsActive = false);

    static Scene *cInstance;

    size_t mFrameCounter;

    Transform *mRoot;
    Viewport *mMainViewport;     // main window viewport
    Viewport *mCurrentViewport;  // viewport currently being rendered to

    std::vector<DirectionalLight *> mDirectionalLightsActive;
    std::vector<PointLight *> mPointLightsActive;
    std::vector<SpotLight *> mSpotLightsActive;

    std::vector<DirectionalLight *> mDirectionalLightsInactive;
    std::vector<PointLight *> mPointLightsInactive;
    std::vector<SpotLight *> mSpotLightsInactive;

    GlslLayout::LightRenderable mLightRenderable;

    std::vector<void (*)()> mListeners;
    std::vector<Renderable *> mShadowCasters;
    std::vector<RenderQueue> mRenderQueues;
    LidarRaycaster mLidarRaycaster;
    std::vector<StaticRecord> mCurStatic;
    std::deque<FlatBvh> mDynBlases;
    Renderable *mSkybox;
    Renderable *mHdrClearQuad;
    ShaderProgram *mFogProgram;

    // 2-cascade directional GPU shadow map (replaces 15-pass CPU stencil shadows)
    unsigned int mShadowMapFbo;
    unsigned int mShadowMapTex;
    unsigned int mShadowDepthProgram;
    int mShadowLightMvpLoc;
    GlslLayout::ShadowMap mShadowMapData;

    bool mRenderSkybox;
    bool mHdrClear;
    bool mTranslucence;
    bool mClearDepth;

    bool mIsFogDirty;
    GlslLayout::Fog mFog;

    int mPixelBufferCount;
    unsigned int *mPixelBufferIds;
  };

}  // namespace wren

#endif  // SCENE_HPP
