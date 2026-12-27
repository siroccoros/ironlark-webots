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

#include "DynamicMesh.hpp"

#include "Config.hpp"
#include "Debug.hpp"
#include "GlState.hpp"
#include "Id.hpp"

#include <wren/dynamic_mesh.h>

#ifdef __EMSCRIPTEN__
#include <GL/gl.h>
#include <GLES3/gl3.h>
#else
#include <glad/glad.h>
#endif

namespace wren {

  void DynamicMesh::addCoord(const glm::vec3 &coord) {
    Mesh::addCoord(coord);

    mCoordsDirty = true;
    mAabbDirty = true;
    mAabbComputed = false;
    mBoundingSphereDirty = true;
  }

  void DynamicMesh::addNormal(const glm::vec3 &normal) {
    Mesh::addNormal(normal);
    mNormalsDirty = true;
  }

  void DynamicMesh::addTexCoord(const glm::vec2 &texCoord) {
    Mesh::addTexCoord(texCoord);
    mTexCoordsDirty = true;
  }

  void DynamicMesh::addIndex(unsigned int index) {
    Mesh::addIndex(index);
    mIndicesDirty = true;
  }

  void DynamicMesh::addColor(const glm::vec3 &color) {
    Mesh::addColor(color);
    mColorsDirty = true;
  }

  DynamicMesh::DynamicMesh(bool hasNormals, bool hasTextureCoordinates, bool hasColorPerVertex) :
    mHasNormals(hasNormals),
    mHasTextureCoordinates(hasTextureCoordinates),
    mHasColorPerVertex(hasColorPerVertex),
    mCoordsDirty(false),
    mIndicesDirty(false),
    mNormalsDirty(false),
    mTexCoordsDirty(false),
    mColorsDirty(false),
    mAabbDirty(false),
    mAabbComputed(false),
    mBoundingSphereDirty(false),
    mSkeletonDirty(true),
    mGlNameVertexArrayObject(0),
    mGlNameBufferIndices(0),
    mGlNameBufferCoords(0),
    mGlNameBufferNormals(0),
    mGlNameBufferTexCoords(0),
    mGlNameBufferColors(0),
    mSkeleton(NULL) {
    Mesh::setup();
  }

  void DynamicMesh::bind() {
    glstate::bindVertexArrayObject(mGlNameVertexArrayObject);
    // Indices should be part VAO state, but this doesn't seem to be the case for all
    // drivers, so we need to bind the buffer manually to be sure
    glstate::bindElementArrayBuffer(mGlNameBufferIndices);

    updateGl();
  }

  void DynamicMesh::release() {
    glstate::releaseVertexArrayObject(mGlNameVertexArrayObject);
    glstate::releaseElementArrayBuffer(mGlNameBufferIndices);
  }

  void DynamicMesh::render(unsigned int drawingMode) {
    bind();
    glDrawElements(drawingMode, mIndices.size(), GL_UNSIGNED_INT, NULL);
    if (config::requiresFlushAfterDraw())
      glFlush();
  }

  void DynamicMesh::clear(bool vertices, bool normals, bool textureCoordinates, bool colors) {
    if (vertices && mCoords.size() > 0)
      mCoords.clear();

    if (normals && mNormals.size() > 0)
      mNormals.clear();

    if (textureCoordinates && mTexCoords.size() > 0)
      mTexCoords.clear();

    if (colors && mColors.size() > 0)
      mColors.clear();
  }

  size_t DynamicMesh::sortingId() const {
    return mMeshId.id();
  }

  primitive::Aabb DynamicMesh::recomputeAabb(const glm::vec3 &scale) {
    if (!mCoords.size())
      mAabb = primitive::Aabb();
    else if (mAabbDirty && !mAabbComputed)
      mAabb = primitive::Aabb(mCoords);

    mAabbDirty = false;

    const glm::vec3 center = scale * 0.5f * (mAabb.mBounds[0] + mAabb.mBounds[1]);
    const glm::vec3 extents = glm::abs(scale) * 0.5f * (mAabb.mBounds[1] - mAabb.mBounds[0]);

    return primitive::Aabb(center - extents, center + extents);
  }

  primitive::Sphere DynamicMesh::recomputeBoundingSphere(const glm::vec3 &scale) {
    if (!mCoords.size())
      mBoundingSphere = primitive::Sphere();
    else if (mBoundingSphereDirty) {
      if (mAabbDirty && !mAabbComputed)
        mBoundingSphere = primitive::computeBoundingSphereFromVertices(mCoords);
      else
        mBoundingSphere = primitive::computeBoundingSphereFromVertices(mAabb.vertices());
    }

    mBoundingSphereDirty = false;

    const glm::vec3 absScale = glm::abs(scale);
    const glm::vec3 center = mBoundingSphere.mCenter * scale;
    const float radius = mBoundingSphere.mRadius * std::max(std::max(absScale.x, absScale.y), absScale.z);

    return primitive::Sphere(center, radius);
  }

  void DynamicMesh::applySkeletonOffset() {
    if (!mSkeleton)
      return;

    mSkinCoords.clear();
    mSkinNormals.clear();
    mSkinCoords.reserve(mCoords.size());
    mSkinNormals.reserve(mNormals.size());

    const glm::mat4 skeletonMatrix = mSkeleton->matrix();
    for (size_t i = 0; i < mCoords.size(); ++i) {
      mCoordsCopy.push_back(mCoords[i]);
      mSkinCoords.push_back(skeletonMatrix * glm::vec4(mCoords[i], 1.0f));

      if (mHasNormals) {
        mNormalsCopy.push_back(mNormals[i]);
        mSkinNormals.push_back(skeletonMatrix * glm::vec4(mNormals[i], 0.0f));
      }
    }

    mBoundingSphereDirty = true;
    mAabbComputed = false;
    mAabbDirty = true;
    mCoordsDirty = true;
    mNormalsDirty = true;
    mSkeletonDirty = true;
  }

  void DynamicMesh::updateSkeletonOffset(const glm::mat4 &offsetMatrix) {
    if (!mSkeleton)
      return;

    mSkinCoords.clear();
    mSkinCoords.reserve(mCoords.size());
    mSkinNormals.clear();
    mSkinNormals.reserve(mNormals.size());

    for (size_t i = 0; i < mCoords.size(); ++i) {
      mSkinCoords.push_back(offsetMatrix * glm::vec4(mCoordsCopy[i], 1.0f));

      if (mHasNormals)
        mSkinNormals.push_back(offsetMatrix * glm::vec4(mNormalsCopy[i], 0.0f));
    }

    mBoundingSphereDirty = true;
    mAabbComputed = false;
    mAabbDirty = true;
    mCoordsDirty = true;
    mNormalsDirty = true;
    mSkeletonDirty = true;
  }

  void DynamicMesh::applySkeletonTransform() {
    if (!mSkeleton || !mSkeletonDirty || mSkinCoords.size() != mCoords.size())
      return;

    const bool uploadGl = glstate::isContextActive() && mGlNameBufferCoords != 0 && !mCoords.empty();
    float *vertexData = NULL;
    float *normalData = NULL;
    if (uploadGl) {
      glBindBuffer(GL_ARRAY_BUFFER, mGlNameBufferCoords);
      glBufferData(GL_ARRAY_BUFFER, mCoords.size() * sizeof(glm::vec3), NULL, GL_STREAM_DRAW);
      vertexData = static_cast<float *>(
        glMapBufferRange(GL_ARRAY_BUFFER, 0, mCoords.size() * sizeof(glm::vec3), GL_MAP_WRITE_BIT | GL_MAP_UNSYNCHRONIZED_BIT));

      if (mHasNormals && mGlNameBufferNormals != 0) {
        glBindBuffer(GL_ARRAY_BUFFER, mGlNameBufferNormals);
        glBufferData(GL_ARRAY_BUFFER, mNormals.size() * sizeof(glm::vec3), NULL, GL_STREAM_DRAW);
        normalData = static_cast<float *>(glMapBufferRange(GL_ARRAY_BUFFER, 0, mNormals.size() * sizeof(glm::vec3),
                                                           GL_MAP_WRITE_BIT | GL_MAP_UNSYNCHRONIZED_BIT));
      }
    }

    mAabb = gAabbEmpty;
    for (size_t i = 0; i < mCoords.size(); ++i) {
      const glm::mat4 matrix = mSkeleton->vertexMatrix(this, i);
      mCoords[i] = matrix * glm::vec4(mSkinCoords[i], 1.0f);

      const size_t index = i * 3;
      if (vertexData) {
        vertexData[index] = mCoords[i][0];
        vertexData[index + 1] = mCoords[i][1];
        vertexData[index + 2] = mCoords[i][2];
      }

      if (mHasNormals) {
        mNormals[i] = matrix * glm::vec4(mSkinNormals[i], 0.0f);
        if (normalData) {
          normalData[index] = mNormals[i][0];
          normalData[index + 1] = mNormals[i][1];
          normalData[index + 2] = mNormals[i][2];
        }
      }

      mAabb.extend(mCoords[i]);
    }

    if (uploadGl) {
      if (normalData) {
        glUnmapBuffer(GL_ARRAY_BUFFER);
        glBindBuffer(GL_ARRAY_BUFFER, mGlNameBufferCoords);
      }
      if (vertexData)
        glUnmapBuffer(GL_ARRAY_BUFFER);
      glBindBuffer(GL_ARRAY_BUFFER, 0);
    }

    mBoundingSphereDirty = true;
    mAabbComputed = true;
    mAabbDirty = true;
    mCoordsDirty = !vertexData;
    mNormalsDirty = mHasNormals && !normalData;
    mSkeletonDirty = false;
  }

  void DynamicMesh::prepareGl() {
    // DEBUG("DynamicMesh::prepareGl, this=" << this << ", VAO=" << mGlNameVertexArrayObject <<
    //       "Normals: " << (mHasNormals ? "Yes" : "No") << " Texture coordinates: " << (mHasTextureCoordinates ? "Yes" :
    //       "No"));

    glGenVertexArrays(1, &mGlNameVertexArrayObject);
    glGenBuffers(1, &mGlNameBufferIndices);
    glGenBuffers(1, &mGlNameBufferCoords);

    // Init buffers
    glstate::bindVertexArrayObject(mGlNameVertexArrayObject);

    glBindBuffer(GL_ARRAY_BUFFER, mGlNameBufferCoords);
    glVertexAttribPointer(GlslLayout::gLocationCoords, 3, GL_FLOAT, GL_FALSE, sizeof(glm::vec3), NULL);
    glEnableVertexAttribArray(GlslLayout::gLocationCoords);

    if (mHasNormals) {
      glGenBuffers(1, &mGlNameBufferNormals);
      glBindBuffer(GL_ARRAY_BUFFER, mGlNameBufferNormals);
      glVertexAttribPointer(GlslLayout::gLocationNormals, 3, GL_FLOAT, GL_FALSE, sizeof(glm::vec3), NULL);
      glEnableVertexAttribArray(GlslLayout::gLocationNormals);
    }

    if (mHasTextureCoordinates) {
      glGenBuffers(1, &mGlNameBufferTexCoords);
      glBindBuffer(GL_ARRAY_BUFFER, mGlNameBufferTexCoords);
      glVertexAttribPointer(GlslLayout::gLocationTexCoords, 2, GL_FLOAT, GL_FALSE, sizeof(glm::vec2), NULL);
      glEnableVertexAttribArray(GlslLayout::gLocationTexCoords);
    }

    if (mHasColorPerVertex) {
      glGenBuffers(1, &mGlNameBufferColors);
      glBindBuffer(GL_ARRAY_BUFFER, mGlNameBufferColors);
      glVertexAttribPointer(GlslLayout::gLocationColors, 3, GL_FLOAT, GL_FALSE, sizeof(glm::vec3), NULL);
      glEnableVertexAttribArray(GlslLayout::gLocationColors);
    }

    // Release
    glstate::bindVertexArrayObject(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glstate::bindElementArrayBuffer(0);
  }

  void DynamicMesh::cleanupGl() {
    release();

    glDeleteVertexArrays(1, &mGlNameVertexArrayObject);
    glDeleteBuffers(1, &mGlNameBufferCoords);
    glDeleteBuffers(1, &mGlNameBufferIndices);

    if (mHasNormals && mGlNameBufferNormals)
      glDeleteBuffers(1, &mGlNameBufferNormals);

    if (mHasTextureCoordinates && mGlNameBufferTexCoords)
      glDeleteBuffers(1, &mGlNameBufferTexCoords);

    if (mHasColorPerVertex && mGlNameBufferColors)
      glDeleteBuffers(1, &mGlNameBufferColors);
  }

  void DynamicMesh::updateGl() {
    applySkeletonTransform();

    if (mIndicesDirty && mIndices.size() > 0) {
      // Indices buffer is set to GL_STATIC_DRAW as we expect the mesh topology not to change
      glBufferData(GL_ELEMENT_ARRAY_BUFFER, mIndices.size() * sizeof(unsigned int), NULL, GL_STATIC_DRAW);

      // Emscripten only accept the GL_MAP_INVALIDATE_BUFFER_BIT option
#ifdef __EMSCRIPTEN__
      void *data = glMapBufferRange(GL_ELEMENT_ARRAY_BUFFER, 0, mIndices.size() * sizeof(unsigned int),
                                    GL_MAP_WRITE_BIT | GL_MAP_INVALIDATE_BUFFER_BIT);
#else
      void *data = glMapBufferRange(GL_ELEMENT_ARRAY_BUFFER, 0, mIndices.size() * sizeof(unsigned int),
                                    GL_MAP_WRITE_BIT | GL_MAP_UNSYNCHRONIZED_BIT);
#endif

      memcpy(data, &mIndices[0], mIndices.size() * sizeof(unsigned int));
      glUnmapBuffer(GL_ELEMENT_ARRAY_BUFFER);
      mIndicesDirty = false;
    }

    if (mCoordsDirty && mCoords.size() > 0) {
      glBindBuffer(GL_ARRAY_BUFFER, mGlNameBufferCoords);
      glBufferData(GL_ARRAY_BUFFER, mCoords.size() * sizeof(glm::vec3), NULL, GL_STREAM_DRAW);

      // Emscripten only accept the GL_MAP_INVALIDATE_BUFFER_BIT option
#ifdef __EMSCRIPTEN__
      void *data = glMapBufferRange(GL_ARRAY_BUFFER, 0, mCoords.size() * sizeof(glm::vec3),
                                    GL_MAP_WRITE_BIT | GL_MAP_INVALIDATE_BUFFER_BIT);
#else
      void *data =
        glMapBufferRange(GL_ARRAY_BUFFER, 0, mCoords.size() * sizeof(glm::vec3), GL_MAP_WRITE_BIT | GL_MAP_UNSYNCHRONIZED_BIT);
#endif
      memcpy(data, &mCoords[0], mCoords.size() * sizeof(glm::vec3));
      glUnmapBuffer(GL_ARRAY_BUFFER);
      mCoordsDirty = false;
    }

    if (mHasNormals && mNormalsDirty) {
      assert(mNormals.size() == mCoords.size());

      glBindBuffer(GL_ARRAY_BUFFER, mGlNameBufferNormals);
      glBufferData(GL_ARRAY_BUFFER, mNormals.size() * sizeof(glm::vec3), NULL, GL_STREAM_DRAW);
      // Emscripten only accept the GL_MAP_INVALIDATE_BUFFER_BIT option
#ifdef __EMSCRIPTEN__
      void *data = glMapBufferRange(GL_ARRAY_BUFFER, 0, mNormals.size() * sizeof(glm::vec3),
                                    GL_MAP_WRITE_BIT | GL_MAP_INVALIDATE_BUFFER_BIT);
#else
      void *data =
        glMapBufferRange(GL_ARRAY_BUFFER, 0, mNormals.size() * sizeof(glm::vec3), GL_MAP_WRITE_BIT | GL_MAP_UNSYNCHRONIZED_BIT);
#endif
      memcpy(data, &mNormals[0], mNormals.size() * sizeof(glm::vec3));
      glUnmapBuffer(GL_ARRAY_BUFFER);
      mNormalsDirty = false;
    }

    if (mHasTextureCoordinates && mTexCoordsDirty) {
      assert(mTexCoords.size() == mCoords.size());

      glBindBuffer(GL_ARRAY_BUFFER, mGlNameBufferTexCoords);
      glBufferData(GL_ARRAY_BUFFER, mTexCoords.size() * sizeof(glm::vec2), NULL, GL_STREAM_DRAW);
#ifdef __EMSCRIPTEN__
      void *data = glMapBufferRange(GL_ARRAY_BUFFER, 0, mTexCoords.size() * sizeof(glm::vec2),
                                    GL_MAP_WRITE_BIT | GL_MAP_INVALIDATE_BUFFER_BIT);
#else
      void *data = glMapBufferRange(GL_ARRAY_BUFFER, 0, mTexCoords.size() * sizeof(glm::vec2),
                                    GL_MAP_WRITE_BIT | GL_MAP_UNSYNCHRONIZED_BIT);
#endif
      memcpy(data, &mTexCoords[0], mTexCoords.size() * sizeof(glm::vec2));
      glUnmapBuffer(GL_ARRAY_BUFFER);
      mTexCoordsDirty = false;
    }

    if (mHasColorPerVertex && mColorsDirty) {
      assert(mCoords.size() == mColors.size());

      glBindBuffer(GL_ARRAY_BUFFER, mGlNameBufferColors);
      glBufferData(GL_ARRAY_BUFFER, mColors.size() * sizeof(glm::vec3), NULL, GL_STREAM_DRAW);
#ifdef __EMSCRIPTEN__
      void *data = glMapBufferRange(GL_ARRAY_BUFFER, 0, mColors.size() * sizeof(glm::vec3),
                                    GL_MAP_WRITE_BIT | GL_MAP_INVALIDATE_BUFFER_BIT);
#else
      void *data =
        glMapBufferRange(GL_ARRAY_BUFFER, 0, mColors.size() * sizeof(glm::vec3), GL_MAP_WRITE_BIT | GL_MAP_UNSYNCHRONIZED_BIT);
#endif
      memcpy(data, &mColors[0], mColors.size() * sizeof(glm::vec3));
      glUnmapBuffer(GL_ARRAY_BUFFER);
      mColorsDirty = false;
    }
  }

}  // namespace wren

// C interface implementation
WrDynamicMesh *wr_dynamic_mesh_new(bool normals, bool texture_coordinates, bool color_per_vertex) {
  return reinterpret_cast<WrDynamicMesh *>(
    wren::DynamicMesh::createDynamicMesh(normals, texture_coordinates, color_per_vertex));
}

void wr_dynamic_mesh_delete(WrDynamicMesh *mesh) {
  wren::Mesh::deleteMesh(reinterpret_cast<wren::DynamicMesh *>(mesh));
}

void wr_dynamic_mesh_clear(WrDynamicMesh *mesh) {
  reinterpret_cast<wren::DynamicMesh *>(mesh)->clear();
}

void wr_dynamic_mesh_clear_selected(WrDynamicMesh *mesh, bool vertices, bool normals, bool texture_coordinates, bool colors) {
  reinterpret_cast<wren::DynamicMesh *>(mesh)->clear(vertices, normals, texture_coordinates, colors);
}

void wr_dynamic_mesh_add_vertex(WrDynamicMesh *mesh, const float *vertex) {
  reinterpret_cast<wren::DynamicMesh *>(mesh)->addCoord(glm::make_vec3(vertex));
}

void wr_dynamic_mesh_add_normal(WrDynamicMesh *mesh, const float *normal) {
  reinterpret_cast<wren::DynamicMesh *>(mesh)->addNormal(glm::make_vec3(normal));
}

void wr_dynamic_mesh_add_texture_coordinate(WrDynamicMesh *mesh, const float *texture_coordinate) {
  reinterpret_cast<wren::DynamicMesh *>(mesh)->addTexCoord(glm::make_vec2(texture_coordinate));
}

void wr_dynamic_mesh_add_index(WrDynamicMesh *mesh, unsigned int index) {
  reinterpret_cast<wren::DynamicMesh *>(mesh)->addIndex(index);
}

void wr_dynamic_mesh_add_color(WrDynamicMesh *mesh, const float *color) {
  reinterpret_cast<wren::DynamicMesh *>(mesh)->addColor(glm::make_vec3(color));
}
