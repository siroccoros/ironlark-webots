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

#include "Texture2d.hpp"

#include "Debug.hpp"
#include "GlState.hpp"

#include <wren/texture_2d.h>

#ifdef __EMSCRIPTEN__
#include <GL/gl.h>
#include <GLES3/gl3.h>
#else
#include <glad/glad.h>
#endif

#include <algorithm>
#include <cstring>
#ifdef __linux__
#include <dlfcn.h>
#endif

namespace {
#if !defined(__EMSCRIPTEN__) && defined(__linux__)
  using PfnGlTexStorage2D = void (*)(GLenum, GLsizei, GLenum, GLsizei, GLsizei);
  using PfnGlxGetProc = void *(*)(const unsigned char *);
  static PfnGlTexStorage2D getGlTexStorage2D() {
    static bool resolved = false;
    static PfnGlTexStorage2D fn = NULL;
    if (!resolved) {
      resolved = true;
      GLint major = 0, minor = 0;
      glGetIntegerv(GL_MAJOR_VERSION, &major);
      glGetIntegerv(GL_MINOR_VERSION, &minor);
      bool supported = (major > 4) || (major == 4 && minor >= 2);
      if (!supported) {
        GLint nExt = 0;
        glGetIntegerv(GL_NUM_EXTENSIONS, &nExt);
        for (GLint i = 0; i < nExt; ++i) {
          const char *ext = reinterpret_cast<const char *>(glGetStringi(GL_EXTENSIONS, i));
          if (ext && std::strcmp(ext, "GL_ARB_texture_storage") == 0) {
            supported = true;
            break;
          }
        }
      }
      if (!supported)
        return NULL;
      void *glx = dlsym(RTLD_DEFAULT, "glXGetProcAddressARB");
      if (!glx)
        glx = dlsym(RTLD_DEFAULT, "glXGetProcAddress");
      if (glx)
        fn = reinterpret_cast<PfnGlTexStorage2D>(
          reinterpret_cast<PfnGlxGetProc>(glx)(reinterpret_cast<const unsigned char *>("glTexStorage2D")));
      if (!fn)
        fn = reinterpret_cast<PfnGlTexStorage2D>(dlsym(RTLD_DEFAULT, "glTexStorage2D"));
    }
    return fn;
  }
#endif
}  // namespace

namespace wren {

  std::unordered_map<cache::Key, cache::Texture2dData> Texture2d::cCache;

  Texture2d *Texture2d::copyFromCache(const std::string &filePath) {
    Texture2d *texture = NULL;

    const cache::Key key(cache::sipHash13c(filePath.data(), filePath.size()));
    auto it = Texture2d::cCache.find(key);
    if (it != Texture2d::cCache.end()) {
      texture = new Texture2d();
      texture->mCacheKey = key;
      texture->mCacheData = &(it->second);
      ++texture->mCacheData->mNumUsers;

      texture->mWidth = texture->mCacheData->mWidth;
      texture->mHeight = texture->mCacheData->mHeight;
      texture->mIsTranslucent = texture->mCacheData->mIsTranslucent;
      texture->mIsCachePersistent = texture->mCacheData->mIsCachePersistent;
      texture->mHaveMipMapsBeenGenerated = texture->mCacheData->mHaveMipMapsBeenGenerated;
      texture->mFilePath = filePath;

      texture->setTextureUnit(0);
    }

    return texture;
  }

  size_t Texture2d::cachedItemCount() {
    size_t nonPersistentCount = 0;
    for (std::pair<cache::Key, cache::Texture2dData> cachedTexture : cCache)
      if (!cachedTexture.second.mIsCachePersistent)
        ++nonPersistentCount;
    return nonPersistentCount;
  }

  void Texture2d::setup() {
    assert(mWidth);
    assert(mHeight);
    assert(mCacheKey.mHash == 0);

    // if no file path was supplied, supply a unique string
    if (!mFilePath.size()) {
      static int uniqueCounter = 0;
      mFilePath = "Texture2d_" + std::to_string(uniqueCounter++);
    }

    mCacheKey = cache::Key(cache::sipHash13c(mFilePath.data(), mFilePath.size()));
    auto it = Texture2d::cCache.find(mCacheKey);
    if (it != Texture2d::cCache.end()) {
      mCacheData = &(it->second);
      ++mCacheData->mNumUsers;
      mHaveMipMapsBeenGenerated = mCacheData->mHaveMipMapsBeenGenerated;
      setTextureUnit(0);
    } else {
      Texture2d::cCache.emplace(mCacheKey, cache::Texture2dData(*this));
      mCacheData = &(Texture2d::cCache.at(mCacheKey));
      Texture::setup();
    }
  }

  Texture2d::Texture2d() : mData(NULL), mIsCachePersistent(false), mCacheData(NULL) {
  }

  void Texture2d::prepareGl() {
    assert(mCacheData);
    assert(!mCacheData->mGlName);

    // DEBUG("Texture2d::prepareGl, this=" << this << ", mWidth=" << mWidth << ", mHeight=" << mHeight << ", mFilePath=" <<
    // mFilePath);

    mCacheData->mGlName = generateNewTexture();

    if (textureUnit() < 0)
      setTextureUnit(0);

    if (!mCompressedMipData.empty()) {
      mHaveMipMapsBeenGenerated = true;
      mCacheData->mHaveMipMapsBeenGenerated = true;
      bind(Texture::DEFAULT_USAGE_PARAMS);
      const int mipCount = static_cast<int>(mCompressedMipData.size());
      for (int level = 0; level < mipCount; ++level) {
        const int mw = std::max(1, mWidth >> level);
        const int mh = std::max(1, mHeight >> level);
        glCompressedTexImage2D(GL_TEXTURE_2D, level, mGlFormatParams.mInternalFormat, mw, mh, 0, mCompressedMipSizes[level],
                               mCompressedMipData[level]);
      }
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, mipCount - 1);
      mCompressedMipData.clear();
      mCompressedMipSizes.clear();
    } else {
      glstate::activateTextureUnit(mTextureUnit);
      glstate::bindTexture(glName(), mTextureUnit);
      const bool unalignedRow = ((mWidth * mGlFormatParams.mPixelSize) & 3) != 0;
      if (unalignedRow)
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
      char *blackData = mData ? NULL : Texture::generateBlackData(mGlFormatParams, mWidth, mHeight);
      const void *srcData = mData ? static_cast<const void *>(mData) : static_cast<const void *>(blackData);
#if !defined(__EMSCRIPTEN__) && defined(__linux__)
      if (auto pTexStorage2D = getGlTexStorage2D()) {
        // Immutable mip-chained VRAM storage avoids NVIDIA's 3.5x realloc+copy penalty inside glGenerateMipmap().
        int levels = 1;
        for (int dim = std::max(mWidth, mHeight); dim > 1; dim >>= 1)
          ++levels;
        pTexStorage2D(GL_TEXTURE_2D, levels, mGlFormatParams.mInternalFormat, mWidth, mHeight);
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, mWidth, mHeight, mGlFormatParams.mFormat, mGlFormatParams.mDataType, srcData);
      } else
#endif
      {
        glTexImage2D(GL_TEXTURE_2D, 0, mGlFormatParams.mInternalFormat, mWidth, mHeight, 0, mGlFormatParams.mFormat,
                     mGlFormatParams.mDataType, srcData);
      }
      delete[] blackData;
      if (unalignedRow)
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
      if (mGlFormatParams.mInternalFormat == GL_R8) {
        static const GLint swizzle[4] = {GL_RED, GL_RED, GL_RED, GL_ONE};
        glTexParameteriv(GL_TEXTURE_2D, GL_TEXTURE_SWIZZLE_RGBA, swizzle);
      }
      glGenerateMipmap(GL_TEXTURE_2D);
      mHaveMipMapsBeenGenerated = true;
      mCacheData->mHaveMipMapsBeenGenerated = true;
    }

    mData = NULL;
  }

  void Texture2d::cleanupGl() {
    if (!mCacheData)
      return;

    --mCacheData->mNumUsers;

    if (!mCacheData->mNumUsers) {
      Texture::cleanupGl();
      Texture2d::cCache.erase(mCacheKey);
    } else
      release();

    mCacheKey = cache::Key();
    mCacheData = NULL;
  }

}  // namespace wren

// C interface implementation
static size_t maxLength = 4096;  // Max. path length for linux as defined in limits.h

WrTexture2d *wr_texture_2d_new() {
  return reinterpret_cast<WrTexture2d *>(wren::Texture2d::createTexture2d());
}

WrTexture2d *wr_texture_2d_copy_from_cache(const char *file_path) {
  std::string s(file_path, std::min(std::strlen(file_path), maxLength));
  return reinterpret_cast<WrTexture2d *>(wren::Texture2d::copyFromCache(s));
}

void wr_texture_2d_set_data(WrTexture2d *texture, const char *data) {
  reinterpret_cast<wren::Texture2d *>(texture)->setData(data);
}

void wr_texture_2d_set_compressed_mip_data(WrTexture2d *texture, int mip_count, const char *const *mip_data,
                                           const int *mip_sizes) {
  reinterpret_cast<wren::Texture2d *>(texture)->setCompressedMipData(mip_count, mip_data, mip_sizes);
}

void wr_texture_2d_set_file_path(WrTexture2d *texture, const char *file_path) {
  std::string s(file_path, std::min(std::strlen(file_path), maxLength));
  reinterpret_cast<wren::Texture2d *>(texture)->setFilePath(s);
}

void wr_texture_2d_set_cache_persistency(WrTexture2d *texture, bool is_persistent) {
  reinterpret_cast<wren::Texture2d *>(texture)->setCachePersistency(is_persistent);
}
