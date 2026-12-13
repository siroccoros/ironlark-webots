#version 330 core

layout(location = 0) in vec3 vCoord;
layout(location = 1) in vec3 vNormal;
layout(location = 2) in vec2 vTexCoord;
layout(location = 4) in vec2 vUnwrappedTexCoord;

out vec3 fragmentPosition;
out vec3 normalTransformed;
out vec3 worldPosition;
out vec3 worldNormal;
out vec2 texUv;
out vec2 penTexUv;

uniform mat4 modelTransform;
uniform mat4 textureTransform;

// Camera transforms for this frame
layout(std140) uniform CameraTransforms {
  mat4 view;
  mat4 projection;
  mat4 infiniteProjection;
}
cameraTransforms;

void main() {
  vec4 worldPos4 = modelTransform * vec4(vCoord, 1.0);
  worldPosition = vec3(worldPos4);

  vec4 vCoordTransformed = cameraTransforms.view * worldPos4;
  fragmentPosition = vec3(vCoordTransformed);
  gl_Position = cameraTransforms.infiniteProjection * vCoordTransformed;

  mat3 m3 = mat3(modelTransform);
  mat3 mCof = mat3(cross(m3[1], m3[2]), cross(m3[2], m3[0]), cross(m3[0], m3[1]));
  vec3 wn = mCof * vNormal;
  if (determinant(m3) < 0.0)
    wn = -wn;
  worldNormal = normalize(wn);
  normalTransformed = mat3(cameraTransforms.view) * worldNormal;

  texUv = vec2(textureTransform * vec4(vTexCoord, 0.0, 1.0));
  penTexUv = vUnwrappedTexCoord;
}
