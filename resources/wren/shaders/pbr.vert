#version 330 core

layout(location = 0) in vec3 vCoord;
layout(location = 1) in vec3 vNormal;
layout(location = 2) in vec2 vTexCoord;
layout(location = 4) in vec2 vUnwrappedTexCoord;

out vec3 fragmentPosition;
out vec3 fragmentNormal;
out vec3 worldPosition;
out vec2 texUv;
out vec2 penTexUv;
out mat3 inverseViewMatrix;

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
  // View matrix is orthonormal rigid rotation+translation: inverse(mat3(view)) == transpose(mat3(view))
  inverseViewMatrix = transpose(mat3(cameraTransforms.view));
  vec4 worldPos4 = modelTransform * vec4(vCoord, 1.0);
  worldPosition = vec3(worldPos4);

  vec4 vCoordTransformed = cameraTransforms.view * worldPos4;
  fragmentPosition = vec3(vCoordTransformed);
  gl_Position = cameraTransforms.infiniteProjection * vCoordTransformed;

  // Exact cofactor normal matrix (supports uniform, non-uniform, and negative scale without 4x4 inverse())
  mat3 mv3 = mat3(cameraTransforms.view) * mat3(modelTransform);
  mat3 normalMat = mat3(cross(mv3[1], mv3[2]), cross(mv3[2], mv3[0]), cross(mv3[0], mv3[1]));
  vec3 nrm = normalMat * vNormal;
  if (determinant(mv3) < 0.0)
    nrm = -nrm;
  fragmentNormal = normalize(nrm);

  texUv = vec2(textureTransform * vec4(vTexCoord, 0.0, 1.0));
  penTexUv = vUnwrappedTexCoord;
}
