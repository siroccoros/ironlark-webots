#version 330 core

precision highp float;

// These constants must be kept in sync with the values in Constants.hpp
const int maxDirectionalLights = 48;
const int maxPointLights = 48;
const int maxSpotLights = 48;

const int mainTextureIndex = 0;
const int penTextureIndex = 1;
const int backgroundTextureIndex = 2;

in vec3 fragmentPosition;
in vec3 normalTransformed;
in vec3 worldPosition;
in vec3 worldNormal;
in vec2 texUv;
in vec2 penTexUv;

layout(location = 0) out vec4 fragColor;
layout(location = 1) out vec4 fragNormal;

uniform sampler2D inputTextures[3];
uniform sampler2DArrayShadow shadowMap;
uniform bool reverseNormals;

struct DirectionalLight {
  vec4 colorAndIntensity;
  vec4 direction;
};

struct PointLight {
  vec4 colorAndIntensity;
  vec4 position;
  vec4 attenuationAndRadius;
};

struct SpotLight {
  vec4 colorAndIntensity;
  vec4 position;
  vec4 direction;
  vec4 attenuationAndRadius;
  vec4 spotParams;  // x: innerCutOffAngle, y: outerCutOffAngle, z: inverse range, w: unused
};

// List of active lights and ambient intensity for this frame
layout(std140) uniform Lights {
  DirectionalLight directionalLights[maxDirectionalLights];
  PointLight pointLights[maxPointLights];
  SpotLight spotLights[maxSpotLights];
  vec4 ambientLight;
  ivec3 mLightCount;
}
lights;

// Material parameters for this renderable
layout(std140) uniform PhongMaterial {
  vec4 ambient;
  vec4 diffuse;
  vec4 specularAndExponent;
  vec4 emissiveAndOpacity;
  vec4 textureFlags;  // x, y, z, w: materialTexture[0]..[3]
}
material;

layout(std140) uniform Fog {
  vec2 mode;    // x: fogType, y: depthType
  vec4 params;  // x: density, y: density2, z: fog end, w: inverse range
  vec4 color;
}
fog;

layout(std140) uniform ShadowMap {
  mat4 lightSpaceMatrix[2];
  vec4 cascadeSplits;
  vec4 texelSizeAndBias;
}
shadowData;

const vec2 kShadowPoisson[12] = vec2[12](
  vec2(-0.326212, -0.405810), vec2(-0.840144, -0.073580),
  vec2(-0.695914,  0.457137), vec2(-0.203345,  0.620716),
  vec2( 0.962340, -0.194983), vec2( 0.473434, -0.480026),
  vec2( 0.519456,  0.767022), vec2( 0.185461, -0.893124),
  vec2( 0.507431,  0.064425), vec2( 0.896420,  0.412458),
  vec2(-0.321940, -0.932615), vec2(-0.791559, -0.597710)
);

float sampleCascade(int c, vec3 worldPos, vec3 worldN) {
  float worldTexel = (c == 0) ? shadowData.texelSizeAndBias.y : shadowData.texelSizeAndBias.z;
  float nBias = 1.5 * worldTexel;
  vec4 ls = shadowData.lightSpaceMatrix[c] * vec4(worldPos + worldN * nBias, 1.0);
  vec3 proj = ls.xyz / ls.w;
  if (proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0 || proj.z < 0.0 || proj.z > 1.0)
    return 1.0;

  float depth = proj.z - shadowData.texelSizeAndBias.w * (c == 0 ? 1.0 : 2.0);
  float radius = shadowData.texelSizeAndBias.x * (c == 0 ? 1.75 : 1.25);
  float layer = float(c);
  float sum = 0.0;
  for (int i = 0; i < 12; ++i)
    sum += texture(shadowMap, vec4(proj.xy + kShadowPoisson[i] * radius, layer, depth));
  return sum * (1.0 / 12.0);
}

float computeDirectionalShadow(vec3 worldPos, vec3 worldN, float viewDepth) {
  if (shadowData.cascadeSplits.z < 0.5 || viewDepth > shadowData.cascadeSplits.y)
    return 1.0;

  float split0 = shadowData.cascadeSplits.x;
  float blendStart = split0 * 0.85;
  float shadow;
  if (viewDepth < blendStart) {
    shadow = sampleCascade(0, worldPos, worldN);
  } else if (viewDepth < split0) {
    float t = (viewDepth - blendStart) / max(split0 - blendStart, 0.001);
    shadow = mix(sampleCascade(0, worldPos, worldN), sampleCascade(1, worldPos, worldN), t);
  } else {
    shadow = sampleCascade(1, worldPos, worldN);
  }

  float fadeStart = shadowData.cascadeSplits.y * 0.85;
  float fade = clamp((viewDepth - fadeStart) / max(shadowData.cascadeSplits.y - fadeStart, 0.001), 0.0, 1.0);
  return mix(shadow, 1.0, fade);
}

vec4 SRGBtoLINEAR(vec4 srgbIn) {
  vec3 bLess = step(vec3(0.04045), srgbIn.xyz);
  vec3 linOut = mix(srgbIn.xyz / vec3(12.92), pow((srgbIn.xyz + vec3(0.055)) / vec3(1.055), vec3(2.4)), bLess);
  return vec4(linOut, srgbIn.w);
}

float specularReflection(in vec3 lightDirection, in vec3 normal, in vec3 viewDirection) {
  vec3 halfwayDirection = normalize(lightDirection + viewDirection);

  return pow(max(dot(normal, halfwayDirection), 0.0), material.specularAndExponent.w);
}

void main() {
  vec3 ambientTotal = vec3(lights.ambientLight);
  vec3 diffuseTotal = vec3(0.0);
  vec3 specularTotal = vec3(0.0);

  vec3 fragmentNormal = normalize(reverseNormals ? -normalTransformed : normalTransformed);
  fragNormal = vec4(fragmentNormal, 1.0) * 0.5 + 0.5;
  vec3 viewDirection = normalize(-fragmentPosition);

  // Apply active directional lights (with 2-cascade GPU shadow map)
  int shadowLightIdx = int(shadowData.cascadeSplits.w + 0.5);
  float viewDepth = -fragmentPosition.z;
  vec3 wNorm = normalize(reverseNormals ? -worldNormal : worldNormal);
  for (int i = 0; i < lights.mLightCount.x; ++i) {
    DirectionalLight light = lights.directionalLights[i];

    // Direction in uniform buffer is already normalized and in view space
    vec3 directionToLight = -vec3(light.direction);

    float lambert = dot(directionToLight, fragmentNormal);

    if (lambert > 0.0) {
      float shadowFactor = 1.0;
      if (i == shadowLightIdx && shadowData.cascadeSplits.z > 0.5)
        shadowFactor = computeDirectionalShadow(worldPosition, wNorm, viewDepth);

      float diffuse = lambert * light.colorAndIntensity.w * shadowFactor;
      diffuseTotal += diffuse * light.colorAndIntensity.xyz;

      float specular = specularReflection(directionToLight, fragmentNormal, viewDirection) * light.colorAndIntensity.w * shadowFactor;
      specularTotal += specular * light.colorAndIntensity.xyz;
    }
  }

  // Apply active point lights
  for (int i = 0; i < lights.mLightCount.y; ++i) {
    PointLight light = lights.pointLights[i];

    vec3 directionToLight = light.position.xyz - fragmentPosition;

    float distanceToLight = length(directionToLight);
    if (distanceToLight > light.attenuationAndRadius.w)
      continue;

    directionToLight = normalize(directionToLight);

    float lambert = dot(directionToLight, fragmentNormal);

    if (lambert > 0.0) {
      vec3 attenuation = light.attenuationAndRadius.xyz;
      float attenuationFactor = 1.0 / (attenuation.x + distanceToLight * (attenuation.y + attenuation.z * distanceToLight));

      float diffuse = lambert * light.colorAndIntensity.w;
      diffuseTotal += attenuationFactor * diffuse * light.colorAndIntensity.xyz;

      float specular = specularReflection(directionToLight, fragmentNormal, viewDirection) * light.colorAndIntensity.w;
      ;
      specularTotal += attenuationFactor * specular * light.colorAndIntensity.xyz;
    }
  }

  // Apply active spot lights
  for (int i = 0; i < lights.mLightCount.z; ++i) {
    SpotLight light = lights.spotLights[i];

    vec3 lightPosition = vec3(light.position);

    // Direction from surface to light position in eye space
    vec3 directionToLight = lightPosition - fragmentPosition;

    // Distance between surface and light position
    float distanceToLight = length(directionToLight);
    if (distanceToLight > light.attenuationAndRadius.w)
      continue;  // not illuminated
    directionToLight = normalize(directionToLight);

    // Inverted spotlight direction
    vec3 spotDirection = -light.direction.xyz;
    // Angle between spotlight direction and direction from light to point
    float spotAngle = acos(dot(directionToLight, spotDirection));
    // Inner angle
    float beamWidth = light.spotParams.x;
    // Outer angle
    float cutoffAngle = light.spotParams.y;

    float attenuationFactor = 1.0;
    // See if point on surface is inside cone of illumination defined by cutoff
    if (spotAngle >= cutoffAngle)    // outside
      continue;                      // light adds no contribution
    else if (spotAngle > beamWidth)  // falloff
      attenuationFactor *= (cutoffAngle - spotAngle) * light.spotParams.z;

    vec3 attenuation = light.attenuationAndRadius.xyz;
    attenuationFactor /= (attenuation.x + distanceToLight * (attenuation.y + attenuation.z * distanceToLight));

    float lambert = dot(directionToLight, fragmentNormal);
    if (lambert < 0.0)
      continue;

    float diffuse = lambert * light.colorAndIntensity.w;
    diffuseTotal += attenuationFactor * diffuse * light.colorAndIntensity.xyz;

    float specular = specularReflection(directionToLight, fragmentNormal, viewDirection) * light.colorAndIntensity.w;
    specularTotal += attenuationFactor * specular * light.colorAndIntensity.xyz;
  }

  vec4 texColor = vec4(1.0);
  ambientTotal *= material.ambient.xyz;
  if (material.textureFlags.x > 0.0 || material.textureFlags.z > 0.0) {
    texColor.w = 0.0;
    diffuseTotal *= material.diffuse.xyz;
    specularTotal = vec3(0.0);

    // Apply background texture
    if (material.textureFlags.z > 0.0) {
      texColor.rgb = SRGBtoLINEAR(texture(inputTextures[backgroundTextureIndex], texUv)).rgb;
      texColor.w = 1.0;
    }

    // Apply main texture
    if (material.textureFlags.x > 0.0) {
      vec4 mainColor = SRGBtoLINEAR(texture(inputTextures[mainTextureIndex], texUv));
      if (material.textureFlags.z == 0.0)
        texColor = mainColor;
      else
        texColor = vec4(mix(texColor.xyz, mainColor.xyz, mainColor.w), clamp(texColor.w + mainColor.w, 0.0, 1.0));
    }

    // Mix with pen texture
    if (material.textureFlags.y > 0.0) {
      vec4 penColor = texture(inputTextures[penTextureIndex], penTexUv);
      texColor = vec4(mix(texColor.xyz, penColor.xyz, penColor.w), texColor.w);
    }
  } else {
    specularTotal *= material.specularAndExponent.xyz;

    // Mix pen texture with mesh diffuse color
    if (material.textureFlags.y > 0.0) {
      vec4 penColor = texture(inputTextures[penTextureIndex], penTexUv);
      diffuseTotal *= mix(material.diffuse.xyz, penColor.xyz, penColor.w);
    } else
      diffuseTotal *= material.diffuse.xyz;
  }

  fragColor = texColor * vec4(material.emissiveAndOpacity.xyz + ambientTotal + diffuseTotal + specularTotal,
                              material.emissiveAndOpacity.w);

  if (fog.mode.x > 0.0) {
    float fogDensity = fog.params.x;
    float fogDensity2 = fog.params.y;
    float fogEnd = fog.params.z;
    float fogInverseScale = fog.params.w;

    float z;
    if (fog.mode.y == 1.0)
      // Real point distance (length)
      z = length(fragmentPosition.xyz);
    else
      // z-depth (plane distance)
      z = -fragmentPosition.z;

    float fogFactor;
    if (fog.mode.x == 1.0)  // FOG_EXP
      fogFactor = exp2(-fogDensity * z);
    else if (fog.mode.x == 2.0)  // FOG_EXP2
      fogFactor = exp2(-fogDensity2 * z * z);
    else  // FOG_LINEAR
      fogFactor = (fogEnd - z) * fogInverseScale;
    fogFactor = clamp(fogFactor, 0.0, 1.0);

    fragColor = vec4(mix(fragColor.xyz, fog.color.xyz, pow(1.0 - fogFactor, 2.2)), fragColor.w);
  }
}
