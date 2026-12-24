namespace Gravemaskin.Shell

/// GLSL 410 core — the macOS ceiling. All shaders are inline strings, no
/// asset files (house style).
[<RequireQualifiedAccess>]
module Shaders =

    let terrainVertex =
        """#version 410 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec3 color;
// Share of each material here: topsoil, dry sand, wet sand | gravel, clay,
// grass. Weights blend; an interpolated layer INDEX ran through every layer
// in between and drew a dashed line round each patch.
layout(location = 3) in vec3 sharesA;
layout(location = 4) in vec4 sharesB;           // w: how loose the soil is

uniform mat4 viewProjection;

out vec3 vNormal;
out vec3 vColor;
out vec3 vWorld;
out vec3 vSharesA;
out vec4 vSharesB;

void main()
{
    vNormal = normal;
    vColor = color;
    vWorld = position;
    vSharesA = sharesA;
    vSharesB = sharesB;
    gl_Position = viewProjection * vec4(position, 1.0);
}
"""

    /// Shared PS3-era shading core: gamma-correct (albedo linearized, lit in
    /// linear, gamma-encoded out), 3×3 PCF sun shadow from the depth map,
    /// hemispheric ambient, optional paint specular, distance fog.
    let private shadingCommon =
        """
uniform vec3 sunDirection;
uniform vec3 cameraPosition;
uniform sampler2DShadow shadowMap;
uniform mat4 lightViewProjection;

float shadowFactor(vec3 world, vec3 n)
{
    // Normal-offset + depth bias against acne; outside the map = lit.
    vec4 p = lightViewProjection * vec4(world + n * 0.05, 1.0);
    vec3 q = p.xyz / p.w * 0.5 + 0.5;
    if (q.x < 0.002 || q.x > 0.998 || q.y < 0.002 || q.y > 0.998 || q.z > 0.999)
        return 1.0;
    float sum = 0.0;
    for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++)
            sum += texture(shadowMap, vec3(q.xy + vec2(float(dx), float(dy)) / 2048.0, q.z - 0.0016));
    return sum / 9.0;
}

vec3 shade(vec3 albedoGamma, vec3 rawNormal, vec3 world, float specStrength)
{
    vec3 albedo = pow(max(albedoGamma, vec3(0.0)), vec3(2.2));
    vec3 n = normalize(rawNormal);
    float sun = max(dot(n, sunDirection), 0.0);
    float shadow = shadowFactor(world, n);
    // Hemispheric ambient (linear): sky from above, ground bounce below.
    vec3 ambient = mix(vec3(0.050, 0.042, 0.036), vec3(0.115, 0.125, 0.150), n.y * 0.5 + 0.5);
    vec3 lit = albedo * (ambient + vec3(1.15, 1.06, 0.90) * sun * shadow);
    if (specStrength > 0.0)
    {
        vec3 viewDirection = normalize(cameraPosition - world);
        float spec = pow(max(dot(reflect(-sunDirection, n), viewDirection), 0.0), 28.0);
        lit += vec3(spec) * specStrength * shadow;
    }
    float dist = length(world - cameraPosition);
    float fog = 1.0 - exp(-dist * 0.007);
    lit = mix(lit, vec3(0.34, 0.37, 0.43), fog);
    return pow(lit, vec3(1.0 / 2.2));
}
"""

    /// The ground's surface texture for a mix of materials. Used by the terrain
    /// and by the grain surface, so one can turn into the other unseen.
    let private groundDetail =
        """
uniform sampler2DArray detailTextures;

vec3 groundLayer(vec2 at, vec2 dx, vec2 dy, float layer)
{
    // Two scales of the per-material detail texture (tileable, generated at
    // startup): close detail + a broader octave to break the repeat.
    vec3 detailNear = textureGrad(detailTextures, vec3(at * 0.9, layer), dx * 0.9, dy * 0.9).rgb;
    // The broad octave samples a blurred mip: it adds patchiness, not a
    // magnified copy of the pattern (which tiled into mazes and swirls).
    vec3 detailFar = textureLod(detailTextures, vec3(at * 0.11, layer), 5.0).rgb;
    return detailNear * mix(vec3(0.5), detailFar, 0.45) * 4.0;
}

vec3 groundDetail(vec2 at, vec3 sharesA, vec3 sharesB)
{
    vec2 dx = dFdx(at);
    vec2 dy = dFdy(at);
    vec3 sum = vec3(0.0);
    float total = 0.0;

    for (int layer = 0; layer < 6; layer++)
    {
        float share = layer < 3 ? sharesA[layer] : sharesB[layer - 3];

        if (share > 0.01)
        {
            vec3 detail = groundLayer(at, dx, dy, float(layer));
            // Bright grit wins first: soils interleave crumb by crumb at
            // their border instead of cross-fading.
            float weight = share * share * (0.15 + dot(detail, vec3(0.33)));
            weight *= weight;
            sum += detail * weight;
            total += weight;
        }
    }

    return sum / max(total, 1e-6);
}

float hash3(vec3 p)
{
    p = fract(p * vec3(0.1031, 0.1030, 0.0973));
    p += dot(p, p.yxz + 33.33);
    return fract((p.x + p.y) * p.z);
}

float noise3(vec3 p)
{
    vec3 cell = floor(p);
    vec3 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    return mix(
        mix(mix(hash3(cell), hash3(cell + vec3(1, 0, 0)), f.x),
            mix(hash3(cell + vec3(0, 1, 0)), hash3(cell + vec3(1, 1, 0)), f.x), f.y),
        mix(mix(hash3(cell + vec3(0, 0, 1)), hash3(cell + vec3(1, 0, 1)), f.x),
            mix(hash3(cell + vec3(0, 1, 1)), hash3(cell + vec3(1, 1, 1)), f.x), f.y), f.z);
}

float lumps(vec3 at)
{
    // Turned off the axes, or flat ground shows the lattice as rows of dots.
    const mat3 turnA = mat3(0.36, 0.48, -0.80, -0.80, 0.60, 0.00, 0.48, 0.64, 0.60);
    const mat3 turnB = mat3(0.60, 0.00, 0.80, 0.64, 0.60, -0.48, -0.48, 0.80, 0.36);
    return noise3(turnA * at * 62.0) * 0.55 + noise3(turnB * at * 151.0) * 0.45;
}

// Broken soil: lumps of a couple of centimetres and finer, in shape and
// shade. Loose terrain and the skin over the grains share it, so soil does
// not change its look when it lands. Fades with distance, before it shimmers.
void crumble(vec3 world, float loose, float distance, inout vec3 normal, inout vec3 detail)
{
    float rough = loose * clamp(4.0 / distance, 0.0, 1.0);
    if (rough < 0.01) return;
    const float e = 0.004;
    float lump = lumps(world);
    vec3 rise = vec3(lumps(world + vec3(e, 0.0, 0.0)), lumps(world + vec3(0.0, e, 0.0)), lumps(world + vec3(0.0, 0.0, e))) - lump;
    normal = normalize(normal - rise * (2.2 * rough));
    detail *= mix(1.0, 0.5 + lump, rough);
}
"""

    let terrainFragment =
        """#version 410 core
in vec3 vNormal;
in vec3 vColor;
in vec3 vWorld;
in vec3 vSharesA;
in vec4 vSharesB;

uniform sampler2D dusting;                  // where grains lie, from above
uniform vec2 groundSize;

out vec4 fragColor;
"""
        + shadingCommon
        + groundDetail
        + """
void main()
{
    // Ground beside loose grains is dusted with them, so a pile has no line
    // round its foot even on firm ground.
    float dust = texture(dusting, vWorld.xz / groundSize).r;
    vec3 detail = groundDetail(vWorld.xz, vSharesA, vSharesB.xyz);
    vec3 normal = normalize(vNormal);
    crumble(vWorld, max(vSharesB.w, dust), length(vWorld - cameraPosition), normal, detail);
    fragColor = vec4(shade(vColor * detail, normal, vWorld, 0.0), 1.0);
}
"""

    // ---- soil surface: loose grains as one skin ----
    // Screen-space metaballs. Ground and grains are drawn into one image of
    // distances, the image is smoothed so neighbouring surfaces run into each
    // other, and the result is lit like terrain. All fragment work: no compute
    // shaders (macOS stops at GL 4.1), nothing meshed on the CPU.

    let soilTerrainVertex =
        """#version 410 core
layout(location = 0) in vec3 position;
uniform mat4 viewProjection;
out float vDistance;

void main()
{
    gl_Position = viewProjection * vec4(position, 1.0);
    vDistance = gl_Position.w;
}
"""

    let soilTerrainFragment =
        """#version 410 core
in float vDistance;
layout(location = 0) out float distanceOut;
layout(location = 1) out vec4 colorOut;
layout(location = 2) out float layerOut;

void main()
{
    distanceOut = vDistance;
    colorOut = vec4(0.0);
    layerOut = 0.0;
}
"""

    /// One camera-facing quad per grain, cut to a ball in the fragment shader.
    let soilBallVertex =
        """#version 410 core
layout(location = 0) in vec4 ball;          // xyz = world pos, w = radius
layout(location = 1) in vec4 tint;          // rgb = soil color, a = layer / 8

uniform mat4 viewProjection;
uniform vec3 cameraRight;
uniform vec3 cameraUp;

out vec2 vCorner;
out vec3 vColor;
flat out float vRadius;
flat out float vLayer;
flat out float vDistance;

void main()
{
    vec2 corner = vec2(gl_VertexID & 1, gl_VertexID >> 1) * 2.0 - 1.0;
    vec4 center = viewProjection * vec4(ball.xyz, 1.0);
    vCorner = corner;
    vColor = tint.rgb;
    vRadius = ball.w;
    vLayer = tint.a;
    vDistance = center.w;
    gl_Position = viewProjection * vec4(ball.xyz + (cameraRight * corner.x + cameraUp * corner.y) * ball.w, 1.0);
}
"""

    let soilBallFragment =
        """#version 410 core
in vec2 vCorner;
in vec3 vColor;
flat in float vRadius;
flat in float vLayer;
flat in float vDistance;
uniform vec2 depthTerms;                    // NDC z = x + y / distance

layout(location = 0) out float distanceOut;
layout(location = 1) out vec4 colorOut;
layout(location = 2) out float layerOut;

void main()
{
    float r2 = dot(vCorner, vCorner);
    if (r2 > 1.0) discard;
    float distance = vDistance - sqrt(1.0 - r2) * vRadius;
    gl_FragDepth = (depthTerms.x + depthTerms.y / distance) * 0.5 + 0.5;
    distanceOut = distance;
    colorOut = vec4(vColor, 1.0);
    layerOut = vLayer;
}
"""

    /// Fullscreen triangle from gl_VertexID — no buffers.
    let fullscreenVertex =
        """#version 410 core
void main()
{
    vec2 corners[3] = vec2[3](vec2(-1.0, -1.0), vec2(3.0, -1.0), vec2(-1.0, 3.0));
    gl_Position = vec4(corners[gl_VertexID], 0.0, 1.0);
}
"""

    /// One direction of an edge-aware blur over distance and color. Its reach
    /// is a size in the world, so soil melts the same amount near and far.
    let soilBlurFragment =
        """#version 410 core
uniform sampler2D distances;
uniform sampler2D colors;
uniform vec2 direction;                     // one texel along x or y
uniform float reach;                        // m
uniform float focal;                        // pixels per metre at 1 m

layout(location = 0) out float distanceOut;
layout(location = 1) out vec4 colorOut;

void main()
{
    ivec2 at = ivec2(gl_FragCoord.xy);
    vec2 texel = 1.0 / vec2(textureSize(distances, 0));
    vec2 uv = gl_FragCoord.xy * texel;
    float center = texelFetch(distances, at, 0).r;
    float pixels = min(reach * focal / center, 30.0);
    float stride = max(pixels / 12.0, 1.0);
    float sum = center;
    float weights = 1.0;
    vec4 color = texelFetch(colors, at, 0);
    float colorWeights = 1.0;

    for (int i = 1; i <= 12; i++)
    {
        float part = float(i) * stride / max(pixels, 1.0);
        if (part > 1.0) break;
        float falloff = exp(-part * part * 2.2);

        for (int side = -1; side <= 1; side += 2)
        {
            vec2 where = uv + direction * float(i * side) * stride;
            float other = textureLod(distances, where, 0.0).r;
            // Surfaces within reach of each other merge; a pile does not
            // smear over the ground far behind it.
            float apart = (other - center) / (reach * 1.6);
            float weight = falloff * exp(-apart * apart);
            sum += other * weight;
            weights += weight;
            color += textureLod(colors, where, 0.0) * weight;
            colorWeights += weight;
        }
    }

    distanceOut = sum / weights;
    colorOut = color / colorWeights;
}
"""

    let soilSurfaceFragment =
        """#version 410 core
uniform sampler2D distances;
uniform sampler2D rawDistances;
uniform sampler2D colors;
uniform sampler2D layers;
uniform mat4 inverseViewProjection;
uniform vec4 distanceRow;                   // distance = dot(row, world)
uniform vec2 depthTerms;

out vec4 fragColor;
"""
        + shadingCommon
        + groundDetail
        + """
vec3 worldAt(ivec2 pixel, float distance)
{
    vec2 ndc = (vec2(pixel) + 0.5) / vec2(textureSize(distances, 0)) * 2.0 - 1.0;
    vec4 onPlane = inverseViewProjection * vec4(ndc, 0.5, 1.0);
    vec3 ray = onPlane.xyz / onPlane.w - cameraPosition;
    return cameraPosition + ray * (distance / dot(ray, distanceRow.xyz));
}

// The flatter of the two one-sided differences: no halo at silhouettes.
vec3 slope(ivec2 at, ivec2 step, vec3 here, float distance)
{
    float ahead = texelFetch(distances, at + step, 0).r;
    float behind = texelFetch(distances, at - step, 0).r;
    // Across a silhouette the difference is not a slope: cap it at the
    // steepest face a pixel can show.
    float limit = distance * 0.012;
    ahead = clamp(ahead, distance - limit, distance + limit);
    behind = clamp(behind, distance - limit, distance + limit);
    return abs(ahead - distance) < abs(behind - distance)
        ? worldAt(at + step, ahead) - here
        : here - worldAt(at - step, behind);
}

void main()
{
    ivec2 at = ivec2(gl_FragCoord.xy);
    vec4 color = texelFetch(colors, at, 0);
    float cover = smoothstep(0.12, 0.7, color.a);
    if (cover <= 0.0) discard;

    float distance = texelFetch(distances, at, 0).r;
    vec3 world = worldAt(at, distance);
    vec3 normal = normalize(cross(slope(at, ivec2(1, 0), world, distance), slope(at, ivec2(0, 1), world, distance)));

    int layer = int(texelFetch(layers, at, 0).r * 8.0 + 0.5);
    vec3 sharesA = vec3(layer == 0, layer == 1, layer == 2);
    vec3 sharesB = vec3(layer == 3, layer == 4, layer == 5);

    // The ground's texture, projected along whichever axis the skin faces.
    // Flat soil gets exactly what the terrain beside it gets; a steep face
    // is not smeared.
    vec3 facing = pow(abs(normal), vec3(4.0));
    facing.y *= 3.0;
    facing /= facing.x + facing.y + facing.z;
    vec3 detail = groundDetail(world.xz, sharesA, sharesB) * facing.y
        + groundDetail(world.zy, sharesA, sharesB) * facing.x
        + groundDetail(world.xy, sharesA, sharesB) * facing.z;

    crumble(world, 1.0, distance, normal, detail);
    fragColor = vec4(shade(color.rgb / color.a * detail, normal, world, 0.0), cover);

    // In front of the ground it melts into, behind any steel in front of it.
    float front = min(distance, texelFetch(rawDistances, at, 0).r) - 0.004;
    gl_FragDepth = (depthTerms.x + depthTerms.y / front) * 0.5 + 0.5;
}
"""

    let solidVertex =
        """#version 410 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;

uniform mat4 viewProjection;
uniform mat4 model;
uniform vec3 solidColor;

out vec3 vNormal;
out vec3 vColor;
out vec3 vWorld;

void main()
{
    vec4 world = model * vec4(position, 1.0);
    vNormal = mat3(model) * normal;
    vColor = solidColor;
    vWorld = world.xyz;
    gl_Position = viewProjection * world;
}
"""

    /// Baked machine parts: per-vertex paint color.
    let partVertex =
        """#version 410 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec3 color;

uniform mat4 viewProjection;
uniform mat4 model;

out vec3 vNormal;
out vec3 vColor;
out vec3 vWorld;

void main()
{
    vec4 world = model * vec4(position, 1.0);
    vNormal = mat3(model) * normal;
    vColor = color;
    vWorld = world.xyz;
    gl_Position = viewProjection * world;
}
"""

    /// Grains: heavily hash-deformed, randomly flattened, and STRETCHED
    /// along their velocity — fast grains draw as streaks, so a pour reads
    /// as a ribbon of sand instead of a scatter of beads.
    let grainVertex =
        """#version 410 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec4 instance;      // xyz = world pos, w = size
layout(location = 2) in vec3 instanceColor;
layout(location = 3) in vec3 instanceVelocity;

uniform mat4 viewProjection;

out vec3 vNormal;
out vec3 vColor;
out vec3 vWorld;

float hash(vec2 p)
{
    return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
}

void main()
{
    // Keyed to shade and size, which a grain keeps for life (see clodVertex).
    vec2 key = vec2(instanceColor.r * 57.0 + instance.w * 911.0, instanceColor.g * 83.0);
    float wobble = hash(position.xy * 7.31 + position.zz * 3.7 + key);
    float squashSeed = hash(key * 3.7);
    vec3 squash = vec3(1.0, mix(0.35, 1.0, squashSeed), 1.0);
    vec3 local = position * squash * instance.w * mix(0.45, 1.55, wobble);

    float speed = length(instanceVelocity);
    if (speed > 0.5)
    {
        vec3 direction = instanceVelocity / speed;
        float stretch = min(1.0 + speed * 0.35, 3.5) - 1.0;
        local += direction * dot(local, direction) * stretch;
    }

    vec3 world = instance.xyz + local;
    vNormal = normalize(position);
    vColor = instanceColor;
    vWorld = world;
    gl_Position = viewProjection * vec4(world, 1.0);
}
"""

    /// Machine surfaces: matte base + a paint-like specular hint.
    let solidFragment =
        """#version 410 core
in vec3 vNormal;
in vec3 vColor;
in vec3 vWorld;

out vec4 fragColor;
"""
        + shadingCommon
        + """
void main()
{
    fragColor = vec4(shade(vColor, vNormal, vWorld, 0.5), 1.0);
}
"""

    /// Depth-only pass for the sun shadow map.
    let depthVertex =
        """#version 410 core
layout(location = 0) in vec3 position;

uniform mat4 mvp;

void main()
{
    gl_Position = mvp * vec4(position, 1.0);
}
"""

    let depthFragment =
        """#version 410 core
void main() {}
"""

    /// Water: a translucent animated sheet with fresnel toward the horizon
    /// and a sun glint.
    let waterVertex =
        """#version 410 core
layout(location = 0) in vec3 position;

uniform mat4 viewProjection;
uniform float time;
uniform float waterLevel;

out vec3 vWorld;

void main()
{
    vec3 p = position;
    // Two crossing ripple trains, small enough to keep shorelines honest.
    p.y = waterLevel + sin(p.x * 1.7 + time * 1.3) * 0.02 + sin(p.z * 2.3 - time * 0.9) * 0.015;
    vWorld = p;
    gl_Position = viewProjection * vec4(p, 1.0);
}
"""

    let waterFragment =
        """#version 410 core
in vec3 vWorld;

uniform vec3 sunDirection;
uniform vec3 cameraPosition;
uniform float time;

out vec4 fragColor;

void main()
{
    // Ripple normal from the same waves the vertex shader displaces with.
    float dx = cos(vWorld.x * 1.7 + time * 1.3) * 0.034;
    float dz = cos(vWorld.z * 2.3 - time * 0.9) * 0.034;
    vec3 n = normalize(vec3(-dx, 1.0, -dz));
    vec3 viewDirection = normalize(cameraPosition - vWorld);
    float fresnel = pow(1.0 - max(dot(n, viewDirection), 0.0), 3.0);
    vec3 deep = vec3(0.05, 0.10, 0.12);
    vec3 sky = vec3(0.45, 0.52, 0.60);
    float glint = pow(max(dot(reflect(-sunDirection, n), viewDirection), 0.0), 90.0);
    vec3 color = mix(deep, sky, fresnel * 0.8) + vec3(glint) * 0.7;
    float dist = length(vWorld - cameraPosition);
    float fog = 1.0 - exp(-dist * 0.007);
    color = mix(color, vec3(0.63, 0.66, 0.70), fog);
    fragColor = vec4(color, 0.62 + fresnel * 0.3);
}
"""

    let clodVertex =
        """#version 410 core
layout(location = 0) in vec3 position;      // unit icosahedron
layout(location = 1) in vec4 instance;      // xyz = world pos, w = radius
layout(location = 2) in vec3 instanceColor;

uniform mat4 viewProjection;

out vec3 vNormal;
out vec3 vColor;
out vec3 vWorld;

void main()
{
    // Hash-deform per vertex per instance: clods, not marbles — lumpy,
    // and squashed as if they had slumped under their own weight. Keyed to
    // the instance's shade and size, which stay with a clod for life; keyed
    // to its position, moving clods changed shape every frame.
    vec2 key = vec2(instanceColor.r * 57.0 + instance.w * 311.0, instanceColor.g * 83.0);
    float wobble = fract(sin(dot(position.xy * 3.1 + position.zz + key, vec2(12.9898, 78.233))) * 43758.5453);
    float squash = 0.62 + 0.3 * fract(sin(dot(key, vec2(41.3, 17.7))) * 9631.7);
    vec3 local = position * vec3(1.0, squash, 1.0) * instance.w * mix(0.7, 1.2, wobble);
    vec3 world = instance.xyz + local;
    vNormal = normalize(position);
    vColor = instanceColor;
    vWorld = world;
    gl_Position = viewProjection * vec4(world, 1.0);
}
"""

    let clodFragment =
        """#version 410 core
in vec3 vNormal;
in vec3 vColor;
in vec3 vWorld;

out vec4 fragColor;
"""
        + shadingCommon
        + """
void main()
{
    // Mostly the lump's real facets: smooth normals turn dirt into beads.
    vec3 facet = normalize(cross(dFdx(vWorld), dFdy(vWorld)));
    fragColor = vec4(shade(vColor, normalize(mix(vNormal, facet, 0.65)), vWorld, 0.0), 1.0);
}
"""
