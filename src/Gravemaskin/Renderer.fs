namespace Gravemaskin.Shell

#nowarn "9"

open System
open System.Numerics
open Silk.NET.OpenGL
open Gravemaskin

/// All GL state. Terrain is one VAO/VBO per soil tile rebuilt on dirty
/// (orphaned uploads only — the classic 4.1 stall lives in glBufferSubData);
/// clumps are one instanced icosahedron draw.
type Renderer(gl: GL, state: SoilState) =
    // Render mesh at 2× the soil-column resolution: heights bilinearly
    // smoothed between column corners plus a whisper of value noise, colors
    // blended across material boundaries. Collision stays at column
    // resolution (physics is unchanged); this is purely finer visuals.
    [<Literal>]
    let SubRes = 4

    let tileVerts = SoilConfig.TileSize * SubRes + 1
    let cornerVerts = SoilConfig.TileSize + 1

    let terrainProgram = GlUtil.program gl Shaders.terrainVertex Shaders.terrainFragment

    /// Tileable per-material detail textures, generated at startup (values
    /// centered on 0.5; the shader multiplies two octaves ×4). Layers match
    /// Volume.byteOfMaterial: topsoil, drysand, wetsand, gravel, clay, grass.
    let detailTextureArray =
        let size = 256
        let handle = gl.GenTexture()
        gl.BindTexture(TextureTarget.Texture2DArray, handle)

        gl.TexImage3D(
            TextureTarget.Texture2DArray,
            0,
            int InternalFormat.Rgb8,
            uint32 size,
            uint32 size,
            uint32 MaterialCount,
            0,
            PixelFormat.Rgb,
            PixelType.UnsignedByte,
            IntPtr.Zero.ToPointer()
        )

        let pixels = Array.zeroCreate<byte> (size * size * 3)

        // Tileable value noise: blend the noise with itself shifted by one
        // period, weighted across the tile.
        let tileableNoise (seed: int) (frequency: float32) (x: int) (y: int) =
            let fx = float32 x / float32 size
            let fy = float32 y / float32 size
            let sample px py = Noise.value2 seed (Vector2(px * frequency, py * frequency))
            let a = sample fx fy
            let b = sample (fx - 1.0f) fy
            let c = sample fx (fy - 1.0f)
            let d = sample (fx - 1.0f) (fy - 1.0f)
            let ab = a + (b - a) * fx
            let cd = c + (d - c) * fx
            ab + (cd - ab) * fy

        // Tileable cellular (Worley) pattern: distance to the nearest and
        // second-nearest of one jittered point per grid cell (the grid wraps
        // at the tile edge), plus a per-cell shade. Pebbles and soil crumbs.
        let pebbleCells = 20

        let pebbles (x: int) (y: int) =
            let px = float32 x / float32 size * float32 pebbleCells
            let py = float32 y / float32 size * float32 pebbleCells
            let cellX = int px
            let cellY = int py
            let mutable nearest = 10.0f
            let mutable second = 10.0f
            let mutable shade = 0.0f

            for dy in -1 .. 1 do
                for dx in -1 .. 1 do
                    let cx = cellX + dx
                    let cy = cellY + dy
                    let wx = float32 (((cx % pebbleCells) + pebbleCells) % pebbleCells)
                    let wy = float32 (((cy % pebbleCells) + pebbleCells) % pebbleCells)
                    let jx = Noise.value2 51 (Vector2(wx, wy))
                    let jy = Noise.value2 52 (Vector2(wx, wy))
                    let ddx = float32 cx + jx - px
                    let ddy = float32 cy + jy - py
                    let distance = MathF.Sqrt(ddx * ddx + ddy * ddy)

                    if distance < nearest then
                        second <- nearest
                        nearest <- distance
                        shade <- Noise.value2 53 (Vector2(wx, wy))
                    elif distance < second then
                        second <- distance

            struct (nearest, second, shade)

        for layer in 0 .. MaterialCount - 1 do
            for y in 0 .. size - 1 do
                for x in 0 .. size - 1 do
                    let fx = float32 x / float32 size
                    let fy = float32 y / float32 size

                    // Per-material pattern, brightness centered on ~0.5.
                    let struct (r0, g0, b0) =
                        match layer with
                        | 1 // dry sand: fine grain speckle over soft mottling
                        | 2 -> // wet sand: the same, damper
                            let speck = (tileableNoise 42 110.0f x y - 0.5f) * 0.16f
                            let mottle = (tileableNoise 41 9.0f x y - 0.5f) * 0.08f
                            let v = 0.5f + speck + mottle
                            struct (v, v, v * 0.97f)
                        | 3 -> // gravel: cellular pebbles, each its own shade
                            let struct (nearest, second, shade) = pebbles x y
                            let gap = Math.Clamp((second - nearest) * 5.0f, 0.0f, 1.0f)
                            let dome = 1.0f - nearest * 0.3f
                            let v = (0.47f + shade * 0.26f) * dome * (0.62f + 0.38f * gap)
                            struct (v * 1.02f, v, v * 0.97f)
                        | 4 -> // clay: broad smooth smears
                            let smear = tileableNoise 44 5.0f x y
                            let v = 0.44f + smear * 0.16f
                            struct (v, v * 0.98f, v * 0.94f)
                        | 5 -> // grass: vertical blade streaks + patchiness
                            let blades =
                                (tileableNoise 45 120.0f x (y / 4) - 0.5f) * 0.22f

                            let patch = (tileableNoise 46 7.0f x y - 0.5f) * 0.18f
                            let v = 0.5f + blades + patch
                            struct (v * 0.9f, v * 1.05f, v * 0.85f)
                        | _ -> // topsoil: crumb structure — clods, grit, the odd stone
                            let coarse = (tileableNoise 47 14.0f x y - 0.5f) * 0.12f
                            let fine = (tileableNoise 48 80.0f x y - 0.5f) * 0.16f
                            let struct (nearest, second, shade) = pebbles x y
                            let crumb = Math.Clamp((second - nearest) * 4.0f, 0.0f, 1.0f) * 0.08f - 0.04f
                            let stone = if shade > 0.93f && nearest < 0.35f then 0.14f else 0.0f
                            let v = 0.5f + coarse + fine + crumb + stone
                            struct (v, v * 0.96f, v * 0.9f)

                    let index = (y * size + x) * 3
                    pixels.[index] <- byte (Math.Clamp(r0, 0.05f, 0.95f) * 255.0f)
                    pixels.[index + 1] <- byte (Math.Clamp(g0, 0.05f, 0.95f) * 255.0f)
                    pixels.[index + 2] <- byte (Math.Clamp(b0, 0.05f, 0.95f) * 255.0f)

            do
                use pointer = fixed pixels

                gl.TexSubImage3D(
                    TextureTarget.Texture2DArray,
                    0,
                    0,
                    0,
                    layer,
                    uint32 size,
                    uint32 size,
                    1u,
                    PixelFormat.Rgb,
                    PixelType.UnsignedByte,
                    NativeInterop.NativePtr.toVoidPtr pointer
                )

        gl.TexParameter(TextureTarget.Texture2DArray, TextureParameterName.TextureMinFilter, int TextureMinFilter.LinearMipmapLinear)
        gl.TexParameter(TextureTarget.Texture2DArray, TextureParameterName.TextureMagFilter, int TextureMagFilter.Linear)
        gl.TexParameter(TextureTarget.Texture2DArray, TextureParameterName.TextureWrapS, int TextureWrapMode.Repeat)
        gl.TexParameter(TextureTarget.Texture2DArray, TextureParameterName.TextureWrapT, int TextureWrapMode.Repeat)
        gl.GenerateMipmap TextureTarget.Texture2DArray
        handle
    let clodProgram = GlUtil.program gl Shaders.clodVertex Shaders.clodFragment
    let solidProgram = GlUtil.program gl Shaders.solidVertex Shaders.solidFragment
    let partProgram = GlUtil.program gl Shaders.partVertex Shaders.solidFragment
    let depthProgram = GlUtil.program gl Shaders.depthVertex Shaders.depthFragment
    let waterProgram = GlUtil.program gl Shaders.waterVertex Shaders.waterFragment
    let grainProgram = GlUtil.program gl Shaders.grainVertex Shaders.clodFragment

    // Sun shadow map: one 2048² depth target, orthographic light frustum
    // re-centered on the machine every frame. Hardware PCF via the
    // comparison sampler.
    [<Literal>]
    let ShadowSize = 2048

    let shadowTexture =
        let handle = gl.GenTexture()
        gl.BindTexture(TextureTarget.Texture2D, handle)

        gl.TexImage2D(
            TextureTarget.Texture2D,
            0,
            int InternalFormat.DepthComponent24,
            uint32 ShadowSize,
            uint32 ShadowSize,
            0,
            PixelFormat.DepthComponent,
            PixelType.Float,
            IntPtr.Zero.ToPointer()
        )

        gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureMinFilter, int TextureMinFilter.Linear)
        gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureMagFilter, int TextureMagFilter.Linear)
        gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureWrapS, int TextureWrapMode.ClampToEdge)
        gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureWrapT, int TextureWrapMode.ClampToEdge)
        gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureCompareMode, int GLEnum.CompareRefToTexture)
        gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureCompareFunc, int GLEnum.Lequal)
        handle

    let shadowFbo =
        let handle = gl.GenFramebuffer()
        gl.BindFramebuffer(FramebufferTarget.Framebuffer, handle)

        gl.FramebufferTexture2D(
            FramebufferTarget.Framebuffer,
            FramebufferAttachment.DepthAttachment,
            TextureTarget.Texture2D,
            shadowTexture,
            0
        )

        gl.DrawBuffer DrawBufferMode.None
        gl.ReadBuffer ReadBufferMode.None
        gl.BindFramebuffer(FramebufferTarget.Framebuffer, 0u)
        handle

    let viewportScratch = Array.zeroCreate<int> 4
    let waterClock = Diagnostics.Stopwatch.StartNew()

    let skyProgram =
        GlUtil.program
            gl
            """#version 410 core
out vec2 vUv;
void main()
{
    // Fullscreen triangle from gl_VertexID — no buffers.
    vec2 corners[3] = vec2[3](vec2(-1.0, -1.0), vec2(3.0, -1.0), vec2(-1.0, 3.0));
    vUv = corners[gl_VertexID] * 0.5 + 0.5;
    gl_Position = vec4(corners[gl_VertexID], 0.99999, 1.0);
}
"""
            """#version 410 core
in vec2 vUv;
uniform vec3 sunDirection;
out vec4 fragColor;
void main()
{
    // Overcast-industrial gradient with a smeared sun glow.
    vec3 horizon = vec3(0.70, 0.72, 0.74);
    vec3 zenith = vec3(0.45, 0.52, 0.62);
    vec3 sky = mix(horizon, zenith, pow(clamp(vUv.y, 0.0, 1.0), 0.8));
    float glow = pow(max(0.0, 1.0 - distance(vUv, vec2(0.68, 0.75)) * 1.6), 3.0);
    fragColor = vec4(sky + vec3(0.35, 0.32, 0.25) * glow, 1.0);
}
"""

    let skyVao = gl.GenVertexArray()

    // Unit cube with face normals, for machine parts.
    let cubeVerts =
        // 6 faces × 4 verts × (pos3 + normal3)
        let faces =
            [| Vector3.UnitX; -Vector3.UnitX; Vector3.UnitY; -Vector3.UnitY; Vector3.UnitZ; -Vector3.UnitZ |]

        let data = ResizeArray<float32>()

        for normal in faces do
            let u = if MathF.Abs normal.Y > 0.9f then Vector3.UnitX else Vector3.Cross(Vector3.UnitY, normal)
            let v = Vector3.Cross(normal, u)

            for (su, sv) in [| (-1.0f, -1.0f); (1.0f, -1.0f); (1.0f, 1.0f); (-1.0f, 1.0f) |] do
                let p = (normal + u * su + v * sv) * 0.5f

                for value in [| p.X; p.Y; p.Z; normal.X; normal.Y; normal.Z |] do
                    data.Add value

        data.ToArray()

    let cubeIndices =
        [| for face in 0..5 do
               let b = uint32 (face * 4)
               yield! [| b; b + 1u; b + 2u; b; b + 2u; b + 3u |] |]

    let cubeVao = gl.GenVertexArray()
    let cubeVbo = gl.GenBuffer()
    let cubeIbo = gl.GenBuffer()

    // 12-sided cylinder along local X (length 1, diameter 1): the round
    // primitive that separates PS2 from Minecraft — hydraulics, wheels,
    // pins, exhausts.
    let cylinderVerts, cylinderIndices =
        let sides = 12
        let data = ResizeArray<float32>()
        let indices = ResizeArray<uint32>()

        let ring (x: float32) (asCap: bool) =
            for i in 0 .. sides - 1 do
                let angle = float32 i / float32 sides * MathF.PI * 2.0f
                let y = MathF.Cos angle * 0.5f
                let z = MathF.Sin angle * 0.5f
                let normal = if asCap then Vector3((if x < 0.0f then -1.0f else 1.0f), 0.0f, 0.0f) else Vector3(0.0f, y, z) * 2.0f

                for v in [| x; y; z; normal.X; normal.Y; normal.Z |] do
                    data.Add v

        ring -0.5f false
        ring 0.5f false
        ring -0.5f true
        ring 0.5f true
        // cap centers
        data.AddRange [| -0.5f; 0.0f; 0.0f; -1.0f; 0.0f; 0.0f |]
        data.AddRange [| 0.5f; 0.0f; 0.0f; 1.0f; 0.0f; 0.0f |]
        let centerLeft = uint32 (sides * 4)
        let centerRight = centerLeft + 1u

        for i in 0 .. sides - 1 do
            let j = (i + 1) % sides
            // side quad
            indices.AddRange [| uint32 i; uint32 (sides + i); uint32 j |]
            indices.AddRange [| uint32 j; uint32 (sides + i); uint32 (sides + j) |]
            // caps
            indices.AddRange [| centerLeft; uint32 (2 * sides + j); uint32 (2 * sides + i) |]
            indices.AddRange [| centerRight; uint32 (3 * sides + i); uint32 (3 * sides + j) |]

        data.ToArray(), indices.ToArray()

    let cylinderVao = gl.GenVertexArray()
    let cylinderVbo = gl.GenBuffer()
    let cylinderIbo = gl.GenBuffer()

    // 12-sided cone along local Y (height 1, base diameter 1, apex up):
    // spruce tiers and traffic cones.
    let coneVerts, coneIndices =
        let sides = 12
        let data = ResizeArray<float32>()
        let indices = ResizeArray<uint32>()

        for i in 0 .. sides - 1 do
            let angle = float32 i / float32 sides * MathF.PI * 2.0f
            let normal = Vector3.Normalize(Vector3(MathF.Cos angle, 0.5f, MathF.Sin angle))
            // base ring (side shading), then one apex per segment
            data.AddRange [| MathF.Cos angle * 0.5f; -0.5f; MathF.Sin angle * 0.5f; normal.X; normal.Y; normal.Z |]

        for i in 0 .. sides - 1 do
            let angle = (float32 i + 0.5f) / float32 sides * MathF.PI * 2.0f
            let normal = Vector3.Normalize(Vector3(MathF.Cos angle, 0.5f, MathF.Sin angle))
            data.AddRange [| 0.0f; 0.5f; 0.0f; normal.X; normal.Y; normal.Z |]

        for i in 0 .. sides - 1 do
            let angle = float32 i / float32 sides * MathF.PI * 2.0f
            data.AddRange [| MathF.Cos angle * 0.5f; -0.5f; MathF.Sin angle * 0.5f; 0.0f; -1.0f; 0.0f |]

        data.AddRange [| 0.0f; -0.5f; 0.0f; 0.0f; -1.0f; 0.0f |]
        let baseCenter = uint32 (sides * 3)

        for i in 0 .. sides - 1 do
            let j = (i + 1) % sides
            indices.AddRange [| uint32 (sides + i); uint32 j; uint32 i |]
            indices.AddRange [| baseCenter; uint32 (2 * sides + i); uint32 (2 * sides + j) |]

        data.ToArray(), indices.ToArray()

    let coneVao = gl.GenVertexArray()
    let coneVbo = gl.GenBuffer()
    let coneIbo = gl.GenBuffer()

    // Water sheet: a tessellated grid over the whole map (the vertex shader
    // lifts it to the water table and ripples it). Terrain above the table
    // simply z-buffers it away, so ponds appear exactly in the dips.
    let waterVerts, waterIndices =
        let grid = 48
        let width = float32 state.Config.CellsX * state.Config.CellSize
        let depth = float32 state.Config.CellsZ * state.Config.CellSize
        let data = Array.zeroCreate<float32> ((grid + 1) * (grid + 1) * 3)

        for z in 0 .. grid do
            for x in 0 .. grid do
                let i = (z * (grid + 1) + x) * 3
                data.[i] <- float32 x / float32 grid * width
                data.[i + 1] <- 0.0f
                data.[i + 2] <- float32 z / float32 grid * depth

        let indices = ResizeArray<uint32>()

        for z in 0 .. grid - 1 do
            for x in 0 .. grid - 1 do
                let v0 = uint32 (z * (grid + 1) + x)
                let v1 = v0 + 1u
                let v2 = v0 + uint32 (grid + 1)
                let v3 = v2 + 1u
                indices.AddRange [| v0; v2; v1; v1; v2; v3 |]

        data, indices.ToArray()

    let waterVao = gl.GenVertexArray()
    let waterVbo = gl.GenBuffer()
    let waterIbo = gl.GenBuffer()

    /// Bucket shell tilt, shared with the collision compound.
    let bucketTilt = Tuning.BucketTilt

    /// Baked machine part meshes (see MachineMesh), built on first use per
    /// machine name: (vao, vbo, ibo, index count) for each of the 5 bodies.
    let partMeshes = Collections.Generic.Dictionary<string, struct (uint32 * uint32 * uint32 * int)[]>()

    let partMeshesFor (name: string) =
        match partMeshes.TryGetValue name with
        | true, meshes -> meshes
        | _ ->
            let meshes =
                MachineMesh.build name bucketTilt
                |> Array.map (fun builder ->
                    let vertices = builder.Vertices
                    let indices = builder.Indices
                    let vao = gl.GenVertexArray()
                    let vbo = gl.GenBuffer()
                    let ibo = gl.GenBuffer()
                    gl.BindVertexArray vao
                    gl.BindBuffer(BufferTargetARB.ArrayBuffer, vbo)
                    GlUtil.upload gl BufferTargetARB.ArrayBuffer vertices vertices.Length BufferUsageARB.StaticDraw
                    gl.BindBuffer(BufferTargetARB.ElementArrayBuffer, ibo)
                    GlUtil.upload gl BufferTargetARB.ElementArrayBuffer indices indices.Length BufferUsageARB.StaticDraw

                    for attribute in 0..2 do
                        gl.EnableVertexAttribArray(uint32 attribute)

                        gl.VertexAttribPointer(
                            uint32 attribute,
                            3,
                            VertexAttribPointerType.Float,
                            false,
                            36u,
                            IntPtr(attribute * 12).ToPointer()
                        )

                    struct (vao, vbo, ibo, indices.Length))

            partMeshes.[name] <- meshes
            meshes

    // Shared index buffer: same grid topology for every tile.
    let tileIndexCount = SoilConfig.TileSize * SubRes * SoilConfig.TileSize * SubRes * 6

    let tileIndices =
        let indices = Array.zeroCreate<uint32> tileIndexCount
        let mutable i = 0

        for z in 0 .. SoilConfig.TileSize * SubRes - 1 do
            for x in 0 .. SoilConfig.TileSize * SubRes - 1 do
                let v0 = uint32 (z * tileVerts + x)
                let v1 = v0 + 1u
                let v2 = v0 + uint32 tileVerts
                let v3 = v2 + 1u
                indices.[i] <- v0
                indices.[i + 1] <- v2
                indices.[i + 2] <- v1
                indices.[i + 3] <- v1
                indices.[i + 4] <- v2
                indices.[i + 5] <- v3
                i <- i + 6

        indices

    let tileCount = state.TilesX * state.TilesZ
    let tileVaos = Array.zeroCreate<uint32> tileCount
    let tileVbos = Array.zeroCreate<uint32> tileCount
    let sharedIbo = gl.GenBuffer()
    // pos3 + normal3 + color3 + material layer.
    let vertexFloats = 16
    let vertexScratch = Array.zeroCreate<float32> (tileVerts * tileVerts * vertexFloats)

    // Unit icosphere (icosahedron subdivided once → 80 faces) for rocks,
    // plus the raw 20-face icosahedron for grains (they're centimeters big —
    // 20 triangles is plenty and 60k of them is already 1.2M tris).
    let icoVerts, icoIndices, grainVerts, grainIndices =
        let t = (1.0f + MathF.Sqrt 5.0f) / 2.0f

        let raw =
            [| Vector3(-1f, t, 0f)
               Vector3(1f, t, 0f)
               Vector3(-1f, -t, 0f)
               Vector3(1f, -t, 0f)
               Vector3(0f, -1f, t)
               Vector3(0f, 1f, t)
               Vector3(0f, -1f, -t)
               Vector3(0f, 1f, -t)
               Vector3(t, 0f, -1f)
               Vector3(t, 0f, 1f)
               Vector3(-t, 0f, -1f)
               Vector3(-t, 0f, 1f) |]
            |> Array.map Vector3.Normalize

        let faces =
            [| 0; 11; 5; 0; 5; 1; 0; 1; 7; 0; 7; 10; 0; 10; 11
               1; 5; 9; 5; 11; 4; 11; 10; 2; 10; 7; 6; 7; 1; 8
               3; 9; 4; 3; 4; 2; 3; 2; 6; 3; 6; 8; 3; 8; 9
               4; 9; 5; 2; 4; 11; 6; 2; 10; 8; 6; 7; 9; 8; 1 |]
            |> Array.map uint32

        // One subdivision pass: each face → 4, midpoints re-projected to
        // the unit sphere. 20 → 80 faces.
        let vertices = ResizeArray<Vector3>(raw)
        let midpointCache = System.Collections.Generic.Dictionary<struct (int * int), int>()

        let midpoint a b =
            let key = struct (min a b, max a b)

            match midpointCache.TryGetValue key with
            | true, index -> index
            | _ ->
                let index = vertices.Count
                vertices.Add(Vector3.Normalize((vertices.[a] + vertices.[b]) * 0.5f))
                midpointCache.[key] <- index
                index

        let subdivided = ResizeArray<uint32>()

        for face in 0 .. faces.Length / 3 - 1 do
            let a = int faces.[face * 3]
            let b = int faces.[face * 3 + 1]
            let c = int faces.[face * 3 + 2]
            let ab = midpoint a b
            let bc = midpoint b c
            let ca = midpoint c a

            for index in [| a; ab; ca; b; bc; ab; c; ca; bc; ab; bc; ca |] do
                subdivided.Add(uint32 index)

        let flat = Array.zeroCreate<float32> (vertices.Count * 3)

        for i in 0 .. vertices.Count - 1 do
            flat.[i * 3] <- vertices.[i].X
            flat.[i * 3 + 1] <- vertices.[i].Y
            flat.[i * 3 + 2] <- vertices.[i].Z

        let baseFlat = Array.zeroCreate<float32> (raw.Length * 3)

        for i in 0 .. raw.Length - 1 do
            baseFlat.[i * 3] <- raw.[i].X
            baseFlat.[i * 3 + 1] <- raw.[i].Y
            baseFlat.[i * 3 + 2] <- raw.[i].Z

        flat, subdivided.ToArray(), baseFlat, faces

    let clodVao = gl.GenVertexArray()
    let clodVbo = gl.GenBuffer()
    let clodIbo = gl.GenBuffer()
    let clodInstanceVbo = gl.GenBuffer()
    // xyz + radius + rgb per instance.
    let instanceFloats = 7
    let instanceScratch = Array.zeroCreate<float32> ((Clumps.MaxClumps * 3 + 400) * instanceFloats)

    // Grain layer: its own VAO over the 20-tri mesh; pool grains + clump
    // clusters share one big instance buffer.
    let grainVao = gl.GenVertexArray()
    let grainVbo = gl.GenBuffer()
    let grainIbo = gl.GenBuffer()
    let grainInstanceVbo = gl.GenBuffer()
    // pos3+size, color3, velocity3.
    let grainInstanceFloats = 10
    let grainScratch = Array.zeroCreate<float32> (420_000 * grainInstanceFloats)

    // Soil surface: grains and ground as one skin (see Shaders.soil*).
    let soilTerrainProgram = GlUtil.program gl Shaders.soilTerrainVertex Shaders.soilTerrainFragment
    let soilBallProgram = GlUtil.program gl Shaders.soilBallVertex Shaders.soilBallFragment
    let soilBlurProgram = GlUtil.program gl Shaders.fullscreenVertex Shaders.soilBlurFragment
    let soilSurfaceProgram = GlUtil.program gl Shaders.fullscreenVertex Shaders.soilSurfaceFragment
    let soilVao = gl.GenVertexArray()
    let soilVbo = gl.GenBuffer()
    let soilFloats = 8
    let soilScratch = Array.zeroCreate<float32> (Tuning.GrainCapacity * soilFloats)
    // Three targets: 0 as drawn (distance, color, layer, depth), 1 and 2 for
    // the blur to bounce between (distance, color). Sized to the window.
    let soilFbos = Array.zeroCreate<uint32> 3
    let soilDistances = Array.zeroCreate<uint32> 3
    let soilColors = Array.zeroCreate<uint32> 3
    let mutable soilLayers = 0u
    let mutable soilDepth = 0u
    let mutable soilWidth = 0
    let mutable soilHeight = 0

    let deleteSoilTargets () =
        for i in 0..2 do
            if soilFbos.[i] <> 0u then
                gl.DeleteFramebuffer soilFbos.[i]
                gl.DeleteTexture soilDistances.[i]
                gl.DeleteTexture soilColors.[i]

        if soilLayers <> 0u then
            gl.DeleteTexture soilLayers
            gl.DeleteRenderbuffer soilDepth

    let resizeSoilTargets (width: int) (height: int) =
        if width <> soilWidth || height <> soilHeight then
            deleteSoilTargets ()
            soilWidth <- width
            soilHeight <- height

            let texture (kind: InternalFormat) (layout: PixelFormat) (filter: TextureMinFilter) =
                let handle = gl.GenTexture()
                gl.BindTexture(TextureTarget.Texture2D, handle)
                gl.TexImage2D(TextureTarget.Texture2D, 0, kind, uint32 width, uint32 height, 0, layout, PixelType.Float, IntPtr.Zero.ToPointer())
                gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureMinFilter, int filter)
                gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureMagFilter, int filter)
                gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureWrapS, int TextureWrapMode.ClampToEdge)
                gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureWrapT, int TextureWrapMode.ClampToEdge)
                handle

            let attach (point: FramebufferAttachment) (handle: uint32) =
                gl.FramebufferTexture2D(FramebufferTarget.Framebuffer, point, TextureTarget.Texture2D, handle, 0)

            for i in 0..2 do
                soilFbos.[i] <- gl.GenFramebuffer()
                gl.BindFramebuffer(FramebufferTarget.Framebuffer, soilFbos.[i])
                soilDistances.[i] <- texture InternalFormat.R32f PixelFormat.Red TextureMinFilter.Nearest
                soilColors.[i] <- texture InternalFormat.Rgba16f PixelFormat.Rgba TextureMinFilter.Linear
                attach FramebufferAttachment.ColorAttachment0 soilDistances.[i]
                attach FramebufferAttachment.ColorAttachment1 soilColors.[i]

                if i = 0 then
                    soilLayers <- texture InternalFormat.R8 PixelFormat.Red TextureMinFilter.Nearest
                    attach FramebufferAttachment.ColorAttachment2 soilLayers
                    soilDepth <- gl.GenRenderbuffer()
                    gl.BindRenderbuffer(RenderbufferTarget.Renderbuffer, soilDepth)
                    gl.RenderbufferStorage(RenderbufferTarget.Renderbuffer, InternalFormat.DepthComponent24, uint32 width, uint32 height)
                    gl.FramebufferRenderbuffer(FramebufferTarget.Framebuffer, FramebufferAttachment.DepthAttachment, RenderbufferTarget.Renderbuffer, soilDepth)

                let buffers =
                    [| DrawBufferMode.ColorAttachment0
                       DrawBufferMode.ColorAttachment1
                       DrawBufferMode.ColorAttachment2 |]

                gl.DrawBuffers(ReadOnlySpan<DrawBufferMode>(buffers, 0, (if i = 0 then 3 else 2)))
                let status = gl.CheckFramebufferStatus FramebufferTarget.Framebuffer

                if status <> GLEnum.FramebufferComplete then
                    failwith $"soil framebuffer {i} incomplete: {status}"

            gl.BindFramebuffer(FramebufferTarget.Framebuffer, 0u)

    /// Deterministic per-(clump,grain) hash → [0,1).
    let hash01 (seed: int) =
        let mutable h = uint seed * 0x9E3779B9u
        h <- (h ^^^ (h >>> 16)) * 0x7FEB352Du
        h <- (h ^^^ (h >>> 15)) * 0x846CA68Bu
        float32 (h ^^^ (h >>> 16)) / 4294967296.0f

    let materialColor (mat: byte) =
        match int mat with
        | 0 -> Vector3(0.36f, 0.27f, 0.18f) // topsoil
        | 1 -> Vector3(0.72f, 0.62f, 0.44f) // dry sand
        | 2 -> Vector3(0.52f, 0.44f, 0.32f) // wet sand
        | 3 -> Vector3(0.48f, 0.47f, 0.45f) // gravel
        | 4 -> Vector3(0.45f, 0.34f, 0.24f) // clay
        | _ -> Vector3(0.28f, 0.42f, 0.16f) // grass

    let columnColor (x: int) (z: int) =
        let config = state.Config
        let cx = min x (config.CellsX - 1)
        let cz = min z (config.CellsZ - 1)
        // Top cell's material and compaction drive the color: fresh loose
        // fill reads lighter than undisturbed bank.
        let mutable y = config.CellsY - 1

        while y > 0 && state.Occupancy.[state.Index(cx, y, cz)] = 0uy do
            y <- y - 1

        let index = state.Index(cx, y, cz)
        let baseColor = materialColor state.Material.[index]
        let loosen = 1.0f + (1.0f - float32 state.Compaction.[index] / 255.0f) * 0.12f
        // Wet ground reads darker — the classic soaked-soil cue.
        let darken = 1.0f - 0.38f * float32 state.Moisture.[index] / 255.0f
        // Steep faces expose raw substrate: blend toward a rocky tone by
        // slope so cut walls and scarps separate from the flats.
        let hL = state.Heights.[state.ColumnIndex(max 0 (cx - 1), cz)]
        let hR = state.Heights.[state.ColumnIndex(min (config.CellsX - 1) (cx + 1), cz)]
        let hD = state.Heights.[state.ColumnIndex(cx, max 0 (cz - 1))]
        let hU = state.Heights.[state.ColumnIndex(cx, min (config.CellsZ - 1) (cz + 1))]
        let slope = (abs (hL - hR) + abs (hD - hU)) / (2.0f * config.CellSize)
        let rockiness = Math.Clamp((slope - 0.8f) * 0.5f, 0.0f, 0.55f)
        let rockTone = Vector3(0.42f, 0.38f, 0.33f)
        Vector3.Lerp(baseColor * loosen * darken, rockTone, rockiness)

    /// 0 on firm ground, 1 on freshly fallen soil.
    let columnLooseness (x: int) (z: int) =
        let config = state.Config
        let mutable y = config.CellsY - 1

        while y > 0 && state.Occupancy.[state.Index(x, y, z)] = 0uy do
            y <- y - 1

        Math.Clamp((140.0f - float32 state.Compaction.[state.Index(x, y, z)]) / 90.0f, 0.0f, 1.0f)

    let columnMaterial (x: int) (z: int) =
        let config = state.Config
        let cx = min x (config.CellsX - 1)
        let cz = min z (config.CellsZ - 1)
        let mutable y = config.CellsY - 1

        while y > 0 && state.Occupancy.[state.Index(cx, y, cz)] = 0uy do
            y <- y - 1

        float32 state.Material.[state.Index(cx, y, cz)]

    let cornerHeight (x: int) (z: int) =
        let config = state.Config
        let mutable total = 0.0f
        let mutable count = 0

        for dz in -1 .. 0 do
            for dx in -1 .. 0 do
                let cx = x + dx
                let cz = z + dz

                if cx >= 0 && cx < config.CellsX && cz >= 0 && cz < config.CellsZ then
                    total <- total + state.Heights.[state.ColumnIndex(cx, cz)]
                    count <- count + 1

        total / float32 count

    // Per-tile scratch for the corner-resolution samples the subdivided
    // grid interpolates from (avoids re-scanning columns per subvertex).
    let cornerHeightScratch = Array.zeroCreate<float32> (cornerVerts * cornerVerts)
    let cornerColorScratch = Array.zeroCreate<Vector3> (cornerVerts * cornerVerts)
    let cornerShareScratch = Array.zeroCreate<float32> (cornerVerts * cornerVerts * 7)

    // The same corner colors and heights for the whole ground, kept from the
    // last rebuild, so grains can take on the color of what they lie on.
    let groundColors = Array.zeroCreate<Vector3> ((state.Config.CellsX + 1) * (state.Config.CellsZ + 1))
    let groundHeights = Array.zeroCreate<float32> ((state.Config.CellsX + 1) * (state.Config.CellsZ + 1))

    /// Loose soil's color, running into the ground's own as it thins out: at
    /// its foot a pile has the color of what it lies on.
    let soilColor (at: Vector3) (material: byte) =
        let config = state.Config
        let fx = Math.Clamp(at.X / config.CellSize, 0.0f, float32 config.CellsX - 0.001f)
        let fz = Math.Clamp(at.Z / config.CellSize, 0.0f, float32 config.CellsZ - 0.001f)
        let index = int fz * (config.CellsX + 1) + int fx
        let below = index + config.CellsX + 1
        let tx = fx - floor fx
        let tz = fz - floor fz

        let ground =
            Vector3.Lerp(
                Vector3.Lerp(groundColors.[index], groundColors.[index + 1], tx),
                Vector3.Lerp(groundColors.[below], groundColors.[below + 1], tx),
                tz
            )

        let height =
            (groundHeights.[index] * (1.0f - tx) + groundHeights.[index + 1] * tx) * (1.0f - tz)
            + (groundHeights.[below] * (1.0f - tx) + groundHeights.[below + 1] * tx) * tz

        let above = Math.Clamp((at.Y - height) / 0.22f, 0.0f, 1.0f)
        Vector3.Lerp(ground, materialColor material * 1.1f, above * above * (3.0f - 2.0f * above))

    // Where grains lie, seen from above, one texel per column: the ground
    // around them gets a dusting of the same grit.
    let dustTexture = gl.GenTexture()
    let dustFine = Array.zeroCreate<float32> (state.Config.CellsX * state.Config.CellsZ)
    let dust = Array.zeroCreate<float32> (state.Config.CellsX * state.Config.CellsZ)
    let mutable dusted = true

    let updateDust (positions: Vector3[]) (count: int) =
        // Nothing to clear and nothing to add: leave the texture alone.
        if dusted || count > 0 then
            let config = state.Config
            let across = config.CellsX
            Array.Clear dustFine
            Array.Clear dust

            for i in 0 .. count - 1 do
                let at = positions.[i]
                let fx = at.X / config.CellSize - 0.5f
                let fz = at.Z / config.CellSize - 0.5f
                let x = int (floor fx)
                let z = int (floor fz)

                if x >= 1 && z >= 1 && x < across - 2 && z < config.CellsZ - 2 then
                    let tx = fx - float32 x
                    let tz = fz - float32 z
                    let index = z * across + x
                    dustFine.[index] <- dustFine.[index] + (1.0f - tx) * (1.0f - tz)
                    dustFine.[index + 1] <- dustFine.[index + 1] + tx * (1.0f - tz)
                    dustFine.[index + across] <- dustFine.[index + across] + (1.0f - tx) * tz
                    dustFine.[index + across + 1] <- dustFine.[index + across + 1] + tx * tz

            if count > 0 then
                for z in 1 .. config.CellsZ - 2 do
                    for x in 1 .. across - 2 do
                        let index = z * across + x
                        // A dozen grains over a column is a full covering.
                        let amount = min 1.0f (dustFine.[index] / 12.0f)

                        if amount > 0.0f then
                            for dz in -1 .. 1 do
                                for dx in -1 .. 1 do
                                    let near = index + dz * across + dx
                                    let share = if dx = 0 && dz = 0 then 0.4f elif dx = 0 || dz = 0 then 0.1f else 0.05f
                                    dust.[near] <- dust.[near] + amount * share * 1.4f

            dusted <- count > 0
            gl.BindTexture(TextureTarget.Texture2D, dustTexture)
            use pixels = fixed dust
            gl.TexImage2D(TextureTarget.Texture2D, 0, InternalFormat.R16f, uint32 across, uint32 config.CellsZ, 0, PixelFormat.Red, PixelType.Float, NativeInterop.NativePtr.toVoidPtr pixels)
            gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureMinFilter, int GLEnum.Linear)
            gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureMagFilter, int GLEnum.Linear)
            gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureWrapS, int GLEnum.ClampToEdge)
            gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureWrapT, int GLEnum.ClampToEdge)

    let rebuildTile (tile: int) =
        let config = state.Config
        let tileX = tile % state.TilesX
        let tileZ = tile / state.TilesX
        let x0 = tileX * SoilConfig.TileSize
        let z0 = tileZ * SoilConfig.TileSize
        let size = config.CellSize

        for cz in 0 .. cornerVerts - 1 do
            for cx in 0 .. cornerVerts - 1 do
                cornerHeightScratch.[cz * cornerVerts + cx] <- cornerHeight (x0 + cx) (z0 + cz)
                // Mean of the columns sharing the corner (as the heights
                // are): a one-column spill is a soft smudge, not a square.
                let mutable sum = Vector3.Zero
                let mutable samples = 0.0f
                let shares = (cz * cornerVerts + cx) * 7
                Array.Clear(cornerShareScratch, shares, 7)

                for dz in -1 .. 0 do
                    for dx in -1 .. 0 do
                        let sx = x0 + cx + dx
                        let sz = z0 + cz + dz

                        if sx >= 0 && sz >= 0 && sx < config.CellsX && sz < config.CellsZ then
                            sum <- sum + columnColor sx sz
                            let share = shares + int (columnMaterial sx sz)
                            cornerShareScratch.[share] <- cornerShareScratch.[share] + 1.0f
                            cornerShareScratch.[shares + 6] <- cornerShareScratch.[shares + 6] + columnLooseness sx sz
                            samples <- samples + 1.0f

                cornerColorScratch.[cz * cornerVerts + cx] <- sum / samples
                groundColors.[(z0 + cz) * (config.CellsX + 1) + x0 + cx] <- sum / samples
                groundHeights.[(z0 + cz) * (config.CellsX + 1) + x0 + cx] <- cornerHeightScratch.[cz * cornerVerts + cx]

                for k in 0..6 do
                    cornerShareScratch.[shares + k] <- cornerShareScratch.[shares + k] / samples

        // Bilinear samplers over the corner grid, in sub-vertex coordinates.
        let inline heightAt (sx: float32) (sz: float32) =
            let fx = Math.Clamp(sx / float32 SubRes, 0.0f, float32 (cornerVerts - 1) - 0.001f)
            let fz = Math.Clamp(sz / float32 SubRes, 0.0f, float32 (cornerVerts - 1) - 0.001f)
            let ix = int fx
            let iz = int fz
            let tx = fx - float32 ix
            let tz = fz - float32 iz
            let h00 = cornerHeightScratch.[iz * cornerVerts + ix]
            let h10 = cornerHeightScratch.[iz * cornerVerts + ix + 1]
            let h01 = cornerHeightScratch.[(iz + 1) * cornerVerts + ix]
            let h11 = cornerHeightScratch.[(iz + 1) * cornerVerts + ix + 1]
            let lo = min (min h00 h10) (min h01 h11)
            let hi = max (max h00 h10) (max h01 h11)

            if hi - lo > 0.32f then
                // Edge-aware: a dig cut is a CLIFF — blending across it
                // melts trenches into dimples. Snap to the nearest corner.
                let cx = if tx < 0.5f then 0 else 1
                let cz = if tz < 0.5f then 0 else 1
                cornerHeightScratch.[(iz + cz) * cornerVerts + ix + cx]
            else
                let bottom = h00 + (h10 - h00) * tx
                let top = h01 + (h11 - h01) * tx
                bottom + (top - bottom) * tz

        let mutable i = 0

        for z in 0 .. tileVerts - 1 do
            for x in 0 .. tileVerts - 1 do
                let worldX = (float32 (x0 * SubRes + x)) * size / float32 SubRes
                let worldZ = (float32 (z0 * SubRes + z)) * size / float32 SubRes

                // Micro-relief: a whisper of value noise so smoothed dirt
                // doesn't read as vinyl. Deterministic in world space, so
                // tile borders agree.
                // Kept small: the grain layer rests against the ANALYTIC
                // surface, so render-only relief this large made settled
                // grains read as floaters.
                let micro =
                    (Noise.value2 1913 (Vector2(worldX * 2.1f, worldZ * 2.1f)) - 0.5f) * 0.02f
                    + (Noise.value2 7477 (Vector2(worldX * 9.3f, worldZ * 9.3f)) - 0.5f) * 0.008f

                let h = heightAt (float32 x) (float32 z) + micro
                let step = 1.0f
                let hL = heightAt (float32 x - step) (float32 z)
                let hR = heightAt (float32 x + step) (float32 z)
                let hD = heightAt (float32 x) (float32 z - step)
                let hU = heightAt (float32 x) (float32 z + step)
                let normal = Vector3.Normalize(Vector3(hL - hR, 2.0f * size / float32 SubRes, hD - hU))

                // Concavity-darkened color (cheap crevice AO).
                let curvature = (hL + hR + hD + hU) * 0.25f - h
                let ao = Math.Clamp(1.0f - curvature * 2.2f, 0.72f, 1.08f)

                let fx = Math.Clamp(float32 x / float32 SubRes, 0.0f, float32 (cornerVerts - 1) - 0.001f)
                let fz = Math.Clamp(float32 z / float32 SubRes, 0.0f, float32 (cornerVerts - 1) - 0.001f)
                let ix = int fx
                let iz = int fz
                let tx = fx - float32 ix
                let tz = fz - float32 iz
                let c00 = cornerColorScratch.[iz * cornerVerts + ix]
                let c10 = cornerColorScratch.[iz * cornerVerts + ix + 1]
                let c01 = cornerColorScratch.[(iz + 1) * cornerVerts + ix]
                let c11 = cornerColorScratch.[(iz + 1) * cornerVerts + ix + 1]
                let color = Vector3.Lerp(Vector3.Lerp(c00, c10, tx), Vector3.Lerp(c01, c11, tx), tz) * ao

                vertexScratch.[i] <- worldX
                vertexScratch.[i + 1] <- h
                vertexScratch.[i + 2] <- worldZ
                vertexScratch.[i + 3] <- normal.X
                vertexScratch.[i + 4] <- normal.Y
                vertexScratch.[i + 5] <- normal.Z
                vertexScratch.[i + 6] <- color.X
                vertexScratch.[i + 7] <- color.Y
                vertexScratch.[i + 8] <- color.Z

                for k in 0..6 do
                    let near00 = cornerShareScratch.[(iz * cornerVerts + ix) * 7 + k]
                    let near10 = cornerShareScratch.[(iz * cornerVerts + ix + 1) * 7 + k]
                    let near01 = cornerShareScratch.[((iz + 1) * cornerVerts + ix) * 7 + k]
                    let near11 = cornerShareScratch.[((iz + 1) * cornerVerts + ix + 1) * 7 + k]
                    let low = near00 + (near10 - near00) * tx
                    let high = near01 + (near11 - near01) * tx
                    vertexScratch.[i + 9 + k] <- low + (high - low) * tz

                i <- i + vertexFloats

        gl.BindVertexArray tileVaos.[tile]
        gl.BindBuffer(BufferTargetARB.ArrayBuffer, tileVbos.[tile])
        // Orphaning upload: full glBufferData every time, never SubData.
        GlUtil.upload gl BufferTargetARB.ArrayBuffer vertexScratch vertexScratch.Length BufferUsageARB.DynamicDraw

    do
        gl.Enable EnableCap.DepthTest
        gl.Enable EnableCap.CullFace
        gl.ClearColor(0.63f, 0.66f, 0.70f, 1.0f)

        gl.BindBuffer(BufferTargetARB.ElementArrayBuffer, sharedIbo)
        GlUtil.upload gl BufferTargetARB.ElementArrayBuffer tileIndices tileIndices.Length BufferUsageARB.StaticDraw

        for tile in 0 .. tileCount - 1 do
            tileVaos.[tile] <- gl.GenVertexArray()
            tileVbos.[tile] <- gl.GenBuffer()
            gl.BindVertexArray tileVaos.[tile]
            gl.BindBuffer(BufferTargetARB.ArrayBuffer, tileVbos.[tile])
            gl.BindBuffer(BufferTargetARB.ElementArrayBuffer, sharedIbo)
            let stride = uint32 (vertexFloats * 4)
            gl.EnableVertexAttribArray 0u
            gl.VertexAttribPointer(0u, 3, VertexAttribPointerType.Float, false, stride, IntPtr.Zero.ToPointer())
            gl.EnableVertexAttribArray 1u
            gl.VertexAttribPointer(1u, 3, VertexAttribPointerType.Float, false, stride, IntPtr(12).ToPointer())
            gl.EnableVertexAttribArray 2u
            gl.VertexAttribPointer(2u, 3, VertexAttribPointerType.Float, false, stride, IntPtr(24).ToPointer())
            gl.EnableVertexAttribArray 3u
            gl.VertexAttribPointer(3u, 3, VertexAttribPointerType.Float, false, stride, IntPtr(36).ToPointer())
            gl.EnableVertexAttribArray 4u
            gl.VertexAttribPointer(4u, 4, VertexAttribPointerType.Float, false, stride, IntPtr(48).ToPointer())
            rebuildTile tile

        // Unit cube for machine parts.
        gl.BindVertexArray cubeVao
        gl.BindBuffer(BufferTargetARB.ArrayBuffer, cubeVbo)
        GlUtil.upload gl BufferTargetARB.ArrayBuffer cubeVerts cubeVerts.Length BufferUsageARB.StaticDraw
        gl.BindBuffer(BufferTargetARB.ElementArrayBuffer, cubeIbo)
        GlUtil.upload gl BufferTargetARB.ElementArrayBuffer cubeIndices cubeIndices.Length BufferUsageARB.StaticDraw
        gl.EnableVertexAttribArray 0u
        gl.VertexAttribPointer(0u, 3, VertexAttribPointerType.Float, false, 24u, IntPtr.Zero.ToPointer())
        gl.EnableVertexAttribArray 1u
        gl.VertexAttribPointer(1u, 3, VertexAttribPointerType.Float, false, 24u, IntPtr(12).ToPointer())

        // Cylinder mesh.
        gl.BindVertexArray cylinderVao
        gl.BindBuffer(BufferTargetARB.ArrayBuffer, cylinderVbo)
        GlUtil.upload gl BufferTargetARB.ArrayBuffer cylinderVerts cylinderVerts.Length BufferUsageARB.StaticDraw
        gl.BindBuffer(BufferTargetARB.ElementArrayBuffer, cylinderIbo)
        GlUtil.upload gl BufferTargetARB.ElementArrayBuffer cylinderIndices cylinderIndices.Length BufferUsageARB.StaticDraw
        gl.EnableVertexAttribArray 0u
        gl.VertexAttribPointer(0u, 3, VertexAttribPointerType.Float, false, 24u, IntPtr.Zero.ToPointer())
        gl.EnableVertexAttribArray 1u
        gl.VertexAttribPointer(1u, 3, VertexAttribPointerType.Float, false, 24u, IntPtr(12).ToPointer())

        // Cone mesh.
        gl.BindVertexArray coneVao
        gl.BindBuffer(BufferTargetARB.ArrayBuffer, coneVbo)
        GlUtil.upload gl BufferTargetARB.ArrayBuffer coneVerts coneVerts.Length BufferUsageARB.StaticDraw
        gl.BindBuffer(BufferTargetARB.ElementArrayBuffer, coneIbo)
        GlUtil.upload gl BufferTargetARB.ElementArrayBuffer coneIndices coneIndices.Length BufferUsageARB.StaticDraw
        gl.EnableVertexAttribArray 0u
        gl.VertexAttribPointer(0u, 3, VertexAttribPointerType.Float, false, 24u, IntPtr.Zero.ToPointer())
        gl.EnableVertexAttribArray 1u
        gl.VertexAttribPointer(1u, 3, VertexAttribPointerType.Float, false, 24u, IntPtr(12).ToPointer())

        // Water sheet mesh (position only).
        gl.BindVertexArray waterVao
        gl.BindBuffer(BufferTargetARB.ArrayBuffer, waterVbo)
        GlUtil.upload gl BufferTargetARB.ArrayBuffer waterVerts waterVerts.Length BufferUsageARB.StaticDraw
        gl.BindBuffer(BufferTargetARB.ElementArrayBuffer, waterIbo)
        GlUtil.upload gl BufferTargetARB.ElementArrayBuffer waterIndices waterIndices.Length BufferUsageARB.StaticDraw
        gl.EnableVertexAttribArray 0u
        gl.VertexAttribPointer(0u, 3, VertexAttribPointerType.Float, false, 12u, IntPtr.Zero.ToPointer())

        // Grain mesh + instance buffer.
        gl.BindVertexArray grainVao
        gl.BindBuffer(BufferTargetARB.ArrayBuffer, grainVbo)
        GlUtil.upload gl BufferTargetARB.ArrayBuffer grainVerts grainVerts.Length BufferUsageARB.StaticDraw
        gl.BindBuffer(BufferTargetARB.ElementArrayBuffer, grainIbo)
        GlUtil.upload gl BufferTargetARB.ElementArrayBuffer grainIndices grainIndices.Length BufferUsageARB.StaticDraw
        gl.EnableVertexAttribArray 0u
        gl.VertexAttribPointer(0u, 3, VertexAttribPointerType.Float, false, 12u, IntPtr.Zero.ToPointer())
        gl.BindBuffer(BufferTargetARB.ArrayBuffer, grainInstanceVbo)

        do
            let instanceStride = uint32 (grainInstanceFloats * 4)
            gl.EnableVertexAttribArray 1u
            gl.VertexAttribPointer(1u, 4, VertexAttribPointerType.Float, false, instanceStride, IntPtr.Zero.ToPointer())
            gl.VertexAttribDivisor(1u, 1u)
            gl.EnableVertexAttribArray 2u
            gl.VertexAttribPointer(2u, 3, VertexAttribPointerType.Float, false, instanceStride, IntPtr(16).ToPointer())
            gl.VertexAttribDivisor(2u, 1u)
            gl.EnableVertexAttribArray 3u
            gl.VertexAttribPointer(3u, 3, VertexAttribPointerType.Float, false, instanceStride, IntPtr(28).ToPointer())
            gl.VertexAttribDivisor(3u, 1u)

        // Soil balls: no mesh, a four-vertex strip per instance.
        gl.BindVertexArray soilVao
        gl.BindBuffer(BufferTargetARB.ArrayBuffer, soilVbo)

        do
            let stride = uint32 (soilFloats * 4)
            gl.EnableVertexAttribArray 0u
            gl.VertexAttribPointer(0u, 4, VertexAttribPointerType.Float, false, stride, IntPtr.Zero.ToPointer())
            gl.VertexAttribDivisor(0u, 1u)
            gl.EnableVertexAttribArray 1u
            gl.VertexAttribPointer(1u, 4, VertexAttribPointerType.Float, false, stride, IntPtr(16).ToPointer())
            gl.VertexAttribDivisor(1u, 1u)

        // Clod mesh + instance buffer.
        gl.BindVertexArray clodVao
        gl.BindBuffer(BufferTargetARB.ArrayBuffer, clodVbo)
        GlUtil.upload gl BufferTargetARB.ArrayBuffer icoVerts icoVerts.Length BufferUsageARB.StaticDraw
        gl.BindBuffer(BufferTargetARB.ElementArrayBuffer, clodIbo)
        GlUtil.upload gl BufferTargetARB.ElementArrayBuffer icoIndices icoIndices.Length BufferUsageARB.StaticDraw
        gl.EnableVertexAttribArray 0u
        gl.VertexAttribPointer(0u, 3, VertexAttribPointerType.Float, false, 12u, IntPtr.Zero.ToPointer())
        gl.BindBuffer(BufferTargetARB.ArrayBuffer, clodInstanceVbo)
        let instanceStride = uint32 (instanceFloats * 4)
        gl.EnableVertexAttribArray 1u
        gl.VertexAttribPointer(1u, 4, VertexAttribPointerType.Float, false, instanceStride, IntPtr.Zero.ToPointer())
        gl.VertexAttribDivisor(1u, 1u)
        gl.EnableVertexAttribArray 2u
        gl.VertexAttribPointer(2u, 3, VertexAttribPointerType.Float, false, instanceStride, IntPtr(16).ToPointer())
        gl.VertexAttribDivisor(2u, 1u)

    /// Hydraulic cylinder visuals: (parent part, local anchor) →
    /// (child part, local anchor). Drawn as barrel+rod beams between the
    /// interpolated part poses, so the cylinders visibly stroke.
    let cylinderRuns =
        [| 1, Vector3(0.6f, -0.3f, 0.0f), 2, Vector3(-0.35f, 0.08f, 0.0f) // boom cyl (between the cheek plates)
           2, Vector3(0.25f, 0.16f, 0.0f), 3, Vector3(-0.72f, 0.1f, 0.0f) // stick cyl
           3, Vector3(-0.35f, 0.14f, 0.0f), 4, Vector3(0.05f, 0.24f, 0.0f) |] // bucket cyl

    /// Model matrix stretching a unit cube into a beam from a to b.
    let beamMatrix (a: Vector3) (b: Vector3) (thickness: float32) =
        let axis = b - a
        let length = axis.Length()

        if length < 1e-4f then
            Matrix4x4.CreateScale 0.0f
        else
            let direction = axis / length

            let reference =
                if MathF.Abs direction.Y > 0.9f then
                    Vector3.UnitX
                else
                    Vector3.UnitY

            let side = Vector3.Normalize(Vector3.Cross(direction, reference))
            let up = Vector3.Cross(side, direction)
            let mutable m = Matrix4x4.Identity
            m.M11 <- direction.X * length
            m.M12 <- direction.Y * length
            m.M13 <- direction.Z * length
            m.M21 <- up.X * thickness
            m.M22 <- up.Y * thickness
            m.M23 <- up.Z * thickness
            m.M31 <- side.X * thickness
            m.M32 <- side.Y * thickness
            m.M33 <- side.Z * thickness
            let mid = (a + b) * 0.5f
            m.M41 <- mid.X
            m.M42 <- mid.Y
            m.M43 <- mid.Z
            m

    /// Model matrix of each baked machine part at the interpolated pose.
    let emitMachineParts
        (previous: RenderSnapshot)
        (current: RenderSnapshot)
        (alpha: float32)
        (draw: struct (uint32 * uint32 * uint32 * int) -> Matrix4x4 -> unit)
        =
        if current.MachinePartCount > 0 then
            let meshes = partMeshesFor current.MachineName

            for part in 0 .. min current.MachinePartCount meshes.Length - 1 do
                let hasPrevious = part < previous.MachinePartCount

                let position =
                    if hasPrevious then
                        Vector3.Lerp(previous.MachinePositions.[part], current.MachinePositions.[part], alpha)
                    else
                        current.MachinePositions.[part]

                let orientation =
                    if hasPrevious then
                        Quaternion.Slerp(previous.MachineOrientations.[part], current.MachineOrientations.[part], alpha)
                    else
                        current.MachineOrientations.[part]

                draw
                    meshes.[part]
                    (Matrix4x4.CreateScale current.MachineScale
                     * Matrix4x4.CreateFromQuaternion orientation
                     * Matrix4x4.CreateTranslation position)

    /// The machine's moving hydraulics at the interpolated pose: barrel+rod
    /// runs between the parts (the parts themselves are baked meshes).
    /// `emit mesh model color` (mesh: 0 cube, 1 cylinder, 2 cone) — shared
    /// by the shadow depth pass and the lit main pass.
    let emitMachineMeshes
        (previous: RenderSnapshot)
        (current: RenderSnapshot)
        (alpha: float32)
        (emit: int -> Matrix4x4 -> Vector3 -> unit)
        =
        if current.MachinePartCount > 0 then
            let scaleFactor = current.MachineScale

            let partPose (part: int) =
                let hasPrevious = part < previous.MachinePartCount

                let position =
                    if hasPrevious then
                        Vector3.Lerp(previous.MachinePositions.[part], current.MachinePositions.[part], alpha)
                    else
                        current.MachinePositions.[part]

                let orientation =
                    if hasPrevious then
                        Quaternion.Slerp(previous.MachineOrientations.[part], current.MachineOrientations.[part], alpha)
                    else
                        current.MachineOrientations.[part]

                position, orientation

            for (parentPart, parentAnchor, childPart, childAnchor) in cylinderRuns do
                if childPart < current.MachinePartCount then
                    let parentPosition, parentOrientation = partPose parentPart
                    let childPosition, childOrientation = partPose childPart

                    let a =
                        parentPosition + Vector3.Transform(parentAnchor * scaleFactor, parentOrientation)

                    let b =
                        childPosition + Vector3.Transform(childAnchor * scaleFactor, childOrientation)

                    // Barrel covers the parent 55%; the rod runs the rest.
                    let barrelEnd = Vector3.Lerp(a, b, 0.55f)
                    emit 1 (beamMatrix a barrelEnd (0.085f * scaleFactor)) (Vector3(0.16f, 0.16f, 0.18f))
                    emit 1 (beamMatrix barrelEnd b (0.045f * scaleFactor)) (Vector3(0.75f, 0.76f, 0.78f))

    /// The job site and its surroundings: spruce, the site cabin, the
    /// staked-and-taped foundation pit, traffic cones. Same `emit` contract
    /// as the machine, so everything here also casts shadows.
    let emitSceneryMeshes (current: RenderSnapshot) (emit: int -> Matrix4x4 -> Vector3 -> unit) =
        let box (center: Vector3) (size: Vector3) (color: Vector3) =
            emit 0 (Matrix4x4.CreateScale size * Matrix4x4.CreateTranslation center) color

        // Spruce: a trunk and three stacked tiers, sized by tree height,
        // each tree its own shade of green.
        for i in 0 .. current.TreeCount - 1 do
            let root = current.TreePositions.[i]
            let height = current.TreeHeights.[i]
            let shade = 0.8f + hash01 (i * 17 + 3) * 0.45f
            let needles = Vector3(0.09f, 0.22f + hash01 (i * 17 + 5) * 0.06f, 0.11f) * shade

            emit
                1
                (Matrix4x4.CreateScale(height * 0.4f, height * 0.07f, height * 0.07f)
                 * Matrix4x4.CreateRotationZ(MathF.PI / 2.0f)
                 * Matrix4x4.CreateTranslation(root + Vector3(0.0f, height * 0.15f, 0.0f)))
                (Vector3(0.24f, 0.17f, 0.11f))

            for (baseAt, tall, radius, tint) in
                [| 0.18f, 0.46f, 0.25f, 0.85f; 0.42f, 0.38f, 0.19f, 1.0f; 0.66f, 0.34f, 0.12f, 1.15f |] do
                emit
                    2
                    (Matrix4x4.CreateScale(height * radius * 2.0f, height * tall, height * radius * 2.0f)
                     * Matrix4x4.CreateRotationY(hash01 (i * 17 + 7) * 6.28f)
                     * Matrix4x4.CreateTranslation(root + Vector3(0.0f, height * (baseAt + tall * 0.5f), 0.0f)))
                    (needles * tint)

        match state.Site with
        | ValueSome site ->
            // Site cabin: a container office with a door, a window, skids.
            let cabin = Vector3(site.CabinX, site.PadHeight, site.CabinZ)
            let paint = Vector3(0.16f, 0.32f, 0.44f)
            box (cabin + Vector3(0.0f, 1.3f, 0.0f)) (Vector3(5.0f, 2.3f, 2.4f)) paint
            box (cabin + Vector3(0.0f, 2.5f, 0.0f)) (Vector3(5.1f, 0.1f, 2.5f)) (Vector3(0.82f, 0.83f, 0.84f))
            box (cabin + Vector3(0.0f, 0.1f, 0.0f)) (Vector3(4.8f, 0.2f, 2.2f)) (Vector3(0.12f, 0.12f, 0.13f))
            box (cabin + Vector3(1.3f, 1.2f, 1.21f)) (Vector3(0.9f, 1.9f, 0.04f)) (paint * 0.7f)
            box (cabin + Vector3(-0.9f, 1.6f, 1.21f)) (Vector3(1.3f, 0.8f, 0.04f)) (Vector3(0.1f, 0.14f, 0.18f))

            for rib in -5 .. 5 do
                box
                    (cabin + Vector3(float32 rib * 0.45f, 1.3f, -1.21f))
                    (Vector3(0.12f, 2.2f, 0.04f))
                    (paint * 0.85f)

            // Foundation pit: corner and mid stakes joined by tape. Stakes
            // stand on whatever ground is left under them.
            let stakeAt (x: float32) (z: float32) =
                Vector3(x, Soil.surfaceHeight state x z, z)

            let midX = (site.PitMinX + site.PitMaxX) * 0.5f
            let midZ = (site.PitMinZ + site.PitMaxZ) * 0.5f

            let stakes =
                [| stakeAt site.PitMinX site.PitMinZ
                   stakeAt midX site.PitMinZ
                   stakeAt site.PitMaxX site.PitMinZ
                   stakeAt site.PitMaxX midZ
                   stakeAt site.PitMaxX site.PitMaxZ
                   stakeAt midX site.PitMaxZ
                   stakeAt site.PitMinX site.PitMaxZ
                   stakeAt site.PitMinX midZ |]

            for i in 0 .. stakes.Length - 1 do
                let foot = stakes.[i]
                box (foot + Vector3(0.0f, 0.4f, 0.0f)) (Vector3(0.06f, 0.9f, 0.06f)) (Vector3(0.78f, 0.66f, 0.45f))
                box (foot + Vector3(0.0f, 0.82f, 0.0f)) (Vector3(0.075f, 0.12f, 0.075f)) (Vector3(0.95f, 0.35f, 0.05f))
                let next = stakes.[(i + 1) % stakes.Length]

                emit
                    0
                    (beamMatrix (foot + Vector3(0.0f, 0.7f, 0.0f)) (next + Vector3(0.0f, 0.7f, 0.0f)) 0.025f)
                    (if i % 2 = 0 then Vector3(0.95f, 0.35f, 0.05f) else Vector3(0.92f, 0.9f, 0.85f))

            // Traffic cones marking the way from the yard to the pit.
            for (dx, dz) in [| 6.6f, -3.4f; 6.6f, 1.4f; 5.4f, -3.4f; 5.4f, 1.4f |] do
                let x = site.YardX + dx
                let z = site.YardZ + dz
                let foot = Vector3(x, Soil.surfaceHeight state x z, z)
                box (foot + Vector3(0.0f, 0.02f, 0.0f)) (Vector3(0.34f, 0.04f, 0.34f)) (Vector3(0.1f, 0.1f, 0.1f))

                emit
                    2
                    (Matrix4x4.CreateScale(0.24f, 0.5f, 0.24f)
                     * Matrix4x4.CreateTranslation(foot + Vector3(0.0f, 0.29f, 0.0f)))
                    (Vector3(0.95f, 0.33f, 0.04f))

                emit
                    1
                    (Matrix4x4.CreateScale(0.07f, 0.15f, 0.15f)
                     * Matrix4x4.CreateRotationZ(MathF.PI / 2.0f)
                     * Matrix4x4.CreateTranslation(foot + Vector3(0.0f, 0.3f, 0.0f)))
                    (Vector3(0.93f, 0.92f, 0.9f))
        | ValueNone -> ()

    /// Rebuild up to `budget` dirty tiles (render meshes only).
    member _.RebuildDirtyTiles(budget: int) =
        let mutable rebuilt = 0
        let mutable tile = 0

        while rebuilt < budget && tile < state.DirtyRender.Length do
            if state.DirtyRender.[tile] then
                state.DirtyRender.[tile] <- false
                rebuildTile tile
                rebuilt <- rebuilt + 1

            tile <- tile + 1

    /// Draw the frame: terrain + clumps interpolated between two snapshots.
    member _.Draw
        (
            viewProjection: Matrix4x4,
            cameraPosition: Vector3,
            previous: RenderSnapshot,
            current: RenderSnapshot,
            alpha: float32,
            grains: GrainPool,
            brush: Vector3 voption,
            brushRadius: float32
        ) =
        let sun = Vector3.Normalize(Vector3(0.4f, 0.8f, 0.3f))

        // ---- sun shadow pass: ortho frustum centered on the machine ----
        let lightCenter =
            if current.MachinePartCount > 0 then
                current.MachinePositions.[0]
            else
                cameraPosition

        let lightViewProjection =
            Matrix4x4.CreateLookAt(lightCenter + sun * 60.0f, lightCenter, Vector3.UnitY)
            * Matrix4x4.CreateOrthographic(56.0f, 56.0f, 1.0f, 130.0f)

        gl.GetInteger(GetPName.Viewport, Span<int>(viewportScratch))
        gl.BindFramebuffer(FramebufferTarget.Framebuffer, shadowFbo)
        gl.Viewport(0, 0, uint32 ShadowSize, uint32 ShadowSize)
        gl.Clear(uint32 ClearBufferMask.DepthBufferBit)
        gl.Enable EnableCap.PolygonOffsetFill
        gl.PolygonOffset(2.0f, 4.0f)
        gl.UseProgram depthProgram
        let depthMvpLocation = gl.GetUniformLocation(depthProgram, "mvp")
        let mutable lightVp = lightViewProjection
        gl.UniformMatrix4(depthMvpLocation, 1u, false, &lightVp.M11)

        for tile in 0 .. tileCount - 1 do
            gl.BindVertexArray tileVaos.[tile]
            gl.DrawElements(PrimitiveType.Triangles, uint32 tileIndexCount, DrawElementsType.UnsignedInt, IntPtr.Zero.ToPointer())

        let meshVao (mesh: int) =
            match mesh with
            | 1 -> cylinderVao
            | 2 -> coneVao
            | _ -> cubeVao

        let meshIndexCount (mesh: int) =
            match mesh with
            | 1 -> cylinderIndices.Length
            | 2 -> coneIndices.Length
            | _ -> cubeIndices.Length

        let drawDepth (mesh: int) (model: Matrix4x4) (_: Vector3) =
            gl.BindVertexArray(meshVao mesh)
            let mutable mvp = model * lightViewProjection
            gl.UniformMatrix4(depthMvpLocation, 1u, false, &mvp.M11)

            gl.DrawElements(
                PrimitiveType.Triangles,
                uint32 (meshIndexCount mesh),
                DrawElementsType.UnsignedInt,
                IntPtr.Zero.ToPointer()
            )

        emitMachineMeshes previous current alpha drawDepth
        emitSceneryMeshes current drawDepth

        emitMachineParts previous current alpha (fun (struct (vao, _, _, indexCount)) model ->
            gl.BindVertexArray vao
            let mutable mvp = model * lightViewProjection
            gl.UniformMatrix4(depthMvpLocation, 1u, false, &mvp.M11)
            gl.DrawElements(PrimitiveType.Triangles, uint32 indexCount, DrawElementsType.UnsignedInt, IntPtr.Zero.ToPointer()))

        gl.Disable EnableCap.PolygonOffsetFill
        gl.BindFramebuffer(FramebufferTarget.Framebuffer, 0u)
        gl.Viewport(viewportScratch.[0], viewportScratch.[1], uint32 viewportScratch.[2], uint32 viewportScratch.[3])

        // ---- main pass ----
        gl.Clear(uint32 (ClearBufferMask.ColorBufferBit ||| ClearBufferMask.DepthBufferBit))
        gl.ActiveTexture TextureUnit.Texture1
        gl.BindTexture(TextureTarget.Texture2D, shadowTexture)
        gl.ActiveTexture TextureUnit.Texture0

        // Shadow + light uniforms shared by every lit program.
        let bindShadedProgram (program: uint32) =
            gl.UseProgram program
            let mutable vp = viewProjection
            gl.UniformMatrix4(gl.GetUniformLocation(program, "viewProjection"), 1u, false, &vp.M11)
            gl.UniformMatrix4(gl.GetUniformLocation(program, "lightViewProjection"), 1u, false, &lightVp.M11)
            GlUtil.uniform3f gl program "sunDirection" sun
            GlUtil.uniform3f gl program "cameraPosition" cameraPosition
            GlUtil.uniform1i gl program "shadowMap" 1

        // Sky: fullscreen gradient at max depth, no writes.
        gl.DepthMask false
        gl.UseProgram skyProgram
        GlUtil.uniform3f gl skyProgram "sunDirection" sun
        gl.BindVertexArray skyVao
        gl.DrawArrays(PrimitiveType.Triangles, 0, 3u)
        gl.DepthMask true

        bindShadedProgram terrainProgram
        GlUtil.uniform1i gl terrainProgram "detailTextures" 0
        gl.ActiveTexture TextureUnit.Texture2
        updateDust current.GrainPositions current.GrainCount
        gl.BindTexture(TextureTarget.Texture2D, dustTexture)
        gl.ActiveTexture TextureUnit.Texture0
        GlUtil.uniform1i gl terrainProgram "dusting" 2
        gl.Uniform2(
            gl.GetUniformLocation(terrainProgram, "groundSize"),
            float32 state.Config.CellsX * state.Config.CellSize,
            float32 state.Config.CellsZ * state.Config.CellSize
        )
        gl.BindTexture(TextureTarget.Texture2DArray, detailTextureArray)

        for tile in 0 .. tileCount - 1 do
            gl.BindVertexArray tileVaos.[tile]
            gl.DrawElements(PrimitiveType.Triangles, uint32 tileIndexCount, DrawElementsType.UnsignedInt, IntPtr.Zero.ToPointer())

        // Machine + scenery: one lit pass over every box/cylinder/cone.
        bindShadedProgram solidProgram
        let modelLocation = gl.GetUniformLocation(solidProgram, "model")

        let drawLit (mesh: int) (model: Matrix4x4) (color: Vector3) =
            gl.BindVertexArray(meshVao mesh)
            let mutable m = model
            gl.UniformMatrix4(modelLocation, 1u, false, &m.M11)
            GlUtil.uniform3f gl solidProgram "solidColor" color

            gl.DrawElements(
                PrimitiveType.Triangles,
                uint32 (meshIndexCount mesh),
                DrawElementsType.UnsignedInt,
                IntPtr.Zero.ToPointer()
            )

        emitMachineMeshes previous current alpha drawLit
        emitSceneryMeshes current drawLit

        bindShadedProgram partProgram
        let partModelLocation = gl.GetUniformLocation(partProgram, "model")

        emitMachineParts previous current alpha (fun (struct (vao, _, _, indexCount)) model ->
            gl.BindVertexArray vao
            let mutable m = model
            gl.UniformMatrix4(partModelLocation, 1u, false, &m.M11)
            gl.DrawElements(PrimitiveType.Triangles, uint32 indexCount, DrawElementsType.UnsignedInt, IntPtr.Zero.ToPointer()))

        // ---- soil surface: grains and ground melted into one skin ----
        if current.GrainCount > 0 then
            let width = viewportScratch.[2]
            let height = viewportScratch.[3]
            resizeSoilTargets width height

            // Distance along the view axis is clip-space w: a row of the matrix.
            let row = Vector4(viewProjection.M14, viewProjection.M24, viewProjection.M34, viewProjection.M44)
            let forward = Vector3(row.X, row.Y, row.Z)
            let columnY = Vector3(viewProjection.M12, viewProjection.M22, viewProjection.M32)
            let columnX = Vector3(viewProjection.M11, viewProjection.M21, viewProjection.M31)
            let focal = columnY.Length() * float32 height * 0.5f
            // NDC z = x + y / distance, read off any two depths.
            let zAt (distance: float32) =
                let clip = Vector4.Transform(Vector4(cameraPosition + forward * distance, 1.0f), viewProjection)
                clip.Z / clip.W

            let z1 = zAt 1.0f
            let z10 = zAt 10.0f
            let termB = (z1 - z10) / 0.9f
            let termA = z1 - termB
            let mutable count = 0
            // Screen rectangle holding every ball: all later work is cut to it.
            let mutable minX = 1.0f
            let mutable minY = 1.0f
            let mutable maxX = -1.0f
            let mutable maxY = -1.0f
            let ball = current.GrainRadius * 1.2f
            let reach = current.GrainRadius * 2.3f

            for i in 0 .. current.GrainCount - 1 do
                let at = Vector3.Lerp(current.GrainPrevious.[i], current.GrainPositions.[i], alpha)
                let clip = Vector4.Transform(Vector4(at, 1.0f), viewProjection)

                if clip.W > 0.1f then
                    let pad = (ball + reach * 2.0f) / clip.W * 2.0f
                    minX <- min minX (clip.X / clip.W - pad)
                    maxX <- max maxX (clip.X / clip.W + pad)
                    minY <- min minY (clip.Y / clip.W - pad)
                    maxY <- max maxY (clip.Y / clip.W + pad)
                    let color = soilColor at current.GrainMaterials.[i]
                    let baseIndex = count * soilFloats
                    soilScratch.[baseIndex] <- at.X
                    soilScratch.[baseIndex + 1] <- at.Y
                    soilScratch.[baseIndex + 2] <- at.Z
                    soilScratch.[baseIndex + 3] <- ball
                    soilScratch.[baseIndex + 4] <- color.X
                    soilScratch.[baseIndex + 5] <- color.Y
                    soilScratch.[baseIndex + 6] <- color.Z
                    soilScratch.[baseIndex + 7] <- float32 current.GrainMaterials.[i] / 8.0f
                    count <- count + 1

            let pixel (ndc: float32) (size: int) =
                int (Math.Clamp((ndc * 0.5f + 0.5f) * float32 size, 0.0f, float32 size))

            let left = pixel minX width
            let bottom = pixel minY height
            let right = pixel maxX width
            let top = pixel maxY height

            if count > 0 && right > left && top > bottom then
                let mutable vp = viewProjection
                gl.Enable EnableCap.ScissorTest
                gl.Scissor(left, bottom, uint32 (right - left), uint32 (top - bottom))
                gl.Viewport(0, 0, uint32 width, uint32 height)

                // 1. Ground, then balls, nearest wins.
                gl.BindFramebuffer(FramebufferTarget.Framebuffer, soilFbos.[0])
                gl.ClearColor(300.0f, 0.0f, 0.0f, 0.0f)
                gl.Clear(uint32 (ClearBufferMask.ColorBufferBit ||| ClearBufferMask.DepthBufferBit))
                // Color must start empty, not at the far distance.
                gl.ClearBuffer(BufferKind.Color, 1, ReadOnlySpan<float32>([| 0.0f; 0.0f; 0.0f; 0.0f |]))
                gl.ClearColor(0.63f, 0.66f, 0.70f, 1.0f)
                gl.UseProgram soilTerrainProgram
                gl.UniformMatrix4(gl.GetUniformLocation(soilTerrainProgram, "viewProjection"), 1u, false, &vp.M11)

                for tile in 0 .. tileCount - 1 do
                    gl.BindVertexArray tileVaos.[tile]
                    gl.DrawElements(PrimitiveType.Triangles, uint32 tileIndexCount, DrawElementsType.UnsignedInt, IntPtr.Zero.ToPointer())

                gl.UseProgram soilBallProgram
                gl.UniformMatrix4(gl.GetUniformLocation(soilBallProgram, "viewProjection"), 1u, false, &vp.M11)
                GlUtil.uniform3f gl soilBallProgram "cameraRight" (Vector3.Normalize columnX)
                GlUtil.uniform3f gl soilBallProgram "cameraUp" (Vector3.Normalize columnY)
                GlUtil.uniform2f gl soilBallProgram "depthTerms" termA termB
                gl.BindVertexArray soilVao
                gl.BindBuffer(BufferTargetARB.ArrayBuffer, soilVbo)
                GlUtil.upload gl BufferTargetARB.ArrayBuffer soilScratch (count * soilFloats) BufferUsageARB.StreamDraw
                gl.Disable EnableCap.CullFace
                gl.DrawArraysInstanced(PrimitiveType.TriangleStrip, 0, 4u, uint32 count)

                // 2. Melt: two rounds of a separable edge-aware blur.
                gl.Disable EnableCap.DepthTest
                gl.UseProgram soilBlurProgram
                GlUtil.uniform1i gl soilBlurProgram "distances" 2
                GlUtil.uniform1i gl soilBlurProgram "colors" 3
                GlUtil.uniform1f gl soilBlurProgram "reach" reach
                GlUtil.uniform1f gl soilBlurProgram "focal" focal
                gl.BindVertexArray skyVao

                for pass in 0..3 do
                    let source = if pass = 0 then 0 elif pass % 2 = 1 then 1 else 2
                    gl.BindFramebuffer(FramebufferTarget.Framebuffer, soilFbos.[if pass % 2 = 0 then 1 else 2])
                    gl.ActiveTexture TextureUnit.Texture2
                    gl.BindTexture(TextureTarget.Texture2D, soilDistances.[source])
                    gl.ActiveTexture TextureUnit.Texture3
                    gl.BindTexture(TextureTarget.Texture2D, soilColors.[source])

                    if pass % 2 = 0 then
                        GlUtil.uniform2f gl soilBlurProgram "direction" (1.0f / float32 width) 0.0f
                    else
                        GlUtil.uniform2f gl soilBlurProgram "direction" 0.0f (1.0f / float32 height)

                    gl.DrawArrays(PrimitiveType.Triangles, 0, 3u)

                // 3. Light it and fade it into the ground.
                gl.BindFramebuffer(FramebufferTarget.Framebuffer, 0u)
                gl.Enable EnableCap.DepthTest
                gl.Enable EnableCap.Blend
                gl.BlendFunc(BlendingFactor.SrcAlpha, BlendingFactor.OneMinusSrcAlpha)
                bindShadedProgram soilSurfaceProgram
                let mutable inverse = Matrix4x4.Identity
                Matrix4x4.Invert(viewProjection, &inverse) |> ignore
                gl.UniformMatrix4(gl.GetUniformLocation(soilSurfaceProgram, "inverseViewProjection"), 1u, false, &inverse.M11)
                GlUtil.uniform4f gl soilSurfaceProgram "distanceRow" (row.X, row.Y, row.Z, row.W)
                GlUtil.uniform2f gl soilSurfaceProgram "depthTerms" termA termB
                GlUtil.uniform1i gl soilSurfaceProgram "detailTextures" 0
                GlUtil.uniform1i gl soilSurfaceProgram "distances" 2
                GlUtil.uniform1i gl soilSurfaceProgram "colors" 3
                GlUtil.uniform1i gl soilSurfaceProgram "layers" 4
                GlUtil.uniform1i gl soilSurfaceProgram "rawDistances" 5

                let bind (texture: TextureUnit) (handle: uint32) =
                    gl.ActiveTexture texture
                    gl.BindTexture(TextureTarget.Texture2D, handle)

                bind TextureUnit.Texture2 soilDistances.[2]
                bind TextureUnit.Texture3 soilColors.[2]
                bind TextureUnit.Texture4 soilLayers
                bind TextureUnit.Texture5 soilDistances.[0]
                gl.ActiveTexture TextureUnit.Texture0
                gl.BindTexture(TextureTarget.Texture2DArray, detailTextureArray)
                gl.BindVertexArray skyVao
                gl.DrawArrays(PrimitiveType.Triangles, 0, 3u)
                gl.Disable EnableCap.Blend
                gl.Disable EnableCap.ScissorTest
                gl.Enable EnableCap.CullFace
                gl.Viewport(viewportScratch.[0], viewportScratch.[1], uint32 width, uint32 height)

        // Loose soil is drawn as CLODS: each clump is a few lumpy, squashed
        // chunks that overlap into one wad, dusted with crumbs (below). The
        // old all-grain clusters read as heaps of coffee beans.
        let mutable instances = 0

        let pushClod (x: float32) (y: float32) (z: float32) (radius: float32) (color: Vector3) =
            if (instances + 1) * instanceFloats <= instanceScratch.Length then
                let baseIndex = instances * instanceFloats
                instanceScratch.[baseIndex] <- x
                instanceScratch.[baseIndex + 1] <- y
                instanceScratch.[baseIndex + 2] <- z
                instanceScratch.[baseIndex + 3] <- radius
                instanceScratch.[baseIndex + 4] <- color.X
                instanceScratch.[baseIndex + 5] <- color.Y
                instanceScratch.[baseIndex + 6] <- color.Z
                instances <- instances + 1

        for i in 0 .. current.Count - 1 do
            let handle = current.Handles.[i]
            let mutable px = current.X.[i]
            let mutable py = current.Y.[i]
            let mutable pz = current.Z.[i]
            let mutable j = 0

            while j < previous.Count do
                if previous.Handles.[j] = handle then
                    px <- previous.X.[j] + (px - previous.X.[j]) * alpha
                    py <- previous.Y.[j] + (py - previous.Y.[j]) * alpha
                    pz <- previous.Z.[j] + (pz - previous.Z.[j]) * alpha
                    j <- previous.Count
                else
                    j <- j + 1

            let radius = current.Radius.[i]
            // Freshly turned soil is damp: a shade darker than the surface.
            let baseColor = materialColor current.Materials.[i] * 0.86f

            for k in 0..2 do
                let seed = handle * 31 + k * 7

                pushClod
                    (px + (hash01 seed - 0.5f) * radius)
                    (py + (hash01 (seed + 1) - 0.6f) * radius * 0.6f)
                    (pz + (hash01 (seed + 2) - 0.5f) * radius)
                    (radius * (0.55f + hash01 (seed + 3) * 0.4f))
                    (baseColor * (0.88f + hash01 (seed + 4) * 0.24f))

        // Payload: a mound of clods in the bowl that grows with the load.
        if current.MachinePartCount > 4 && current.PayloadKg > 0.5f then
            let part = 4
            let hasPrevious = part < previous.MachinePartCount

            let bucketPosition =
                if hasPrevious then
                    Vector3.Lerp(previous.MachinePositions.[part], current.MachinePositions.[part], alpha)
                else
                    current.MachinePositions.[part]

            let bucketOrientation =
                if hasPrevious then
                    Quaternion.Slerp(previous.MachineOrientations.[part], current.MachineOrientations.[part], alpha)
                else
                    current.MachineOrientations.[part]

            let scaleFactor = current.MachineScale
            let tiltRotation = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, bucketTilt)
            let fill = Math.Clamp(current.PayloadKg / MathF.Max(current.PayloadCapacityKg, 1.0f), 0.05f, 1.0f)
            let heapColor = materialColor current.PayloadMaterial * 0.86f

            // A few big lumps fill the bowl out of sight; crumbs make the
            // surface, domed in the middle and heaped over the lip when full.
            // All of it stays a clod's radius inside the shell.
            let level = -0.12f + 0.2f * fill

            let place (localPosition: Vector3) (size: float32) (shade: float32) =
                let world =
                    bucketPosition
                    + Vector3.Transform(
                        Vector3.Transform(localPosition * scaleFactor, tiltRotation),
                        bucketOrientation
                    )

                pushClod world.X world.Y world.Z (size * scaleFactor) (heapColor * shade)

            for k in 0..15 do
                let x = -0.17f + 0.31f * (float32 (k % 4) / 3.0f)
                let z = -0.18f + 0.36f * (float32 (k / 4) / 3.0f)
                place (Vector3(x, level - 0.055f, z)) 0.075f 0.95f

            for k in 0 .. 150 + int (fill * 420.0f) do
                let u = hash01 (k * 11 + 1)
                let w = hash01 (k * 11 + 5)
                let dome = 16.0f * u * (1.0f - u) * w * (1.0f - w)
                let x = -0.215f + u * 0.4f
                let z = (w - 0.5f) * 0.47f
                let y = level + dome * (0.03f + 0.05f * fill) - hash01 (k * 11 + 3) * 0.02f
                place (Vector3(x, y, z)) (0.007f + hash01 (k * 11 + 7) * hash01 (k * 11 + 8) * 0.018f) (1.0f + hash01 (k * 11 + 9) * 0.4f)

        // Rocks: same instancing, boulder grey.
        for i in 0 .. current.RockCount - 1 do
            let baseIndex = instances * instanceFloats
            instanceScratch.[baseIndex] <- current.RockPositions.[i].X
            instanceScratch.[baseIndex + 1] <- current.RockPositions.[i].Y
            instanceScratch.[baseIndex + 2] <- current.RockPositions.[i].Z
            instanceScratch.[baseIndex + 3] <- current.RockRadii.[i]
            // Each boulder its own granite: grey to faintly warm.
            let tone = 0.34f + hash01 (i * 13 + 1) * 0.16f
            let warmth = hash01 (i * 13 + 2) * 0.05f
            instanceScratch.[baseIndex + 4] <- tone + warmth
            instanceScratch.[baseIndex + 5] <- tone + warmth * 0.5f
            instanceScratch.[baseIndex + 6] <- tone
            instances <- instances + 1

        // Brush indicator rides along as one extra instance.
        match brush with
        | ValueSome position ->
            let baseIndex = instances * instanceFloats
            instanceScratch.[baseIndex] <- position.X
            instanceScratch.[baseIndex + 1] <- position.Y
            instanceScratch.[baseIndex + 2] <- position.Z
            instanceScratch.[baseIndex + 3] <- brushRadius
            instanceScratch.[baseIndex + 4] <- 0.9f
            instanceScratch.[baseIndex + 5] <- 0.55f
            instanceScratch.[baseIndex + 6] <- 0.2f
            instances <- instances + 1
        | ValueNone -> ()

        if instances > 0 then
            bindShadedProgram clodProgram
            gl.BindVertexArray clodVao
            gl.BindBuffer(BufferTargetARB.ArrayBuffer, clodInstanceVbo)

            GlUtil.upload
                gl
                BufferTargetARB.ArrayBuffer
                instanceScratch
                (instances * instanceFloats)
                BufferUsageARB.StreamDraw

            gl.DrawElementsInstanced(
                PrimitiveType.Triangles,
                uint32 icoIndices.Length,
                DrawElementsType.UnsignedInt,
                IntPtr.Zero.ToPointer(),
                uint32 instances
            )

        // ---- the grain layer: pool grains + clump clusters ----
        let mutable grainInstances = 0
        let grainCapacity = grainScratch.Length / grainInstanceFloats

        let inline pushGrainMoving
            (x: float32)
            (y: float32)
            (z: float32)
            (size: float32)
            (color: Vector3)
            (vx: float32)
            (vy: float32)
            (vz: float32)
            =
            if grainInstances < grainCapacity then
                let baseIndex = grainInstances * grainInstanceFloats
                grainScratch.[baseIndex] <- x
                grainScratch.[baseIndex + 1] <- y
                grainScratch.[baseIndex + 2] <- z
                grainScratch.[baseIndex + 3] <- size
                grainScratch.[baseIndex + 4] <- color.X
                grainScratch.[baseIndex + 5] <- color.Y
                grainScratch.[baseIndex + 6] <- color.Z
                grainScratch.[baseIndex + 7] <- vx
                grainScratch.[baseIndex + 8] <- vy
                grainScratch.[baseIndex + 9] <- vz
                grainInstances <- grainInstances + 1

        let inline pushGrain (x: float32) (y: float32) (z: float32) (size: float32) (color: Vector3) =
            pushGrainMoving x y z size color 0.0f 0.0f 0.0f

        // Falling/resting grains from the pool, wet ones darker, each with a
        // stable per-slot tint so a stream shimmers instead of banding.
        for i in 0 .. grains.Count - 1 do
            let baseColor = materialColor grains.Materials.[i]
            let darken = 1.0f - 0.32f * float32 grains.Wetness.[i] / 255.0f
            // Moderate tint: the old 1.0–1.35 range blew light materials
            // (gravel) out to white specks against the terrain.
            let tint = 0.88f + hash01 i * 0.24f

            pushGrainMoving
                grains.PositionsX.[i]
                grains.PositionsY.[i]
                grains.PositionsZ.[i]
                grains.Sizes.[i]
                (baseColor * darken * tint)
                grains.VelocitiesX.[i]
                grains.VelocitiesY.[i]
                grains.VelocitiesZ.[i]

        // Crumbs: a few fine grains round each clump so the clods don't
        // read as clean boulders.
        for i in 0 .. current.Count - 1 do
            let handle = current.Handles.[i]
            let radius = current.Radius.[i]
            let baseColor = materialColor current.Materials.[i] * 0.86f

            for k in 0..7 do
                let seed = handle * 31 + k

                pushGrain
                    (current.X.[i] + (hash01 seed - 0.5f) * 2.4f * radius)
                    (current.Y.[i] + (hash01 (seed + 101) - 0.7f) * radius)
                    (current.Z.[i] + (hash01 (seed + 202) - 0.5f) * 2.4f * radius)
                    (radius * (0.06f + hash01 (seed + 404) * 0.07f))
                    (baseColor * (0.8f + hash01 (seed + 303) * 0.4f))

        // Crumbs on the soil surface. The surface itself is the melted skin
        // above; these are what gives it grit, and what a lone falling grain
        // is seen by. Moving soil is rough; as it comes to rest its crumbs
        // sink into the skin, so a settled pile meets the ground without an
        // edge. Size, place and shade vary by id, never by frame.
        for i in 0 .. current.GrainCount - 1 do
            let seed = current.GrainIds.[i] * 17
            let position = current.GrainPositions.[i]
            let previousPosition = current.GrainPrevious.[i]
            let at = Vector3.Lerp(previousPosition, position, alpha)
            let color = soilColor at current.GrainMaterials.[i]
            let size = current.GrainRadius
            let speed = Vector3.Distance(position, previousPosition) * float32 Tuning.TickRate
            let stir = Math.Clamp(speed * 3.0f, 0.0f, 1.0f)
            pushGrain at.X at.Y at.Z (size * (0.8f + hash01 seed * 0.5f)) (color * (0.8f + hash01 (seed + 1) * 0.3f))

            if Vector3.DistanceSquared(at, cameraPosition) < 144.0f * current.MachineScale then
                for k in 0..4 do
                    let key = seed + 7 * k + 3
                    let grown = if hash01 (key + 6) < 0.45f then 1.0f else stir

                    if grown > 0.05f then
                        let dx = hash01 key - 0.5f
                        let dy = hash01 (key + 1) * 0.6f + 0.55f
                        let dz = hash01 (key + 2) - 0.5f

                        pushGrain
                            (at.X + dx * size * 2.3f)
                            (at.Y + dy * size * 1.35f)
                            (at.Z + dz * size * 2.3f)
                            (size * grown * (0.14f + hash01 (key + 3) * hash01 (key + 4) * 0.4f))
                            (color * (0.8f + hash01 (key + 5) * 0.4f))

        if grainInstances > 0 then
            bindShadedProgram grainProgram
            gl.BindVertexArray grainVao
            gl.BindBuffer(BufferTargetARB.ArrayBuffer, grainInstanceVbo)

            GlUtil.upload
                gl
                BufferTargetARB.ArrayBuffer
                grainScratch
                (grainInstances * grainInstanceFloats)
                BufferUsageARB.StreamDraw

            gl.DrawElementsInstanced(
                PrimitiveType.Triangles,
                uint32 grainIndices.Length,
                DrawElementsType.UnsignedInt,
                IntPtr.Zero.ToPointer(),
                uint32 grainInstances
            )

        // ---- water: translucent sheet at the water table ----
        // Wherever the ground was dug (or lies) below the table, the sheet
        // shows through — trenches flood visibly, exactly where the moisture
        // sim already floods them.
        if state.WaterTableHeight > 0.05f then
            gl.Enable EnableCap.Blend
            gl.BlendFunc(BlendingFactor.SrcAlpha, BlendingFactor.OneMinusSrcAlpha)
            gl.DepthMask false
            gl.Disable EnableCap.CullFace
            gl.UseProgram waterProgram
            let mutable vp = viewProjection
            gl.UniformMatrix4(gl.GetUniformLocation(waterProgram, "viewProjection"), 1u, false, &vp.M11)
            GlUtil.uniform3f gl waterProgram "sunDirection" sun
            GlUtil.uniform3f gl waterProgram "cameraPosition" cameraPosition
            gl.Uniform1(gl.GetUniformLocation(waterProgram, "time"), float32 waterClock.Elapsed.TotalSeconds)
            gl.Uniform1(gl.GetUniformLocation(waterProgram, "waterLevel"), state.WaterTableHeight)
            gl.BindVertexArray waterVao

            gl.DrawElements(
                PrimitiveType.Triangles,
                uint32 waterIndices.Length,
                DrawElementsType.UnsignedInt,
                IntPtr.Zero.ToPointer()
            )

            gl.Enable EnableCap.CullFace
            gl.DepthMask true
            gl.Disable EnableCap.Blend

    /// Deletes every GL object this renderer owns — the F9 world reload
    /// creates a fresh renderer against the new soil state.
    interface IDisposable with
        member _.Dispose() =
            for program in
                [| terrainProgram; clodProgram; solidProgram; partProgram; grainProgram; skyProgram; depthProgram; waterProgram
                   soilTerrainProgram; soilBallProgram; soilBlurProgram; soilSurfaceProgram |] do
                gl.DeleteProgram program

            for meshes in partMeshes.Values do
                for struct (vao, vbo, ibo, _) in meshes do
                    gl.DeleteVertexArray vao
                    gl.DeleteBuffer vbo
                    gl.DeleteBuffer ibo

            for tile in 0 .. tileCount - 1 do
                gl.DeleteVertexArray tileVaos.[tile]
                gl.DeleteBuffer tileVbos.[tile]

            gl.DeleteBuffer sharedIbo
            gl.DeleteTexture dustTexture
            gl.DeleteTexture detailTextureArray
            gl.DeleteVertexArray cubeVao
            gl.DeleteBuffer cubeVbo
            gl.DeleteBuffer cubeIbo
            gl.DeleteVertexArray clodVao
            gl.DeleteBuffer clodVbo
            gl.DeleteBuffer clodIbo
            gl.DeleteBuffer clodInstanceVbo
            gl.DeleteVertexArray grainVao
            gl.DeleteBuffer grainVbo
            gl.DeleteBuffer grainIbo
            gl.DeleteBuffer grainInstanceVbo
            gl.DeleteVertexArray cylinderVao
            gl.DeleteBuffer cylinderVbo
            gl.DeleteBuffer cylinderIbo
            gl.DeleteVertexArray coneVao
            gl.DeleteBuffer coneVbo
            gl.DeleteBuffer coneIbo
            gl.DeleteVertexArray waterVao
            gl.DeleteBuffer waterVbo
            gl.DeleteBuffer waterIbo
            deleteSoilTargets ()
            gl.DeleteVertexArray soilVao
            gl.DeleteBuffer soilVbo
            gl.DeleteTexture shadowTexture
            gl.DeleteFramebuffer shadowFbo
            gl.DeleteVertexArray skyVao
