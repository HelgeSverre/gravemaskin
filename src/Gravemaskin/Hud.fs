namespace Gravemaskin.Shell

#nowarn "9"
#nowarn "51"

open System
open System.IO
open System.Numerics
open Microsoft.FSharp.NativeInterop
open Silk.NET.OpenGL
open StbTrueTypeSharp

/// Clean 2D overlay: antialiased TrueType text (falling back to the built-in
/// bitmap font if no system TTF is present) and SDF-antialiased rounded panels,
/// pills, hairlines, and progress bars. Pixel coordinates, origin top-left.
type Hud(gl: GL) =
    // ---- text shader (R8 glyph atlas, alpha-blended) ----
    let textProgram =
        GlUtil.program
            gl
            """#version 410 core
layout(location = 0) in vec2 position;
layout(location = 1) in vec2 uv;
layout(location = 2) in vec4 color;

uniform vec2 screenSize;

out vec2 vUv;
out vec4 vColor;

void main()
{
    vec2 ndc = vec2(position.x / screenSize.x * 2.0 - 1.0, 1.0 - position.y / screenSize.y * 2.0);
    vUv = uv;
    vColor = color;
    gl_Position = vec4(ndc, 0.0, 1.0);
}
"""
            """#version 410 core
in vec2 vUv;
in vec4 vColor;

uniform sampler2D atlas;

out vec4 fragColor;

void main()
{
    float glyph = vUv.x < 0.0 ? 1.0 : texture(atlas, vUv).r;
    fragColor = vec4(vColor.rgb, vColor.a * glyph);
}
"""

    // ---- rounded-rect SDF shader (panels, pills, bars, hairlines) ----
    let rectProgram =
        GlUtil.program
            gl
            """#version 410 core
layout(location = 0) in vec2 position;
layout(location = 1) in vec2 localPos;   // pixels from rect center
layout(location = 2) in vec4 rectParams; // halfW, halfH, radius, borderWidth
layout(location = 3) in vec4 fillColor;
layout(location = 4) in vec4 borderColor;

uniform vec2 screenSize;

out vec2 vLocal;
out vec4 vParams;
out vec4 vFill;
out vec4 vBorder;

void main()
{
    vec2 ndc = vec2(position.x / screenSize.x * 2.0 - 1.0, 1.0 - position.y / screenSize.y * 2.0);
    vLocal = localPos;
    vParams = rectParams;
    vFill = fillColor;
    vBorder = borderColor;
    gl_Position = vec4(ndc, 0.0, 1.0);
}
"""
            """#version 410 core
in vec2 vLocal;
in vec4 vParams;
in vec4 vFill;
in vec4 vBorder;

out vec4 fragColor;

float roundedBoxSdf(vec2 p, vec2 halfSize, float radius)
{
    vec2 q = abs(p) - halfSize + vec2(radius);
    return length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - radius;
}

void main()
{
    vec2 halfSize = vParams.xy;
    float radius = min(vParams.z, min(halfSize.x, halfSize.y));
    float borderW = vParams.w;
    float d = roundedBoxSdf(vLocal, halfSize, radius);
    float aa = 0.75;
    float outerAlpha = 1.0 - smoothstep(-aa, aa, d);
    if (outerAlpha <= 0.001) discard;

    vec4 col = vFill;
    if (borderW > 0.01 && vBorder.a > 0.001)
    {
        float innerMask = 1.0 - smoothstep(-aa, aa, d + borderW);
        float borderMix = clamp(1.0 - innerMask, 0.0, 1.0);
        // Blend border over fill cleanly.
        vec3 rgb = mix(vFill.rgb, vBorder.rgb, borderMix * vBorder.a);
        float a = mix(vFill.a, max(vFill.a, vBorder.a), borderMix);
        col = vec4(rgb, a);
    }

    fragColor = vec4(col.rgb, col.a * outerAlpha);
}
"""

    // ---- TrueType font atlas (baked once at startup) ----
    let atlasWidth = 512
    let atlasHeight = 512
    let firstChar = 32
    let charCount = 95
    let bakePixelHeight = 44.0f
    let bakedChars = Array.zeroCreate<StbTrueType.stbtt_bakedchar> charCount
    let mutable useTtf = false
    let mutable fontAscent = 0.80f

    let tryLoadSystemFont () =
        let candidates =
            [| "/System/Library/Fonts/SFNS.ttf"
               "/System/Library/Fonts/Supplemental/Arial.ttf"
               "/Library/Fonts/Arial.ttf"
               "C:\\Windows\\Fonts\\segoeui.ttf"
               "C:\\Windows\\Fonts\\arial.ttf"
               "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
               "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf" |]

        candidates |> Array.tryFind File.Exists

    let texture = gl.GenTexture()

    // Separate VAOs/VBOs for rects (drawn first) and text (drawn on top).
    let rectVao = gl.GenVertexArray()
    let rectVbo = gl.GenBuffer()
    // 16 floats per vertex (pos2 + local2 + params4 + fill4 + border4), 6 verts per quad, up to 1024 rects.
    let rectScratch = Array.zeroCreate<float32> (1024 * 6 * 16)
    let mutable rectFloats = 0

    let textVao = gl.GenVertexArray()
    let textVbo = gl.GenBuffer()
    // 8 floats per vertex (pos2 + uv2 + color4), 6 verts per glyph, up to 4096 glyphs.
    let textScratch = Array.zeroCreate<float32> (4096 * 6 * 8)
    let mutable textFloats = 0

    let mutable screenWidth = 1.0f
    let mutable screenHeight = 1.0f

    do
        gl.BindTexture(TextureTarget.Texture2D, texture)
        gl.PixelStore(PixelStoreParameter.UnpackAlignment, 1)

        match tryLoadSystemFont () with
        | Some fontPath ->
            try
                let ttfBytes = File.ReadAllBytes fontPath
                let bitmap = Array.zeroCreate<byte> (atlasWidth * atlasHeight)

                let res =
                    use dataPtr = fixed ttfBytes
                    use bmpPtr = fixed bitmap
                    use charPtr = fixed bakedChars

                    StbTrueType.stbtt_BakeFontBitmap(
                        dataPtr,
                        0,
                        bakePixelHeight,
                        bmpPtr,
                        atlasWidth,
                        atlasHeight,
                        firstChar,
                        charCount,
                        charPtr
                    )

                if res <> 0 then
                    useTtf <- true
                    let info = StbTrueType.CreateFont(ttfBytes, 0)

                    if not (isNull info) then
                        let mutable asc = 0
                        let mutable desc = 0
                        let mutable gap = 0
                        StbTrueType.stbtt_GetFontVMetrics(info, &&asc, &&desc, &&gap)
                        let span = float32 (asc - desc)
                        if span > 1.0f then
                            fontAscent <- float32 asc / span

                    do
                        use ptr = fixed bitmap

                        gl.TexImage2D(
                            TextureTarget.Texture2D,
                            0,
                            int InternalFormat.R8,
                            uint32 atlasWidth,
                            uint32 atlasHeight,
                            0,
                            PixelFormat.Red,
                            PixelType.UnsignedByte,
                            NativePtr.toVoidPtr ptr
                        )

                    gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureMinFilter, int TextureMinFilter.Linear)
                    gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureMagFilter, int TextureMagFilter.Linear)
                    gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureWrapS, int TextureWrapMode.ClampToEdge)
                    gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureWrapT, int TextureWrapMode.ClampToEdge)
            with _ ->
                useTtf <- false
        | None -> ()

        if not useTtf then
            let atlas = Font.buildAtlas ()

            do
                use ptr = fixed atlas

                gl.TexImage2D(
                    TextureTarget.Texture2D,
                    0,
                    int InternalFormat.R8,
                    uint32 Font.AtlasWidth,
                    uint32 Font.AtlasHeight,
                    0,
                    PixelFormat.Red,
                    PixelType.UnsignedByte,
                    NativePtr.toVoidPtr ptr
                )

            gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureMinFilter, int TextureMinFilter.Nearest)
            gl.TexParameter(TextureTarget.Texture2D, TextureParameterName.TextureMagFilter, int TextureMagFilter.Nearest)

        // Rect VAO layout: 16 floats = 64 bytes stride.
        gl.BindVertexArray rectVao
        gl.BindBuffer(BufferTargetARB.ArrayBuffer, rectVbo)
        let rStride = 64u
        gl.EnableVertexAttribArray 0u
        gl.VertexAttribPointer(0u, 2, VertexAttribPointerType.Float, false, rStride, IntPtr.Zero.ToPointer())
        gl.EnableVertexAttribArray 1u
        gl.VertexAttribPointer(1u, 2, VertexAttribPointerType.Float, false, rStride, IntPtr(8).ToPointer())
        gl.EnableVertexAttribArray 2u
        gl.VertexAttribPointer(2u, 4, VertexAttribPointerType.Float, false, rStride, IntPtr(16).ToPointer())
        gl.EnableVertexAttribArray 3u
        gl.VertexAttribPointer(3u, 4, VertexAttribPointerType.Float, false, rStride, IntPtr(32).ToPointer())
        gl.EnableVertexAttribArray 4u
        gl.VertexAttribPointer(4u, 4, VertexAttribPointerType.Float, false, rStride, IntPtr(48).ToPointer())

        // Text VAO layout: 8 floats = 32 bytes stride.
        gl.BindVertexArray textVao
        gl.BindBuffer(BufferTargetARB.ArrayBuffer, textVbo)
        let tStride = 32u
        gl.EnableVertexAttribArray 0u
        gl.VertexAttribPointer(0u, 2, VertexAttribPointerType.Float, false, tStride, IntPtr.Zero.ToPointer())
        gl.EnableVertexAttribArray 1u
        gl.VertexAttribPointer(1u, 2, VertexAttribPointerType.Float, false, tStride, IntPtr(8).ToPointer())
        gl.EnableVertexAttribArray 2u
        gl.VertexAttribPointer(2u, 4, VertexAttribPointerType.Float, false, tStride, IntPtr(16).ToPointer())

    let pushRectVert
        (x: float32)
        (y: float32)
        (lx: float32)
        (ly: float32)
        (hw: float32)
        (hh: float32)
        (radius: float32)
        (borderW: float32)
        (fill: Vector4)
        (border: Vector4)
        =
        if rectFloats + 16 <= rectScratch.Length then
            let i = rectFloats
            rectScratch.[i] <- x
            rectScratch.[i + 1] <- y
            rectScratch.[i + 2] <- lx
            rectScratch.[i + 3] <- ly
            rectScratch.[i + 4] <- hw
            rectScratch.[i + 5] <- hh
            rectScratch.[i + 6] <- radius
            rectScratch.[i + 7] <- borderW
            rectScratch.[i + 8] <- fill.X
            rectScratch.[i + 9] <- fill.Y
            rectScratch.[i + 10] <- fill.Z
            rectScratch.[i + 11] <- fill.W
            rectScratch.[i + 12] <- border.X
            rectScratch.[i + 13] <- border.Y
            rectScratch.[i + 14] <- border.Z
            rectScratch.[i + 15] <- border.W
            rectFloats <- i + 16

    let pushTextVert (x: float32) (y: float32) (u: float32) (v: float32) (color: Vector4) =
        if textFloats + 8 <= textScratch.Length then
            let i = textFloats
            textScratch.[i] <- x
            textScratch.[i + 1] <- y
            textScratch.[i + 2] <- u
            textScratch.[i + 3] <- v
            textScratch.[i + 4] <- color.X
            textScratch.[i + 5] <- color.Y
            textScratch.[i + 6] <- color.Z
            textScratch.[i + 7] <- color.W
            textFloats <- i + 8

    let textQuad x0 y0 x1 y1 u0 v0 u1 v1 color =
        pushTextVert x0 y0 u0 v0 color
        pushTextVert x1 y0 u1 v0 color
        pushTextVert x1 y1 u1 v1 color
        pushTextVert x0 y0 u0 v0 color
        pushTextVert x1 y1 u1 v1 color
        pushTextVert x0 y1 u0 v1 color

    member _.Begin(width: int, height: int) =
        rectFloats <- 0
        textFloats <- 0
        screenWidth <- float32 width
        screenHeight <- float32 height

    /// Antialiased rounded rectangle with optional 1px border.
    member _.Panel(x: float32, y: float32, width: float32, height: float32, radius: float32, fill: Vector4, border: Vector4, ?borderWidth: float32) =
        if width > 0.5f && height > 0.5f then
            let bw = defaultArg borderWidth (if border.W > 0.001f then 1.0f else 0.0f)
            let hw = width * 0.5f
            let hh = height * 0.5f
            let pad = 1.0f
            let x0 = x - pad
            let y0 = y - pad
            let x1 = x + width + pad
            let y1 = y + height + pad
            let lx0 = -hw - pad
            let ly0 = -hh - pad
            let lx1 = hw + pad
            let ly1 = hh + pad
            pushRectVert x0 y0 lx0 ly0 hw hh radius bw fill border
            pushRectVert x1 y0 lx1 ly0 hw hh radius bw fill border
            pushRectVert x1 y1 lx1 ly1 hw hh radius bw fill border
            pushRectVert x0 y0 lx0 ly0 hw hh radius bw fill border
            pushRectVert x1 y1 lx1 ly1 hw hh radius bw fill border
            pushRectVert x0 y1 lx0 ly1 hw hh radius bw fill border

    /// Plain solid rectangle (sharp corners).
    member this.Solid(x: float32, y: float32, width: float32, height: float32, color: Vector4) =
        this.Panel(x, y, width, height, 0.0f, color, Vector4.Zero, 0.0f)

    /// Pill-shaped rounded badge.
    member this.Pill(x: float32, y: float32, width: float32, height: float32, fill: Vector4, border: Vector4) =
        this.Panel(x, y, width, height, height * 0.5f, fill, border, 1.0f)

    /// Crisp 1px horizontal divider line.
    member this.Divider(x: float32, y: float32, width: float32, color: Vector4) =
        this.Panel(x, y, width, 1.0f, 0.0f, color, Vector4.Zero, 0.0f)

    /// Slim rounded progress bar over a quiet translucent track.
    member this.Bar(x: float32, y: float32, width: float32, height: float32, fraction: float32, color: Vector4) =
        let r = height * 0.5f
        this.Panel(x, y, width, height, r, Vector4(1.0f, 1.0f, 1.0f, 0.13f), Vector4.Zero, 0.0f)
        let filled = Math.Clamp(fraction, 0.0f, 1.0f) * width

        if filled > 1.0f then
            this.Panel(x, y, max filled height, height, r, color, Vector4.Zero, 0.0f)

    /// Pixel width of `text` rendered at `sizePx`.
    member _.MeasureText(sizePx: float32, text: string) =
        if String.IsNullOrEmpty text then
            0.0f
        elif useTtf then
            let scale = sizePx / bakePixelHeight
            let mutable width = 0.0f

            for ch in text do
                let idx = int ch - firstChar

                if idx >= 0 && idx < charCount then
                    width <- width + bakedChars.[idx].xadvance * scale
                else
                    width <- width + sizePx * 0.4f

            width
        else
            let scale = sizePx / 8.0f
            float32 text.Length * 6.0f * scale

    /// Render text at top-left `(x, y)` with height `sizePx`.
    member _.Text(x: float32, y: float32, sizePx: float32, color: Vector4, text: string) =
        if not (String.IsNullOrEmpty text) then
            if useTtf then
                let scale = sizePx / bakePixelHeight
                let invW = 1.0f / float32 atlasWidth
                let invH = 1.0f / float32 atlasHeight
                let mutable penX = x
                let baselineY = y + sizePx * fontAscent

                for ch in text do
                    let idx = int ch - firstChar

                    if idx >= 0 && idx < charCount then
                        let bc = bakedChars.[idx]
                        let gx0 = penX + bc.xoff * scale
                        let gy0 = baselineY + bc.yoff * scale
                        let gw = float32 (bc.x1 - bc.x0) * scale
                        let gh = float32 (bc.y1 - bc.y0) * scale

                        if gw > 0.1f && gh > 0.1f then
                            let u0 = float32 bc.x0 * invW
                            let v0 = float32 bc.y0 * invH
                            let u1 = float32 bc.x1 * invW
                            let v1 = float32 bc.y1 * invH
                            textQuad gx0 gy0 (gx0 + gw) (gy0 + gh) u0 v0 u1 v1 color

                        penX <- penX + bc.xadvance * scale
                    else
                        penX <- penX + sizePx * 0.4f
            else
                let scale = sizePx / 8.0f
                let glyphWidth = 6.0f * scale
                let cellU = 1.0f / float32 Font.Columns
                let cellV = 1.0f / float32 Font.Rows
                let mutable penX = x

                for ch in text do
                    let cell = Font.cellIndex ch

                    if cell > 0 then
                        let u0 = float32 (cell % Font.Columns) * cellU
                        let v0 = float32 (cell / Font.Columns) * cellV
                        textQuad penX y (penX + 8.0f * scale) (y + 8.0f * scale) u0 v0 (u0 + cellU) (v0 + cellV) color

                    penX <- penX + glyphWidth

    member this.TextRight(rightX: float32, y: float32, sizePx: float32, color: Vector4, text: string) =
        let w = this.MeasureText(sizePx, text)
        this.Text(rightX - w, y, sizePx, color, text)

    member this.TextCenter(centerX: float32, y: float32, sizePx: float32, color: Vector4, text: string) =
        let w = this.MeasureText(sizePx, text)
        this.Text(centerX - w * 0.5f, y, sizePx, color, text)

    /// Draw a clean keycap/button badge and return its rendered pixel width.
    member this.Keycap(x: float32, y: float32, sizePx: float32, label: string) =
        let padX = sizePx * 0.48f
        let padY = sizePx * 0.22f
        let textW = this.MeasureText(sizePx, label)
        let w = max (sizePx * 1.45f) (textW + padX * 2.0f)
        let h = sizePx + padY * 2.0f
        this.Panel(x, y, w, h, 4.5f, Vector4(1.0f, 1.0f, 1.0f, 0.09f), Vector4(1.0f, 1.0f, 1.0f, 0.18f), 1.0f)
        this.TextCenter(x + w * 0.5f, y + padY, sizePx, Vector4(0.95f, 0.94f, 0.91f, 0.96f), label)
        w

    member _.End() =
        if rectFloats > 0 || textFloats > 0 then
            gl.Disable EnableCap.DepthTest
            gl.Disable EnableCap.CullFace
            gl.Enable EnableCap.Blend
            gl.BlendFunc(BlendingFactor.SrcAlpha, BlendingFactor.OneMinusSrcAlpha)

            if rectFloats > 0 then
                gl.UseProgram rectProgram
                GlUtil.uniform2f gl rectProgram "screenSize" screenWidth screenHeight
                gl.BindVertexArray rectVao
                gl.BindBuffer(BufferTargetARB.ArrayBuffer, rectVbo)
                GlUtil.upload gl BufferTargetARB.ArrayBuffer rectScratch rectFloats BufferUsageARB.StreamDraw
                gl.DrawArrays(PrimitiveType.Triangles, 0, uint32 (rectFloats / 16))

            if textFloats > 0 then
                gl.UseProgram textProgram
                GlUtil.uniform2f gl textProgram "screenSize" screenWidth screenHeight
                GlUtil.uniform1i gl textProgram "atlas" 0
                gl.ActiveTexture TextureUnit.Texture0
                gl.BindTexture(TextureTarget.Texture2D, texture)
                gl.BindVertexArray textVao
                gl.BindBuffer(BufferTargetARB.ArrayBuffer, textVbo)
                GlUtil.upload gl BufferTargetARB.ArrayBuffer textScratch textFloats BufferUsageARB.StreamDraw
                gl.DrawArrays(PrimitiveType.Triangles, 0, uint32 (textFloats / 8))

            gl.Disable EnableCap.Blend
            gl.Enable EnableCap.CullFace
            gl.Enable EnableCap.DepthTest
