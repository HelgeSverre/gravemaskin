namespace Gravemaskin

open System
open System.Numerics
open BepuPhysics
open BepuPhysics.Collidables

/// Voxel material palette for Teardown-style destructible structures.
/// 0 = empty; non-zero = solid voxel with material-specific toughness & density.
[<RequireQualifiedAccess>]
module VoxelMat =
    [<Literal>]
    let Empty = 0uy
    [<Literal>]
    let CabinSteel = 1uy
    [<Literal>]
    let CabinDark = 2uy
    [<Literal>]
    let RoofPanel = 3uy
    [<Literal>]
    let Glass = 4uy
    [<Literal>]
    let Wood = 5uy
    [<Literal>]
    let Brick = 6uy
    [<Literal>]
    let Concrete = 7uy
    [<Literal>]
    let StakeOrange = 8uy

    /// Density (kg/m³) for realistic mass & inertia of split chunks.
    let density (mat: byte) =
        match mat with
        | Glass -> 1200.0f
        | Wood -> 650.0f
        | StakeOrange -> 650.0f
        | Brick -> 1800.0f
        | Concrete -> 2200.0f
        | RoofPanel -> 900.0f
        | _ -> 1100.0f

    /// Minimum bucket speed (m/s) required to carve this material.
    let breakSpeed (mat: byte) =
        match mat with
        | Glass -> 0.12f
        | Wood
        | StakeOrange -> 0.22f
        | RoofPanel -> 0.28f
        | CabinSteel
        | CabinDark -> 0.30f
        | Brick -> 0.34f
        | Concrete -> 0.45f
        | _ -> 0.30f

    let baseColor (mat: byte) =
        match mat with
        | CabinSteel -> Vector3(0.16f, 0.32f, 0.44f)
        | CabinDark -> Vector3(0.11f, 0.20f, 0.29f)
        | RoofPanel -> Vector3(0.81f, 0.83f, 0.85f)
        | Glass -> Vector3(0.10f, 0.18f, 0.24f)
        | Wood -> Vector3(0.64f, 0.48f, 0.28f)
        | Brick -> Vector3(0.56f, 0.33f, 0.24f)
        | Concrete -> Vector3(0.50f, 0.50f, 0.48f)
        | StakeOrange -> Vector3(0.95f, 0.35f, 0.05f)
        | _ -> Vector3(0.5f, 0.5f, 0.5f)

/// One carved voxel chip emitted as visual debris.
[<Struct>]
type VoxelChip =
    { Position: Vector3
      Velocity: Vector3
      Color: Vector3
      Size: float32
      Age: float32 }

/// A Teardown-style destructible voxel rigid body: holds a 3D grid of fine
/// voxels (typically 8–16 cm), backed by a single greedy-merged BEPU Compound
/// collider. Carving removes voxels in local space; connected-component
/// splitting detaches unsupported islands into independent falling VoxelBodies.
type VoxelBody
    (
        id: int,
        structureTag: int,
        nx: int,
        ny: int,
        nz: int,
        voxelSize: float32,
        voxels: byte[],
        grounded: bool[],
        anchored: bool,
        worldOrigin: Vector3
    ) =
    let mutable solidCount = 0
    let mutable version = 1
    let mutable isAnchored = anchored
    let mutable bodyHandle = BodyHandle(-1)
    let mutable hasBody = false
    let mutable comLocal = Vector3.Zero
    let mutable lastVelocityY = 0.0f
    // Cached world-space AABB radius for fast broad-phase bucket tests.
    let mutable boundingRadius =
        Vector3(float32 nx, float32 ny, float32 nz).Length() * voxelSize * 0.55f

    do
        for i in 0 .. voxels.Length - 1 do
            if voxels.[i] <> VoxelMat.Empty then
                solidCount <- solidCount + 1

    member _.Id = id
    member _.StructureTag = structureTag
    member _.Nx = nx
    member _.Ny = ny
    member _.Nz = nz
    member _.VoxelSize = voxelSize
    member _.Voxels = voxels
    member _.Grounded = grounded
    member _.SolidCount = solidCount
    member _.Version = version
    member _.IsAnchored = isAnchored
    member _.BodyHandle = bodyHandle
    member _.HasBody = hasBody
    /// Offset from the grid's (0,0,0) corner to the BEPU body's center of mass.
    member _.ComLocal = comLocal
    member _.BoundingRadius = boundingRadius
    member _.LastVelocityY with get () = lastVelocityY and set v = lastVelocityY <- v

    member _.Index(x: int, y: int, z: int) = (y * nz + z) * nx + x

    member this.Get(x: int, y: int, z: int) =
        if x < 0 || y < 0 || z < 0 || x >= nx || y >= ny || z >= nz then
            VoxelMat.Empty
        else
            voxels.[this.Index(x, y, z)]

    /// World-space position of voxel center (x, y, z) given the body's current pose.
    member this.VoxelWorldPos(pose: RigidPose, x: int, y: int, z: int) =
        let local =
            Vector3(
                (float32 x + 0.5f) * voxelSize,
                (float32 y + 0.5f) * voxelSize,
                (float32 z + 0.5f) * voxelSize
            )
            - comLocal

        pose.Position + Vector3.Transform(local, pose.Orientation)

    /// Build or rebuild the greedy-merged BEPU Compound body for this voxel grid.
    /// Returns false if no solid voxels remain.
    member this.RebuildBody(simulation: Simulation, pool: BepuUtilities.Memory.BufferPool, currentPose: RigidPose option, initialVelocity: BodyVelocity) =
        if hasBody then
            let prevShape = simulation.Bodies.[bodyHandle].Collidable.Shape
            simulation.Bodies.Remove bodyHandle
            simulation.Shapes.RecursivelyRemoveAndDispose(prevShape, pool)
            hasBody <- false

        if solidCount <= 0 then
            false
        else
            // 3D greedy box merging: merge solid voxels along X, then Z, then Y
            // into minimal axis-aligned boxes so a 2000-voxel cabin becomes ~20
            // compound boxes instead of 2000 separate colliders.
            let visited = Array.zeroCreate<bool> voxels.Length
            let boxes = ResizeArray<struct (int * int * int * int * int * int * float32)>(64)
            let voxelVol = voxelSize * voxelSize * voxelSize

            for y in 0 .. ny - 1 do
                for z in 0 .. nz - 1 do
                    for x in 0 .. nx - 1 do
                        let idx = this.Index(x, y, z)

                        if not visited.[idx] && voxels.[idx] <> VoxelMat.Empty then
                            // Expand along X.
                            let mutable dx = 1

                            while x + dx < nx
                                  && not visited.[this.Index(x + dx, y, z)]
                                  && voxels.[this.Index(x + dx, y, z)] <> VoxelMat.Empty do
                                dx <- dx + 1

                            // Expand along Z.
                            let mutable dz = 1
                            let mutable canZ = true

                            while canZ && z + dz < nz do
                                for ix in x .. x + dx - 1 do
                                    let i2 = this.Index(ix, y, z + dz)

                                    if visited.[i2] || voxels.[i2] = VoxelMat.Empty then
                                        canZ <- false

                                if canZ then
                                    dz <- dz + 1

                            // Expand along Y.
                            let mutable dy = 1
                            let mutable canY = true

                            while canY && y + dy < ny do
                                for iz in z .. z + dz - 1 do
                                    for ix in x .. x + dx - 1 do
                                        let i2 = this.Index(ix, y + dy, iz)

                                        if visited.[i2] || voxels.[i2] = VoxelMat.Empty then
                                            canY <- false

                                if canY then
                                    dy <- dy + 1

                            let mutable boxMass = 0.0f

                            for iy in y .. y + dy - 1 do
                                for iz in z .. z + dz - 1 do
                                    for ix in x .. x + dx - 1 do
                                        let i2 = this.Index(ix, iy, iz)
                                        visited.[i2] <- true
                                        boxMass <- boxMass + voxelVol * VoxelMat.density voxels.[i2]

                            boxes.Add(struct (x, y, z, dx, dy, dz, max boxMass 0.5f))

            let mutable builder = new CompoundBuilder(pool, simulation.Shapes, max 1 boxes.Count)
            let mutable totalMass = 0.0f
            let mutable weightedCenter = Vector3.Zero

            for struct (x, y, z, dx, dy, dz, mass) in boxes do
                let size = Vector3(float32 dx * voxelSize, float32 dy * voxelSize, float32 dz * voxelSize)

                let center =
                    Vector3(
                        (float32 x + float32 dx * 0.5f) * voxelSize,
                        (float32 y + float32 dy * 0.5f) * voxelSize,
                        (float32 z + float32 dz * 0.5f) * voxelSize
                    )

                totalMass <- totalMass + mass
                weightedCenter <- weightedCenter + center * mass
                let mutable boxShape = Box(size.X, size.Y, size.Z)
                let mutable localPose = RigidPose(center)
                builder.Add(&boxShape, &localPose, mass)

            let oldCom = comLocal
            let newCom = if totalMass > 0.0f then weightedCenter / totalMass else Vector3.Zero
            comLocal <- newCom

            let mutable children = Unchecked.defaultof<BepuUtilities.Memory.Buffer<CompoundChild>>
            let mutable inertia = Unchecked.defaultof<BodyInertia>
            let mutable builderCenter = Vector3.Zero
            builder.BuildDynamicCompound(&children, &inertia, &builderCenter)
            // Keep our ComLocal synced with BEPU's exact recentered COM!
            comLocal <- builderCenter
            let mutable compound = Compound(children)
            let shapeIndex = simulation.Shapes.Add(&compound)
            builder.Dispose()

            let pose =
                match currentPose with
                | Some p ->
                    let shift = Vector3.Transform(comLocal - oldCom, p.Orientation)
                    RigidPose(p.Position + shift, p.Orientation)
                | None -> RigidPose(worldOrigin + comLocal, Quaternion.Identity)

            let handle =
                if isAnchored then
                    let desc =
                        BodyDescription.CreateKinematic(
                            pose,
                            CollidableDescription(shapeIndex),
                            BodyActivityDescription(0.01f)
                        )

                    simulation.Bodies.Add(&desc)
                else
                    let desc =
                        BodyDescription.CreateDynamic(
                            pose,
                            initialVelocity,
                            inertia,
                            CollidableDescription(shapeIndex),
                            BodyActivityDescription(0.02f)
                        )

                    simulation.Bodies.Add(&desc)

            bodyHandle <- handle
            hasBody <- true
            version <- version + 1

            // Recompute tight bounding radius around comLocal.
            let mutable maxR2 = 0.0f

            for struct (x, y, z, dx, dy, dz, _) in boxes do
                let c =
                    Vector3(
                        (float32 x + float32 dx * 0.5f) * voxelSize,
                        (float32 y + float32 dy * 0.5f) * voxelSize,
                        (float32 z + float32 dz * 0.5f) * voxelSize
                    )
                    - comLocal

                let halfExt = Vector3(float32 dx, float32 dy, float32 dz).Length() * 0.5f * voxelSize
                let r = c.Length() + halfExt
                if r * r > maxR2 then maxR2 <- r * r

            boundingRadius <- MathF.Sqrt maxR2
            true

    /// Carve a jagged sphere out of this VoxelBody in world space.
    /// Appends removed voxel chips into `outChips` and returns count removed.
    member this.CarveWorldSphere
        (
            pose: RigidPose,
            worldCenter: Vector3,
            radius: float32,
            impactSpeed: float32,
            impactVelocity: Vector3,
            outChips: ResizeArray<VoxelChip>,
            rng: byref<Rng.State>
        ) =
        let invRot = Quaternion.Conjugate pose.Orientation
        let localCenter = Vector3.Transform(worldCenter - pose.Position, invRot) + comLocal
        let pad = radius + voxelSize
        let x0 = max 0 (int ((localCenter.X - pad) / voxelSize))
        let x1 = min (nx - 1) (int ((localCenter.X + pad) / voxelSize))
        let y0 = max 0 (int ((localCenter.Y - pad) / voxelSize))
        let y1 = min (ny - 1) (int ((localCenter.Y + pad) / voxelSize))
        let z0 = max 0 (int ((localCenter.Z - pad) / voxelSize))
        let z1 = min (nz - 1) (int ((localCenter.Z + pad) / voxelSize))
        let mutable removed = 0

        for y in y0..y1 do
            for z in z0..z1 do
                for x in x0..x1 do
                    let idx = this.Index(x, y, z)
                    let mat = voxels.[idx]

                    if mat <> VoxelMat.Empty && impactSpeed >= VoxelMat.breakSpeed mat then
                        let vc =
                            Vector3(
                                (float32 x + 0.5f) * voxelSize,
                                (float32 y + 0.5f) * voxelSize,
                                (float32 z + 0.5f) * voxelSize
                            )

                        let dist = Vector3.Distance(vc, localCenter)
                        // Jagged organic fracture edge (Teardown-style chipped look).
                        let jitter = 0.72f + Rng.nextFloat32 &rng * 0.45f

                        if dist <= radius * jitter then
                            voxels.[idx] <- VoxelMat.Empty
                            grounded.[idx] <- false
                            solidCount <- solidCount - 1
                            removed <- removed + 1

                            if outChips.Count < 480 then
                                let wp = pose.Position + Vector3.Transform(vc - comLocal, pose.Orientation)
                                let scatter =
                                    Vector3(
                                        (Rng.nextFloat32 &rng - 0.5f) * 2.4f,
                                        0.6f + Rng.nextFloat32 &rng * 2.0f,
                                        (Rng.nextFloat32 &rng - 0.5f) * 2.4f
                                    )

                                let chipVel = impactVelocity * 0.55f + scatter
                                let shade = 0.85f + Rng.nextFloat32 &rng * 0.25f

                                outChips.Add
                                    { Position = wp
                                      Velocity = chipVel
                                      Color = VoxelMat.baseColor mat * shade
                                      Size = voxelSize * (0.65f + Rng.nextFloat32 &rng * 0.35f)
                                      Age = 0.0f }

        if removed > 0 then
            version <- version + 1

        removed

    /// Clear `Grounded` on any ground-row voxel whose supporting soil has been
    /// excavated away. Returns true if any support was lost.
    member this.CheckSoilSupport(pose: RigidPose, surfaceHeight: float32 -> float32 -> float32, dropThreshold: float32) =
        if not isAnchored then
            false
        else
            let mutable lost = false

            for z in 0 .. nz - 1 do
                for x in 0 .. nx - 1 do
                    let idx = this.Index(x, 0, z)

                    if grounded.[idx] && voxels.[idx] <> VoxelMat.Empty then
                        let wp = this.VoxelWorldPos(pose, x, 0, z)
                        let soilY = surfaceHeight wp.X wp.Z

                        if soilY < wp.Y - voxelSize * 0.5f - dropThreshold then
                            grounded.[idx] <- false
                            lost <- true

            lost

    /// 6-connected 3D flood fill to detect disconnected voxel islands.
    /// Returns a list of newly detached VoxelBodies (while keeping the primary
    /// grounded component — or largest dynamic component — in `this`).
    member this.SplitDisconnected(simulation: Simulation, pool: BepuUtilities.Memory.BufferPool, nextId: unit -> int) =
        let spawned = ResizeArray<VoxelBody>()

        if solidCount <= 0 || not hasBody then
            spawned
        else
            let pose = simulation.Bodies.[bodyHandle].Pose
            let vel = simulation.Bodies.[bodyHandle].Velocity
            let total = voxels.Length
            let compId = Array.zeroCreate<int> total
            let queue = Array.zeroCreate<int> total
            let mutable numComps = 0
            let compGrounded = ResizeArray<bool>(8)
            let compCounts = ResizeArray<int>(8)
            let compMin = ResizeArray<struct (int * int * int)>(8)
            let compMax = ResizeArray<struct (int * int * int)>(8)

            for y in 0 .. ny - 1 do
                for z in 0 .. nz - 1 do
                    for x in 0 .. nx - 1 do
                        let startIdx = this.Index(x, y, z)

                        if voxels.[startIdx] <> VoxelMat.Empty && compId.[startIdx] = 0 then
                            numComps <- numComps + 1
                            let cid = numComps
                            let mutable head = 0
                            let mutable tail = 0
                            compId.[startIdx] <- cid
                            queue.[tail] <- startIdx
                            tail <- tail + 1
                            let mutable isGnd = false
                            let mutable cnt = 0
                            let mutable minX, minY, minZ = x, y, z
                            let mutable maxX, maxY, maxZ = x, y, z

                            while head < tail do
                                let cur = queue.[head]
                                head <- head + 1
                                cnt <- cnt + 1
                                if grounded.[cur] then isGnd <- true
                                let cx = cur % nx
                                let rem = cur / nx
                                let cz = rem % nz
                                let cy = rem / nz
                                if cx < minX then minX <- cx
                                if cx > maxX then maxX <- cx
                                if cy < minY then minY <- cy
                                if cy > maxY then maxY <- cy
                                if cz < minZ then minZ <- cz
                                if cz > maxZ then maxZ <- cz

                                let inline visit nx2 ny2 nz2 =
                                    if nx2 >= 0 && ny2 >= 0 && nz2 >= 0 && nx2 < nx && ny2 < ny && nz2 < nz then
                                        let ni = this.Index(nx2, ny2, nz2)

                                        if compId.[ni] = 0 && voxels.[ni] <> VoxelMat.Empty then
                                            compId.[ni] <- cid
                                            queue.[tail] <- ni
                                            tail <- tail + 1

                                visit (cx + 1) cy cz
                                visit (cx - 1) cy cz
                                visit cx (cy + 1) cz
                                visit cx (cy - 1) cz
                                visit cx cy (cz + 1)
                                visit cx cy (cz - 1)

                            compGrounded.Add isGnd
                            compCounts.Add cnt
                            compMin.Add(struct (minX, minY, minZ))
                            compMax.Add(struct (maxX, maxY, maxZ))

            if numComps = 1 && (not isAnchored || compGrounded.[0]) then
                // Still one intact piece with valid support: just rebuild collider.
                this.RebuildBody(simulation, pool, Some pose, vel) |> ignore
                spawned
            elif numComps = 1 && isAnchored && not compGrounded.[0] then
                // Entire structure lost all ground support → becomes dynamic!
                isAnchored <- false
                this.RebuildBody(simulation, pool, Some pose, BodyVelocity(Vector3(0.0f, -0.3f, 0.0f), Vector3.Zero)) |> ignore
                spawned
            else
                // Multiple components! Keep all grounded components in `this`
                // (or if dynamic, keep the largest component in `this`), and
                // spawn every other component as a new dynamic VoxelBody!
                let keepComp =
                    if isAnchored then
                        // Keep every grounded component in `this`; if none are
                        // grounded, keep the largest and turn `this` dynamic.
                        let mutable anyGnd = false

                        for c in 0 .. numComps - 1 do
                            if compGrounded.[c] then anyGnd <- true

                        if anyGnd then
                            -1 // special: keep all grounded components
                        else
                            isAnchored <- false
                            let mutable best = 0

                            for c in 1 .. numComps - 1 do
                                if compCounts.[c] > compCounts.[best] then best <- c

                            best + 1
                    else
                        let mutable best = 0

                        for c in 1 .. numComps - 1 do
                            if compCounts.[c] > compCounts.[best] then best <- c

                        best + 1

                for c in 0 .. numComps - 1 do
                    let cid = c + 1
                    let shouldKeep =
                        if keepComp = -1 then compGrounded.[c]
                        else cid = keepComp

                    if not shouldKeep then
                        let struct (minX, minY, minZ) = compMin.[c]
                        let struct (maxX, maxY, maxZ) = compMax.[c]
                        let snx = maxX - minX + 1
                        let sny = maxY - minY + 1
                        let snz = maxZ - minZ + 1
                        let subVoxels = Array.zeroCreate<byte> (snx * sny * snz)
                        let subGrounded = Array.zeroCreate<bool> (snx * sny * snz)

                        for y in minY..maxY do
                            for z in minZ..maxZ do
                                for x in minX..maxX do
                                    let oldIdx = this.Index(x, y, z)

                                    if compId.[oldIdx] = cid then
                                        let newIdx = ((y - minY) * snz + (z - minZ)) * snx + (x - minX)
                                        subVoxels.[newIdx] <- voxels.[oldIdx]
                                        voxels.[oldIdx] <- VoxelMat.Empty
                                        grounded.[oldIdx] <- false
                                        solidCount <- solidCount - 1

                        // Only spawn a real physics chunk if it has >= 2 voxels
                        // (single-voxel crumbs just vanish cleanly).
                        if compCounts.[c] >= 2 then
                            let subLocalOrigin =
                                Vector3(
                                    float32 minX * voxelSize,
                                    float32 minY * voxelSize,
                                    float32 minZ * voxelSize
                                )
                                - comLocal

                            let subWorldOrigin = pose.Position + Vector3.Transform(subLocalOrigin, pose.Orientation)
                            let child =
                                VoxelBody(
                                    nextId (),
                                    structureTag,
                                    snx,
                                    sny,
                                    snz,
                                    voxelSize,
                                    subVoxels,
                                    subGrounded,
                                    false,
                                    subWorldOrigin
                                )

                            // Compute child's exact rotated pose so it starts
                            // seamlessly where it detached from the parent!
                            let childPose = RigidPose(subWorldOrigin, pose.Orientation)
                            let tumbleVel =
                                BodyVelocity(
                                    vel.Linear + Vector3(0.0f, -0.35f, 0.0f),
                                    vel.Angular
                                )

                            // Build at origin first to know comLocal, then place seamlessly.
                            if child.RebuildBody(simulation, pool, None, tumbleVel) then
                                let mutable bodyRef = simulation.Bodies.[child.BodyHandle]
                                let worldCom =
                                    subWorldOrigin + Vector3.Transform(child.ComLocal, childPose.Orientation)
                                bodyRef.Pose <- RigidPose(worldCom, childPose.Orientation)
                                bodyRef.Velocity <- tumbleVel
                                bodyRef.Awake <- true
                                spawned.Add child

                this.RebuildBody(simulation, pool, Some pose, vel) |> ignore
                spawned

    /// Remove this body's BEPU handle & compound shape cleanly.
    member _.Dispose(simulation: Simulation, pool: BepuUtilities.Memory.BufferPool) =
        if hasBody then
            let prevShape = simulation.Bodies.[bodyHandle].Collidable.Shape
            simulation.Bodies.Remove bodyHandle
            simulation.Shapes.RecursivelyRemoveAndDispose(prevShape, pool)
            hasBody <- false

/// Procedural builders for Teardown-style fine-voxel structures.
[<RequireQualifiedAccess>]
module VoxelStructures =

    /// Site office cabin: 32 × 16 × 16 grid at 0.16 m voxels (~2,200 solid voxels).
    /// Blue steel walls, fragile glass windows, dark steel door, white roof deck.
    let createCabin (id: int) (center: Vector3) =
        let vs = 0.16f
        let nx, ny, nz = 32, 16, 16
        let voxels = Array.zeroCreate<byte> (nx * ny * nz)
        let grounded = Array.zeroCreate<bool> (nx * ny * nz)
        let inline idx x y z = (y * nz + z) * nx + x

        for y in 0 .. ny - 1 do
            for z in 0 .. nz - 1 do
                for x in 0 .. nx - 1 do
                    let isRoof = y = ny - 1
                    let isBase = y = 0 && (x = 0 || x = nx - 1 || z = 0 || z = nz - 1)
                    let isFront = z = nz - 1
                    let isBack = z = 0
                    let isSide = x = 0 || x = nx - 1
                    let isWall = isFront || isBack || isSide

                    let mat =
                        if isRoof then
                            VoxelMat.RoofPanel
                        elif isBase then
                            VoxelMat.CabinDark
                        elif isFront && x >= 5 && x <= 12 && y >= 7 && y <= 11 then
                            VoxelMat.Glass
                        elif isFront && x >= 20 && x <= 25 && y >= 1 && y <= 11 then
                            VoxelMat.CabinDark
                        elif isWall then
                            if (isBack && x % 3 = 0) || y = ny - 2 then VoxelMat.CabinDark
                            else VoxelMat.CabinSteel
                        else
                            VoxelMat.Empty

                    if mat <> VoxelMat.Empty then
                        let i = idx x y z
                        voxels.[i] <- mat
                        if y = 0 then grounded.[i] <- true

        let origin =
            Vector3(
                center.X - float32 nx * vs * 0.5f,
                center.Y,
                center.Z - float32 nz * vs * 0.5f
            )

        VoxelBody(id, 1, nx, ny, nz, vs, voxels, grounded, true, origin)

    /// Brick retaining wall: 24 × 10 × 2 grid at 0.15 m voxels (480 voxels).
    let createBrickWall (id: int) (origin: Vector3) =
        let vs = 0.15f
        let nx, ny, nz = 24, 10, 2
        let voxels = Array.zeroCreate<byte> (nx * ny * nz)
        let grounded = Array.zeroCreate<bool> (nx * ny * nz)
        let inline idx x y z = (y * nz + z) * nx + x

        for y in 0 .. ny - 1 do
            for z in 0 .. nz - 1 do
                for x in 0 .. nx - 1 do
                    let i = idx x y z
                    voxels.[i] <- if y = ny - 1 then VoxelMat.Concrete else VoxelMat.Brick
                    if y = 0 then grounded.[i] <- true

        VoxelBody(id, 2, nx, ny, nz, vs, voxels, grounded, true, origin)

    /// Hollow wooden shipping crate: 7 × 7 × 7 grid at 0.12 m voxels (~190 voxels).
    let createCrate (id: int) (center: Vector3) =
        let vs = 0.12f
        let nx, ny, nz = 7, 7, 7
        let voxels = Array.zeroCreate<byte> (nx * ny * nz)
        let grounded = Array.zeroCreate<bool> (nx * ny * nz)
        let inline idx x y z = (y * nz + z) * nx + x

        for y in 0 .. ny - 1 do
            for z in 0 .. nz - 1 do
                for x in 0 .. nx - 1 do
                    let onFace =
                        x = 0 || x = nx - 1 || y = 0 || y = ny - 1 || z = 0 || z = nz - 1

                    if onFace then
                        let i = idx x y z
                        voxels.[i] <- VoxelMat.Wood
                        if y = 0 then grounded.[i] <- true

        let origin =
            Vector3(
                center.X - float32 nx * vs * 0.5f,
                center.Y,
                center.Z - float32 nz * vs * 0.5f
            )

        VoxelBody(id, 20, nx, ny, nz, vs, voxels, grounded, true, origin)

    /// Slender wooden pit stake: 1 × 11 × 1 grid at 0.085 m voxels (orange top tip).
    let createStake (id: int) (tag: int) (foot: Vector3) =
        let vs = 0.085f
        let nx, ny, nz = 1, 11, 1
        let voxels = Array.zeroCreate<byte> ny
        let grounded = Array.zeroCreate<bool> ny

        for y in 0 .. ny - 1 do
            voxels.[y] <- if y >= ny - 2 then VoxelMat.StakeOrange else VoxelMat.Wood
            if y = 0 then grounded.[y] <- true

        let origin = Vector3(foot.X - vs * 0.5f, foot.Y, foot.Z - vs * 0.5f)
        VoxelBody(id, tag, nx, ny, nz, vs, voxels, grounded, true, origin)
