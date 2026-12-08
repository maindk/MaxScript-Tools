/*==============================================================================
  Open Cylinder & Loop Bridger (Pipe Elbow Tool)
  Host: Autodesk 3ds Max (MAXScript)

  Overview:
    Provides a floating rollout with two sections for building and joining
    tubular/pipe geometry from open edge loops:
      1. Open Cylinder Creator: Converts selected geometry (primitives or
         tilted/arbitrary meshes) into capless cylinders aligned to the
         detected centerline axis, with optional XForm bake and side syncing.
      2. Closest Loop Bridger: Attaches multiple selected geometry nodes into a
         single Editable_Poly, tracks pre-attach loop ownership and centers, and
         iteratively bridges the closest cross-object open edge loops along a
         circular-arc pipe elbow sweep with single-step undo support.

  Key Behavior & Guardrails:
    - Degree-based trigonometry: MAXScript sin/cos operate in degrees.
    - Self-bridge prevention: Pre-attach loop centers and owner indices are
      captured before polyOp.attach; post-attach loops are matched spatially and
      only pairs with distinct owners (postOwners[i] != postOwners[j]) are
      eligible, and each owner pair key is bridged at most once per run.
    - Gap filtering: Pairs beyond Max Loop Gap (explicit or auto-scaled from
      loop radii) are skipped so distant/far-end loops are not joined.
    - Undo stack: Both button actions wrap their edits in `undo ... on`.
==============================================================================*/

(
	-- Close any existing instance of the dialog so running the script never duplicates windows
	try (destroyDialog openCylCombinedRollout) catch ()

	/*----------------------------------------------------------------------------
	  Returns true if `obj` is a valid scene node whose baseObject is a Cylinder
	  primitive.
	----------------------------------------------------------------------------*/
	fn isCylinderPrim obj =
	(
		-- Check non-undefined, valid scene node, and Cylinder primitive baseObject class
		obj != undefined and isValidNode obj and (classOf obj.baseObject == Cylinder)
	)

	/*----------------------------------------------------------------------------
	  Converts `polyObj` to Editable_Poly and deletes end-cap faces whose normals
	  align closely with local +Z or -Z (|dot(fnorm, [0,0,1])| > 0.999), removing
	  isolated vertices left behind.
	----------------------------------------------------------------------------*/
	fn removeCylinderCaps polyObj =
	(
		-- Convert source object to Editable_Poly so polyOp face/vertex methods work
		convertTo polyObj Editable_Poly
		-- Accumulator array for top and bottom cap face indices
		local capFaces = #()
		-- Total face count on the converted Editable_Poly
		local numFaces = polyOp.getNumFaces polyObj

		-- Inspect every face normal to find flat caps perpendicular to local Z
		for f = 1 to numFaces do
		(
			-- Fetch unit face normal vector for face `f`
			local fnorm = polyOp.getFaceNormal polyObj f
			-- Test alignment with +Z or -Z using dot product magnitude near 1.0
			if abs(dot fnorm [0, 0, 1]) > 0.999 then
			(
				-- Mark face `f` as a cap face to remove
				append capFaces f
			)
		)

		-- Delete collected cap faces and clean up orphaned/isolated vertices
		if capFaces.count > 0 then
		(
			polyOp.deleteFaces polyObj capFaces delIsoVerts:true
		)
		-- Return true to signal completion
		true
	)

	/*----------------------------------------------------------------------------
	  Analyzes `obj` in world space and returns:
	    #(centerPos, zAxis, xAxis, yAxis, height, radius)
	  When `usePrincipalAxis` is true (and vCount >= 3), estimates the primary
	  axis via power iteration on the vertex covariance matrix; otherwise uses
	  the node's local Z / primitive dimensions.
	----------------------------------------------------------------------------*/
	fn analyzeCenterline obj usePrincipalAxis =
	(
		-- Snapshot evaluated world-space mesh of `obj` (including modifiers)
		local tempMesh = snapshotAsMesh obj
		-- Total vertex count in the snapshot mesh
		local vCount = tempMesh.numverts
		-- Default center position from node bounding box center
		local centerPos = obj.center
		-- Default centerline Z axis from row 3 of the node transform matrix
		local zAxis = normalize obj.transform.row3

		-- Use primitive Cylinder height and local Z axis when principal-axis detection is off
		if isCylinderPrim obj and not usePrincipalAxis then
		(
			-- Normalize local Z axis in world space
			zAxis = normalize obj.transform.row3
			-- Compute midpoint along local height in world space
			centerPos = ([0, 0, obj.baseObject.height * 0.5]) * obj.transform
		)
		-- Estimate dominant axis via PCA / power iteration for tilted or arbitrary meshes
		else if vCount >= 3 and usePrincipalAxis then
		(
			-- Compute centroid (mean vertex position) of the mesh
			local meanPt = [0, 0, 0]
			for v = 1 to vCount do meanPt += (getVert tempMesh v)
			meanPt /= vCount

			-- Accumulate covariance matrix components (XX, YY, ZZ, XY, XZ, YZ)
			local xx = 0.0; local yy = 0.0; local zz = 0.0
			local xy = 0.0; local xz = 0.0; local yz = 0.0
			for v = 1 to vCount do
			(
				-- Vertex position relative to the mesh centroid
				local d = (getVert tempMesh v) - meanPt
				xx += d.x * d.x; yy += d.y * d.y; zz += d.z * d.z
				xy += d.x * d.y; xz += d.x * d.z; yz += d.y * d.z
			)

			-- Start power iteration with a non-degenerate initial unit vector
			local vec = normalize [0.37, 0.58, 0.72]
			-- Run 35 power iterations to converge onto the dominant eigenvector
			for i = 1 to 35 do
			(
				local nx = xx * vec.x + xy * vec.y + xz * vec.z
				local ny = xy * vec.x + yy * vec.y + yz * vec.z
				local nz = xz * vec.x + yz * vec.y + zz * vec.z
				local lenNext = sqrt (nx*nx + ny*ny + nz*nz)
				if lenNext > 1e-6 then vec = [nx, ny, nz] / lenNext
			)

			-- Adopt the solved principal vector as centerline Z and centroid as centerPos
			if length vec > 1e-6 then
			(
				zAxis = normalize vec
				centerPos = meanPt
			)
		)

		-- Pick an auxiliary reference vector not nearly parallel to `zAxis`
		local refVec = if abs(dot zAxis [0, 0, 1]) < 0.92 then [0, 0, 1] else [1, 0, 0]
		-- Build orthonormal X and Y axes perpendicular to `zAxis`
		local xAxis = normalize (cross refVec zAxis)
		local yAxis = normalize (cross zAxis xAxis)

		-- Fallback height and radius values
		local hgt = 20.0
		local rad = 10.0

		-- Compute scaled primitive dimensions when using raw Cylinder parameters
		if isCylinderPrim obj and not usePrincipalAxis then
		(
			hgt = amax 0.001 (abs (obj.baseObject.height * obj.scale.z))
			rad = amax 0.001 (abs (obj.baseObject.radius * 0.5 * (abs obj.scale.x + abs obj.scale.y)))
		)
		-- Project all vertices onto (xAxis, yAxis, zAxis) to measure span and max radius
		else if vCount > 0 then
		(
			local minZ = 1e30; local maxZ = -1e30
			local maxRadialSq = 0.0

			for v = 1 to vCount do
			(
				-- Offset vertex relative to detected centerline origin
				local rel = (getVert tempMesh v) - centerPos
				-- Axial projection along centerline
				local pz = dot rel zAxis
				-- Radial coordinates in the plane perpendicular to `zAxis`
				local px = dot rel xAxis
				local py = dot rel yAxis

				-- Track min and max axial bounds
				if pz < minZ then minZ = pz
				if pz > maxZ then maxZ = pz

				-- Track maximum squared radial distance from centerline
				local rSq = px * px + py * py
				if rSq > maxRadialSq then maxRadialSq = rSq
			)

			-- Clamp height and radius above zero to avoid degenerate primitives
			hgt = amax 0.001 (maxZ - minZ)
			rad = amax 0.001 (sqrt maxRadialSq)
		)

		-- Free temporary mesh memory before returning results
		delete tempMesh
		#(centerPos, zAxis, xAxis, yAxis, hgt, rad)
	)

	/*----------------------------------------------------------------------------
	  Finds all open boundary edges on `polyObj` and groups connected boundary
	  edges into closed edge loops (arrays of edge indices with >= 3 edges).
	----------------------------------------------------------------------------*/
	fn getOpenEdgeLoops polyObj =
	(
		-- Collected array of edge-index arrays (one entry per closed boundary loop)
		local loops = #()
		if not isValidNode polyObj then return loops

		-- BitArray of all open (single-face boundary) edges on `polyObj`
		local openEdgeBits = polyOp.getOpenEdges polyObj
		-- Working list of unvisited open edge indices
		local remaining = openEdgeBits as array

		-- Flood-fill connected open edges until every open edge is assigned to a loop
		while remaining.count > 0 do
		(
			local loopEdges = #()
			local stack = #(remaining[1])
			deleteItem remaining 1

			while stack.count > 0 do
			(
				-- Pop next edge from DFS stack
				local e = stack[stack.count]
				deleteItem stack stack.count
				append loopEdges e

				-- Find neighboring open edges sharing either endpoint vertex of edge `e`
				local eVerts = polyOp.getEdgeVerts polyObj e
				local adjA = polyOp.getEdgesUsingVert polyObj eVerts[1]
				local adjB = polyOp.getEdgesUsingVert polyObj eVerts[2]
				local adjAll = (adjA + adjB) * openEdgeBits

				for cand in (adjAll as array) do
				(
					local idx = findItem remaining cand
					if idx > 0 then
					(
						deleteItem remaining idx
						append stack cand
					)
				)
			)

			-- Keep loops with at least 3 edges to filter out stray noise edges
			if loopEdges.count >= 3 then
			(
				append loops loopEdges
			)
		)

		loops
	)

	/*----------------------------------------------------------------------------
	  Returns the average world-space position of all vertices belonging to
	  `edgeArr` on `polyObj`.
	----------------------------------------------------------------------------*/
	fn getLoopCenter polyObj edgeArr =
	(
		if not isValidNode polyObj or edgeArr.count == 0 then return [0, 0, 0]
		-- Convert loop edges to unique vertex indices
		local vBits = polyOp.getVertsUsingEdge polyObj (edgeArr as bitArray)
		local vArr = vBits as array
		if vArr.count == 0 then return [0, 0, 0]
		-- Sum vertex positions and divide by count for centroid
		local sumPt = [0, 0, 0]
		for v in vArr do sumPt += (polyOp.getVert polyObj v)
		sumPt / vArr.count
	)

	/*----------------------------------------------------------------------------
	  Returns the maximum distance (clamped to >= 1.0) from `centerPt` to any
	  vertex in `edgeArr` on `polyObj`.
	----------------------------------------------------------------------------*/
	fn getLoopRadius polyObj edgeArr centerPt =
	(
		if not isValidNode polyObj or edgeArr.count == 0 then return 10.0
		local vBits = polyOp.getVertsUsingEdge polyObj (edgeArr as bitArray)
		local vArr = vBits as array
		if vArr.count == 0 then return 10.0
		-- Measure largest radial distance from loop centroid to loop vertices
		local maxD = 0.0
		for v in vArr do
		(
			local d = distance (polyOp.getVert polyObj v) centerPt
			if d > maxD then maxD = d
		)
		amax 1.0 maxD
	)

	/*----------------------------------------------------------------------------
	  Estimates a unit vector pointing outward/away from adjacent faces for a
	  boundary loop `edgeArr` whose centroid is `centerPt`.
	----------------------------------------------------------------------------*/
	fn getLoopOutwardDir polyObj edgeArr centerPt =
	(
		-- Collect faces touching any edge in `edgeArr`
		local fBits = polyOp.getFacesUsingEdge polyObj (edgeArr as bitArray)
		local fArr = fBits as array
		if fArr.count == 0 then return [0, 0, 1]

		-- Compute average face center of the adjacent ring
		local fSum = [0, 0, 0]
		for f in fArr do fSum += (polyOp.getFaceCenter polyObj f)
		local fCenter = fSum / fArr.count
		-- Vector from adjacent faces toward the boundary loop centroid points outward
		local away = centerPt - fCenter
		if length away < 1e-5 then return [0, 0, 1]
		normalize away
	)

	/*----------------------------------------------------------------------------
	  Walks connected edges in `edgeArr` and returns an ordered array of vertex
	  indices forming the boundary ring.
	----------------------------------------------------------------------------*/
	fn getOrderedLoopVerts polyObj edgeArr =
	(
		local ordered = #()
		if not isValidNode polyObj or edgeArr.count == 0 then return ordered

		-- Copy edges into a mutable queue/pool and seed with the first edge's vertices
		local unused = for e in edgeArr collect e
		local firstEV = polyOp.getEdgeVerts polyObj unused[1]
		deleteItem unused 1

		append ordered firstEV[1]
		append ordered firstEV[2]
		local progressed = true

		-- Chain adjacent edges end-to-end around the loop
		while unused.count > 0 and progressed do
		(
			progressed = false
			local tailV = ordered[ordered.count]

			for i = 1 to unused.count do
			(
				local ev = polyOp.getEdgeVerts polyObj unused[i]
				if ev[1] == tailV then
				(
					append ordered ev[2]
					deleteItem unused i
					progressed = true
					exit
				)
				else if ev[2] == tailV then
				(
					append ordered ev[1]
					deleteItem unused i
					progressed = true
					exit
				)
			)
		)

		-- Remove duplicate closing vertex if the last vertex matches the first
		if ordered.count > 1 and ordered[ordered.count] == ordered[1] then
		(
			deleteItem ordered ordered.count
		)

		ordered
	)

	/*----------------------------------------------------------------------------
	  Resamples `orderedVerts` to `targetCount` vertex indices around the loop.
	----------------------------------------------------------------------------*/
	fn sampleOrderedLoopVerts polyObj orderedVerts targetCount =
	(
		local m = orderedVerts.count
		local outVerts = #()
		if not isValidNode polyObj or m == 0 or targetCount < 3 then return outVerts

		-- Map `i` in [0..targetCount-1] evenly around `m` ordered loop vertices
		for i = 0 to (targetCount - 1) do
		(
			local fIdx = ((i as float) * (m as float)) / (targetCount as float)
			local idx0 = ((mod ((floor fIdx) as integer) m) + 1)
			append outVerts orderedVerts[idx0]
		)
		outVerts
	)

	/*----------------------------------------------------------------------------
	  Constructs the local orthonormal frame for a pipe elbow between `pStart`
	  and `pEnd`:
	    - chordDir: unit vector along pEnd - pStart
	    - chordLen: distance between pStart and pEnd
	    - radialDir: unit bend/arc direction in the plane perpendicular to
	      `chordDir`, aligned with (outA + outB) and rolled by `bendDirDeg`
	  Returns #(chordDir, chordLen, radialDir).
	----------------------------------------------------------------------------*/
	fn buildPipeBendBasis pStart pEnd outA outB bendDirDeg =
	(
		-- Chord vector and length between the two loop sample points
		local spanVec = pEnd - pStart
		local chordLen = length spanVec
		local chordDir = if chordLen > 1e-5 then (spanVec / chordLen) else [1, 0, 0]

		-- Combine outward loop normals to define the natural elbow bend plane
		local bendPlane = outA + outB
		if length bendPlane < 1e-4 then bendPlane = outA
		-- Project `bendPlane` perpendicular to `chordDir`
		local perp = bendPlane - (chordDir * (dot bendPlane chordDir))

		-- Fallback to a non-collinear axis if `bendPlane` is parallel to `chordDir`
		if length perp < 1e-4 then
		(
			local refVec = if abs(dot chordDir [0, 0, 1]) < 0.92 then [0, 0, 1] else [1, 0, 0]
			perp = cross refVec chordDir
		)

		-- Orthonormal basis in the plane perpendicular to `chordDir`
		local orthoA = normalize perp
		local orthoB = normalize (cross chordDir orthoA)
		-- Rotate radial arc direction by `bendDirDeg` (in degrees) around `chordDir`
		local radialDir = normalize ((orthoA * (cos bendDirDeg)) + (orthoB * (sin bendDirDeg)))

		#(chordDir, chordLen, radialDir)
	)

	/*----------------------------------------------------------------------------
	  Evaluates a point at normalized parameter `t` in [0, 1] along a circular
	  arc of total angle `bendDeg` (in degrees, clamped to [-175, 175]) whose
	  endpoints sit at `pStart` and `pEnd`, curving in `radialDir`.
	  Arc radius: R = (chordLen / 2) / sin(bendDeg / 2).
	----------------------------------------------------------------------------*/
	fn evalPipeElbowPoint pStart pEnd t bendDeg bendDirDeg outA outB =
	(
		local basis = buildPipeBendBasis pStart pEnd outA outB bendDirDeg
		local chordDir = basis[1]
		local chordLen = basis[2]
		local radialDir = basis[3]

		-- Return straight linear interpolation if chord is tiny or bend angle is ~0
		if chordLen < 1e-5 or abs bendDeg <= 0.01 then
		(
			return (pStart + ((pEnd - pStart) * t))
		)

		-- Clamp total sweep angle to avoid near-180 deg division-by-zero singularity
		local clampedDeg = amax -175.0 (amin 175.0 bendDeg)
		local halfAngle = clampedDeg * 0.5
		local sinHalf = sin halfAngle
		if abs sinHalf < 1e-4 then
		(
			return (pStart + ((pEnd - pStart) * t))
		)

		-- Compute circular arc radius and local angle offset at normalized step `t`
		local arcRadius = (chordLen * 0.5) / sinHalf
		local cosHalf = cos halfAngle
		local subAngle = clampedDeg * (t - 0.5)

		-- Offsets along `chordDir` (uOffset) and `radialDir` (vOffset) from `pStart`
		local uOffset = (chordLen * 0.5) + (arcRadius * (sin subAngle))
		local vOffset = arcRadius * ((cos subAngle) - cosHalf)

		pStart + (chordDir * uOffset) + (radialDir * vOffset)
	)

	/*----------------------------------------------------------------------------
	  Bridges two open edge loops (`loopA` and `loopB`) on `polyObj` using
	  `segs` intermediate segments and circular-arc pipe bending (`bendDeg`,
	  `bendDirDeg`). Reverses and cyclically shifts `loopB` to minimize winding
	  mismatch and vertex travel distance, creates quads/tris, and optionally
	  welds newly created bridge vertices within `weldThresh`.
	----------------------------------------------------------------------------*/
	fn bridgeLoopPair polyObj loopA loopB segs bendDeg:0.0 bendDirDeg:0.0 weldThresh:0.001 =
	(
		if not isValidNode polyObj then return false
		-- Extract ordered boundary vertex rings for both loops
		local rawA = getOrderedLoopVerts polyObj loopA
		local rawB = getOrderedLoopVerts polyObj loopB
		if rawA.count < 3 or rawB.count < 3 then return false

		-- Match vertex count `n` by resampling the shorter/longer loop as needed
		local n = amax rawA.count rawB.count
		local ringA = sampleOrderedLoopVerts polyObj rawA n
		local ringB = sampleOrderedLoopVerts polyObj rawB n
		if ringA.count != n or ringB.count != n then return false

		-- Compute loop centers and outward directions for pipe-elbow basis alignment
		local cA = getLoopCenter polyObj loopA
		local cB = getLoopCenter polyObj loopB
		local outA = getLoopOutwardDir polyObj loopA cA
		local outB = getLoopOutwardDir polyObj loopB cB

		-- Check whether `ringA` and `ringB` travel in the same angular direction
		local dirDot = 0.0
		for k = 1 to n do
		(
			local kNext = (mod k n) + 1
			local vA = (polyOp.getVert polyObj ringA[kNext]) - (polyOp.getVert polyObj ringA[k])
			local vB = (polyOp.getVert polyObj ringB[kNext]) - (polyOp.getVert polyObj ringB[k])
			dirDot += dot vA vB
		)

		-- Reverse `ringB` (keeping index 1 anchored) if winding opposes `ringA`
		if dirDot < 0.0 then
		(
			local revB = #(ringB[1])
			for i = n to 2 by -1 do append revB ringB[i]
			ringB = revB
		)

		-- Find cyclic shift of `ringB` that minimizes total distance to `ringA` (avoids twist)
		local bestShift = 0
		local bestDist = 1e30
		for shift = 0 to (n - 1) do
		(
			local sumD = 0.0
			for k = 1 to n do
			(
				local idxB = (mod ((k - 1 + shift) as integer) n) + 1
				sumD += distance (polyOp.getVert polyObj ringA[k]) (polyOp.getVert polyObj ringB[idxB])
			)
			if sumD < bestDist then
			(
				bestDist = sumD
				bestShift = shift
			)
		)

		-- Build vertex-aligned copy of `ringB`
		local alignedB = #()
		for k = 1 to n do
		(
			local idxB = (mod ((k - 1 + bestShift) as integer) n) + 1
			append alignedB ringB[idxB]
		)

		-- Generate intermediate vertex rings along the curved pipe elbow path
		local steps = amax 1 segs
		local rings = #(ringA)
		local newBridgeVerts = #{}

		for s = 1 to (steps - 1) do
		(
			local t = (s as float) / (steps as float)
			local midRing = #()
			for k = 1 to n do
			(
				local pA = polyOp.getVert polyObj ringA[k]
				local pB = polyOp.getVert polyObj alignedB[k]
				local bentPt = evalPipeElbowPoint pA pB t bendDeg bendDirDeg outA outB
				local nv = polyOp.createVert polyObj bentPt
				if classOf nv == Integer then
				(
					append midRing nv
					newBridgeVerts[nv] = true
				)
			)
			append rings midRing
		)
		append rings alignedB

		-- Create quad polygons connecting consecutive rings around all `n` segments
		local addedFaces = #()
		for r = 1 to steps do
		(
			local r0 = rings[r]
			local r1 = rings[r + 1]
			for k = 1 to n do
			(
				local kNext = (mod k n) + 1
				local fIdx = undefined
				try
				(
					fIdx = polyOp.createPolygon polyObj #(r0[k], r0[kNext], r1[kNext], r1[k])
				)
				catch
				(
					-- Fallback to triangle if a degenerate quad is rejected
					try (fIdx = polyOp.createPolygon polyObj #(r0[k], r0[kNext], r1[kNext])) catch ()
				)
				if classOf fIdx == Integer then append addedFaces fIdx
			)
		)

		-- Weld only newly created bridge vertices with a tight threshold to prevent mesh spikes
		if weldThresh > 0.0 and not newBridgeVerts.isEmpty then
		(
			try (polyOp.weldVertsByThreshold polyObj newBridgeVerts weldThresh) catch ()
		)

		-- Refresh mesh/viewport cache on `polyObj`
		update polyObj
		addedFaces.count > 0
	)

	/*----------------------------------------------------------------------------
	  Re-queries open boundary loops on `polyObj` after attaching and matches
	  each loop center to the nearest pre-attach loop center to recover its
	  source object owner ID.
	  Returns #(postLoops, postOwners, postCenters, postRadii).
	----------------------------------------------------------------------------*/
	fn classifyPostAttachLoops polyObj preLoopCenters preLoopOwners =
	(
		local postLoops = getOpenEdgeLoops polyObj
		local postOwners = #()
		local postCenters = #()
		local postRadii = #()

		for lEdges in postLoops do
		(
			local cPos = getLoopCenter polyObj lEdges
			local rVal = getLoopRadius polyObj lEdges cPos
			local nearestOwner = 0
			local bestMatchDist = 1e30

			-- Match post-attach loop center against pre-attach centers to assign owner ID
			for m = 1 to preLoopCenters.count do
			(
				local md = distance cPos preLoopCenters[m]
				if md < bestMatchDist then
				(
					bestMatchDist = md
					nearestOwner = preLoopOwners[m]
				)
			)

			append postCenters cPos
			append postOwners nearestOwner
			append postRadii rVal
		)

		#(postLoops, postOwners, postCenters, postRadii)
	)

	/*----------------------------------------------------------------------------
	  Returns a canonical string key ("minOwner-maxOwner") for a pair of
	  source object indices so each object pair is bridged at most once.
	----------------------------------------------------------------------------*/
	fn makeOwnerPairKey ownerA ownerB =
	(
		if ownerA < ownerB then ((ownerA as string) + "-" + (ownerB as string))
		else ((ownerB as string) + "-" + (ownerA as string))
	)

	/*----------------------------------------------------------------------------
	  Main floating rollout UI and event handlers.
	----------------------------------------------------------------------------*/
	rollout openCylCombinedRollout "Open Cylinder & Loop Bridger" width:260 height:385
	(
		-- Section 1: Generates capless cylinders aligned to selected geometry
		group "1. Open Cylinder Creator"
		(
			spinner spnSides "Sides (Radial):" range:[3, 500, 24] type:#integer fieldWidth:60
			checkbox chkPrincipalAxis "Detect Tilted Mesh Axis" checked:true
			checkbox chkBakeXForm "Reset XForm & Convert to Poly" checked:false
			checkbox chkSyncSource "Match Source Sides" checked:true
			button btnCreate "Create Open Cylinders" width:215 height:30
		)

		-- Section 2: Attaches selected pieces and bridges closest cross-object open loops
		group "2. Closest Loop Bridger"
		(
			spinner spnBridgeSegs "Bridge Segments:" range:[1, 64, 14] type:#integer fieldWidth:60
			spinner spnBendAngle "Bend Angle (deg):" range:[-175.0, 175.0, 90.0] scale:1.0 fieldWidth:60
			spinner spnBendDir "Bend Direction (deg):" range:[-180.0, 180.0, 0.0] scale:1.0 fieldWidth:60
			spinner spnMaxGap "Max Loop Gap (0=Auto):" range:[0.0, 100000.0, 0.0] scale:1.0 fieldWidth:60
			spinner spnWeldThresh "Weld Threshold:" range:[0.0, 1.0, 0.001] scale:0.001 fieldWidth:60
			button btnBridge "Attach & Bridge Closest Loops" width:215 height:30
		)

		-- Syncs `spnSides` from the first selected Cylinder primitive when enabled
		fn syncFromSelection =
		(
			if selection.count >= 1 and chkSyncSource.checked then
			(
				for obj in selection where isCylinderPrim obj do
				(
					spnSides.value = obj.baseObject.sides
					exit
				)
			)
		)

		-- Sync radial sides when the dialog opens or when "Match Source Sides" is toggled on
		on openCylCombinedRollout open do syncFromSelection()
		on chkSyncSource changed state do if state then syncFromSelection()

		-- Batch-creates capless cylinders aligned to each selected geometry node
		on btnCreate pressed do
		(
			-- Snapshot selection array so changing selection later does not affect iteration
			local selSnapshot = for o in selection as array where isValidNode o and (superClassOf o == GeometryClass) collect o
			if selSnapshot.count == 0 then
			(
				messageBox "Please select one or more valid geometry objects first." title:"Open Cylinder Creator"
				return undefined
			)

			-- Record the entire batch creation as a single undo step
			undo "Batch Create Open Cylinders" on
			(
				local createdCyls = #()
				local skippedNames = #()

				for src in selSnapshot do
				(
					if not isValidNode src then continue
					try
					(
						-- Measure centerline position, orientation basis, height, and radius
						local data = analyzeCenterline src chkPrincipalAxis.checked
						local centerPos = data[1]
						local zAxis = data[2]
						local xAxis = data[3]
						local yAxis = data[4]
						local hgt = data[5]
						local rad = data[6]

						-- Convert basis axes to quaternion rotation for the new Cylinder node
						local rotMat = matrix3 xAxis yAxis zAxis [0, 0, 0]
						local targetQuat = inverse (rotMat as quat)

						-- Create a Cylinder primitive with matching radius, height, and radial sides
						local openCyl = Cylinder \
							radius: rad \
							height: hgt \
							sides: spnSides.value \
							heightsegs: 1 \
							capsegs: 1 \
							name: (uniqueName (src.name + "_OpenCyl"))

						-- Remove top/bottom cap faces and align to source centerline
						removeCylinderCaps openCyl
						openCyl.rotation = targetQuat
						openCyl.pos = centerPos - (zAxis * (hgt * 0.5))

						-- Optionally bake transforms and convert to Editable_Poly
						if chkBakeXForm.checked then
						(
							ResetXForm openCyl
							convertTo openCyl Editable_Poly
						)

						append createdCyls openCyl
					)
					catch
					(
						append skippedNames src.name
					)
				)

				-- Notify user if any selected geometry could not be processed
				if skippedNames.count > 0 then
				(
					messageBox ("Skipped unsupported objects: " + (skippedNames as string)) title:"Open Cylinder Creator"
				)

				-- Select all newly created valid open cylinders and refresh viewports
				if createdCyls.count > 0 then
				(
					local validFinal = for o in createdCyls where isValidNode o collect o
					if validFinal.count > 0 then select validFinal
					redrawViews()
				)
			)
		)

		-- Attaches >= 2 selected geometry nodes and iteratively bridges closest
		-- cross-object open loops within Max Loop Gap without repeating pairs
		on btnBridge pressed do
		(
			-- Collect all valid selected geometry nodes
			local selObjs = for o in selection where isValidNode o and (superClassOf o == GeometryClass) collect o
			if selObjs.count < 2 then
			(
				messageBox "Select at least two open cylinder objects to bridge." title:"Closest Loop Bridger"
				return undefined
			)

			-- Record attach + multi-bridge pass as a single undo step
			undo "Batch Attach & Bridge Loops" on
			(
				-- Capture loop centers and owning object indices before `polyOp.attach` reindexes edges
				local preLoopCenters = #()
				local preLoopOwners = #()

				for objIdx = 1 to selObjs.count do
				(
					local o = selObjs[objIdx]
					convertTo o Editable_Poly
					local oLoops = getOpenEdgeLoops o
					for lEdges in oLoops do
					(
						append preLoopCenters (getLoopCenter o lEdges)
						append preLoopOwners objIdx
					)
				)

				-- Attach all remaining selected objects into the first selected object
				local targetPoly = selObjs[1]
				for i = 2 to selObjs.count do
				(
					local nextObj = selObjs[i]
					if isValidNode nextObj then
					(
						polyOp.attach targetPoly nextObj
					)
				)

				if isValidNode targetPoly then
				(
					-- Track already-bridged owner pairs and total bridges created
					local bridgedPairs = #()
					local totalBridged = 0
					local maxPasses = selObjs.count * 4
					local passCount = 0

					-- Iteratively bridge the closest remaining cross-object loop pair
					while passCount < maxPasses do
					(
						passCount += 1
						local classified = classifyPostAttachLoops targetPoly preLoopCenters preLoopOwners
						local postLoops = classified[1]
						local postOwners = classified[2]
						local postCenters = classified[3]
						local postRadii = classified[4]

						if postLoops.count < 2 then exit

						local bestA = 0
						local bestB = 0
						local minDist = 1e30

						-- Evaluate all pairs of open loops from different source objects
						for i = 1 to (postLoops.count - 1) do
						(
							if postOwners[i] > 0 then
							(
								for j = (i + 1) to postLoops.count do
								(
									-- Enforce distinct source owners so an object never bridges to itself
									if postOwners[j] > 0 and postOwners[i] != postOwners[j] then
									(
										local pairKey = makeOwnerPairKey postOwners[i] postOwners[j]
										-- Skip pairs already bridged in an earlier pass
										if findItem bridgedPairs pairKey == 0 then
										(
											local d = distance postCenters[i] postCenters[j]
											-- Use user Max Loop Gap or auto-compute threshold from loop radii
											local allowedGap = if spnMaxGap.value > 0.0 then spnMaxGap.value else (amax 200.0 ((postRadii[i] + postRadii[j]) * 3.5))
											if d <= allowedGap and d < minDist then
											(
												minDist = d
												bestA = i
												bestB = j
											)
										)
									)
								)
							)
						)

						-- Stop when no eligible loop pair remains
						if bestA == 0 or bestB == 0 then exit

						-- Bridge the winning pair with pipe-elbow bending
						local okBridge = bridgeLoopPair targetPoly postLoops[bestA] postLoops[bestB] spnBridgeSegs.value bendDeg:spnBendAngle.value bendDirDeg:spnBendDir.value weldThresh:spnWeldThresh.value
						if not okBridge then exit

						append bridgedPairs (makeOwnerPairKey postOwners[bestA] postOwners[bestB])
						totalBridged += 1
					)

					if totalBridged == 0 then
					(
						messageBox "No nearby cross-object open edge loop pairs found within the gap limit." title:"Closest Loop Bridger"
					)

					-- Keep resulting combined mesh selected and redraw viewports
					if isValidNode targetPoly then select targetPoly
					redrawViews()
				)
			)
		)
	)

	-- Display the floating rollout dialog
	createDialog openCylCombinedRollout
)
