/*==============================================================================
  Open Cylinder & Loop Bridger (Pipe Elbow Tool)
  Host: Autodesk 3ds Max (MAXScript)

  Overview:
    Provides a floating rollout with two sections for creating open-ended
    cylinders from selected geometry and bridging closest open edge loops
    across multiple pieces with a twist-free circular pipe arc:
      1. Open Cylinder Creator: Creates capless cylinders aligned to each
         selected geometry node's principal or local/primitive axis, with
         optional XForm reset / Editable_Poly conversion and side syncing.
      2. Closest Loop Bridger: Attaches selected geometry nodes into a single
         Editable_Poly, tracks pre-attach loop centers and source object IDs,
         and iteratively bridges closest cross-object open loops along a
         twist-free circular pipe arc with parallel-transported frames,
         automatic gap limit, safe welding, and single-step undo.
==============================================================================*/

(
	try (destroyDialog openCylCombinedRollout) catch ()

	-- Safely normalizes a vector `v`; returns `fallback` when length <= `eps`
	fn oclbSafeNorm v fallback eps:1e-8 =
	(
		local ln = length v
		if ln <= eps then return fallback
		v / ln
	)

	-- Checks whether a scene node is a valid primitive Cylinder
	fn isCylinderPrim obj =
	(
		obj != undefined and isValidNode obj and (classOf obj.baseObject == Cylinder)
	)

	-- Converts node to Editable_Poly and deletes cap faces whose normals align with local Z
	fn removeCylinderCaps polyObj =
	(
		convertTo polyObj Editable_Poly
		local capFaces = #()
		local numFaces = polyOp.getNumFaces polyObj

		for f = 1 to numFaces do
		(
			local fnorm = polyOp.getFaceNormal polyObj f
			if abs(dot fnorm [0, 0, 1]) > 0.999 then
			(
				append capFaces f
			)
		)

		if capFaces.count > 0 then
		(
			polyOp.deleteFaces polyObj capFaces delIsoVerts:true
		)
		true
	)

	-- Analyzes geometry in world space and returns #(centerPos, zAxis, xAxis, yAxis, height, radius)
	fn analyzeCenterline obj usePrincipalAxis =
	(
		local tempMesh = snapshotAsMesh obj
		local vCount = tempMesh.numverts
		local centerPos = obj.center
		local zAxis = oclbSafeNorm obj.transform.row3 [0, 0, 1]

		if isCylinderPrim obj and not usePrincipalAxis then
		(
			zAxis = oclbSafeNorm obj.transform.row3 [0, 0, 1]
			centerPos = ([0, 0, obj.baseObject.height * 0.5]) * obj.transform
		)
		else if vCount >= 3 and usePrincipalAxis then
		(
			-- Compute vertex centroid
			local meanPt = [0, 0, 0]
			for v = 1 to vCount do meanPt += (getVert tempMesh v)
			meanPt /= vCount

			-- Accumulate covariance entries around centroid
			local xx = 0.0; local yy = 0.0; local zz = 0.0
			local xy = 0.0; local xz = 0.0; local yz = 0.0
			for v = 1 to vCount do
			(
				local d = (getVert tempMesh v) - meanPt
				xx += d.x * d.x; yy += d.y * d.y; zz += d.z * d.z
				xy += d.x * d.y; xz += d.x * d.z; yz += d.y * d.z
			)

			-- Power iteration to estimate principal axis (largest variance direction)
			local covScale = amax 1e-12 ((abs xx) + (abs yy) + (abs zz))
			local vec = oclbSafeNorm [0.37, 0.58, 0.72] [0, 0, 1] eps:1e-9
			for i = 1 to 40 do
			(
				local nx = (xx * vec.x + xy * vec.y + xz * vec.z) / covScale
				local ny = (xy * vec.x + yy * vec.y + yz * vec.z) / covScale
				local nz = (xz * vec.x + yz * vec.y + zz * vec.z) / covScale
				local cand = [nx, ny, nz]
				if length cand > 1e-9 then vec = oclbSafeNorm cand vec eps:1e-9
			)

			if length vec > 1e-6 then
			(
				zAxis = oclbSafeNorm vec zAxis eps:1e-9
				centerPos = meanPt
			)
		)

		-- Build right-handed orthonormal frame around zAxis
		local refVec = if abs(dot zAxis [0, 0, 1]) < 0.92 then [0, 0, 1] else [1, 0, 0]
		local xAxis = oclbSafeNorm (cross refVec zAxis) [1, 0, 0] eps:1e-9
		local yAxis = oclbSafeNorm (cross zAxis xAxis) [0, 1, 0] eps:1e-9

		local hgt = 0.02
		local rad = 0.01

		if isCylinderPrim obj and not usePrincipalAxis then
		(
			hgt = amax 1e-5 (abs (obj.baseObject.height * obj.scale.z))
			rad = amax 1e-5 (abs (obj.baseObject.radius * 0.5 * (abs obj.scale.x + abs obj.scale.y)))
		)
		else if vCount > 0 then
		(
			local minZ = 1e30; local maxZ = -1e30
			local maxRadialSq = 0.0

			for v = 1 to vCount do
			(
				local rel = (getVert tempMesh v) - centerPos
				local pz = dot rel zAxis
				local px = dot rel xAxis
				local py = dot rel yAxis

				if pz < minZ then minZ = pz
				if pz > maxZ then maxZ = pz

				local rSq = px * px + py * py
				if rSq > maxRadialSq then maxRadialSq = rSq
			)

			hgt = amax 1e-5 (maxZ - minZ)
			rad = amax 1e-5 (sqrt maxRadialSq)
		)

		delete tempMesh
		#(centerPos, zAxis, xAxis, yAxis, hgt, rad)
	)

	-- Extracts connected open edge loops (each with >= 3 edges) from an Editable_Poly
	fn getOpenEdgeLoops polyObj =
	(
		local loops = #()
		if not isValidNode polyObj then return loops

		local openEdgeBits = polyOp.getOpenEdges polyObj
		local remaining = openEdgeBits as array

		while remaining.count > 0 do
		(
			local loopEdges = #()
			local stack = #(remaining[1])
			deleteItem remaining 1

			while stack.count > 0 do
			(
				local e = stack[stack.count]
				deleteItem stack stack.count
				append loopEdges e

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

			if loopEdges.count >= 3 then
			(
				append loops loopEdges
			)
		)

		loops
	)

	-- Returns average world-space position of all vertices on an edge loop
	fn getLoopCenter polyObj edgeArr =
	(
		if not isValidNode polyObj or edgeArr.count == 0 then return [0, 0, 0]
		local vBits = polyOp.getVertsUsingEdge polyObj (edgeArr as bitArray)
		local vArr = vBits as array
		if vArr.count == 0 then return [0, 0, 0]
		local sumPt = [0, 0, 0]
		for v in vArr do sumPt += (polyOp.getVert polyObj v)
		sumPt / vArr.count
	)

	-- Returns maximum vertex distance from `centerPt` on an edge loop
	fn getLoopRadius polyObj edgeArr centerPt =
	(
		if not isValidNode polyObj or edgeArr.count == 0 then return 1e-4
		local vBits = polyOp.getVertsUsingEdge polyObj (edgeArr as bitArray)
		local vArr = vBits as array
		if vArr.count == 0 then return 1e-4
		local maxD = 0.0
		for v in vArr do
		(
			local d = distance (polyOp.getVert polyObj v) centerPt
			if d > maxD then maxD = d
		)
		amax 1e-6 maxD
	)

	-- Estimates unit vector pointing outward along the open end of the pipe loop
	fn getLoopOutwardDir polyObj edgeArr centerPt loopRad:1.0 =
	(
		local fBits = polyOp.getFacesUsingEdge polyObj (edgeArr as bitArray)
		local fArr = fBits as array
		if fArr.count == 0 then return [0, 0, 1]

		local fSum = [0, 0, 0]
		for f in fArr do fSum += (polyOp.getFaceCenter polyObj f)
		local fCenter = fSum / fArr.count
		local away = centerPt - fCenter
		local eps = amax 1e-9 (loopRad * 1e-5)
		oclbSafeNorm away [0, 0, 1] eps:eps
	)

	-- Orders vertices sequentially around a closed edge loop
	fn getOrderedLoopVerts polyObj edgeArr =
	(
		local ordered = #()
		if not isValidNode polyObj or edgeArr.count == 0 then return ordered

		local unused = for e in edgeArr collect e
		local firstEV = polyOp.getEdgeVerts polyObj unused[1]
		deleteItem unused 1

		append ordered firstEV[1]
		append ordered firstEV[2]
		local progressed = true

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

		if ordered.count > 1 and ordered[ordered.count] == ordered[1] then
		(
			deleteItem ordered ordered.count
		)

		ordered
	)

	-- Resamples an ordered vertex loop to `targetCount` vertices
	fn sampleOrderedLoopVerts polyObj orderedVerts targetCount =
	(
		local m = orderedVerts.count
		local outVerts = #()
		if not isValidNode polyObj or m == 0 or targetCount < 3 then return outVerts

		for i = 0 to (targetCount - 1) do
		(
			local fIdx = ((i as float) * (m as float)) / (targetCount as float)
			local idx0 = ((mod ((floor fIdx) as integer) m) + 1)
			append outVerts orderedVerts[idx0]
		)
		outVerts
	)

	-- Rotates vector `v` around unit axis `ax` by `angleDeg` (degrees) using Rodrigues' formula
	fn rotateAroundAxis v ax angleDeg =
	(
		local c = cos angleDeg
		local s = sin angleDeg
		(v * c) + ((cross ax v) * s) + (ax * ((dot ax v) * (1.0 - c)))
	)

	-- Parallel-transports unit or general vector `v` from `tFrom` to `tTo`
	fn parallelTransport v tFrom tTo =
	(
		local rotAxis = cross tFrom tTo
		local axLen = length rotAxis
		if axLen <= 1e-8 then
		(
			if (dot tFrom tTo) < -0.9999 then return (-v)
			return v
		)
		local ax = rotAxis / axLen
		local ang = acos (amax -1.0 (amin 1.0 (dot tFrom tTo)))
		rotateAroundAxis v ax ang
	)

	-- Evaluates a circular-arc pipe centerline point and unit tangent at t in [0, 1]
	-- from cA to cB, bowing outward toward the outer side of the bend.
	-- Returns #(centerPt, tangentDir)
	fn evalCircularArcPoint cA cB t bendDeg bendDirDeg outA outB scaleRef:1.0 =
	(
		local spanVec = cB - cA
		local chordLen = length spanVec
		local eps = amax 1e-9 (scaleRef * 1e-5)

		if chordLen <= eps then
		(
			return #((cA + (spanVec * t)), (oclbSafeNorm outA [0, 1, 0] eps:1e-9))
		)

		local chordDir = oclbSafeNorm spanVec [1, 0, 0] eps:eps

		-- Compute perpendicular hint in the plane of the two pipe outward directions
		local dirRef = outA + outB
		if length dirRef <= eps then dirRef = outA
		local perp = dirRef - (chordDir * (dot dirRef chordDir))
		if length perp <= eps then
		(
			local candZ = [0, 0, 1] - (chordDir * chordDir.z)
			local candX = [1, 0, 0] - (chordDir * chordDir.x)
			perp = if (length candZ) >= (length candX) then candZ else candX
		)

		local baseNormal = oclbSafeNorm perp [0, 1, 0] eps:1e-9
		local sideDir = oclbSafeNorm (cross chordDir baseNormal) [0, 0, 1] eps:1e-9

		-- Orient baseNormal toward the outer side of the bend (away from inside corner)
		local outerHint = (outA + outB) - (chordDir * (dot (outA + outB) chordDir))
		if length outerHint > eps and (dot baseNormal outerHint) < 0.0 then
		(
			baseNormal = -baseNormal
			sideDir = -sideDir
		)

		-- In-plane bow direction where the circular arc curves, rolled by bendDirDeg
		local arcOutDir = oclbSafeNorm ((baseNormal * (cos bendDirDeg)) + (sideDir * (sin bendDirDeg))) baseNormal eps:1e-9

		if abs bendDeg <= 0.01 then
		(
			return #((cA + (spanVec * t)), chordDir)
		)

		-- Circular arc from cA (theta = -halfSweep) to cB (theta = +halfSweep)
		local sweepDeg = amax -160.0 (amin 160.0 bendDeg)
		local halfSweep = sweepDeg * 0.5
		local sinHalf = sin halfSweep
		if abs sinHalf <= 1e-4 then
		(
			return #((cA + (spanVec * t)), chordDir)
		)

		local cosHalf = cos halfSweep
		local arcRadius = (chordLen * 0.5) / sinHalf
		local theta = sweepDeg * (t - 0.5)

		local uVal = (chordLen * 0.5) + (arcRadius * (sin theta))
		local vVal = arcRadius * ((cos theta) - cosHalf)
		local pt = cA + (chordDir * uVal) + (arcOutDir * vVal)

		-- Analytical tangent along the circular arc
		local dUdTh = arcRadius * (cos theta)
		local dVdTh = -arcRadius * (sin theta)
		local rawTan = (chordDir * dUdTh) + (arcOutDir * dVdTh)
		if sweepDeg < 0.0 then rawTan = -rawTan
		local tanDir = oclbSafeNorm rawTan chordDir eps:1e-9

		#(pt, tanDir)
	)

	-- Builds an initial orthonormal cross-section frame (uAxis, vAxis) perpendicular to `tangentDir`
	fn initSectionFrame tangentDir =
	(
		local ax = oclbSafeNorm tangentDir [0, 1, 0] eps:1e-9
		local refVec = if abs(dot ax [0, 0, 1]) < 0.92 then [0, 0, 1] else [1, 0, 0]
		local uAx = oclbSafeNorm (cross refVec ax) [1, 0, 0] eps:1e-9
		local vAx = oclbSafeNorm (cross ax uAx) [0, 0, 1] eps:1e-9
		#(uAx, vAx)
	)

	-- Bridges two open edge loops along a twist-free circular pipe arc with safe welding
	fn bridgeLoopPair polyObj loopA loopB segs bendDeg:90.0 bendDirDeg:0.0 weldThresh:0.001 =
	(
		if not isValidNode polyObj then return false
		local rawA = getOrderedLoopVerts polyObj loopA
		local rawB = getOrderedLoopVerts polyObj loopB
		if rawA.count < 3 or rawB.count < 3 then return false

		local n = amax rawA.count rawB.count
		local ringA = sampleOrderedLoopVerts polyObj rawA n
		local ringB = sampleOrderedLoopVerts polyObj rawB n
		if ringA.count != n or ringB.count != n then return false

		local cA = getLoopCenter polyObj loopA
		local cB = getLoopCenter polyObj loopB
		local radA = getLoopRadius polyObj loopA cA
		local radB = getLoopRadius polyObj loopB cB
		local outA = getLoopOutwardDir polyObj loopA cA loopRad:radA
		local outB = getLoopOutwardDir polyObj loopB cB loopRad:radB

		-- Compute minimum ring edge length to cap weld threshold safely
		local minEdgeLen = 1e30
		for k = 1 to n do
		(
			local kNext = (mod k n) + 1
			local ea = distance (polyOp.getVert polyObj ringA[k]) (polyOp.getVert polyObj ringA[kNext])
			local eb = distance (polyOp.getVert polyObj ringB[k]) (polyOp.getVert polyObj ringB[kNext])
			if ea > 1e-9 and ea < minEdgeLen then minEdgeLen = ea
			if eb > 1e-9 and eb < minEdgeLen then minEdgeLen = eb
		)
		if minEdgeLen > 1e20 then
		(
			minEdgeLen = amax 1e-6 ((amin radA radB) * 0.25)
		)

		local centerDist = distance cA cB
		local scaleRef = amax 1e-6 (amin radA (amin radB centerDist))

		-- Flip loop B winding if opposite to loop A
		local dirDot = 0.0
		for k = 1 to n do
		(
			local kNext = (mod k n) + 1
			local vA = (polyOp.getVert polyObj ringA[kNext]) - (polyOp.getVert polyObj ringA[k])
			local vB = (polyOp.getVert polyObj ringB[kNext]) - (polyOp.getVert polyObj ringB[k])
			dirDot += dot vA vB
		)

		if dirDot < 0.0 then
		(
			local revB = #(ringB[1])
			for i = n to 2 by -1 do append revB ringB[i]
			ringB = revB
		)

		-- Find cyclic vertex shift on ringB that minimizes total paired vertex distance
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

		local alignedB = #()
		for k = 1 to n do
		(
			local idxB = (mod ((k - 1 + bestShift) as integer) n) + 1
			append alignedB ringB[idxB]
		)

		-- Initialize orthonormal frame at start of arc and parallel-transport it to end of arc
		local startInfo = evalCircularArcPoint cA cB 0.0 bendDeg bendDirDeg outA outB scaleRef:scaleRef
		local prevTan = startInfo[2]
		local initFrame = initSectionFrame prevTan
		local uCur = initFrame[1]
		local vCur = initFrame[2]

		-- Measure start ring coordinates in initial frame (uCur, vCur)
		local locUA = #(); local locVA = #()
		for k = 1 to n do
		(
			local ra = (polyOp.getVert polyObj ringA[k]) - cA
			append locUA (dot ra uCur)
			append locVA (dot ra vCur)
		)

		-- Transport frame to t = 1.0 to measure end ring coordinates in matching frame
		local steps = amax 1 segs
		local uEnd = uCur
		local vEnd = vCur
		local tPrev = prevTan
		for s = 1 to steps do
		(
			local tEndStep = (s as float) / (steps as float)
			local infoEndStep = evalCircularArcPoint cA cB tEndStep bendDeg bendDirDeg outA outB scaleRef:scaleRef
			local tanStep = infoEndStep[2]
			uEnd = oclbSafeNorm (parallelTransport uEnd tPrev tanStep) uEnd eps:1e-9
			vEnd = oclbSafeNorm (cross tanStep uEnd) vEnd eps:1e-9
			uEnd = oclbSafeNorm (cross vEnd tanStep) uEnd eps:1e-9
			tPrev = tanStep
		)

		local locUB = #(); local locVB = #()
		for k = 1 to n do
		(
			local rb = (polyOp.getVert polyObj alignedB[k]) - cB
			append locUB (dot rb uEnd)
			append locVB (dot rb vEnd)
		)

		-- Sweep rings along arc using incremental parallel transport (zero twist)
		uCur = initFrame[1]
		vCur = initFrame[2]
		prevTan = startInfo[2]

		local rings = #(ringA)
		local newBridgeVerts = #{}

		for s = 1 to (steps - 1) do
		(
			local t = (s as float) / (steps as float)
			local arcInfo = evalCircularArcPoint cA cB t bendDeg bendDirDeg outA outB scaleRef:scaleRef
			local cPt = arcInfo[1]
			local curTan = arcInfo[2]

			uCur = oclbSafeNorm (parallelTransport uCur prevTan curTan) uCur eps:1e-9
			vCur = oclbSafeNorm (cross curTan uCur) vCur eps:1e-9
			uCur = oclbSafeNorm (cross vCur curTan) uCur eps:1e-9
			prevTan = curTan

			local w = t * t * (3.0 - 2.0 * t)
			local midRing = #()
			for k = 1 to n do
			(
				local lu = (locUA[k] * (1.0 - w)) + (locUB[k] * w)
				local lv = (locVA[k] * (1.0 - w)) + (locVB[k] * w)
				local ringPt = cPt + (uCur * lu) + (vCur * lv)

				local nv = polyOp.createVert polyObj ringPt
				if classOf nv == Integer then
				(
					append midRing nv
					newBridgeVerts[nv] = true
				)
			)
			append rings midRing
		)
		append rings alignedB

		-- Build quad strips between consecutive rings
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
					try (fIdx = polyOp.createPolygon polyObj #(r0[k], r0[kNext], r1[kNext])) catch ()
				)
				if classOf fIdx == Integer then append addedFaces fIdx
			)
		)

		-- Weld new bridge vertices safely without collapsing small rings
		local safeWeld = amin weldThresh (minEdgeLen * 0.25)
		if safeWeld > 0.0 and not newBridgeVerts.isEmpty then
		(
			try (polyOp.weldVertsByThreshold polyObj newBridgeVerts safeWeld) catch ()
		)

		update polyObj
		addedFaces.count > 0
	)

	-- Classifies remaining open edge loops after attach by nearest pre-attach loop owner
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

	-- Builds canonical undirected pair key for two owner IDs
	fn makeOwnerPairKey ownerA ownerB =
	(
		if ownerA < ownerB then ((ownerA as string) + "-" + (ownerB as string))
		else ((ownerB as string) + "-" + (ownerA as string))
	)

	rollout openCylCombinedRollout "Open Cylinder & Loop Bridger" width:260 height:350
	(
		group "1. Open Cylinder Creator"
		(
			spinner spnSides "Sides (Radial):" range:[3, 500, 24] type:#integer fieldWidth:60
			checkbox chkPrincipalAxis "Detect Tilted Mesh Axis" checked:true
			checkbox chkBakeXForm "Reset XForm & Convert to Poly" checked:false
			checkbox chkSyncSource "Match Source Sides" checked:true
			button btnCreate "Create Open Cylinders" width:215 height:30
		)

		group "2. Closest Loop Bridger"
		(
			spinner spnBridgeSegs "Bridge Segments:" range:[1, 64, 20] type:#integer fieldWidth:60
			spinner spnBendAngle "Bend Angle (deg):" range:[-160.0, 160.0, 90.0] scale:1.0 fieldWidth:60
			spinner spnBendDir "Bend Direction (deg):" range:[-180.0, 180.0, 0.0] scale:1.0 fieldWidth:60
			spinner spnWeldThresh "Weld Threshold:" range:[0.0, 1.0, 0.001] scale:0.001 fieldWidth:60
			button btnBridge "Attach & Bridge Closest Loops" width:215 height:30
		)

		-- Syncs radial side count from first selected Cylinder primitive when enabled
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

		on openCylCombinedRollout open do syncFromSelection()
		on chkSyncSource changed state do if state then syncFromSelection()

		on btnCreate pressed do
		(
			local selSnapshot = for o in selection as array where isValidNode o and (superClassOf o == GeometryClass) collect o
			if selSnapshot.count == 0 then
			(
				messageBox "Please select one or more valid geometry objects first." title:"Open Cylinder Creator"
				return undefined
			)

			undo "Batch Create Open Cylinders" on
			(
				local createdCyls = #()
				local skippedNames = #()

				for src in selSnapshot do
				(
					if not isValidNode src then continue
					try
					(
						local data = analyzeCenterline src chkPrincipalAxis.checked
						local centerPos = data[1]
						local zAxis = data[2]
						local xAxis = data[3]
						local yAxis = data[4]
						local hgt = data[5]
						local rad = data[6]

						local rotMat = matrix3 xAxis yAxis zAxis [0, 0, 0]
						local targetQuat = inverse (rotMat as quat)

						local openCyl = Cylinder \
							radius: rad \
							height: hgt \
							sides: spnSides.value \
							heightsegs: 1 \
							capsegs: 1 \
							name: (uniqueName (src.name + "_OpenCyl"))

						removeCylinderCaps openCyl
						openCyl.rotation = targetQuat
						openCyl.pos = centerPos - (zAxis * (hgt * 0.5))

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

				if skippedNames.count > 0 then
				(
					messageBox ("Skipped unsupported objects: " + (skippedNames as string)) title:"Open Cylinder Creator"
				)

				if createdCyls.count > 0 then
				(
					local validFinal = for o in createdCyls where isValidNode o collect o
					if validFinal.count > 0 then select validFinal
					redrawViews()
				)
			)
		)

		on btnBridge pressed do
		(
			local selObjs = for o in selection where isValidNode o and (superClassOf o == GeometryClass) collect o
			if selObjs.count < 2 then
			(
				messageBox "Select at least two open cylinder objects to bridge." title:"Closest Loop Bridger"
				return undefined
			)

			undo "Batch Attach & Bridge Loops" on
			(
				local preLoopCenters = #()
				local preLoopOwners = #()

				-- Record pre-attach open loop centers and source object ownership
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

				-- Attach all selected geometry nodes into targetPoly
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
					local bridgedPairs = #()
					local totalBridged = 0
					local maxPasses = selObjs.count * 4
					local passCount = 0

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
						local fallbackA = 0
						local fallbackB = 0
						local fallbackMinDist = 1e30

						for i = 1 to (postLoops.count - 1) do
						(
							if postOwners[i] > 0 then
							(
								for j = (i + 1) to postLoops.count do
								(
									if postOwners[j] > 0 and postOwners[i] != postOwners[j] then
									(
										local pairKey = makeOwnerPairKey postOwners[i] postOwners[j]
										if findItem bridgedPairs pairKey == 0 then
										(
											local d = distance postCenters[i] postCenters[j]
											if d < fallbackMinDist then
											(
												fallbackMinDist = d
												fallbackA = i
												fallbackB = j
											)

											-- Automatic gap limit scaled to both loops' radii
											local autoGap = amax 1e-2 ((postRadii[i] + postRadii[j]) * 12.0)
											if d <= autoGap and d < minDist then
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

						if bestA == 0 or bestB == 0 then
						(
							bestA = fallbackA
							bestB = fallbackB
						)

						if bestA == 0 or bestB == 0 then exit

						local okBridge = bridgeLoopPair targetPoly postLoops[bestA] postLoops[bestB] spnBridgeSegs.value bendDeg:spnBendAngle.value bendDirDeg:spnBendDir.value weldThresh:spnWeldThresh.value
						if not okBridge then exit

						append bridgedPairs (makeOwnerPairKey postOwners[bestA] postOwners[bestB])
						totalBridged += 1
					)

					if totalBridged == 0 then
					(
						messageBox "Could not bridge any cross-object open edge loop pairs." title:"Closest Loop Bridger"
					)

					if isValidNode targetPoly then select targetPoly
					redrawViews()
				)
			)
		)
	)

	createDialog openCylCombinedRollout
)
