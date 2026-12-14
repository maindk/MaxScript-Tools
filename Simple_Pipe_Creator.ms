(
	-- =========================================================================
	-- STEP 1: CLEANUP EXISTING DIALOGS & CALLBACKS
	-- Closes any previously open instances and removes stale selection callbacks.
	-- =========================================================================
	global mainDialogUI
	global cylCurveDialog
	global rlOpenCylAutoMatch
	try (destroyDialog mainDialogUI) catch()
	try (destroyDialog cylCurveDialog) catch()
	try (destroyDialog rlOpenCylAutoMatch) catch()
	try (callbacks.removeScripts id:#cylCurveLiveSelectionCB) catch()

	-- =========================================================================
	-- STEP 2: MESH & AXIS ANALYSIS HELPERS
	-- Extracts world-space vertices, finds centroids, estimates principal axes,
	-- and locates the two end-loop / end-cap center points along each cylinder.
	-- =========================================================================

	/*
	 * getWorldVerts obj
	 *   Snapshots `obj` to a temporary TriMesh in world coordinates, copies all
	 *   vertex positions into an array, deletes the temporary mesh, and returns
	 *   the array of Point3 world positions.
	 */
	fn getWorldVerts obj =
	(
		local tm = snapshotAsMesh obj
		local n = tm.numVerts
		local verts = #()
		for i = 1 to n do append verts (getVert tm i)
		delete tm
		verts
	)

	/*
	 * computeCentroid pts
	 *   Computes the arithmetic average (centroid) of an array of Point3 positions.
	 *   Returns [0, 0, 0] if `pts` is empty.
	 */
	fn computeCentroid pts =
	(
		if pts.count == 0 then return [0, 0, 0]
		local sum = [0, 0, 0]
		for p in pts do sum += p
		sum / (pts.count as float)
	)

	/*
	 * getPrincipalAxis pts center
	 *   Builds the 3x3 covariance matrix of `pts` relative to `center` and runs
	 *   40 power-iteration steps to estimate the dominant unit axis vector.
	 */
	fn getPrincipalAxis pts center =
	(
		local cxx = 0.0, cxy = 0.0, cxz = 0.0
		local cyy = 0.0, cyz = 0.0, czz = 0.0

		for p in pts do
		(
			local d = p - center
			cxx += d.x * d.x
			cxy += d.x * d.y
			cxz += d.x * d.z
			cyy += d.y * d.y
			cyz += d.y * d.z
			czz += d.z * d.z
		)

		local invN = 1.0 / (pts.count as float)
		cxx *= invN; cxy *= invN; cxz *= invN
		cyy *= invN; cyz *= invN; czz *= invN

		local v = normalize [1.0, 0.37, 0.71]
		for iter = 1 to 40 do
		(
			local nx = cxx * v.x + cxy * v.y + cxz * v.z
			local ny = cxy * v.x + cyy * v.y + cyz * v.z
			local nz = cxz * v.x + cyz * v.y + czz * v.z
			local nv = [nx, ny, nz]
			local len = length nv
			if len > 1e-9 then v = nv / len
		)
		v
	)

	/*
	 * getEndLoopCenters obj
	 *   Finds the two end-cap / open-edge loop center points for a cylinder or
	 *   cylindrical mesh. Uses local Z height endpoints for primitive `Cylinder`
	 *   nodes, or open border vertices (when >= 4) / world vertices projected along
	 *   a rough axis into opposite end slices for editable meshes. Returns #(centerA, centerB)
	 *   or `undefined` if degenerate.
	 */
	fn getEndLoopCenters obj =
	(
		if (classOf obj == Cylinder) then
		(
			local h = obj.height
			local pStart = in coordsys obj [0, 0, 0]
			local pEnd   = in coordsys obj [0, 0, h]
			return #(pStart, pEnd)
		)

		local verts = getWorldVerts obj
		if verts.count < 2 then return undefined

		local loopVerts = #()
		if (classOf obj == Editable_Poly) then
		(
			local openEdges = polyOp.getOpenEdges obj
			if not openEdges.isEmpty then
			(
				local vBit = polyOp.getVertsUsingEdge obj openEdges
				for vIdx in vBit do append loopVerts (polyOp.getVert obj vIdx)
			)
		)

		local refPt = computeCentroid verts
		local seedPt = verts[1]
		local maxDist = 0.0
		for p in verts do
		(
			local d = distance refPt p
			if d > maxDist then
			(
				maxDist = d
				seedPt = p
			)
		)
		local roughAxis = if maxDist > 1e-6 then normalize (seedPt - refPt) else [0, 0, 1]

		local samplePts = if loopVerts.count >= 4 then loopVerts else verts

		local minProj = 1e30
		local maxProj = -1e30
		for p in samplePts do
		(
			local proj = dot (p - refPt) roughAxis
			if proj < minProj then minProj = proj
			if proj > maxProj then maxProj = proj
		)

		local span = maxProj - minProj
		if span <= 1e-6 then return undefined

		local band = amax #(span * 0.08, 1e-4)
		local sumA = [0, 0, 0], cntA = 0
		local sumB = [0, 0, 0], cntB = 0

		for p in samplePts do
		(
			local proj = dot (p - refPt) roughAxis
			if (proj - minProj) <= band then ( sumA += p; cntA += 1 )
			if (maxProj - proj) <= band then ( sumB += p; cntB += 1 )
		)

		if cntA == 0 or cntB == 0 then return undefined

		local centerA = sumA / (cntA as float)
		local centerB = sumB / (cntB as float)

		if (distance centerA centerB) <= 1e-6 then return undefined
		#(centerA, centerB)
	)

	/*
	 * makeAxisAlignedMatrix center axisVec
	 *   Constructs a world-space `matrix3` positioned at `center` whose local Z
	 *   axis aligns with `normalize axisVec`, with orthonormal X and Y axes.
	 */
	fn makeAxisAlignedMatrix center axisVec =
	(
		local zDir = normalize axisVec
		local refDir = if (abs (dot zDir [0, 0, 1])) < 0.95 then [0, 0, 1] else [1, 0, 0]
		local xDir = normalize (cross refDir zDir)
		local yDir = normalize (cross zDir xDir)

		matrix3 xDir yDir zDir center
	)

	/*
	 * getCylinderEdgeLoopEnds obj
	 *   Returns the two cylinder end points #(p1, p2) in world space: exact local
	 *   Z endpoints for `Cylinder` objects, or projected min/max end centroids
	 *   along the principal axis for mesh/poly objects.
	 */
	fn getCylinderEdgeLoopEnds obj =
	(
		if (classOf obj == Cylinder) then
		(
			local h = obj.height
			local pStart = in coordsys obj [0, 0, 0]
			local pEnd   = in coordsys obj [0, 0, h]
			return #(pStart, pEnd)
		)

		local verts = getWorldVerts obj
		if verts.count < 2 then return #(obj.pos, obj.pos + [0, 0, 10])

		local center = computeCentroid verts
		local axis = getPrincipalAxis verts center

		local loopVerts = #()
		if (classOf obj == Editable_Poly) then
		(
			local openEdges = polyOp.getOpenEdges obj
			if not openEdges.isEmpty then
			(
				local vBit = polyOp.getVertsUsingEdge obj openEdges
				for vIdx in vBit do append loopVerts (polyOp.getVert obj vIdx)
			)
		)

		local samplePts = if loopVerts.count >= 4 then loopVerts else verts

		local minProj = 1e30, maxProj = -1e30
		for p in samplePts do
		(
			local proj = dot (p - center) axis
			if proj < minProj then minProj = proj
			if proj > maxProj then maxProj = proj
		)

		local span = maxProj - minProj
		local band = amax #(span * 0.05, 1e-4)

		local sumStart = [0, 0, 0], cntStart = 0
		local sumEnd   = [0, 0, 0], cntEnd   = 0

		for p in samplePts do
		(
			local proj = dot (p - center) axis
			if (proj - minProj) <= band then ( sumStart += p; cntStart += 1 )
			if (maxProj - proj) <= band then ( sumEnd   += p; cntEnd   += 1 )
		)

		local rawStart = if cntStart > 0 then (sumStart / (cntStart as float)) else (center + axis * minProj)
		local rawEnd   = if cntEnd   > 0 then (sumEnd   / (cntEnd   as float)) else (center + axis * maxProj)

		local base = center + axis * minProj
		local p1 = base + axis * (dot (rawStart - base) axis)
		local p2 = base + axis * (dot (rawEnd   - base) axis)

		#(p1, p2)
	)

	-- =========================================================================
	-- STEP 3: CROSS-SECTION MATCHING & SPLINE RENDERING
	-- Reads thickness, radial side count, and base angle from the source pipe,
	-- applies angleOffset, and configures renderable spline properties.
	-- =========================================================================

	/*
	 * getPipeRenderingProps obj
	 *   Extracts #(thickness, sidesCount, baseAngleDeg) from `obj` (either a
	 *   primitive `Cylinder` or a mesh/poly cylinder) so a renderable spline can
	 *   match its diameter, facet count, and twist angle.
	 */
	fn getPipeRenderingProps obj =
	(
		if (classOf obj == Cylinder) then
		(
			local thick = if isProperty obj #radius then (obj.radius * 2.0) else 0.2
			local sCount = if isProperty obj #sides then (amax #(3, obj.sides)) else 12
			local p0 = in coordsys obj [0, 0, 0]
			local p1 = in coordsys obj [0, 0, obj.height]
			local ax = normalize (p1 - p0)
			local refDir = if (abs (dot ax [1, 0, 0])) < 0.9 then [1, 0, 0] else [0, 1, 0]
			local uAxis = normalize (cross refDir ax)
			local vAxis = normalize (cross ax uAxis)
			local edgePt = in coordsys obj [obj.radius, 0, 0]
			local radVec = edgePt - p0
			radVec -= ax * (dot radVec ax)
			local angDeg = atan2 (dot radVec vAxis) (dot radVec uAxis)
			return #(thick, sCount, angDeg)
		)

		local verts = getWorldVerts obj
		if verts.count < 3 then return #(0.2, 12, 0.0)

		local center = computeCentroid verts
		local axis = getPrincipalAxis verts center

		local loopVerts = #()
		if (classOf obj == Editable_Poly) then
		(
			local openEdges = polyOp.getOpenEdges obj
			if not openEdges.isEmpty then
			(
				local vBit = polyOp.getVertsUsingEdge obj openEdges
				for vIdx in vBit do append loopVerts (polyOp.getVert obj vIdx)
			)
		)

		local minProj = 1e30, maxProj = -1e30
		for p in verts do
		(
			local proj = dot (p - center) axis
			if proj < minProj then minProj = proj
			if proj > maxProj then maxProj = proj
		)

		local span = maxProj - minProj
		local band = amax #(span * 0.05, 1e-4)

		local sumR = 0.0, cntR = 0
		local endPts = #()

		for p in verts do
		(
			local d = p - center
			local proj = dot d axis
			local axial = d - axis * proj
			local rLen = length axial
			sumR += rLen
			cntR += 1

			if (maxProj - proj) <= band and rLen > 1e-5 then
			(
				append endPts p
			)
		)

		local avgRadius = if cntR > 0 then (sumR / (cntR as float)) else 0.1
		local thick = amax #(0.01, avgRadius * 2.0)

		local ringPts = if loopVerts.count >= 3 then loopVerts else endPts
		local ringCenter = if ringPts.count > 0 then (computeCentroid ringPts) else center

		local refDir = if (abs (dot axis [1, 0, 0])) < 0.9 then [1, 0, 0] else [0, 1, 0]
		local uAxis = normalize (cross refDir axis)
		local vAxis = normalize (cross axis uAxis)

		local angles = #()
		local firstRadial = undefined

		for p in ringPts do
		(
			local d = p - ringCenter
			local radVec = d - axis * (dot d axis)
			if (length radVec) > 1e-5 then
			(
				if firstRadial == undefined then firstRadial = radVec
				local aDeg = atan2 (dot radVec vAxis) (dot radVec uAxis)
				if aDeg < 0.0 then aDeg += 360.0

				local isDup = false
				for existing in angles do
				(
					if (abs (existing - aDeg)) < 1.5 then ( isDup = true; exit )
				)
				if not isDup then append angles aDeg
			)
		)

		local sCount = if angles.count >= 3 then angles.count else 12
		local angDeg = 0.0
		if firstRadial != undefined then
		(
			angDeg = atan2 (dot firstRadial vAxis) (dot firstRadial uAxis)
		)

		#(thick, sCount, angDeg)
	)

	/*
	 * applyPipeRenderingToCurve sp sourceObj angleOffset:0.0
	 *   Enables viewport/renderer spline mesh generation on `sp` using
	 *   thickness, sides, and angle derived from `sourceObj` plus `angleOffset`,
	 *   then calls `updateShape sp`. Returns `true` on success or `false` if invalid.
	 */
	fn applyPipeRenderingToCurve sp sourceObj angleOffset:0.0 =
	(
		if not (isValidNode sp) or not (isValidNode sourceObj) then return false

		local props = getPipeRenderingProps sourceObj
		local thick = props[1]
		local sCount = props[2]
		local angDeg = props[3] + angleOffset

		try (if isProperty sp #render_renderable then sp.render_renderable = true) catch()
		try (if isProperty sp #render_displayRenderMesh then sp.render_displayRenderMesh = true) catch()
		try (if isProperty sp #render_viewport then sp.render_viewport = true) catch()
		try (if isProperty sp #render_useViewSettings then sp.render_useViewSettings = false) catch()
		try (if isProperty sp #render_mapcoords then sp.render_mapcoords = true) catch()
		try (if isProperty sp #render_cap then sp.render_cap = false) catch()
		try (if isProperty sp #render_thickness then sp.render_thickness = thick) catch()
		try (if isProperty sp #render_sides then sp.render_sides = sCount) catch()
		try (if isProperty sp #render_angle then sp.render_angle = angDeg) catch()

		updateShape sp
		true
	)

	-- =========================================================================
	-- STEP 4: OPEN-ENDED POLY CONVERSION & LINE GEOMETRY
	-- =========================================================================

	/*
	 * openEditablePolyEnds polyObj ptStart ptEnd
	 *   Deletes faces on an `Editable_Poly` whose face centers lie within a
	 *   tolerance of `ptStart` or `ptEnd` (removing end caps and isolating unused
	 *   vertices) so both ends remain hollow/open.
	 */
	fn openEditablePolyEnds polyObj ptStart ptEnd =
	(
		if not (isValidNode polyObj) or (classOf polyObj != Editable_Poly) then return false

		local numFaces = polyOp.getNumFaces polyObj
		if numFaces < 3 then return false

		local tol = amax #((distance ptStart ptEnd) * 0.02, 0.05)
		local toDelete = #()

		for f = 1 to numFaces do
		(
			local fCenter = polyOp.getFaceCenter polyObj f
			local dA = distance fCenter ptStart
			local dB = distance fCenter ptEnd
			if dA <= tol or dB <= tol then append toDelete f
		)

		if toDelete.count > 0 then
		(
			polyOp.deleteFaces polyObj toDelete delIsoVerts:true
		)
		true
	)

	/*
	 * closestPointsBetweenLines p1 p2 q1 q2
	 *   Computes the closest points on infinite line (p1 -> p2) and line
	 *   (q1 -> q2). Returns #(pt1, pt2, isParallel, t, s) where `pt1` is on
	 *   line 1 at parameter `t` and `pt2` is on line 2 at parameter `s`.
	 */
	fn closestPointsBetweenLines p1 p2 q1 q2 =
	(
		local d1 = p2 - p1
		local d2 = q2 - q1
		local r  = p1 - q1

		local a = dot d1 d1
		local e = dot d2 d2
		local f = dot d2 r

		local eps = 1e-9
		local pt1 = p1, pt2 = q1, isParallel = false, t = 0.0, s = 0.0

		if (a <= eps and e <= eps) then return #(p1, q1, false, 0.0, 0.0)

		if (a <= eps) then
		(
			s = f / e
			pt1 = p1
			pt2 = q1 + d2 * s
		)
		else
		(
			local c = dot d1 r
			if (e <= eps) then
			(
				t = -c / a
				pt1 = p1 + d1 * t
				pt2 = q1
			)
			else
			(
				local b = dot d1 d2
				local denom = a * e - b * b

				if (abs denom > eps) then t = (b * f - c * e) / denom
				else ( t = 0.0; isParallel = true )

				s = (b * t + f) / e
				if isParallel then s = f / e

				pt1 = p1 + d1 * t
				pt2 = q1 + d2 * s
			)
		)

		#(pt1, pt2, isParallel, t, s)
	)

	/*
	 * createLineSpline pts spName
	 *   Creates a two-knot straight line `SplineShape` named `spName` through
	 *   `pts[1]` and `pts[2]` and returns the spline node.
	 */
	fn createLineSpline pts spName =
	(
		local sp = splineShape name:spName
		addNewSpline sp
		addKnot sp 1 #corner #line pts[1]
		addKnot sp 1 #corner #line pts[2]
		updateShape sp
		sp
	)

	-- =========================================================================
	-- STEP 5: CURVE KNOT GENERATION
	-- =========================================================================

	/*
	 * populateCurveKnots sp endA axisDirA interPt endB axisDirB
	 *   pull:0.35 bendReach:0.28 curveLength:1.0 filletRad:0.0 filletLoops:3
	 *   Rebuilds spline 1 on `sp` with bezier knots connecting `endA` and `endB`
	 *   through a midpoint pulled toward `interPt` (with optional multi-knot
	 *   quadratic fillet rounding). Returns #(sp, adjEndA, adjEndB).
	 */
	fn populateCurveKnots sp endA axisDirA interPt endB axisDirB pull:0.35 bendReach:0.28 curveLength:1.0 filletRad:0.0 filletLoops:3 =
	(
		while (numSplines sp) > 0 do deleteSpline sp 1
		addNewSpline sp

		local dirA = normalize axisDirA
		if (dot dirA (interPt - endA)) < 0 then dirA = -dirA

		local dirB = normalize axisDirB
		if (dot dirB (interPt - endB)) < 0 then dirB = -dirB

		local adjEndA = endA + (interPt - endA) * (1.0 - (amin #(1.5, curveLength)))
		local adjEndB = endB + (interPt - endB) * (1.0 - (amin #(1.5, curveLength)))

		local chordMid = 0.5 * (adjEndA + adjEndB)
		local midKnot = chordMid + (interPt - chordMid) * pull

		local chordDir = normalize (adjEndB - adjEndA)
		local lenA = distance adjEndA midKnot
		local lenB = distance midKnot adjEndB

		local hLenA = lenA * bendReach
		local hLenB = lenB * bendReach
		local hLenMid = (amin #(lenA, lenB)) * bendReach

		addKnot sp 1 #bezier #curve adjEndA (adjEndA - dirA * hLenA) (adjEndA + dirA * hLenA)

		local maxFilletA = lenA * 0.45
		local maxFilletB = lenB * 0.45
		local fDist = amin #(filletRad, maxFilletA, maxFilletB)

		if fDist > 1e-4 then
		(
			local toA = normalize (adjEndA - midKnot)
			local toB = normalize (adjEndB - midKnot)

			local fPtA = midKnot + toA * fDist
			local fPtB = midKnot + toB * fDist
			local chordPt = 0.5 * (fPtA + fPtB)

			local bendBias = 0.35 + bendReach * 0.5
			local arcApex = chordPt + (midKnot - chordPt) * bendBias

			local loops = amax #(1, filletLoops)
			local arcPts = #()

			for i = 0 to loops do
			(
				local u = (i as float) / (loops as float)
				local invU = 1.0 - u
				local pt = (invU * invU) * fPtA + (2.0 * invU * u) * arcApex + (u * u) * fPtB
				append arcPts pt
			)

			local totalArcSpan = distance fPtA fPtB
			for i = 0 to loops do
			(
				local pt = arcPts[i + 1]
				local prevPt = if i > 0 then arcPts[i] else (fPtA - toA * (fDist * 0.5))
				local nextPt = if i < loops then arcPts[i + 2] else (fPtB - toB * (fDist * 0.5))
				local tanDir = normalize (nextPt - prevPt)
				if length tanDir < 1e-6 then tanDir = normalize (fPtB - fPtA)

				local segStep = if i < loops then (distance pt arcPts[i + 2]) else (distance arcPts[i] pt)
				local hScale = (0.42 + bendReach * 0.35)
				local hLen = amax #((segStep * hScale), (totalArcSpan / (loops as float)) * 0.25)

				addKnot sp 1 #bezier #curve pt (pt - tanDir * hLen) (pt + tanDir * hLen)
			)
		)
		else
		(
			addKnot sp 1 #bezier #curve midKnot (midKnot - chordDir * hLenMid) (midKnot + chordDir * hLenMid)
		)

		addKnot sp 1 #bezier #curve adjEndB (adjEndB + dirB * hLenB) (adjEndB - dirB * hLenB)

		if isProperty sp #steps then sp.steps = 0
		updateShape sp
		#(sp, adjEndA, adjEndB)
	)

	-- =========================================================================
	-- STEP 6: OPEN CYLINDER AUTO MATCH ROLLOUT
	-- =========================================================================
	rollout rlOpenCylAutoMatch "Open Cyl Match" width:260 height:260
	(
		spinner spnSides "Sides:" range:[3,128,24] type:#integer scale:4
		spinner spnScale "Scale:" range:[0.1,5.0,1.0] type:#float scale:0.05
		checkbox chkKeep "Keep Original" checked:true
		button btnCreate "Create Open Cylinders" width:230 height:32
		button btnSeparate "Separate Objects" width:230 height:28
		label lblMsg "Select object(s) and click Create."
		group "Cylinder Diameter & Facet Info"
		(
			label lblCylInfo "Select two objects to inspect diameter & facets." height:48
		)

		/*
		 * inspectSingleCylinderSummary obj labelPrefix
		 *   Returns a compact readout of `obj`'s detected radial side count and
		 *   outer diameter (`Dia`) in scene units.
		 */
		fn inspectSingleCylinderSummary obj labelPrefix =
		(
			if not (isValidNode obj) or not (canConvertTo obj TriMeshGeometry) then
			(
				return (labelPrefix + ": invalid mesh")
			)

			local props = getPipeRenderingProps obj
			local detectedSides = props[2]
			local detectedDiam = props[1]

			labelPrefix + " (" + obj.name + "): Dia " + (formattedPrint detectedDiam format:".3f") + " | " + (detectedSides as string) + " sides"
		)

		/*
		 * inspectSelectedCylindersInfo
		 *   Formats live diameter and side-count info at the bottom of the rollout
		 *   when two objects are selected.
		 */
		fn inspectSelectedCylindersInfo =
		(
			local sel = selection as array
			if sel.count == 2 then
			(
				local lineA = inspectSingleCylinderSummary sel[1] "Obj 1"
				local lineB = inspectSingleCylinderSummary sel[2] "Obj 2"
				return (lineA + "\n" + lineB)
			)
			else if sel.count == 1 then
			(
				return ((inspectSingleCylinderSummary sel[1] "Obj 1") + "\nSelect a 2nd object to compare both.")
			)
			else
			(
				return "Select two objects to inspect diameter & facets."
			)
		)

		/*
		 * updateCylinderInfoDisplay
		 *   Refreshes `lblCylInfo` live from the current viewport selection.
		 */
		fn updateCylinderInfoDisplay =
		(
			try
			(
				if rlOpenCylAutoMatch.open then
				(
					rlOpenCylAutoMatch.lblCylInfo.text = inspectSelectedCylindersInfo()
				)
			)
			catch()
		)

		/*
		 * makeOpenCyl rad hgt sides xform
		 *   Builds an open-ended (uncapped) cylinder `Editable_Poly` with `sides`
		 *   radial segments, radius `rad`, and height `hgt` centered at the
		 *   origin, then applies world transform `xform`.
		 */
		fn makeOpenCyl rad hgt sides xform =
		(
			local n = amax 3 (sides as integer)
			local hh = hgt * 0.5
			local m = mesh numVerts:(n * 2) numFaces:(n * 2) name:(uniqueName "OpenCyl_")

			for i = 0 to (n - 1) do
			(
				local a = 360.0 * i / (n as float)
				local x = rad * (cos a)
				local y = rad * (sin a)
				setVert m (i + 1) [x, y, -hh]
				setVert m (n + i + 1) [x, y, hh]
			)

			local fIdx = 1
			for i = 1 to n do
			(
				local nxt = if i == n then 1 else (i + 1)
				local b1 = i
				local b2 = nxt
				local t1 = n + i
				local t2 = n + nxt

				setFace m fIdx [b1, b2, t2]
				setEdgeVis m fIdx 1 true
				setEdgeVis m fIdx 2 true
				setEdgeVis m fIdx 3 false
				fIdx += 1

				setFace m fIdx [b1, t2, t1]
				setEdgeVis m fIdx 1 false
				setEdgeVis m fIdx 2 true
				setEdgeVis m fIdx 3 true
				fIdx += 1
			)

			update m
			convertToPoly m
			m.transform = xform
			m
		)

		/*
		 * matchObject obj sides mult
		 *   Derives `obj`'s centerline axis and endpoints from `getEndLoopCenters`,
		 *   computes centerline length and mean radial distance perpendicular to
		 *   the axis scaled by `mult`, and creates a matching open cylinder via
		 *   `makeOpenCyl`. Returns `undefined` if `obj` cannot be matched.
		 */
		fn matchObject obj sides mult =
		(
			if not isValidNode obj or not (canConvertTo obj TriMeshGeometry) do return undefined

			local endCenters = getEndLoopCenters obj
			if endCenters == undefined then return undefined

			local pStart = endCenters[1]
			local pEnd   = endCenters[2]
			local axisVec = pEnd - pStart
			local rawLen = length axisVec
			if rawLen <= 1e-6 then return undefined

			local axisDir = axisVec / rawLen
			local midPt = 0.5 * (pStart + pEnd)
			local hgt = (amax 0.001 rawLen) * mult

			local verts = getWorldVerts obj
			local sumR = 0.0
			local cntR = 0

			for p in verts do
			(
				local d = p - pStart
				local proj = dot d axisDir
				local radialVec = d - axisDir * proj
				local rLen = length radialVec
				if rLen > 1e-6 then
				(
					sumR += rLen
					cntR += 1
				)
			)

			local avgRad = if cntR > 0 then (sumR / (cntR as float)) else 0.1
			local rad = (amax 0.001 avgRad) * mult

			local xf = makeAxisAlignedMatrix midPt axisDir
			makeOpenCyl rad hgt sides xf
		)

		/*
		 * separateMeshElements obj
		 *   Converts `obj` to an `Editable_Poly` if needed, finds each connected
		 *   face element via `polyOp.getElementsUsingFace`, detaches extra
		 *   elements into separate named nodes, and returns all resulting nodes.
		 */
		fn separateMeshElements obj =
		(
			if not isValidNode obj or not (canConvertTo obj PolyMeshGeometry) do return #()
			if classOf obj != Editable_Poly do convertToPoly obj

			local totalFaces = polyOp.getNumFaces obj
			if totalFaces < 1 do return #()

			local visited = #{}
			local elements = #()

			for f = 1 to totalFaces where not visited[f] do
			(
				local elemFaces = polyOp.getElementsUsingFace obj f
				visited += elemFaces
				append elements elemFaces
			)

			if elements.count <= 1 do return #(obj)

			local baseName = obj.name
			local created = #()

			for i = 1 to (elements.count - 1) do
			(
				local newName = uniqueName (baseName + "_Part_")
				if polyOp.detachFaces obj elements[i] delete:true asNode:true name:newName then
				(
					local detachedNode = getNodeByName newName
					if isValidNode detachedNode do append created detachedNode
				)
			)

			if isValidNode obj do
			(
				obj.name = uniqueName (baseName + "_Part_")
				append created obj
			)

			created
		)

		/*
		 * on btnCreate pressed
		 *   Creates matched open cylinders for all currently selected objects,
		 *   optionally deletes originals when `chkKeep` is unchecked, and selects
		 *   the newly created cylinders inside a single undo block.
		 */
		on btnCreate pressed do
		(
			local sel = selection as array
			if sel.count == 0 then
			(
				lblMsg.text = "Nothing selected."
				updateCylinderInfoDisplay()
				return()
			)

			local made = #()
			undo "Create Open Cylinders" on
			(
				for o in sel do
				(
					local c = matchObject o spnSides.value spnScale.value
					if isValidNode c do append made c
				)
				if not chkKeep.checked and made.count > 0 do
				(
					for o in sel where isValidNode o do delete o
				)
				if made.count > 0 do select made
			)
			lblMsg.text = "Created " + (made.count as string) + " object(s)."
			updateCylinderInfoDisplay()
			redrawViews()
		)

		/*
		 * on btnSeparate pressed
		 *   Separates disconnected polygon elements across all selected objects
		 *   into individual `Editable_Poly` nodes and selects them.
		 */
		on btnSeparate pressed do
		(
			local sel = selection as array
			if sel.count == 0 then
			(
				lblMsg.text = "Nothing selected to separate."
				updateCylinderInfoDisplay()
				return()
			)

			local allParts = #()
			undo "Separate Objects" on
			(
				for o in sel where isValidNode o do
				(
					local parts = separateMeshElements o
					for p in parts where isValidNode p do append allParts p
				)
				if allParts.count > 0 do select allParts
			)
			lblMsg.text = "Separated into " + (allParts.count as string) + " object(s)."
			updateCylinderInfoDisplay()
			redrawViews()
		)

		on rlOpenCylAutoMatch close do
		(
			try (callbacks.removeScripts id:#cylCurveLiveSelectionCB) catch()
		)
	)

	-- =========================================================================
	-- STEP 7: 3-POINT CYLINDER CURVE ROLLOUT
	-- =========================================================================
	rollout cylCurveDialog "3-Point Cylinder Curve" width:260 height:480
	(
		local activeCurve = undefined
		local lastObjA = undefined
		local lastObjB = undefined

		group "Endpoint Selection"
		(
			checkbox chkFlipA "Flip End A" checked:true
			checkbox chkFlipB "Flip End B" checked:false
		)

		group "Curve Shaping"
		(
			spinner spnPull "Intersection Pull" range:[0.0, 1.0, 1.0] scale:0.01 type:#float
			spinner spnBend "Bend Reach" range:[0.1, 1.2, 0.28] scale:0.01 type:#float
			spinner spnLength "Curve Length" range:[0.5, 1.5, 1.0] scale:0.05 type:#float
			spinner spnFillet "Fillet Radius" range:[0.0, 50.0, 0.0] scale:0.1 type:#float
			spinner spnFilletLoops "Fillet Loops" range:[1, 24, 3] type:#integer
			spinner spnAngleOffset "Angle Offset" range:[-180.0, 180.0, 0.0] scale:1.0 type:#float
		)

		group "Output & Helpers"
		(
			checkbox chkToPoly "Convert to Editable Poly" checked:true
			checkbox chkExtA "Make Cyl A Ext" checked:true
			checkbox chkExtB "Make Cyl B Ext" checked:true
			checkbox chkBridge "Make Skew Bridge" checked:true
			checkbox chkCleanup "Delete Helpers After" checked:true
		)

		button btnRun "Create / Update Curve" width:224 height:28

		group "Weld to Cylinders"
		(
			spinner spnWeldThresh "Weld Threshold" range:[0.0001, 10.0, 0.005] scale:0.005 type:#float
			button btnWeld "Weld Curve & Cylinders" width:224 height:28
		)

		/*
		 * buildCurve
		 *   Reads two selected objects (or reuses `lastObjA` and `lastObjB`),
		 *   finds their end-loop centerlines and closest line intersection point,
		 *   creates optional extension/bridge helper splines, generates and updates
		 *   `activeCurve` with pipe rendering properties, optionally converts to
		 *   an open-ended `Editable_Poly`, and cleans up helpers if requested.
		 */
		fn buildCurve =
		(
			local objA = undefined
			local objB = undefined

			if selection.count == 2 then
			(
				objA = selection[1]
				objB = selection[2]
				lastObjA = objA
				lastObjB = objB
			)
			else if (isValidNode lastObjA and isValidNode lastObjB) then
			(
				objA = lastObjA
				objB = lastObjB
			)
			else
			(
				messageBox "Please select two cylinder objects." title:"3-Point Curve"
				return false
			)

			local tol = 0.01

			undo "3-Point Cylinder Curve" on
			(
				local ptsA = getCylinderEdgeLoopEnds objA
				local ptsB = getCylinderEdgeLoopEnds objB

				local axisDirA = normalize (ptsA[2] - ptsA[1])
				local axisDirB = normalize (ptsB[2] - ptsB[1])

				local res = closestPointsBetweenLines ptsA[1] ptsA[2] ptsB[1] ptsB[2]
				local cpA = res[1]
				local cpB = res[2]
				local isPar = res[3]

				if isPar then
				(
					messageBox "Cylinder axes are parallel; no intersection point exists." title:"Parallel Axes"
					return false
				)

				local helperSplines = #()
				local nearA = if (distance ptsA[1] cpA) < (distance ptsA[2] cpA) then ptsA[1] else ptsA[2]
				local nearB = if (distance ptsB[1] cpB) < (distance ptsB[2] cpB) then ptsB[1] else ptsB[2]

				if chkExtA.checked then append helperSplines (createLineSpline #(nearA, cpA) (objA.name + "_Ext"))
				if chkExtB.checked then append helperSplines (createLineSpline #(nearB, cpB) (objB.name + "_Ext"))

				local endA = if chkFlipA.checked then ptsA[2] else ptsA[1]
				local endB = if chkFlipB.checked then ptsB[2] else ptsB[1]
				local interPt = 0.5 * (cpA + cpB)
				local gap = distance cpA cpB

				if chkBridge.checked and gap > tol then
				(
					append helperSplines (createLineSpline #(cpA, cpB) "Centerlines_Closest_Bridge")
				)

				if (isValidNode activeCurve) and (classOf activeCurve != SplineShape) then
				(
					delete activeCurve
					activeCurve = undefined
				)

				if not (isValidNode activeCurve) then
				(
					activeCurve = splineShape name:"Cylinder_Intersection_Curve"
				)

				local built = populateCurveKnots activeCurve endA axisDirA interPt endB axisDirB pull:spnPull.value bendReach:spnBend.value curveLength:spnLength.value filletRad:spnFillet.value filletLoops:spnFilletLoops.value
				local finalEndA = built[2]
				local finalEndB = built[3]

				applyPipeRenderingToCurve activeCurve objA angleOffset:spnAngleOffset.value

				if chkToPoly.checked then
				(
					convertToPoly activeCurve
					activeCurve.name = "Cylinder_Intersection_Curve"
					openEditablePolyEnds activeCurve finalEndA finalEndB
				)

				if chkCleanup.checked then
				(
					for sp in helperSplines where (isValidNode sp) do delete sp
				)

				select activeCurve
			)
			true
		)

		/*
		 * weldCurveToCylinders
		 *   Converts `activeCurve`, `lastObjA`, and `lastObjB` to `Editable_Poly`,
		 *   attaches both cylinder nodes onto `activeCurve`, and welds boundary
		 *   vertices within `spnWeldThresh.value`.
		 */
		fn weldCurveToCylinders =
		(
			if not (isValidNode activeCurve) or not (isValidNode lastObjA) or not (isValidNode lastObjB) then
			(
				messageBox "Build the curve from two selected cylinders first." title:"Weld Curve"
				return false
			)

			undo "Weld Curve to Cylinders" on
			(
				if (classOf activeCurve != Editable_Poly) then convertToPoly activeCurve
				if (classOf lastObjA != Editable_Poly) then convertToPoly lastObjA
				if (classOf lastObjB != Editable_Poly) then convertToPoly lastObjB

				if lastObjA != activeCurve and isValidNode lastObjA then
				(
					polyOp.attach activeCurve lastObjA
				)
				if lastObjB != activeCurve and isValidNode lastObjB then
				(
					polyOp.attach activeCurve lastObjB
				)

				activeCurve.weldThreshold = spnWeldThresh.value
				local numV = polyOp.getNumVerts activeCurve
				if numV > 0 then
				(
					polyOp.weldVertsByThreshold activeCurve #{1..numV}
				)

				activeCurve.name = "Cylinder_Intersection_Curve"
				select activeCurve
			)
			true
		)

		on btnRun pressed do buildCurve()
		on btnWeld pressed do weldCurveToCylinders()
		on chkFlipA changed state do if isValidNode activeCurve then buildCurve()
		on chkFlipB changed state do if isValidNode activeCurve then buildCurve()
		on spnPull changed val do if isValidNode activeCurve then buildCurve()
		on spnBend changed val do if isValidNode activeCurve then buildCurve()
		on spnLength changed val do if isValidNode activeCurve then buildCurve()
		on spnFillet changed val do if isValidNode activeCurve then buildCurve()
		on spnFilletLoops changed val do if isValidNode activeCurve then buildCurve()
		on spnAngleOffset changed val do if isValidNode activeCurve then buildCurve()
		on chkToPoly changed state do if isValidNode activeCurve then buildCurve()
		on chkCleanup changed state do if isValidNode activeCurve then buildCurve()
	)

	-- =========================================================================
	-- STEP 8: SINGLE COMBINED DIALOG UI WITH SUB-ROLLOUTS & LIVE CALLBACK
	-- =========================================================================
	rollout mainDialogUI "Cylinder & Curve Tools" width:292 height:760
	(
		subRollout subMain "Tools" width:276 height:740

		on mainDialogUI close do
		(
			try (callbacks.removeScripts id:#cylCurveLiveSelectionCB) catch()
		)
	)

	createDialog mainDialogUI
	addSubRollout mainDialogUI.subMain rlOpenCylAutoMatch
	addSubRollout mainDialogUI.subMain cylCurveDialog

	callbacks.addScript #selectionSetChanged "if rlOpenCylAutoMatch != undefined do rlOpenCylAutoMatch.updateCylinderInfoDisplay()" id:#cylCurveLiveSelectionCB
	rlOpenCylAutoMatch.updateCylinderInfoDisplay()
)
