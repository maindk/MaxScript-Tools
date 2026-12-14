(
	/*
	 * Function: getCenterlineAxisAndPivot
	 * Parameters:
	 *   obj - Scene node (Cylinder, Editable_Poly, Editable_Mesh, or convertible geometry).
	 * Purpose:
	 *   Computes the world-space centerline midpoint, unit axis vector, and end-loop /
	 *   end-cap centers for `obj`. For primitive `Cylinder` nodes, it uses local Z height
	 *   endpoints transformed into world space. For mesh/poly objects, it snapshots world
	 *   vertices, prefers open border vertices on `Editable_Poly` when available, runs
	 *   40 power iterations on the 3x3 covariance matrix to find the principal axis,
	 *   averages opposite end slices, and returns #(midPt, finalAxis, pStart, pEnd) or
	 *   `undefined` if the geometry is invalid or degenerate.
	 */
	fn getCenterlineAxisAndPivot obj =
	(
		if not (isValidNode obj) or not (canConvertTo obj TriMeshGeometry) then return undefined

		if (classOf obj == Cylinder) then
		(
			local p0 = in coordsys obj [0, 0, 0]
			local p1 = in coordsys obj [0, 0, obj.height]
			local vec = p1 - p0
			local len = length vec
			if len <= 1e-6 then return undefined
			local ax = vec / len
			return #(0.5 * (p0 + p1), ax, p0, p1)
		)

		local tm = snapshotAsMesh obj
		local nVerts = tm.numVerts
		if nVerts < 2 then
		(
			delete tm
			return undefined
		)

		local verts = #()
		local sumAll = [0, 0, 0]
		for i = 1 to nVerts do
		(
			local p = getVert tm i
			append verts p
			sumAll += p
		)
		delete tm

		local center = sumAll / (nVerts as float)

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

		local cxx = 0.0, cxy = 0.0, cxz = 0.0
		local cyy = 0.0, cyz = 0.0, czz = 0.0
		for p in verts do
		(
			local d = p - center
			cxx += d.x * d.x
			cxy += d.x * d.y
			cxz += d.x * d.z
			cyy += d.y * d.y
			cyz += d.y * d.z
			czz += d.z * d.z
		)

		local invN = 1.0 / (nVerts as float)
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

		local minProj = 1e30, maxProj = -1e30
		for p in samplePts do
		(
			local proj = dot (p - center) v
			if proj < minProj then minProj = proj
			if proj > maxProj then maxProj = proj
		)

		local span = maxProj - minProj
		if span <= 1e-6 then return undefined

		local axisDir = normalize v
		local band = amax #(span * 0.06, 1e-4)
		local sumA = [0, 0, 0], cntA = 0
		local sumB = [0, 0, 0], cntB = 0

		for p in samplePts do
		(
			local proj = dot (p - center) axisDir
			if (proj - minProj) <= band then ( sumA += p; cntA += 1 )
			if (maxProj - proj) <= band then ( sumB += p; cntB += 1 )
		)

		local pStart = if cntA > 0 then (sumA / (cntA as float)) else (center + axisDir * minProj)
		local pEnd   = if cntB > 0 then (sumB / (cntB as float)) else (center + axisDir * maxProj)

		local segVec = pEnd - pStart
		local segLen = length segVec
		if segLen <= 1e-6 then return undefined

		local finalAxis = segVec / segLen
		local midPt = 0.5 * (pStart + pEnd)

		#(midPt, finalAxis, pStart, pEnd)
	)

	/*
	 * Function: getLocalZInWorld
	 * Parameters:
	 *   obj - Scene node whose node transform rotation is queried.
	 * Purpose:
	 *   Extracts the normalized world-space direction of `obj`'s current local Z axis
	 *   (`row3` of its rotation matrix).
	 */
	fn getLocalZInWorld obj =
	(
		normalize ((obj.transform.rotationPart as matrix3).row3)
	)

	/*
	 * Function: alignPivotToCenterline
	 * Parameters:
	 *   obj         - Scene node whose pivot is aligned.
	 *   centerPivot - Boolean keyword (default `true`); when `true`, moves `obj.pivot`
	 *                 to the centerline midpoint `midPt`, otherwise keeps `obj.pivot`.
	 * Purpose:
	 *   Reorients `obj`'s pivot so its local Z axis matches the detected centerline
	 *   while projecting existing local X onto the perpendicular plane, and updates
	 *   `objectOffsetRot` and `objectOffsetPos` so underlying mesh geometry stays put.
	 */
	fn alignPivotToCenterline obj centerPivot:true =
	(
		local info = getCenterlineAxisAndPivot obj
		if info == undefined then return false

		local midPt = info[1]
		local zAxis = normalize info[2]

		local oldTM = obj.transform
		local oldOffsetMat = (obj.objectOffsetRot as matrix3) * (transMatrix obj.objectOffsetPos)
		local oldMeshWorldTM = oldOffsetMat * oldTM

		local curX = (oldTM.rotationPart as matrix3).row1
		local xProj = curX - zAxis * (dot curX zAxis)
		if (length xProj) <= 1e-5 then
		(
			local fallback = if (abs (dot zAxis [0, 0, 1])) < 0.95 then [0, 0, 1] else [1, 0, 0]
			xProj = cross fallback zAxis
		)
		local xAxis = normalize xProj
		local yAxis = normalize (cross zAxis xAxis)
		local pivPos = if centerPivot then midPt else obj.pivot
		local newTM = matrix3 xAxis yAxis zAxis pivPos

		animate off
		(
			obj.transform = newTM
			local newOffsetMat = oldMeshWorldTM * (inverse newTM)
			obj.objectOffsetRot = newOffsetMat.rotationPart as quat
			obj.objectOffsetPos = newOffsetMat.row4
		)
		true
	)

	/*
	 * Function: getDeltaRotBetweenAxes
	 * Parameters:
	 *   fromAxis - Starting Point3 axis vector in world space.
	 *   toAxis   - Target Point3 axis vector in world space.
	 * Purpose:
	 *   Compares normalized `fromAxis` and `toAxis` via dot and cross products and
	 *   returns a `quat` representing the shortest rotation from `fromAxis` to
	 *   `toAxis` (including identity when nearly aligned and a 180-degree rotation
	 *   around an orthogonal axis when opposite).
	 */
	fn getDeltaRotBetweenAxes fromAxis toAxis =
	(
		local a = normalize fromAxis
		local b = normalize toAxis
		local d = amin #(1.0, amax #(-1.0, (dot a b)))

		if (abs (d - 1.0)) <= 1e-6 then return (quat 0.0 [0, 0, 1])
		if (abs (d + 1.0)) <= 1e-6 then
		(
			local ortho = if (abs a.x) < 0.9 then [1, 0, 0] else [0, 1, 0]
			local perp = normalize (cross a ortho)
			return (quat 180.0 perp)
		)

		local angDeg = acos d
		local rotAx = normalize (cross a b)
		quat angDeg rotAx
	)

	/*
	 * Function: rotateObjInWorldAroundPivot
	 * Parameters:
	 *   obj       - Scene node to rotate.
	 *   deltaQuat - Quaternion rotation to apply in world coordinates.
	 * Purpose:
	 *   Rotates `obj` around `obj.pivot` in world coordinates by `deltaQuat` with
	 *   keyframe recording disabled (`animate off`).
	 */
	fn rotateObjInWorldAroundPivot obj deltaQuat =
	(
		if not (isValidNode obj) then return false
		animate off
		(
			in coordsys world about obj.pivot rotate obj deltaQuat
		)
		true
	)

	/*
	 * Function: straightenObjectToWorldZ
	 * Parameters:
	 *   obj         - Scene node to straighten.
	 *   centerPivot - Boolean keyword (default `true`) forwarded to pivot alignment.
	 * Purpose:
	 *   Aligns `obj`'s pivot to its centerline, computes the rotation delta between
	 *   its local Z axis and world `[0, 0, 1]`, rotates the object around its pivot
	 *   onto world +Z, and re-aligns the pivot cleanly along world +Z.
	 */
	fn straightenObjectToWorldZ obj centerPivot:true =
	(
		local info = getCenterlineAxisAndPivot obj
		if info == undefined then return false

		alignPivotToCenterline obj centerPivot:centerPivot

		local curLocalZ = getLocalZInWorld obj
		local worldZ = [0, 0, 1]
		local deltaQuat = getDeltaRotBetweenAxes curLocalZ worldZ

		rotateObjInWorldAroundPivot obj deltaQuat
		alignPivotToCenterline obj centerPivot:centerPivot
	)

	/*
	 * Rollout: rlPivotCenterline ("Pivot & Straighten")
	 * Purpose:
	 *   Provides a compact UI with a "Center Pivot on Axis" checkbox, "Align Pivot
	 *   to Centerline" button, "Straighten to World Z" button, and status label to
	 *   run centerline pivot alignment and world-Z straightening across selected
	 *   objects inside single undo steps.
	 */
	rollout rlPivotCenterline "Pivot & Straighten" width:246 height:145
	(
		checkbox chkCenterPivot "Center Pivot on Axis" checked:true
		button btnAlign "Align Pivot to Centerline" width:216 height:28
		button btnStraighten "Straighten to World Z" width:216 height:28
		label lblStatus "Select object(s) and click an action."

		/*
		 * Handler: btnAlign.pressed
		 * Purpose:
		 *   Iterates over selected objects, calls `alignPivotToCenterline` for each
		 *   under a single `"Align Pivot to Centerline"` undo block, updates `lblStatus`,
		 *   and redraws the viewports.
		 */
		on btnAlign pressed do
		(
			local sel = selection as array
			if sel.count == 0 then
			(
				lblStatus.text = "Nothing selected."
				return()
			)

			local countDone = 0
			undo "Align Pivot to Centerline" on
			(
				for o in sel do
				(
					if alignPivotToCenterline o centerPivot:chkCenterPivot.checked then
					(
						countDone += 1
					)
				)
			)

			lblStatus.text = "Aligned pivot on " + (countDone as string) + " object(s)."
			redrawViews()
		)

		/*
		 * Handler: btnStraighten.pressed
		 * Purpose:
		 *   Iterates over selected objects, calls `straightenObjectToWorldZ` for each
		 *   under a single `"Straighten to World Z"` undo block, updates `lblStatus`,
		 *   and redraws the viewports.
		 */
		on btnStraighten pressed do
		(
			local sel = selection as array
			if sel.count == 0 then
			(
				lblStatus.text = "Nothing selected."
				return()
			)

			local countDone = 0
			undo "Straighten to World Z" on
			(
				for o in sel do
				(
					if straightenObjectToWorldZ o centerPivot:chkCenterPivot.checked then
					(
						countDone += 1
					)
				)
			)

			lblStatus.text = "Straightened " + (countDone as string) + " object(s)."
			redrawViews()
		)
	)

	try (destroyDialog rlPivotCenterline) catch()
	createDialog rlPivotCenterline
)
