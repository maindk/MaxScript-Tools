import math
import tkinter as tk
from tkinter import messagebox
from pymxs import runtime as rt


def is_cylinder_prim(obj):
    return obj is not None and rt.isValidNode(obj) and (rt.classOf(obj.baseObject) == rt.Cylinder)


def remove_cylinder_caps(poly_obj):
    rt.convertTo(poly_obj, rt.Editable_Poly)
    cap_faces = rt.BitArray()
    num_faces = rt.polyOp.getNumFaces(poly_obj)

    for f in range(1, num_faces + 1):
        fnorm = rt.polyOp.getFaceNormal(poly_obj, f)
        if abs(rt.dot(fnorm, rt.Point3(0, 0, 1))) > 0.999:
            cap_faces[f] = True

    if not cap_faces.isEmpty:
        rt.polyOp.deleteFaces(poly_obj, cap_faces, delIsoVerts=True)
    return True


def analyze_centerline(obj, use_principal_axis):
    temp_mesh = rt.snapshotAsMesh(obj)
    v_count = temp_mesh.numverts
    center_pos = obj.center
    z_axis = rt.normalize(obj.transform.row3)

    if is_cylinder_prim(obj) and not use_principal_axis:
        z_axis = rt.normalize(obj.transform.row3)
        center_pos = rt.Point3(0, 0, obj.baseObject.height * 0.5) * obj.transform
    elif v_count >= 3 and use_principal_axis:
        mean_pt = rt.Point3(0, 0, 0)
        for v in range(1, v_count + 1):
            mean_pt += rt.getVert(temp_mesh, v)
        mean_pt /= float(v_count)

        xx = yy = zz = xy = xz = yz = 0.0
        for v in range(1, v_count + 1):
            d = rt.getVert(temp_mesh, v) - mean_pt
            xx += d.x * d.x
            yy += d.y * d.y
            zz += d.z * d.z
            xy += d.x * d.y
            xz += d.x * d.z
            yz += d.y * d.z

        vec = rt.normalize(rt.Point3(0.37, 0.58, 0.72))
        for _ in range(35):
            nx = xx * vec.x + xy * vec.y + xz * vec.z
            ny = xy * vec.x + yy * vec.y + yz * vec.z
            nz = xz * vec.x + yz * vec.y + zz * vec.z
            len_next = math.sqrt(nx * nx + ny * ny + nz * nz)
            if len_next > 1e-6:
                vec = rt.Point3(nx / len_next, ny / len_next, nz / len_next)

        if rt.length(vec) > 1e-6:
            z_axis = rt.normalize(vec)
            center_pos = mean_pt

    ref_vec = rt.Point3(0, 0, 1) if abs(rt.dot(z_axis, rt.Point3(0, 0, 1))) < 0.92 else rt.Point3(1, 0, 0)
    x_axis = rt.normalize(rt.cross(ref_vec, z_axis))
    y_axis = rt.normalize(rt.cross(z_axis, x_axis))

    hgt = 20.0
    rad = 10.0

    if is_cylinder_prim(obj) and not use_principal_axis:
        hgt = max(0.001, abs(obj.baseObject.height * obj.scale.z))
        rad = max(0.001, abs(obj.baseObject.radius * 0.5 * (abs(obj.scale.x) + abs(obj.scale.y))))
    elif v_count > 0:
        min_z = 1e30
        max_z = -1e30
        max_rad_sq = 0.0
        for v in range(1, v_count + 1):
            rel = rt.getVert(temp_mesh, v) - center_pos
            pz = rt.dot(rel, z_axis)
            px = rt.dot(rel, x_axis)
            py = rt.dot(rel, y_axis)
            min_z = min(min_z, pz)
            max_z = max(max_z, pz)
            max_rad_sq = max(max_rad_sq, px * px + py * py)

        hgt = max(0.001, max_z - min_z)
        rad = max(0.001, math.sqrt(max_rad_sq))

    rt.delete(temp_mesh)
    return center_pos, z_axis, x_axis, y_axis, hgt, rad


def get_open_edge_loops(poly_obj):
    loops = []
    if not rt.isValidNode(poly_obj):
        return loops

    open_edge_bits = rt.polyOp.getOpenEdges(poly_obj)
    remaining = list(open_edge_bits)

    while remaining:
        loop_edges = []
        stack = [remaining.pop(0)]

        while stack:
            e = stack.pop()
            loop_edges.append(e)
            e_verts = rt.polyOp.getEdgeVerts(poly_obj, e)
            adj_a = rt.polyOp.getEdgesUsingVert(poly_obj, e_verts[0])
            adj_b = rt.polyOp.getEdgesUsingVert(poly_obj, e_verts[1])
            adj_all = (adj_a + adj_b) * open_edge_bits

            for cand in adj_all:
                if cand in remaining:
                    remaining.remove(cand)
                    stack.append(cand)

        if len(loop_edges) >= 3:
            loops.append(loop_edges)

    return loops


def _edges_to_bitarray(edge_list):
    ba = rt.BitArray()
    for e in edge_list:
        ba[e] = True
    return ba


def get_loop_center(poly_obj, edge_list):
    if not rt.isValidNode(poly_obj) or not edge_list:
        return rt.Point3(0, 0, 0)
    v_bits = rt.polyOp.getVertsUsingEdge(poly_obj, _edges_to_bitarray(edge_list))
    v_list = list(v_bits)
    if not v_list:
        return rt.Point3(0, 0, 0)
    total = rt.Point3(0, 0, 0)
    for v in v_list:
        total += rt.polyOp.getVert(poly_obj, v)
    return total / float(len(v_list))


def get_loop_radius(poly_obj, edge_list, center_pt):
    if not rt.isValidNode(poly_obj) or not edge_list:
        return 10.0
    v_bits = rt.polyOp.getVertsUsingEdge(poly_obj, _edges_to_bitarray(edge_list))
    v_list = list(v_bits)
    if not v_list:
        return 10.0
    max_d = 0.0
    for v in v_list:
        d = rt.distance(rt.polyOp.getVert(poly_obj, v), center_pt)
        if d > max_d:
            max_d = d
    return max(1.0, max_d)


def get_loop_outward_dir(poly_obj, edge_list, center_pt):
    f_bits = rt.polyOp.getFacesUsingEdge(poly_obj, _edges_to_bitarray(edge_list))
    f_list = list(f_bits)
    if not f_list:
        return rt.Point3(0, 0, 1)
    f_sum = rt.Point3(0, 0, 0)
    for f in f_list:
        f_sum += rt.polyOp.getFaceCenter(poly_obj, f)
    away = center_pt - (f_sum / float(len(f_list)))
    if rt.length(away) < 1e-5:
        return rt.Point3(0, 0, 1)
    return rt.normalize(away)


def get_ordered_loop_verts(poly_obj, edge_list):
    ordered = []
    if not rt.isValidNode(poly_obj) or not edge_list:
        return ordered

    unused = list(edge_list)
    first_ev = rt.polyOp.getEdgeVerts(poly_obj, unused.pop(0))
    ordered.append(first_ev[0])
    ordered.append(first_ev[1])
    progressed = True

    while unused and progressed:
        progressed = False
        tail_v = ordered[-1]
        for idx, edge_id in enumerate(unused):
            ev = rt.polyOp.getEdgeVerts(poly_obj, edge_id)
            if ev[0] == tail_v:
                ordered.append(ev[1])
                unused.pop(idx)
                progressed = True
                break
            if ev[1] == tail_v:
                ordered.append(ev[0])
                unused.pop(idx)
                progressed = True
                break

    if len(ordered) > 1 and ordered[-1] == ordered[0]:
        ordered.pop()

    return ordered


def sample_ordered_loop_verts(ordered_verts, target_count):
    m = len(ordered_verts)
    if m == 0 or target_count < 3:
        return []
    out = []
    for i in range(target_count):
        f_idx = (float(i) * float(m)) / float(target_count)
        idx0 = int(math.floor(f_idx)) % m
        out.append(ordered_verts[idx0])
    return out


def eval_pipe_elbow_point(p_start, p_end, t, bend_deg, bend_dir_deg, out_a, out_b):
    span_vec = p_end - p_start
    chord_len = rt.length(span_vec)
    if chord_len < 1e-5 or abs(bend_deg) <= 0.01:
        return p_start + (span_vec * t)

    chord_dir = span_vec / chord_len
    bend_plane = out_a + out_b
    if rt.length(bend_plane) < 1e-4:
        bend_plane = out_a

    perp = bend_plane - (chord_dir * rt.dot(bend_plane, chord_dir))
    if rt.length(perp) < 1e-4:
        ref_vec = rt.Point3(0, 0, 1) if abs(rt.dot(chord_dir, rt.Point3(0, 0, 1))) < 0.92 else rt.Point3(1, 0, 0)
        perp = rt.cross(ref_vec, chord_dir)

    ortho_a = rt.normalize(perp)
    ortho_b = rt.normalize(rt.cross(chord_dir, ortho_a))
    dir_rad = math.radians(bend_dir_deg)
    radial_dir = rt.normalize((ortho_a * math.cos(dir_rad)) + (ortho_b * math.sin(dir_rad)))

    clamped_deg = max(-175.0, min(175.0, bend_deg))
    half_rad = math.radians(clamped_deg * 0.5)
    sin_half = math.sin(half_rad)
    if abs(sin_half) < 1e-4:
        return p_start + (span_vec * t)

    arc_radius = (chord_len * 0.5) / sin_half
    cos_half = math.cos(half_rad)
    sub_rad = math.radians(clamped_deg * (t - 0.5))

    u_offset = (chord_len * 0.5) + (arc_radius * math.sin(sub_rad))
    v_offset = arc_radius * (math.cos(sub_rad) - cos_half)
    return p_start + (chord_dir * u_offset) + (radial_dir * v_offset)


def bridge_loop_pair(poly_obj, loop_a, loop_b, segs, bend_deg=90.0, bend_dir_deg=0.0, weld_thresh=0.001):
    if not rt.isValidNode(poly_obj):
        return False
    raw_a = get_ordered_loop_verts(poly_obj, loop_a)
    raw_b = get_ordered_loop_verts(poly_obj, loop_b)
    if len(raw_a) < 3 or len(raw_b) < 3:
        return False

    n = max(len(raw_a), len(raw_b))
    ring_a = sample_ordered_loop_verts(raw_a, n)
    ring_b = sample_ordered_loop_verts(raw_b, n)
    if len(ring_a) != n or len(ring_b) != n:
        return False

    c_a = get_loop_center(poly_obj, loop_a)
    c_b = get_loop_center(poly_obj, loop_b)
    out_a = get_loop_outward_dir(poly_obj, loop_a, c_a)
    out_b = get_loop_outward_dir(poly_obj, loop_b, c_b)

    dir_dot = 0.0
    for k in range(n):
        k_next = (k + 1) % n
        va = rt.polyOp.getVert(poly_obj, ring_a[k_next]) - rt.polyOp.getVert(poly_obj, ring_a[k])
        vb = rt.polyOp.getVert(poly_obj, ring_b[k_next]) - rt.polyOp.getVert(poly_obj, ring_b[k])
        dir_dot += rt.dot(va, vb)

    if dir_dot < 0.0:
        ring_b = [ring_b[0]] + list(reversed(ring_b[1:]))

    best_shift = 0
    best_dist = 1e30
    for shift in range(n):
        sum_d = 0.0
        for k in range(n):
            idx_b = (k + shift) % n
            sum_d += rt.distance(rt.polyOp.getVert(poly_obj, ring_a[k]), rt.polyOp.getVert(poly_obj, ring_b[idx_b]))
        if sum_d < best_dist:
            best_dist = sum_d
            best_shift = shift

    aligned_b = [ring_b[(k + best_shift) % n] for k in range(n)]
    steps = max(1, int(segs))
    rings = [ring_a]
    new_verts = rt.BitArray()

    for s in range(1, steps):
        t = float(s) / float(steps)
        mid_ring = []
        for k in range(n):
            pa = rt.polyOp.getVert(poly_obj, ring_a[k])
            pb = rt.polyOp.getVert(poly_obj, aligned_b[k])
            pt = eval_pipe_elbow_point(pa, pb, t, bend_deg, bend_dir_deg, out_a, out_b)
            nv = rt.polyOp.createVert(poly_obj, pt)
            if isinstance(nv, int) or rt.classOf(nv) == rt.Integer:
                nv_int = int(nv)
                mid_ring.append(nv_int)
                new_verts[nv_int] = True
        rings.append(mid_ring)
    rings.append(aligned_b)

    added_faces = 0
    for r in range(steps):
        r0 = rings[r]
        r1 = rings[r + 1]
        for k in range(n):
            k_next = (k + 1) % n
            f_idx = None
            try:
                f_idx = rt.polyOp.createPolygon(poly_obj, [r0[k], r0[k_next], r1[k_next], r1[k]])
            except Exception:
                try:
                    f_idx = rt.polyOp.createPolygon(poly_obj, [r0[k], r0[k_next], r1[k_next]])
                except Exception:
                    f_idx = None
            if f_idx is not None:
                added_faces += 1

    if weld_thresh > 0.0 and not new_verts.isEmpty:
        try:
            rt.polyOp.weldVertsByThreshold(poly_obj, new_verts, weld_thresh)
        except Exception:
            pass

    rt.update(poly_obj)
    return added_faces > 0


def classify_post_attach_loops(poly_obj, pre_centers, pre_owners):
    post_loops = get_open_edge_loops(poly_obj)
    post_owners = []
    post_centers = []
    post_radii = []

    for l_edges in post_loops:
        c_pos = get_loop_center(poly_obj, l_edges)
        r_val = get_loop_radius(poly_obj, l_edges, c_pos)
        nearest_owner = 0
        best_match_dist = 1e30
        for m, pre_c in enumerate(pre_centers):
            md = rt.distance(c_pos, pre_c)
            if md < best_match_dist:
                best_match_dist = md
                nearest_owner = pre_owners[m]
        post_centers.append(c_pos)
        post_owners.append(nearest_owner)
        post_radii.append(r_val)

    return post_loops, post_owners, post_centers, post_radii


def make_owner_pair_key(a, b):
    return f"{min(a, b)}-{max(a, b)}"


def launch_max_pipe_tool():
    root = tk.Tk()
    root.title("Open Cylinder & Loop Bridger (Max Python)")
    root.resizable(False, False)

    var_sides = tk.IntVar(value=24)
    var_pca = tk.BooleanVar(value=True)
    var_bake = tk.BooleanVar(value=False)
    var_sync = tk.BooleanVar(value=True)
    var_segs = tk.IntVar(value=14)
    var_bend = tk.DoubleVar(value=90.0)
    var_bend_dir = tk.DoubleVar(value=0.0)
    var_max_gap = tk.DoubleVar(value=0.0)
    var_weld = tk.DoubleVar(value=0.001)

    def sync_from_selection(*_):
        if var_sync.get():
            for o in rt.selection:
                if is_cylinder_prim(o):
                    var_sides.set(int(o.baseObject.sides))
                    break

    var_sync.trace_add("write", sync_from_selection)
    sync_from_selection()

    def on_create():
        sel_snapshot = [o for o in rt.selection if rt.isValidNode(o) and rt.superClassOf(o) == rt.GeometryClass]
        if not sel_snapshot:
            messagebox.showwarning("Open Cylinder Creator", "Select one or more geometry objects first.")
            return

        with rt.undo("Batch Create Open Cylinders", True):
            created = []
            for src in sel_snapshot:
                if not rt.isValidNode(src):
                    continue
                center_pos, z_axis, x_axis, y_axis, hgt, rad = analyze_centerline(src, var_pca.get())
                rot_mat = rt.Matrix3(x_axis, y_axis, z_axis, rt.Point3(0, 0, 0))
                open_cyl = rt.Cylinder(
                    radius=rad,
                    height=hgt,
                    sides=max(3, min(500, int(var_sides.get()))),
                    heightsegs=1,
                    capsegs=1,
                    name=rt.uniqueName(f"{src.name}_OpenCyl"),
                )
                remove_cylinder_caps(open_cyl)
                open_cyl.rotation = rt.inverse(rot_mat.rotation)
                open_cyl.pos = center_pos - (z_axis * (hgt * 0.5))

                if var_bake.get():
                    rt.ResetXForm(open_cyl)
                    rt.convertTo(open_cyl, rt.Editable_Poly)

                created.append(open_cyl)

            valid = [o for o in created if rt.isValidNode(o)]
            if valid:
                rt.select(valid)
            rt.redrawViews()

    def on_bridge():
        sel_objs = [o for o in rt.selection if rt.isValidNode(o) and rt.superClassOf(o) == rt.GeometryClass]
        if len(sel_objs) < 2:
            messagebox.showwarning("Closest Loop Bridger", "Select at least two open cylinder objects to bridge.")
            return

        with rt.undo("Batch Attach & Bridge Loops", True):
            pre_centers = []
            pre_owners = []

            for obj_idx, o in enumerate(sel_objs, start=1):
                rt.convertTo(o, rt.Editable_Poly)
                for l_edges in get_open_edge_loops(o):
                    pre_centers.append(get_loop_center(o, l_edges))
                    pre_owners.append(obj_idx)

            target_poly = sel_objs[0]
            for next_obj in sel_objs[1:]:
                if rt.isValidNode(next_obj):
                    rt.polyOp.attach(target_poly, next_obj)

            if rt.isValidNode(target_poly):
                bridged_pairs = set()
                total_bridged = 0
                max_passes = len(sel_objs) * 4

                for _ in range(max_passes):
                    post_loops, post_owners, post_centers, post_radii = classify_post_attach_loops(
                        target_poly, pre_centers, pre_owners
                    )
                    if len(post_loops) < 2:
                        break

                    best_a = -1
                    best_b = -1
                    min_dist = 1e30

                    for i in range(len(post_loops) - 1):
                        if post_owners[i] <= 0:
                            continue
                        for j in range(i + 1, len(post_loops)):
                            if post_owners[j] > 0 and post_owners[i] != post_owners[j]:
                                pair_key = make_owner_pair_key(post_owners[i], post_owners[j])
                                if pair_key not in bridged_pairs:
                                    d = rt.distance(post_centers[i], post_centers[j])
                                    allowed_gap = (
                                        float(var_max_gap.get())
                                        if float(var_max_gap.get()) > 0.0
                                        else max(200.0, (post_radii[i] + post_radii[j]) * 3.5)
                                    )
                                    if d <= allowed_gap and d < min_dist:
                                        min_dist = d
                                        best_a = i
                                        best_b = j

                    if best_a < 0 or best_b < 0:
                        break

                    ok = bridge_loop_pair(
                        target_poly,
                        post_loops[best_a],
                        post_loops[best_b],
                        int(var_segs.get()),
                        bend_deg=float(var_bend.get()),
                        bend_dir_deg=float(var_bend_dir.get()),
                        weld_thresh=float(var_weld.get()),
                    )
                    if not ok:
                        break

                    bridged_pairs.add(make_owner_pair_key(post_owners[best_a], post_owners[best_b]))
                    total_bridged += 1

                if total_bridged == 0:
                    messagebox.showinfo("Closest Loop Bridger", "No nearby cross-object open edge loop pairs found.")

                if rt.isValidNode(target_poly):
                    rt.select(target_poly)
                rt.redrawViews()

    f1 = tk.LabelFrame(root, text="1. Open Cylinder Creator", padx=8, pady=6)
    f1.pack(fill="x", padx=8, pady=6)
    tk.Label(f1, text="Sides (Radial):").grid(row=0, column=0, sticky="w")
    tk.Entry(f1, textvariable=var_sides, width=8).grid(row=0, column=1, sticky="e")
    tk.Checkbutton(f1, text="Detect Tilted Mesh Axis", variable=var_pca).grid(row=1, column=0, columnspan=2, sticky="w")
    tk.Checkbutton(f1, text="Reset XForm & Convert to Poly", variable=var_bake).grid(row=2, column=0, columnspan=2, sticky="w")
    tk.Checkbutton(f1, text="Match Source Sides", variable=var_sync).grid(row=3, column=0, columnspan=2, sticky="w")
    tk.Button(f1, text="Create Open Cylinders", command=on_create).grid(row=4, column=0, columnspan=2, sticky="ew", pady=(4, 0))

    f2 = tk.LabelFrame(root, text="2. Closest Loop Bridger", padx=8, pady=6)
    f2.pack(fill="x", padx=8, pady=(0, 8))
    rows = [
        ("Bridge Segments:", var_segs),
        ("Bend Angle (deg):", var_bend),
        ("Bend Direction (deg):", var_bend_dir),
        ("Max Loop Gap (0=Auto):", var_max_gap),
        ("Weld Threshold:", var_weld),
    ]
    for r_idx, (label, var) in enumerate(rows):
        tk.Label(f2, text=label).grid(row=r_idx, column=0, sticky="w")
        tk.Entry(f2, textvariable=var, width=8).grid(row=r_idx, column=1, sticky="e")
    tk.Button(f2, text="Attach & Bridge Closest Loops", command=on_bridge).grid(
        row=len(rows), column=0, columnspan=2, sticky="ew", pady=(4, 0)
    )

    root.mainloop()


if __name__ == "__main__":
    launch_max_pipe_tool()
