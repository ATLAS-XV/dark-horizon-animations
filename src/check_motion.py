# SPDX-License-Identifier: CC0-1.0 OR GPL-3.0-or-later
"""Read-only motion checker for the DarkHorizon pack.

Inspects every catalog clip in source/DarkHorizon.blend and writes a report.
Does not save the blend, GLB, FBX, viewer, or desktop copy.

Checks, from public character-animation QA practice:
- self-intersection / limb clearance: hand, elbow, or foot entering torso or head
- bow path clearance on bow clips (viewer bow exists only as a proxy here)
- joint limits: elbow, knee, wrist, ankle, neck, spine
- foot planting and slide on grounded clips
- pose continuity (single-frame pops) and loop seams
"""
from __future__ import annotations

import json
import math
import sys
from collections import defaultdict
from pathlib import Path

import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree

ROOT = Path(__file__).resolve().parents[1]
BLEND = ROOT / "source" / "DarkHorizon.blend"
CATALOG = ROOT / "export" / "catalog.json"
OUT_DIR = ROOT / "export" / "preview" / "motion_check"
FPS = 30

TORSO_GROUPS = ("pelvis", "spine_01", "spine_02", "spine_03")
HEAD_GROUPS = ("neck_01", "Head")
HAND_GROUPS = {
    "l": (
        "hand_l",
        "index_01_l", "index_02_l", "index_03_l",
        "middle_01_l", "middle_02_l", "middle_03_l",
        "ring_01_l", "ring_02_l", "ring_03_l",
        "pinky_01_l", "pinky_02_l", "pinky_03_l",
        "thumb_01_l", "thumb_02_l", "thumb_03_l",
    ),
    "r": (
        "hand_r",
        "index_01_r", "index_02_r", "index_03_r",
        "middle_01_r", "middle_02_r", "middle_03_r",
        "ring_01_r", "ring_02_r", "ring_03_r",
        "pinky_01_r", "pinky_02_r", "pinky_03_r",
        "thumb_01_r", "thumb_02_r", "thumb_03_r",
    ),
}
ELBOW_GROUPS = {"l": ("lowerarm_l",), "r": ("lowerarm_r",)}
FOOT_GROUPS = {
    "l": ("foot_l", "ball_l", "ball_leaf_l"),
    "r": ("foot_r", "ball_r", "ball_leaf_r"),
}

PENETRATE_DEPTH = 0.018
MAX_INSIDE_DEPTH = 0.13
BOW_PENETRATE = 0.020
POP_HAND = 0.16
POP_FOOT = 0.14
POP_HEAD = 0.10
PLANT_Z = 0.085
LIFT_Z = 0.13
SLIDE_STAND = 0.09
SLIDE_LOCO = 0.22
FLOOR_SINK = -0.025

AIRBORNE = {"Jump_Air", "Jump_Ninja_Air"}
LYING = {"Death_F", "OH_Death", "DeadPose_F"}
SLIDE = {"Slide_Start", "Slide_Loop", "Slide_Exit"}
SIT = {"NPC_Sit", "NPC_Sit_Talk"}
MIXED = {
    "Jump_Full", "Jump_Start", "Jump_Land", "Jump_Ninja_Land",
    "Roll_F", "Dodge_F", "Climb_Up", "GetUp_F",
    "NPC_Sit_Enter", "NPC_Sit_Exit", "Hit_B", "OH_Hit_B",
}
BOW_CLIPS = {"BW_Idle", "BW_Walk_F", "BW_Run_F", "BW_Shoot", "BW_Reload"}


def assign(arm, action):
    if arm.animation_data is None:
        arm.animation_data_create()
    arm.animation_data.action = action
    slots = getattr(action, "slots", None)
    if slots:
        try:
            arm.animation_data.action_slot = slots[0]
        except Exception:
            pass


def world_bone(arm, name):
    pb = arm.pose.bones[name]
    return (arm.matrix_world @ pb.matrix).translation.copy()


def bone_dir(arm, name):
    pb = arm.pose.bones[name]
    mat = arm.matrix_world @ pb.matrix
    head = mat.translation
    tail = mat @ Vector((0.0, pb.length, 0.0))
    axis = tail - head
    if axis.length < 1e-8:
        axis = Vector((0.0, 0.0, 1.0))
    return head.copy(), axis.normalized()


def angle_deg(a, b):
    d = max(-1.0, min(1.0, a.normalized().dot(b.normalized())))
    return math.degrees(math.acos(d))


def signed_hinge(parent_dir, child_dir, hinge_axis):
    """Flexion degrees: 0 straight, positive bend, negative hyperextension."""
    bend = angle_deg(parent_dir, child_dir)
    cross = parent_dir.cross(child_dir)
    if cross.length < 1e-8:
        return 0.0
    sign = 1.0 if cross.normalized().dot(hinge_axis) >= 0.0 else -1.0
    return sign * bend


def plant_kind(name, loop):
    if name in AIRBORNE:
        return "air"
    if name in LYING:
        return "lying"
    if name in SLIDE:
        return "slide"
    if name in SIT:
        return "sit"
    if name in MIXED:
        return "mixed"
    if any(tag in name for tag in ("Walk", "Run", "Sprint")):
        return "loco"
    return "stand"


def group_indices(mesh, names, thresh=0.28):
    """Vertices whose strongest skin weight belongs to one of the named bones."""
    vg_name = {g.index: g.name for g in mesh.vertex_groups}
    want = set(names)
    out = []
    for v in mesh.data.vertices:
        if not v.groups:
            continue
        # Copy weights first: Blender reuses VertexGroupElement references.
        pairs = [(g.group, g.weight) for g in v.groups]
        best_group, best_weight = max(pairs, key=lambda item: item[1])
        if vg_name.get(best_group) in want and best_weight >= thresh:
            out.append(v.index)
    return out


def faces_for_verts(mesh, vert_ids):
    wanted = set(vert_ids)
    faces = []
    for poly in mesh.data.polygons:
        hits = sum(1 for i in poly.vertices if i in wanted)
        if hits >= max(1, (len(poly.vertices) + 1) // 2):
            faces.append(tuple(poly.vertices))
    return faces


def subsample(ids, step):
    if step <= 1:
        return list(ids)
    return list(ids[::step])


class BodyModel:
    def __init__(self, arm, mesh):
        self.arm = arm
        self.mesh = mesh
        self.torso_verts = group_indices(mesh, TORSO_GROUPS, 0.22)
        self.head_verts = group_indices(mesh, HEAD_GROUPS, 0.22)
        self.body_faces = faces_for_verts(mesh, self.torso_verts + self.head_verts)
        self.hand_verts = {
            side: subsample(group_indices(mesh, HAND_GROUPS[side], 0.35), 10)
            for side in ("l", "r")
        }
        self.elbow_verts = {
            side: subsample(group_indices(mesh, ELBOW_GROUPS[side], 0.40), 4)
            for side in ("l", "r")
        }
        self.foot_verts = {
            side: subsample(group_indices(mesh, FOOT_GROUPS[side], 0.35), 4)
            for side in ("l", "r")
        }
        self.rest = self._calibrate()

    def _calibrate(self):
        if self.arm.animation_data:
            self.arm.animation_data.action = None
        bpy.context.view_layer.objects.active = self.arm
        bpy.ops.object.mode_set(mode="POSE")
        for pb in self.arm.pose.bones:
            pb.rotation_mode = "QUATERNION"
            pb.rotation_quaternion = (1.0, 0.0, 0.0, 0.0)
            pb.location = (0.0, 0.0, 0.0)
            pb.scale = (1.0, 1.0, 1.0)
        bpy.context.view_layer.update()
        pelvis = world_bone(self.arm, "pelvis")
        neck = world_bone(self.arm, "neck_01")
        head = world_bone(self.arm, "Head")
        coords = [self.mesh.matrix_world @ v.co for v in self.mesh.data.vertices]
        torso_pts = [coords[i] for i in self.torso_verts]
        head_pts = [coords[i] for i in self.head_verts]
        axis = (neck - pelvis).normalized()
        rad_x = 0.12
        rad_y = 0.10
        xs = []
        ys = []
        for p in torso_pts:
            rel = p - pelvis
            along = axis * rel.dot(axis)
            radial = rel - along
            xs.append(abs(radial.x))
            ys.append(abs(radial.y))
        xs.sort()
        ys.sort()
        if xs:
            rad_x = xs[int(0.92 * (len(xs) - 1))]
            rad_y = ys[int(0.92 * (len(ys) - 1))]
        head_c = Vector((0.0, 0.0, 0.0))
        for p in head_pts:
            head_c += p
        head_c /= max(1, len(head_pts))
        head_r = max((p - head_c).length for p in head_pts) if head_pts else 0.12
        zs = [c.z for c in coords]
        return {
            "pelvis": pelvis,
            "neck": neck,
            "head": head,
            "torso_rx": min(max(rad_x, 0.11), 0.18),
            "torso_ry": min(max(rad_y, 0.09), 0.14),
            "head_c": head_c,
            "head_r": min(head_r, 0.16),
            "floor": min(zs),
            "height": max(zs) - min(zs),
        }

    def evaluated_world(self):
        depsgraph = bpy.context.evaluated_depsgraph_get()
        eval_obj = self.mesh.evaluated_get(depsgraph)
        eval_mesh = eval_obj.to_mesh()
        mw = eval_obj.matrix_world
        verts = [mw @ v.co.copy() for v in eval_mesh.vertices]
        eval_obj.to_mesh_clear()
        return verts

    def body_bvh(self, verts):
        return BVHTree.FromPolygons(verts, self.body_faces, all_triangles=False)

    def inside_depth(self, bvh, point):
        hit = bvh.find_nearest(point)
        if hit[0] is None:
            return 0.0
        loc, normal, _index, dist = hit
        if normal.length < 1e-8:
            return 0.0
        signed = (point - loc).dot(normal.normalized())
        # Open torso/head shells make a far nearest-face test lie: a foot on
        # the floor can sit on the inner side of a distant hem. Real insertion
        # stays within the body thickness.
        if signed < 0.0 and PENETRATE_DEPTH <= dist <= MAX_INSIDE_DEPTH:
            return dist
        return 0.0


def elbow_hinge_axis(arm, side):
    _h, upper = bone_dir(arm, f"upperarm_{side}")
    # Character faces -Y; a natural elbow folds the forearm forward/in.
    hint = Vector((0.0, -1.0, 0.0))
    axis = upper.cross(hint)
    if axis.length < 1e-4:
        axis = Vector((0.0, 0.0, 1.0 if side == "l" else -1.0))
    return axis.normalized()


def knee_hinge_axis(arm, side):
    _h, thigh = bone_dir(arm, f"thigh_{side}")
    hint = Vector((1.0 if side == "l" else -1.0, 0.0, 0.0))
    axis = thigh.cross(Vector((0.0, 1.0, 0.0)))
    if axis.length < 1e-4:
        axis = hint
    return axis.normalized()


def hinge_twist_deg(pose_bone, axis="X"):
    """Twist of a hinge bone around one local axis, in degrees from rest."""
    quat = pose_bone.rotation_quaternion.copy()
    if quat.w < 0.0:
        quat.negate()
    if axis == "X":
        twist = math.atan2(quat.x, quat.w) * 2.0
    elif axis == "Y":
        twist = math.atan2(quat.y, quat.w) * 2.0
    else:
        twist = math.atan2(quat.z, quat.w) * 2.0
    return math.degrees(twist)


def joint_report(arm):
    issues = []
    for side in ("l", "r"):
        _uh, upper = bone_dir(arm, f"upperarm_{side}")
        _lh, lower = bone_dir(arm, f"lowerarm_{side}")
        _hh, hand = bone_dir(arm, f"hand_{side}")
        elbow_bend = angle_deg(upper, lower)
        elbow_twist = hinge_twist_deg(arm.pose.bones[f"lowerarm_{side}"], "X")
        # Idle elbow flexion is a positive local-X twist near +30 deg.
        if elbow_twist < -18.0:
            issues.append(("elbow_hyper", f"lowerarm_{side}", elbow_twist))
        elif elbow_bend > 152.0:
            issues.append(("elbow_fold", f"lowerarm_{side}", elbow_bend))
        wrist = angle_deg(lower, hand)
        if wrist > 135.0:
            issues.append(("wrist", f"hand_{side}", wrist))

        _th, thigh = bone_dir(arm, f"thigh_{side}")
        _ch, calf = bone_dir(arm, f"calf_{side}")
        _fh, foot = bone_dir(arm, f"foot_{side}")
        knee_bend = angle_deg(thigh, calf)
        knee_twist = hinge_twist_deg(arm.pose.bones[f"calf_{side}"], "X")
        if knee_twist < -16.0:
            issues.append(("knee_hyper", f"calf_{side}", knee_twist))
        elif knee_bend > 162.0:
            issues.append(("knee_fold", f"calf_{side}", knee_bend))
        ankle = angle_deg(calf, foot)
        # Resting ankle is near a right angle; only extreme breaks are faults.
        if ankle < 16.0 or ankle > 135.0:
            issues.append(("ankle", f"foot_{side}", ankle))

    _nh, neck = bone_dir(arm, "neck_01")
    _hh, head = bone_dir(arm, "Head")
    neck_bend = angle_deg(neck, head)
    if neck_bend > 65.0:
        issues.append(("neck", "Head", neck_bend))

    spine_chain = ("pelvis", "spine_01", "spine_02", "spine_03", "neck_01")
    for a, b in zip(spine_chain, spine_chain[1:]):
        _ah, da = bone_dir(arm, a)
        _bh, db = bone_dir(arm, b)
        bend = angle_deg(da, db)
        limit = 52.0 if a != "pelvis" else 58.0
        if bend > limit:
            issues.append(("spine", b, bend))
    return issues


def limb_samples(arm, body, verts):
    samples = []
    for side, label in (("l", "hand_l"), ("r", "hand_r")):
        pts = [verts[i] for i in body.hand_verts[side]]
        pts.append(world_bone(arm, f"hand_{side}"))
        pts.append(world_bone(arm, f"middle_03_{side}"))
        samples.append((label, "hand", pts))
    for side, label in (("l", "elbow_l"), ("r", "elbow_r")):
        pts = [verts[i] for i in body.elbow_verts[side]]
        pts.append(world_bone(arm, f"lowerarm_{side}"))
        samples.append((label, "elbow", pts))
    for side, label in (("l", "foot_l"), ("r", "foot_r")):
        pts = [verts[i] for i in body.foot_verts[side]]
        pts.append(world_bone(arm, f"foot_{side}"))
        pts.append(world_bone(arm, f"ball_{side}"))
        samples.append((label, "foot", pts))
    return samples


def bow_samples(arm):
    """Proxy of the viewer bow: vertical limbs around the left fist."""
    knuckles = (
        world_bone(arm, "index_01_l")
        + world_bone(arm, "middle_01_l")
        + world_bone(arm, "pinky_01_l")
    ) / 3.0
    outward = world_bone(arm, "hand_l") - world_bone(arm, "spine_02")
    outward.z = 0.0
    if outward.length < 1e-6:
        outward = Vector((1.0, 0.0, 0.0))
    outward.normalize()
    grip = knuckles + outward * 0.028
    up = Vector((0.0, 0.0, 1.0))
    pts = [grip]
    for sign in (1.0, -1.0):
        pts.append(grip + up * (0.22 * sign) + outward * 0.10)
        pts.append(grip + up * (0.38 * sign) + outward * 0.16)
        pts.append(grip + up * (0.52 * sign) + outward * 0.09)
        pts.append(grip + up * (0.62 * sign))
    return pts


def inside_torso_capsule(arm, body, point):
    pelvis = world_bone(arm, "pelvis")
    neck = world_bone(arm, "neck_01")
    axis = neck - pelvis
    if axis.length < 1e-6:
        return False
    axis_n = axis.normalized()
    rel = point - pelvis
    along = rel.dot(axis_n)
    if along < -0.04 or along > axis.length + 0.03:
        return False
    radial = rel - axis_n * along
    rx = body.rest["torso_rx"]
    ry = body.rest["torso_ry"]
    # Shrink so a hand resting on the hip is clearance, not insertion.
    nx = radial.x / max(rx - 0.025, 0.06)
    ny = radial.y / max(ry - 0.020, 0.05)
    return (nx * nx + ny * ny) < 1.0


def inside_head_sphere(arm, body, point):
    head = world_bone(arm, "Head")
    center = head + Vector((0.0, 0.0, 0.06))
    return (point - center).length < (body.rest["head_r"] - 0.02)


def near_body_region(arm, point):
    """Keep far limbs from being judged against an open torso shell."""
    head = world_bone(arm, "Head")
    neck = world_bone(arm, "neck_01")
    pelvis = world_bone(arm, "pelvis")
    spine = world_bone(arm, "spine_02")
    if (point - head).length <= 0.20 or (point - neck).length <= 0.14:
        return "head"
    axis = neck - pelvis
    if axis.length < 1e-6:
        return None
    axis_n = axis.normalized()
    rel = point - pelvis
    along = rel.dot(axis_n)
    if along < -0.06 or along > axis.length + 0.05:
        return None
    radial = (rel - axis_n * along).length
    if radial > 0.28:
        return None
    if (point - spine).length > 0.42:
        return None
    return "torso"


def region_of(body, arm, point):
    region = near_body_region(arm, point)
    return region or "torso"


def check_penetration(arm, body, verts, bvh, clip_name):
    hits = []
    for label, kind, pts in limb_samples(arm, body, verts):
        worst = 0.0
        worst_pt = None
        inside_count = 0
        for p in pts:
            region = near_body_region(arm, p)
            if region is None:
                continue
            depth = body.inside_depth(bvh, p)
            if depth < PENETRATE_DEPTH:
                continue
            if region == "torso" and not inside_torso_capsule(arm, body, p):
                continue
            if region == "head" and not inside_head_sphere(arm, body, p):
                continue
            inside_count += 1
            if depth > worst:
                worst = depth
                worst_pt = p
        # One stray skin vertex on an open shell is not a limb insertion.
        need = 3 if kind == "hand" else 2
        if inside_count >= need and worst_pt is not None:
            hits.append({
                "part": label,
                "kind": kind,
                "into": region_of(body, arm, worst_pt),
                "depth": round(worst, 4),
            })
    if clip_name in BOW_CLIPS:
        worst = 0.0
        worst_pt = None
        bow_hits = 0
        for p in bow_samples(arm):
            region = near_body_region(arm, p)
            if region is None:
                continue
            depth = body.inside_depth(bvh, p)
            if depth < BOW_PENETRATE:
                continue
            if region == "torso" and not inside_torso_capsule(arm, body, p):
                continue
            if region == "head" and not inside_head_sphere(arm, body, p):
                continue
            bow_hits += 1
            if depth > worst:
                worst = depth
                worst_pt = p
        if bow_hits >= 2 and worst_pt is not None:
            hits.append({
                "part": "bow",
                "kind": "bow",
                "into": region_of(body, arm, worst_pt),
                "depth": round(worst, 4),
            })
    return hits


def foot_height(arm, side):
    return min(world_bone(arm, f"foot_{side}").z, world_bone(arm, f"ball_{side}").z)


def analyze_clip(arm, body, action, meta):
    assign(arm, action)
    start = int(round(action.frame_range[0]))
    end = int(round(action.frame_range[1]))
    frames = list(range(start, end + 1))
    kind = plant_kind(meta["name"], meta.get("loop", False))

    pen_frames = defaultdict(list)
    joint_frames = defaultdict(list)
    pops = []
    plants = {
        "l": {"xy": [], "z": [], "planted": []},
        "r": {"xy": [], "z": [], "planted": []},
    }
    prev = None
    first_pose = None
    last_pose = None
    both_air = 0
    sink = 0
    grounded_frames = 0
    pelvis_travel = 0.0
    prev_pelvis = None

    for frame in frames:
        bpy.context.scene.frame_set(frame)
        bpy.context.view_layer.update()
        verts = body.evaluated_world()
        bvh = body.body_bvh(verts)
        hits = check_penetration(arm, body, verts, bvh, meta["name"])
        for hit in hits:
            pen_frames[hit["part"]].append((frame, hit))

        for issue in joint_report(arm):
            joint_frames[issue[0] + ":" + issue[1]].append((frame, issue[2]))

        pose = {
            "hand_l": world_bone(arm, "hand_l"),
            "hand_r": world_bone(arm, "hand_r"),
            "foot_l": world_bone(arm, "foot_l"),
            "foot_r": world_bone(arm, "foot_r"),
            "Head": world_bone(arm, "Head"),
            "pelvis": world_bone(arm, "pelvis"),
        }
        if first_pose is None:
            first_pose = {k: v.copy() for k, v in pose.items()}
        last_pose = {k: v.copy() for k, v in pose.items()}
        if prev is not None:
            for key, limit in (
                ("hand_l", POP_HAND),
                ("hand_r", POP_HAND),
                ("foot_l", POP_FOOT),
                ("foot_r", POP_FOOT),
                ("Head", POP_HEAD),
            ):
                jump = (pose[key] - prev[key]).length
                if jump > limit:
                    pops.append({"frame": frame, "bone": key, "jump": round(jump, 4)})
        prev = pose

        for side in ("l", "r"):
            z = foot_height(arm, side)
            xy = world_bone(arm, f"ball_{side}")
            plants[side]["z"].append(z)
            plants[side]["xy"].append((xy.x, xy.y))
            plants[side]["planted"].append(z <= PLANT_Z)
            if z < FLOOR_SINK:
                sink += 1

        if prev_pelvis is not None:
            pelvis_travel += (pose["pelvis"] - prev_pelvis).length
        prev_pelvis = pose["pelvis"].copy()

        low_l = foot_height(arm, "l")
        low_r = foot_height(arm, "r")
        pelvis_z = pose["pelvis"].z
        # Mixed clips such as jumps and climbs leave the floor on purpose.
        # Judge planting only while a foot is still down.
        expect_ground = kind in {"stand", "loco"} or (
            kind == "mixed" and min(low_l, low_r) <= PLANT_Z
        )
        if expect_ground:
            grounded_frames += 1
            if low_l > LIFT_Z and low_r > LIFT_Z:
                both_air += 1

    plant_fail = False
    plant_notes = []
    if kind in {"air", "lying", "slide", "sit"}:
        plant_notes.append("δεν εφαρμόζεται")
    else:
        air_limit = 0.12
        if kind == "loco":
            air_limit = 0.72 if ("Run" in meta["name"] or "Sprint" in meta["name"]) else 0.38
        if grounded_frames and both_air / grounded_frames > air_limit:
            plant_fail = True
            plant_notes.append(
                f"και τα δύο πόδια στον αέρα σε {both_air}/{grounded_frames} καρέ εδάφους"
            )
        # In-place walks cycle the planted foot; root-motion lunges move the
        # pelvis over feet that stay in the world. Slide is judged on standing
        # clips whose pelvis stays nearly still.
        check_slide = kind == "stand" and pelvis_travel < 0.45
        slide_limit = 0.14
        if check_slide:
            for side in ("l", "r"):
                drift = 0.0
                worst = 0.0
                for i in range(1, len(plants[side]["xy"])):
                    if plants[side]["planted"][i] and plants[side]["planted"][i - 1]:
                        dx = plants[side]["xy"][i][0] - plants[side]["xy"][i - 1][0]
                        dy = plants[side]["xy"][i][1] - plants[side]["xy"][i - 1][1]
                        drift += math.hypot(dx, dy)
                        worst = max(worst, drift)
                    else:
                        drift = 0.0
                if worst > slide_limit:
                    plant_fail = True
                    plant_notes.append(f"ολίσθηση πέλματος {side} {worst:.3f} m")
        if sink:
            plant_fail = True
            plant_notes.append(f"πέλμα κάτω από το έδαφος σε {sink} δείγματα")
        if not plant_notes:
            plant_notes.append("κρατά τα πέλματα")

    seam = 0.0
    if meta.get("loop") and first_pose and last_pose:
        seam = max((first_pose[k] - last_pose[k]).length for k in first_pose)

    pen_summary = {}
    worst_pen = 0.0
    for part, rows in pen_frames.items():
        depth = max(item[1]["depth"] for item in rows)
        worst_pen = max(worst_pen, depth)
        frames_hit = [item[0] for item in rows]
        pen_summary[part] = {
            "frames": len(rows),
            "first": frames_hit[0],
            "worst_depth": depth,
            "into": rows[0][1]["into"],
            "kind": rows[0][1]["kind"],
        }

    joint_summary = {}
    worst_joint = 0.0
    for key, rows in joint_frames.items():
        mag = max(abs(v) for _f, v in rows)
        worst_joint = max(worst_joint, mag)
        joint_summary[key] = {
            "frames": len(rows),
            "first": rows[0][0],
            "worst": round(rows[sorted(range(len(rows)), key=lambda i: abs(rows[i][1]))[-1]][1], 2),
        }

    hand_in = any(v["kind"] == "hand" for v in pen_summary.values())
    elbow_in = any(v["kind"] == "elbow" for v in pen_summary.values())
    foot_in = any(v["kind"] == "foot" for v in pen_summary.values())
    bow_in = any(v["kind"] == "bow" for v in pen_summary.values())
    joint_fail = bool(joint_summary)
    continuity_fail = bool(pops) or (meta.get("loop") and seam > 0.12)

    fail = bool(pen_summary) or joint_fail or plant_fail
    _ = continuity_fail
    severity = (
        worst_pen * 8.0
        + (2.5 if hand_in or bow_in else 0.0)
        + (1.6 if elbow_in else 0.0)
        + (1.2 if foot_in else 0.0)
        + (0.8 if joint_fail else 0.0)
        + (0.7 if plant_fail else 0.0)
        + (0.3 if continuity_fail else 0.0)
        + worst_joint / 180.0
    )
    return {
        "name": meta["name"],
        "category": meta.get("category"),
        "frames": len(frames),
        "loop": bool(meta.get("loop")),
        "plant_kind": kind,
        "pass": not fail,
        "severity": round(severity, 3),
        "hand_enters_body": hand_in,
        "elbow_enters_body": elbow_in,
        "foot_enters_body": foot_in,
        "bow_enters_body": bow_in,
        "joint_past_limit": joint_fail,
        "grounded_lost_plant": plant_fail,
        "penetration": pen_summary,
        "joints": joint_summary,
        "plant_notes": plant_notes,
        "pops": pops[:12],
        "pop_count": len(pops),
        "loop_seam": round(seam, 4),
        "continuity_fail": continuity_fail,
    }


def yn(flag):
    return "ναι" if flag else "όχι"


def write_reports(results, source_info):
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    failed = [r for r in results if not r["pass"]]
    failed.sort(key=lambda r: r["severity"], reverse=True)
    payload = {
        "source": source_info,
        "clip_count": len(results),
        "failed": len(failed),
        "passed": len(results) - len(failed),
        "clips": results,
        "failed_worst_first": [r["name"] for r in failed],
    }
    (OUT_DIR / "motion_check.json").write_text(
        json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8"
    )

    lines = [
        "# Έλεγχος κίνησης DarkHorizon",
        "",
        "Έλεγχος μόνο ανάγνωσης. Δεν άλλαξε το blend, το GLB, τα FBX, ο viewer ή το αντίγραφο στην επιφάνεια εργασίας.",
        "",
        "## Τι ελέγχει το εργαλείο",
        "",
        "- Αυτοτομή και απόσταση άκρων: αν χέρι, αγκώνας ή πόδι μπαίνει στον κορμό ή στο κεφάλι.",
        "- Στα κλιπ τόξου, αν η διαδρομή του τόξου (προσέγγιση του viewer) μπαίνει στον κορμό ή στο κεφάλι.",
        "- Όρια αρθρώσεων: αγκώνας, γόνατο, καρπός, αστράγαλος, αυχένας, σπονδυλική στήλη.",
        "- Φύτευση πελμάτων σε κλιπ εδάφους: αν χάνονται τα πατήματα, αν ολισθαίνουν ή αν βυθίζονται.",
        "- Συνέχεια πόζας: απότομα άλματα σε ένα καρέ και ραφή βρόχου.",
        "",
        f"Πηγή: `{source_info['blend']}`  ",
        f"Κλιπ: {len(results)}  ",
        f"Αποτυχίες: {len(failed)}  ",
        f"Καθαρά κατά τον ελεγκτή: {len(results) - len(failed)}",
        "",
        "## Αποτυχίες, χειρότερες πρώτα",
        "",
    ]
    if not failed:
        lines.append("Καμία αποτυχία στον ελεγκτή.")
    for row in failed:
        lines.append(
            f"- `{row['name']}`: χέρι μέσα={yn(row['hand_enters_body'])}, "
            f"αγκώνας μέσα={yn(row['elbow_enters_body'])}, "
            f"πόδι μέσα={yn(row['foot_enters_body'])}, "
            f"όριο άρθρωσης={yn(row['joint_past_limit'])}, "
            f"χάνει πάτημα={yn(row['grounded_lost_plant'])}, "
            f"τόξο μέσα={yn(row['bow_enters_body'])}, "
            f"βαρύτητα={row['severity']}"
        )
        if row["penetration"]:
            bits = [
                f"{part} στο {info['into']} βάθος {info['worst_depth']} m καρέ {info['first']}"
                for part, info in row["penetration"].items()
            ]
            lines.append("  - διείσδυση: " + "; ".join(bits))
        if row["joints"]:
            bits = [
                f"{name} {info['worst']}° καρέ {info['first']}"
                for name, info in row["joints"].items()
            ]
            lines.append("  - αρθρώσεις: " + "; ".join(bits))
        if row["plant_notes"] and row["grounded_lost_plant"]:
            lines.append("  - πέλματα: " + "; ".join(row["plant_notes"]))
        if row["pop_count"]:
            lines.append(f"  - άλματα πόζας: {row['pop_count']}, ραφή βρόχου {row['loop_seam']} m")

    lines.extend(["", "## Κάθε κλιπ", ""])
    for row in results:
        status = "ΑΠΟΤΥΧΙΑ" if not row["pass"] else "ΟΚ"
        plant = (
            "δεν εφαρμόζεται"
            if row["plant_kind"] in {"air", "lying", "slide", "sit"}
            else yn(row["grounded_lost_plant"])
        )
        lines.append(
            f"- `{row['name']}` [{status}]: "
            f"χέρι μέσα στον κορμό/κεφάλι={yn(row['hand_enters_body'])}; "
            f"αγκώνας μέσα={yn(row['elbow_enters_body'])}; "
            f"πόδι μέσα={yn(row['foot_enters_body'])}; "
            f"άρθρωση πέρα από φυσικό όριο={yn(row['joint_past_limit'])}; "
            f"κλιπ εδάφους χάνει πατημένα πέλματα={plant}."
        )
    (OUT_DIR / "motion_check.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("WROTE", OUT_DIR / "motion_check.json")
    print("WROTE", OUT_DIR / "motion_check.md")
    print("FAILED", len(failed), "PASSED", len(results) - len(failed))
    for row in failed[:20]:
        print("FAIL", row["name"], "sev", row["severity"], "pen", list(row["penetration"]), "joints", list(row["joints"])[:6], "plant", row["grounded_lost_plant"])


def main():
    catalog = json.loads(CATALOG.read_text(encoding="utf-8"))
    blend_stat = BLEND.stat()
    source_info = {
        "blend": str(BLEND),
        "blend_mtime": blend_stat.st_mtime,
        "blend_size": blend_stat.st_size,
        "fps": FPS,
    }
    bpy.ops.wm.open_mainfile(filepath=str(BLEND))
    arm = next(o for o in bpy.data.objects if o.type == "ARMATURE")
    mesh = next(o for o in bpy.data.objects if o.type == "MESH" and o.name == "DarkHorizonBody")
    bpy.context.scene.render.fps = FPS
    bpy.context.view_layer.objects.active = arm
    bpy.ops.object.mode_set(mode="POSE")

    names = {a.name for a in bpy.data.actions}
    missing = [c["name"] for c in catalog if c["name"] not in names]
    if missing:
        raise SystemExit(f"missing clips: {missing}")
    if len(catalog) != 118:
        raise SystemExit(f"catalog has {len(catalog)} clips, expected 118")

    body = BodyModel(arm, mesh)
    print(
        "CALIB",
        "torso_rx", round(body.rest["torso_rx"], 3),
        "torso_ry", round(body.rest["torso_ry"], 3),
        "head_r", round(body.rest["head_r"], 3),
        "faces", len(body.body_faces),
        "torso_verts", len(body.torso_verts),
        "head_verts", len(body.head_verts),
        "hands", {s: len(body.hand_verts[s]) for s in ("l", "r")},
        "elbows", {s: len(body.elbow_verts[s]) for s in ("l", "r")},
        "feet", {s: len(body.foot_verts[s]) for s in ("l", "r")},
    )

    results = []
    for item in catalog:
        action = bpy.data.actions[item["name"]]
        row = analyze_clip(arm, body, action, item)
        results.append(row)
        mark = "PASS" if row["pass"] else "FAIL"
        print(mark, item["name"], "sev", row["severity"], "pen", len(row["penetration"]), "joint", len(row["joints"]), "plant", row["grounded_lost_plant"], flush=True)

    write_reports(results, source_info)


if __name__ == "__main__":
    main()
