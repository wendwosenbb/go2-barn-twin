# Mid-360 asset builder (laptop, no GPU): turns the measured pattern into Mid360.usdc, a reusable
# RTX lidar asset you reference into any scene, like NVIDIA's OS1.usd.
#
# Run:  python build_mid360_asset.py            (venv active; reads the npz written by mid360_twin.py)
#       python build_mid360_asset.py --check    (validate an existing Mid360.usdc only)
#       python build_mid360_asset.py --overbudget  (Mid360_c3_overbudget.usdc for mid360_probe.py
#                                                    --exp c3: deliberately 12.2 MiB in one prim)
# Out:  third_party/livox_scan_mode/Mid360.usdc  (contains the third-party pattern: git-ignored;
#       this script is public, so anyone with the CSV can rebuild the asset)
#
# Layout (Lesson 3 notes, "One prim per LASER"; same pattern as the shipped OS1):
#   /Mid360                 Xform, kind = component, defaultPrim     <- the mount pose goes HERE
#       housing             reference to Mid360_housing.usdc (Livox CAD via step_to_usd.py), ACTIVE + rangeOffsetM (step 3c)
#       variant set "build":
#         lasers4_states40  laser_0..laser_3: OmniLidar, 40 states x 5,000 emitters each (3.05 MiB)
#         single_states16   laser_all: one OmniLidar, 16 states x 20,000 emitters (4.88 MiB)
#
# What Part B fixed (inspect_emitter_states.txt, Dec 6), copied here as rules:
#   - Per state k: apply the token "OmniSensorGenericLidarCoreEmitterStateAPI:sNNN" (k = 1..N,
#     3 digits) and author omni:sensor:Core:emitterState:sNNN:<field>. Applying creates no
#     attributes: you author them.
#   - Author ONLY azimuthDeg, elevationDeg (float[]), fireTimeNs, channelId (uint[]): 16 B per
#     emitter. Every optional array authored adds 4 B/emitter and breaks the budget.
#   - Every array of a state has exactly numberOfEmitters entries. channelId counts from 1.
#   - No tickRate / emitterStateCount attributes in 6.1: the state count IS the number of
#     applied instances; the frame rate is scanRateBaseHz.
#   - The laptop has no NVIDIA schema plugin: use prim.AddAppliedSchema(token) (no check: spell
#     tokens exactly) and CreateAttribute(name, Sdf.ValueTypeNames.X, custom=False).
#   - Budget ~5 MiB of emitter data per prim (forum figure; ZVISION ML-Xs ships 4.12 MiB in one).
#
# Strategy: the asset is built ONCE, validated on the laptop, then referenced by every later
# experiment (C1-C3, D, E). A bug found here costs a minute; the same bug found on the VM shows
# up as "0 points, no error" and costs a session.

# --- 0. Imports and constants ----------------------------------------------------------------
# os, sys, numpy, pxr (Usd, UsdGeom, Sdf, Vt, Kind).
# HERE = folder of this file (built from __file__, the Lesson 3 path rule).
# NPZ = HERE/../../../data/mid360/mid360_pattern_own.npz  (our own recording, bag_to_pattern.py;
#   publishable). The CSV-derived third_party/livox_scan_mode/mid360_emitter_states.npz has the
#   same keys and layout and stays usable for private comparisons.
# OUT = same folder, "Mid360.usdc" (.usdc: binary crate; 800,000 angles as text would be huge)
# Constants: FRAME_NS = 100_000_000; LASERS = 4; BUDGET = 5 * 2**20; BYTES_PER_EMITTER = 16.
# SCHEMA_STATE = "OmniSensorGenericLidarCoreEmitterStateAPI"
# CORE_SCHEMAS = ["OmniSensorGenericLidarCoreAPI", "OmniSensorAPI"]   (the OS1's list, minus
#   the encryption API: ours isn't encrypted)
# HOUSING = same folder, "Mid360_housing.usdc" (written by step_to_usd.py: run it first).
# OPTICAL_CENTER_Z = ? m above the mounting face. Candidate: the CAD's own origin, which
#   step_to_usd.py puts 25.92 mm above the base (stored as customData barn:cadOriginZ on the
#   housing). CAD origins are often, not always, the sensor frame: confirm with the
#   coordinate-system figure in Livox's Mid-360 user manual and write the source next to it.
#   Same figure: which way +X points. The CAD puts the connector at +X; if Livox's X axis points
#   the other way, rotate the housing 180 deg about Z (the pattern's azimuth 0 must be Livox's +X).
import os
import sys
import numpy as np
from pxr import Usd, UsdGeom, Sdf, Vt, Kind
HERE = os.path.dirname(__file__)
NPZ = os.path.join(os.path.abspath(HERE), '../../..', 'data/mid360/mid360_pattern_own.npz')
TP = os.path.join(os.path.abspath(HERE), '../../../third_party/livox_scan_mode')
OUT = os.path.join(TP, 'Mid360.usdc')
FRAME_NS = 100_000_000
LASERS = 4
BUDGET = 5*2**20
BYTES_PER_EMITTER = 16
SCHEMA_STATE = "OmniSensorGenericLidarCoreEmitterStateAPI"
CORE_SCHEMAS = ["OmniSensorGenericLidarCoreAPI", "OmniSensorAPI"]
HOUSING = './Mid360_housing.usdc'
OPTICAL_CENTER_Z = 0.047
RANGE_OFFSET_M = 0.05      # > farthest housing hit (0.0217 m), < nearRangeM (0.1 m): skips our own housing
# --- 1. Load and prepare the arrays ------------------------------------------------------------
# np.load(NPZ): azimuthDeg, elevationDeg (float32), fireTimeNs, channelId (uint32), each shaped
# (LASERS, n_frames, per_state) = laser, frame, firing: (4, 40, 5000) for both the own bag
# (bag_to_pattern.py cuts the continuous firing stream into blocks of exactly 20,000) and the CSV
# npz. Read the shape anyway, don't hard-code it; fail fast if LASERS != 4.
# Print the npz's provenance (source, frames, no_return_fraction, unreliable_fraction) into the
# asset's customData, and REFUSE to build if unreliable_fraction > 1%: those firings' directions
# are interpolated over long no-return gaps and are not known (bag_to_pattern.py, rule 1).
pattern_array = np.load(NPZ)
azimuth, elevation = pattern_array['azimuthDeg'], pattern_array['elevationDeg']       # (4, 40, 5000) float32
fireTime, channelid = pattern_array['fireTimeNs'], pattern_array['channelId']       # (4, 40, 5000) float32
 
# Timing: MEASURED by the bag (Dec 7), so C0 copies fireTimeNs as it is. The 4 lasers do NOT
# fire together: line 0, 1, 2, 3 fire one after the other, 4,947 ns apart inside a packet, 5,000
# ns on average (200,000 points/s). The CSV npz's row-index times (i x 5,000 ns) were right; the
# Part A Q4 "fire together, j x 20 us" decision is withdrawn.
# channelId: 1..per_state per prim (every shipped profile numbers its emitters 1..N: OS1
#   1..128, Example 1..50,000). The laser number lives in the prim name (laser_k); Part E maps
#   it to the driver's "line" field. [OPEN, test in C1: does the renderer need unique channelIds?]
lasers, n_frames, per_state = azimuth.shape
if lasers != LASERS:
    raise SystemExit(f"expected {LASERS} lasers, got {lasers}")
if float(pattern_array["unreliable_fraction"]) > 0.01:
    raise SystemExit(f"unreliable_fraction {float(pattern_array['unreliable_fraction']):.2%} > 1%: re-record")

# Variant lasers4_states40: nothing to prepare. Laser k's states are az[k], el[k], t[k], ch[k], each (40, 5000).

# Variant single_states16: one prim holding all 4 lasers, in firing order (laser 0, 1, 2, 3 of
# firing j, then firing j+1), first 16 frames:
def interleave(x, n=16):               # (4, n, 5000) -> (n, 20000); n = frames kept
    return x[:, :n].transpose(1, 2, 0).reshape(n, -1)
az16, el16, t16 = interleave(azimuth), interleave(elevation), interleave(fireTime)
ch1 = np.tile(np.arange(1, 4 * per_state + 1, dtype=np.uint32), (16, 1))
# For single_states16: concatenate the 4 lasers of each frame into one list in FIRING order
# (firing j of lasers 0, 1, 2, 3, then j + 1: the bag's arrival order), the first 16 frames
# only, with their own fireTimeNs; channelId 1..(4 x per_state).

# --- 2. author_lidar(stage, path, az, el, t_ns, ch) --------------------------------------------
# One OmniLidar with all its states; az/el/t_ns/ch shaped (n_states, n_emitters).
# a. prim = stage.DefinePrim(path, "OmniLidar"); identity transform except
#    translate (0, 0, OPTICAL_CENTER_Z): all lasers share the optical centre (Lesson 3 notes).
# b. prim.AddAppliedSchema(s) for each of CORE_SCHEMAS.
# c. Prim-level settings: a dict {name: (Sdf.ValueTypeNames.X, value)} authored in one loop
#    under "omni:sensor:Core:" (types from the report: token / uint / float):
#      scanType          Token  "SOLID_STATE"
#      rayType           Token  "IDEALIZED"
#      numberOfEmitters  UInt   n_emitters      numberOfChannels  UInt  n_emitters
#      scanRateBaseHz    UInt   10   reportRateBaseHz  UInt  10   patternFiringRateHz  UInt  10
#      stateResolutionStep UInt 1
#      nearRangeM        Float  0.1     farRangeM  Float  40.0   (datasheet: 0.1 m; 40 m @ 10%)
#      rangeOffsetM      Float  RANGE_OFFSET_M  (rays start past our own housing: step 3c)
#      minReflectance    Float  0.1     maxReturns UInt   1      (first return, like our spec)
#      rangeAccuracyM    Float  0.02    (datasheet: <= 2 cm @ 10 m)
#      azimuthErrorStd / elevationErrorStd  Float 0.0  (IDEAL for C1-C3: noise is Lesson 4;
#        the Example ships 0.025 deg; the datasheet's < 0.15 deg goes in then)
#      accumulateOutputs Bool True; intensityMappingType Token "LINEAR";
#      intensityProcessing Token "NORMALIZATION"; skipDroppingInvalidPoints Bool False
#        (all four authored the same on the OS1 AND the Example: copy them)
#    Leave everything else at its fallback (numLines / numRaysPerLine are for grid patterns).
# d. For k in 1..n_states: inst = f"s{k:03d}"; AddAppliedSchema(f"{SCHEMA_STATE}:{inst}");
#    author the 4 arrays with Vt.FloatArray.FromNumpy(x.astype(np.float32)) /
#    Vt.UIntArray.FromNumpy(x.astype(np.uint32)) (Lesson 3 notes, "How to apply emitter states").
def author_lidar(stage, path, az, el, t_ns, ch):
    n_states, n_emitters = az.shape
    prim = stage.DefinePrim(path, "OmniLidar")
    # Xformable.AddTranslateOp, not XformCommonAPI: on the laptop "OmniLidar" is an unknown type,
    # and XformCommonAPI then returns False WITHOUT raising, leaving the prim at the origin.
    UsdGeom.Xformable(prim).AddTranslateOp().Set((0, 0, OPTICAL_CENTER_Z))
    for s in CORE_SCHEMAS:
        prim.AddAppliedSchema(s)
    core_settings = {
        'scanType': (Sdf.ValueTypeNames.Token, "SOLID_STATE"),
        'rayType': (Sdf.ValueTypeNames.Token, "IDEALIZED"),
        'numberOfEmitters': (Sdf.ValueTypeNames.UInt, n_emitters),
        'numberOfChannels': (Sdf.ValueTypeNames.UInt, n_emitters),
        'scanRateBaseHz': (Sdf.ValueTypeNames.UInt, 10),
        'reportRateBaseHz': (Sdf.ValueTypeNames.UInt, 10),
        'patternFiringRateHz': (Sdf.ValueTypeNames.UInt, 10),
        'stateResolutionStep': (Sdf.ValueTypeNames.UInt, 1),
        'nearRangeM': (Sdf.ValueTypeNames.Float, 0.1),
        'rangeOffsetM': (Sdf.ValueTypeNames.Float, RANGE_OFFSET_M),
        'farRangeM': (Sdf.ValueTypeNames.Float, 40.0),
        'maxReturns': (Sdf.ValueTypeNames.UInt, 1),
        'intensityMappingType': (Sdf.ValueTypeNames.Token, 'LINEAR'),
        'minReflectance': (Sdf.ValueTypeNames.Float, 0.1),
        'rangeAccuracyM': (Sdf.ValueTypeNames.Float, 0.02),
        'azimuthErrorStd': (Sdf.ValueTypeNames.Float, 0.0),
        'elevationErrorStd': (Sdf.ValueTypeNames.Float, 0.0),
        'accumulateOutputs': (Sdf.ValueTypeNames.Bool, True),
        'intensityProcessing': (Sdf.ValueTypeNames.Token, "NORMALIZATION"),
        'skipDroppingInvalidPoints': (Sdf.ValueTypeNames.Bool, False),
    }
    for name, (val_type, val) in core_settings.items():
        prim.CreateAttribute(f"omni:sensor:Core:{name}", val_type, custom=False).Set(val)    
    # d. Apply emitter state schemas and author per-state arrays
    for idx in range(n_states):
        inst = f"s{idx + 1:03d}"
        prim.AddAppliedSchema(f"{SCHEMA_STATE}:{inst}")
        prefix = f"omni:sensor:Core:emitterState:{inst}:"

        prim.CreateAttribute(f"{prefix}azimuthDeg", Sdf.ValueTypeNames.FloatArray, custom=False).Set(
            Vt.FloatArray.FromNumpy(np.ascontiguousarray(az[idx], dtype=np.float32))
        )
        prim.CreateAttribute(f"{prefix}elevationDeg", Sdf.ValueTypeNames.FloatArray, custom=False).Set(
            Vt.FloatArray.FromNumpy(np.ascontiguousarray(el[idx], dtype=np.float32))
        )
        prim.CreateAttribute(f"{prefix}fireTimeNs", Sdf.ValueTypeNames.UIntArray, custom=False).Set(
            Vt.UIntArray.FromNumpy(np.ascontiguousarray(t_ns[idx], dtype=np.uint32))
        )
        prim.CreateAttribute(f"{prefix}channelId", Sdf.ValueTypeNames.UIntArray, custom=False).Set(
            Vt.UIntArray.FromNumpy(np.ascontiguousarray(ch[idx], dtype=np.uint32))
        )

    return prim
# --- 3. build(out_path) ---------------------------------------------------------------------
# a. Usd.Stage.CreateNew(out_path); upAxis Z, metersPerUnit 1.0 (scene conventions).
# b. /Mid360 Xform; Usd.ModelAPI(root).SetKind(Kind.Tokens.component); SetDefaultPrim(root).
#    customData barn:source = "livox_scan_mode/mid360.csv", barn:built = today.
# c. housing: a prim "housing" under /Mid360 that REFERENCES HOUSING (relative path
#    "./Mid360_housing.usdc": both files live in the same folder, so the asset moves as a pair),
#    left ACTIVE so the sensor is visible in every scene. The beams start inside it, and the RTX
#    lidar hits any active geometry, guide purpose included (Lesson 2, pitfall 9: the scan
#    layer): without a fix every ray stops on the housing (all within 21.7 mm: ray-cast of
#    1,080 beam directions, -8..54.2 deg, against the mesh; below nearRangeM) and the twin
#    returns 0 points. The fix is RANGE_OFFSET_M (step 2c): rays start 5 cm out, past the
#    housing and still inside the 0.1 m blind zone, so no real return is lost. NVIDIA staff give
#    rangeOffset for this self-hit; Isaac Sim 6.1 itself is unconfirmed [OPEN, C1: same point
#    count with the housing active and inactive]. If C1 fails, author it inactive again.
# d. vset = root.GetVariantSets().AddVariantSet("build"); for each variant name:
#    vset.AddVariant(name); vset.SetVariantSelection(name);
#    with vset.GetVariantEditContext(): author_lidar(...) for its prims.
#    Finish with SetVariantSelection("lasers4_states40") (the default).
# e. stage.GetRootLayer().Save(); print the file size in MiB.
def new_asset_stage(out_path):
    """Steps 3a-3c, shared by both builds: stage, /Mid360 root, housing reference."""
    stage = Usd.Stage.CreateNew(out_path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    mid360 = UsdGeom.Xform.Define(stage, '/Mid360')
    stage.SetDefaultPrim(mid360.GetPrim())
    housing = UsdGeom.Xform.Define(stage, mid360.GetPath().AppendPath('housing'))
    housing.GetPrim().GetReferences().AddReference(HOUSING)
    Usd.ModelAPI(mid360.GetPrim()).SetKind(Kind.Tokens.component)

    return stage, mid360


def build(out_path):
    stage, mid360 = new_asset_stage(out_path)
    # --- variants: what each one contains, as data (name -> list of (prim name, az, el, t, ch)) ---
    VARIANTS = {
        "lasers4_states40": [(f"laser_{k}", azimuth[k], elevation[k], fireTime[k], channelid[k])
                             for k in range(lasers)],                  # 4 prims, each (40, 5000)
        "single_states16":  [("laser_all", az16, el16, t16, ch1)],      # 1 prim, (16, 20000)
    }

    vset = mid360.GetPrim().GetVariantSets().AddVariantSet("build")
    for name, lidars in VARIANTS.items():
        vset.AddVariant(name)
        vset.SetVariantSelection(name)               # the edit context writes into the SELECTED variant
        with vset.GetVariantEditContext():           # from here on, edits land inside {build=name}
            for prim_name, az, el, t, ch in lidars:
                author_lidar(stage, mid360.GetPath().AppendChild(prim_name), az, el, t, ch)
    vset.SetVariantSelection("lasers4_states40")     # the default a user gets on open

    stage.GetRootLayer().Save()
    print(f"{out_path}: {os.path.getsize(out_path) / 2**20:.2f} MiB")

# --- 4. validate(out_path): runs after every build, and alone with --check --------------------
# Reopen the file (fresh Usd.Stage.Open: test what's on disk, not what's in memory). For EACH
# variant of "build" (select it, then look for OmniLidar prims again):
#   - prims found, expected count (4 or 1)
#   - per prim: states = applied "EmitterStateAPI" tokens (40 or 16); core schemas present
#   - per state: the 4 arrays exist, type names "float[]" / "uint[]", length == numberOfEmitters;
#     no OTHER emitterState fields authored (budget)
#   - fireTimeNs within 0..FRAME_NS and non-decreasing; channelId == 1..N
#   - elevation within -7.3..52.3 deg (the pattern's own range from Part A)
#   - bytes of emitter data per prim <= BUDGET (print MiB, and the headroom)
# Print one PASS/FAIL line per check and a final verdict; exit non-zero on any FAIL.
# Expected: lasers4_states40 -> 4 prims x 40 states x 5,000, 3.05 MiB each;
#           single_states16  -> 1 prim x 16 states x 20,000, 4.88 MiB.
# Elevation: compare with the npz value for value instead of a fixed range. The CSV spans
# -7.3..52.3 deg, our own bag -7.9..54.2 deg: a hard-coded range fails one or the other.
EXPECTED = {"lasers4_states40": (4, 40, 5000),          # variant -> (prims, states, emitters)
            "single_states16":  (1, 16, 20000)}
FIELDS = {"azimuthDeg": "float[]", "elevationDeg": "float[]",   # the ONLY fields allowed, with
          "fireTimeNs": "uint[]", "channelId": "uint[]"}         # their USD type names
STATE_NS = "omni:sensor:Core:emitterState:"


def source_arrays(variant, prim_name):
    """What build() was asked to write into this prim: the npz cube cut the same way."""
    if variant == "single_states16":
        return {"azimuthDeg": az16, "elevationDeg": el16, "fireTimeNs": t16, "channelId": ch1}
    k = int(prim_name.split("_")[1])                               # laser_k -> k
    return {"azimuthDeg": azimuth[k], "elevationDeg": elevation[k],
            "fireTimeNs": fireTime[k], "channelId": channelid[k]}


def validate(out_path):
    stage = Usd.Stage.Open(out_path)                     # fresh open: test what's ON DISK
    stage.SetEditTarget(stage.GetSessionLayer())         # variant switching below must not dirty the file
    root = stage.GetDefaultPrim()
    vset = root.GetVariantSets().GetVariantSet("build")
    failures = 0

    def check(cond, msg):                                # one PASS/FAIL line, count the FAILs
        nonlocal failures
        failures += not cond
        print(f"  {'PASS' if cond else 'FAIL'}  {msg}")

    check(root.GetPath() == Sdf.Path("/Mid360"), f"defaultPrim {root.GetPath()}")
    check(vset.GetVariantSelection() == "lasers4_states40",
          f"default variant {vset.GetVariantSelection()!r}")
    check(sorted(vset.GetVariantNames()) == sorted(EXPECTED), f"variants {vset.GetVariantNames()}")
    housing = root.GetChild("housing")
    check(housing.IsActive() and len(housing.GetChildren()) == 4,
          f"housing active, reference resolves ({[c.GetName() for c in housing.GetChildren()]})")

    for variant, (n_prims, n_states, n_emit) in EXPECTED.items():
        vset.SetVariantSelection(variant)                # recomposes: other variant's prims vanish
        print(f"\n[{variant}]")
        lidars = [p for p in root.GetChildren() if p.GetTypeName() == "OmniLidar"]
        check(len(lidars) == n_prims, f"{len(lidars)} OmniLidar prims (want {n_prims})")

        for prim in lidars:
            name = prim.GetName()
            # Raw apiSchemas metadata, not GetAppliedSchemas(): without NVIDIA's schema plugin
            # (laptop) GetAppliedSchemas() hides every token it doesn't know, i.e. all of ours.
            applied = list(prim.GetMetadata("apiSchemas").GetAddedOrExplicitItems())
            states = [s for s in applied if s.startswith(SCHEMA_STATE + ":")]
            want = [f"{SCHEMA_STATE}:s{k:03d}" for k in range(1, n_states + 1)]
            check(all(s in applied for s in CORE_SCHEMAS), f"{name}: core schemas applied")
            check(states == want, f"{name}: {len(states)} emitter-state schemas, s001..s{n_states:03d}")

            core = lambda f: prim.GetAttribute(f"omni:sensor:Core:{f}").Get()
            check(core("numberOfEmitters") == n_emit, f"{name}: numberOfEmitters {core('numberOfEmitters')}")
            check(core("scanType") == "SOLID_STATE", f"{name}: scanType {core('scanType')}")
            off = core("rangeOffsetM")
            check(off is not None and 0.0217 < off < core("nearRangeM"),
                  f"{name}: rangeOffsetM {off} clears the housing, inside nearRangeM")

            z = UsdGeom.Xformable(prim).GetLocalTransformation().ExtractTranslation()
            check(np.allclose(z, (0, 0, OPTICAL_CENTER_Z)), f"{name}: at optical centre {tuple(z)}")

            # Budget: no emitterState field outside FIELDS may be authored.
            authored = [a for a in prim.GetAuthoredAttributes() if a.GetName().startswith(STATE_NS)]
            extra = {a.GetName().split(":")[-1] for a in authored} - set(FIELDS)
            check(not extra and len(authored) == n_states * len(FIELDS),
                  f"{name}: {len(authored)} state attributes, extra fields {sorted(extra) or 'none'}")

            # Per state: type, length, timing, channel ids, values == npz. Collect, print once.
            src = source_arrays(variant, name)
            bad, nbytes = [], 0
            for k in range(n_states):
                inst = f"s{k + 1:03d}"
                for field, type_name in FIELDS.items():
                    attr = prim.GetAttribute(f"{STATE_NS}{inst}:{field}")
                    if not attr or str(attr.GetTypeName()) != type_name or attr.IsCustom():
                        bad.append(f"{inst}:{field} missing/wrong type/custom"); continue
                    a = np.asarray(attr.Get())
                    nbytes += a.nbytes
                    if a.size != n_emit:
                        bad.append(f"{inst}:{field} length {a.size}"); continue
                    if not np.array_equal(a, src[field][k]):
                        bad.append(f"{inst}:{field} differs from the npz")
                    if field == "fireTimeNs" and (a.max() >= FRAME_NS or np.any(np.diff(a.astype(np.int64)) < 0)):
                        bad.append(f"{inst}: fireTimeNs outside 0..{FRAME_NS} or decreasing")
                    if field == "channelId" and not np.array_equal(a, np.arange(1, n_emit + 1)):
                        bad.append(f"{inst}: channelId is not 1..{n_emit}")
            check(not bad, f"{name}: {n_states} states x 4 arrays x {n_emit} "
                           f"(type, length, timing, channelId, == npz){'' if not bad else ': ' + '; '.join(bad[:5])}")
            check(nbytes <= BUDGET, f"{name}: {nbytes / 2**20:.2f} MiB emitter data, "
                                    f"headroom {(BUDGET - nbytes) / 2**20:.2f} MiB")

    print(f"\n{'PASS' if failures == 0 else f'FAIL ({failures} checks)'}: {out_path}")
    return failures == 0


# --- 5. The deliberately over-budget asset (mid360_probe.py --exp c3) -------------------------
# ONE prim, all 4 lasers interleaved, all 40 frames: 40 x 20,000 x 16 B = 12.2 MiB, ~2.4x the
# ~5 MiB budget. Same root, housing and settings as Mid360.usdc so the budget is the ONLY change
# (one change at a time). No variant set: the probe's c3 entry has variant=None.
# The FILE is ~6 MiB (.usdc compresses arrays on disk); the budget is the arrays in memory.
OUT_C3 = os.path.join(TP, "Mid360_c3_overbudget.usdc")


def build_overbudget(out_path):
    stage, mid360 = new_asset_stage(out_path)
    ch = np.tile(np.arange(1, lasers * per_state + 1, dtype=np.uint32), (n_frames, 1))
    author_lidar(stage, mid360.GetPath().AppendChild("laser_all"), interleave(azimuth, n_frames),
                 interleave(elevation, n_frames), interleave(fireTime, n_frames), ch)
    stage.GetRootLayer().Save()
    print(f"{out_path}: {os.path.getsize(out_path) / 2**20:.2f} MiB")


def check_overbudget(out_path):
    """Everything as valid as Mid360.usdc EXCEPT the budget: so c3 tests the budget alone."""
    stage = Usd.Stage.Open(out_path)      # keep the stage in a variable: a prim dies with it
    prim = stage.GetPrimAtPath("/Mid360/laser_all")
    states = [t for t in prim.GetMetadata("apiSchemas").GetAddedOrExplicitItems()
              if t.startswith(SCHEMA_STATE + ":")]
    n_emit = prim.GetAttribute("omni:sensor:Core:numberOfEmitters").Get()
    t_all = interleave(fireTime, n_frames)
    nbytes, bad = 0, 0
    for k in range(len(states)):
        for field in FIELDS:
            a = np.asarray(prim.GetAttribute(f"{STATE_NS}s{k + 1:03d}:{field}").Get())
            nbytes += a.nbytes
            bad += a.size != n_emit
        bad += not np.array_equal(
            np.asarray(prim.GetAttribute(f"{STATE_NS}s{k + 1:03d}:fireTimeNs").Get()), t_all[k])
    ok = len(states) == n_frames and n_emit == lasers * per_state and bad == 0 and nbytes > BUDGET
    print(f"  states {len(states)}, numberOfEmitters {n_emit}, bad arrays {bad}, "
          f"{nbytes / 2**20:.2f} MiB = {nbytes / BUDGET:.1f}x the budget (MUST be over)")
    print(f"{'PASS' if ok else 'FAIL'}: {out_path} is valid except for the budget")
    return ok


if __name__ == "__main__":
    if "--overbudget" in sys.argv:
        build_overbudget(OUT_C3)
        sys.exit(0 if check_overbudget(OUT_C3) else 1)
    if "--check" not in sys.argv:
        build(OUT)
    if not validate(OUT):
        sys.exit(1)
