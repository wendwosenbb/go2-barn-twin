# Emitter-state inspection (GPU, Script Editor): how a shipped RTX lidar profile stores its
# firing pattern in Isaac Sim 6.1, read before writing our own (the Mid-360 asset).
#
# Run INSIDE Isaac Sim (Window > Script Editor > File > Open this file > Ctrl+Enter), timeline
# stopped. Nothing is rendered or simulated: the script only READS authored USD values.
# Copying text out of the streamed app doesn't work, so everything printed also goes to
# REPORT (read it with ssh + cat, copy it to the laptop with scp).
#
# Questions this answers (write your PREDICTION next to each before running):
#   Q1. Which applied API schemas does the OS1's OmniLidar carry, and which of them is the
#       multiple-apply emitter-state schema (name and instance names)?
#   Q2. Per emitter-state attribute: exact name, USD value type (float[]? double[]? uint[]?
#       int[]?) and array length. Does every length equal numberOfEmitters?
#   Q3. The prim-level settings that matter for the twin: scanType, numberOfEmitters,
#       stateResolutionStep, tickRate / scan rate, near/far range, emitterStatesFile.
#       Which are AUTHORED on the asset and which come from the schema's fallback?
#   Q4. Which shipped lidar assets are SOLID_STATE, and how many emitter states does each
#       carry? (One state per frame of a repeating pattern, or several?)
#   Q5. emitterStatesFile: empty on every shipped asset, or used somewhere? If used, what
#       kind of file does it point to?
#   Q6. Bytes of emitter data per prim on the shipped assets: how far below the ~5 MiB
#       budget (forum figure) do NVIDIA's own profiles stay?
#
# GUI findings (Dec 3, OS1 /OS1/sensor, Property panel): emitterState:s001:* sit under Raw USD
# Properties; azimuthDeg, channelId, elevationDeg, fireTimeNs, ... are non-empty arrays ([...]);
# bank and emitterPeakPowerW are empty ([]); scanType ROTARY; numberOfEmitters =
# numberOfChannels = 128; stateResolutionStep 1; emitterStatesFile empty; encryption params empty.
#
# Rules learned the hard way (rtx_lidar/rtx_lidar_probe.py and this script):
#   - The asset root is an Xform wrapper; the OmniLidar is a CHILD (/OS1/sensor). Reference
#     the asset onto an UNTYPED prim and find the OmniLidar with Usd.PrimRange.
#   - A reference to a missing file leaves an empty prim, silently: no OmniLidar found means
#     the path is wrong, not that the asset has no lidar.
#   - Applied schemas belong to ONE prim, never inherited: the wrapper has none of the lidar's.
#   - Profiles are VARIANTS on the asset ROOT (OS1: variant set "sensor" on /OS1), not on the
#     OmniLidar child. Select the variant on the root, then look for the OmniLidar again.
#   - A stage opened with Usd.Stage.Open edits the asset's OWN layer, which Kit shares with any
#     open stage that references the same file. Author variant selections in the SESSION layer.
#   - attr.Get() on an unauthored attribute returns the schema fallback: use attr.HasAuthoredValue()
#     to tell "the asset set this" from "the default".
#   - Don't guess attribute names: list them from the prim and from the schema definition.
#   - In the Script Editor: raise RuntimeError, never SystemExit (it can take the app down);
#     __file__ is a temporary copy in /tmp, so don't import neighbouring repo files.
#   - Kit 6.1 runs Python 3.11: an f-string can't reuse its own quote character inside {}.
#
# Strategy: copy a working layout instead of guessing. The classic failure with a hand-built
# lidar is an attribute that exists with the wrong TYPE: the renderer ignores it and the
# sensor returns 0 points with no error. So the types in this report are what
# build_mid360_asset.py (Part C0) will copy.

# --- 0. Imports and report file ------------------------------------------------------------
import sys

import numpy as np
import omni.client
import omni.usd as usd
from isaacsim.storage.native import get_assets_root_path
from pxr import Sdf, Usd, UsdGeom

REPORT = "/isaac-sim/work/inspect_emitter_states.txt"
CORE = "omni:sensor:Core:"          # namespace of every lidar-core attribute
ES = ":emitterState:"               # marks a per-state attribute: ...:emitterState:s001:azimuthDeg

OS1_ASSET = "/Isaac/Sensors/Ouster/OS1/OS1.usd"          # [VERIFIED Nov 24] in the printout
OS1_VARIANT_SET = "sensor"                               # [VERIFIED Nov 24] on the root /OS1
OS1_VARIANT = "OS1_REV6_128ch10hz1024res"                # [VERIFIED Nov 24] the asset default; no "Ouster_" prefix


class Tee:
    """Send print() output to the Script Editor AND the report file (same as compare_go2.py)."""

    def __init__(self, *streams):
        self.streams = streams

    def write(self, text):
        for s in self.streams:
            s.write(text)

    def flush(self):
        for s in self.streams:
            s.flush()


def find_attr(prim, suffix):
    """The prim-level attribute whose name ends in ':<suffix>' (never a per-state one)."""
    for attr in prim.GetAttributes():
        name = attr.GetName()
        if ES not in name and name.endswith(":" + suffix):
            return attr
    return None


def is_array(val):
    """Vt arrays have a length; strings and tokens also do, but are single values."""
    return val is not None and hasattr(val, "__len__") and not isinstance(val, str)


# --- 1. A fresh stage with the OS1 referenced -------------------------------------------------
def lidar_from_prim(prim):
    """The one OmniLidar at or under prim (PrimRange includes prim itself); fail fast otherwise."""
    lidars = [p for p in Usd.PrimRange(prim) if p.GetTypeName() == "OmniLidar"]
    if len(lidars) != 1:
        raise RuntimeError(f"expected one OmniLidar under {prim.GetPath()}, "
                           f"found {[str(p.GetPath()) for p in lidars]}")
    return lidars[0]


# --- 2. describe(prim): the function you'll call for every lidar -------------------------------
# a. Applied schemas, emitter-state instances (Q1), encryption attributes.
# b. Per-state arrays grouped by instance: name | type | length | first 3 | min..max (Q2).
# c. Every non-empty array in every state has numberOfEmitters entries: PASS/FAIL per state.
def describe_lidar(prim):
    lidar_prim = lidar_from_prim(prim)
    print(f"\n######## {lidar_prim.GetPath()}  (type {lidar_prim.GetTypeName()})")

    applied_schemas = [str(t) for t in lidar_prim.GetAppliedSchemas()]
    print("=============list of applied schemas of omnilidar=========")
    for schema in applied_schemas:
        print(f"  {schema}")

    # Split each token at ":" into (schema, instance) and collect EmitterState instances
    emitter_instances = []
    emitter_schema = None
    for token_str in applied_schemas:
        if ":" in token_str and "EmitterState" in token_str:
            schema, instance = token_str.split(":", 1)
            emitter_schema = schema
            emitter_instances.append(instance)
    print("EmitterState schema:", emitter_schema)
    print("EmitterState instances:", emitter_instances)
    print("Count (Q1):", len(emitter_instances))

    # A vendor profile stored encrypted can't be read back with attr.Get(): empty arrays on such
    # an asset are the encryption, not a bug in this script.
    print("=====OmniSensorEncryptionAPI======")
    for attr in lidar_prim.GetAttributes():
        attr_name = attr.GetName()
        if "ncrypt" in attr_name.lower():
            src = "AUTHORED" if attr.HasAuthoredValue() else "fallback"
            print(f"  {attr_name}: {attr.Get()!r} ({src})")

    print("======EmitterStateAttributes (Grouped by Instance) + emitter count vs array length pass/fail========")
    count_attr = find_attr(lidar_prim, "numberOfEmitters")
    emitter_count = int(count_attr.Get()) if count_attr and count_attr.Get() is not None else 0
    grouped_attrs = {}
    for attr in lidar_prim.GetAttributes():
        attr_name = attr.GetName()
        if ES in attr_name:
            # "omni:sensor:Core:emitterState:s001:azimuthDeg" -> instance "s001", field "azimuthDeg"
            instance, field = attr_name.split(ES, 1)[1].split(":", 1)
            grouped_attrs.setdefault(instance, []).append((field, attr))

    field_types = {}
    template = None
    for instance in sorted(grouped_attrs.keys()):
        print(f"\n--- Instance: {instance} (numberOfEmitters = {emitter_count}) ---")
        state_ok = True
        for field, attr in grouped_attrs[instance]:
            if template is None:
                template = attr.GetName().replace(f"{ES}{instance}:", f"{ES}<state>:")
            val = attr.Get()
            type_name = str(attr.GetTypeName())
            field_types[field] = type_name
            src = "AUTHORED" if attr.HasAuthoredValue() else "fallback"
            if is_array(val):
                arr = np.asarray(val)
                if len(arr) == 0:
                    check = "empty (optional field)"
                elif len(arr) == emitter_count:
                    check = "len OK"
                else:
                    check = "LEN MISMATCH"
                    state_ok = False
                val_range = f"{arr.min()}..{arr.max()}" if len(arr) else "-"
                print(f"  {field:24s} | {type_name:10s} | len={len(arr):6d} | {arr[:3].tolist()} | "
                      f"{val_range} | {src} | {check}")
            else:
                print(f"  {field:24s} | {type_name:10s} | single   | {val!r} | {src}")
        print(f"  state {instance}: {'PASS' if state_ok else 'FAIL'} "
              "(every non-empty array has numberOfEmitters entries)")

    return {"emitter_schema": emitter_schema, "instances": emitter_instances,
            "field_types": field_types, "template": template, "n_emitters": emitter_count}


# d. The prim-level settings (Q3): name | type | value | authored or fallback.
#    Every omni:sensor:Core:* attribute that isn't per-state, then the Q3 ones picked out.
def prim_level_setting(prim):
    lidar_prim = lidar_from_prim(prim)
    print("\n====== prim-level settings (omni:sensor:Core:*, not per state) ======")
    authored = {}
    for attr in lidar_prim.GetAttributes():
        attr_name = attr.GetName()
        if attr_name.startswith(CORE) and ES not in attr_name:
            short = attr_name[len(CORE):]
            text = repr(attr.Get())
            text = text[:80] + (" ..." if len(text) > 80 else "")
            src = "AUTHORED" if attr.HasAuthoredValue() else "FALLBACK"
            if attr.HasAuthoredValue():
                authored[short] = str(attr.GetTypeName())
            print(f"  {short:34s} {str(attr.GetTypeName()):10s} {text} {src}")

    print("\n  Q3 settings:")
    keys = ("scanType", "numberOfEmitters", "numberOfChannels", "stateResolutionStep", "tickRate",
            "Rate", "Range", "emitterStatesFile")
    for attr in lidar_prim.GetAttributes():
        attr_name = attr.GetName()
        if attr_name.startswith(CORE) and ES not in attr_name and any(k in attr_name for k in keys):
            src = "AUTHORED" if attr.HasAuthoredValue() else "FALLBACK"
            print(f"    {attr_name[len(CORE):]:34s} {str(attr.GetTypeName()):10s} {attr.Get()!r} {src}")
    return authored


# e. Budget (Q6): bytes of all emitter-state arrays, MiB, bytes per emitter vs the forum's 16.
def check_budget(prim):
    lidar_prim = lidar_from_prim(prim)
    # 1. Count EmitterState instances from applied schemas
    num_states = sum(1 for t in lidar_prim.GetAppliedSchemas()
                     if ":" in str(t) and "EmitterState" in str(t))

    # 2. numberOfEmitters
    count_attr = find_attr(lidar_prim, "numberOfEmitters")
    num_emitters = int(count_attr.Get()) if count_attr and count_attr.Get() is not None else 0

    # 3. Sum nbytes over all :emitterState: arrays
    total_bytes = 0
    per_field_bytes = {}
    for attr in lidar_prim.GetAttributes():
        attr_name = attr.GetName()
        if ES in attr_name:
            val = attr.Get()
            if is_array(val) and len(val) > 0:
                arr = np.asarray(val)
                total_bytes += arr.nbytes
                # Track itemsize per field name (e.g., azimuthDeg, elevationDeg, fireTimeNs)
                field_name = attr_name.rsplit(":", 1)[-1]
                per_field_bytes[field_name] = (str(arr.dtype), arr.itemsize)

    total_mib = total_bytes / (1024 ** 2)
    denom = num_states * num_emitters
    bytes_per_emitter = (total_bytes / denom) if denom > 0 else 0.0

    print("\n====== Emitter-State Memory Budget ======")
    print(f"States (instances) : {num_states}")
    print(f"numberOfEmitters   : {num_emitters}")
    print(f"Total bytes        : {total_bytes:,} B")
    print(f"Total MiB          : {total_mib:.6f} MiB  (budget ~5 MiB, forum figure)")
    print(f"Bytes per emitter  : {bytes_per_emitter:.2f} B  (forum figure: 16)")
    print("\n--- Per-Field Element Sizes (from b) ---")
    for field, (dtype, itemsize) in sorted(per_field_bytes.items()):
        print(f"  {field:20s} | dtype={dtype:10s} | {itemsize} bytes/elem")
    return total_bytes


def describe(prim):
    """Steps a-e on one lidar; returns what the summary needs."""
    info = describe_lidar(prim)
    info["authored"] = prim_level_setting(prim)
    info["total_bytes"] = check_budget(prim)
    return info


# --- 3. The schema itself: what COULD be authored ---------------------------------------------
# The emitter-state schema's full field list (template names with __INSTANCE_NAME__), and the
# core schema's emitterStatesFile / stateResolutionStep with their types and fallbacks.
def schema_properties(prim):
    lidar_prim = lidar_from_prim(prim)
    applied_schemas = lidar_prim.GetAppliedSchemas()

    emitter_schema_name = None
    core_schema_name = None

    for token in applied_schemas:
        s = str(token)
        if ":" in s and "EmitterState" in s:
            # e.g., "OmniSensorGenericLidarCoreEmitterStateAPI:s001" -> "OmniSensorGenericLidarCoreEmitterStateAPI"
            emitter_schema_name = s.split(":", 1)[0]
        elif ":" not in s and "Lidar" in s and "EmitterState" not in s:
            # e.g., "OmniSensorGenericLidarCoreAPI"
            core_schema_name = s

    print(f"\nDetected Emitter-State Schema : {emitter_schema_name}")
    print(f"Detected Core Lidar Schema    : {core_schema_name}")

    reg = Usd.SchemaRegistry()

    # 1. Emitter-state schema properties (with __INSTANCE_NAME__ placeholders)
    if emitter_schema_name:
        emitter_def = reg.FindAppliedAPIPrimDefinition(emitter_schema_name)
        print(f"\n====== {emitter_schema_name} Properties ======")
        if emitter_def:
            for prop_name in emitter_def.GetPropertyNames():
                print(f"  {prop_name}")
        else:
            print("  not in the schema registry (schema plugin not loaded?)")

    # 2. Core lidar API schema properties (emitterStatesFile & stateResolutionStep)
    if core_schema_name:
        core_def = reg.FindAppliedAPIPrimDefinition(core_schema_name)
        print(f"\n====== {core_schema_name} Target Attributes ======")
        if core_def:
            targets = ("emitterStatesFile", "stateResolutionStep")
            for prop_name in core_def.GetPropertyNames():
                if any(t in str(prop_name) for t in targets):
                    attr_def = core_def.GetAttributeDefinition(prop_name)
                    if attr_def:
                        type_name = attr_def.GetTypeName()
                        if hasattr(attr_def, "GetFallbackValue"):
                            fallback = attr_def.GetFallbackValue()
                        else:
                            fallback = attr_def.GetMetadata("default")
                        print(f"  {prop_name} | type={type_name} | fallback={fallback!r}")
        else:
            print("  not in the schema registry (schema plugin not loaded?)")


# --- 4. Find the shipped solid-state lidars ---------------------------------------------------
# Walk /Isaac/Sensors, open each USD file read-only, select every variant on the asset ROOT
# (session layer), find the OmniLidar prims, read scanType / emitters / states / MiB /
# emitterStatesFile. Returns one record per (file, variant, lidar) for steps 5-7. (Q4)
def omni_shipped_lidars(max_files=300):
    root = get_assets_root_path()
    base_url = root.rstrip("/") + "/Isaac/Sensors"

    # 1. Recursively collect up to max_files .usd / .usda / .usdc files
    usd_files = []
    skip_dirs = {"Materials", "Props", "Textures"}
    valid_exts = (".usd", ".usda", ".usdc")

    def collect_usd_files(folder_url):
        if len(usd_files) >= max_files:
            return
        result, entries = omni.client.list(folder_url)
        if result != omni.client.Result.OK:
            print(f"  cannot list {folder_url}: {result}")
            return

        for entry in entries:
            if len(usd_files) >= max_files:
                break
            rel_path = entry.relative_path
            if not rel_path or rel_path.startswith("."):
                continue

            full_url = f"{folder_url.rstrip('/')}/{rel_path}"

            if rel_path.lower().endswith(valid_exts):
                usd_files.append(full_url)
            elif entry.flags & omni.client.ItemFlags.CAN_HAVE_CHILDREN and rel_path not in skip_dirs:
                collect_usd_files(full_url)

    collect_usd_files(base_url)
    print(f"\nFound {len(usd_files)} USD files under {base_url}"
          f"{' (stopped at max_files: raise it if a vendor is missing)' if len(usd_files) >= max_files else ''}\n")

    # Metrics of one OmniLidar prim in the stage's current variant selection
    def inspect_lidar_prim(file_label, variant_label, prim):
        scan_attr = find_attr(prim, "scanType")
        scan_type = str(scan_attr.Get()) if scan_attr and scan_attr.Get() is not None else "N/A"
        count_attr = find_attr(prim, "numberOfEmitters")
        num_emitters = int(count_attr.Get()) if count_attr and count_attr.Get() is not None else 0

        num_states = sum(1 for t in prim.GetAppliedSchemas()
                         if ":" in str(t) and "EmitterState" in str(t))

        total_bytes = 0
        for attr in prim.GetAttributes():
            if ES in attr.GetName():
                val = attr.Get()
                if is_array(val) and len(val) > 0:
                    total_bytes += np.asarray(val).nbytes

        # emitterStatesFile: an asset path (resolved by Get() on a composed stage) or a string
        sf_attr = find_attr(prim, "emitterStatesFile")
        sf_val = sf_attr.Get() if sf_attr else None
        if isinstance(sf_val, Sdf.AssetPath):
            states_file = sf_val.resolvedPath or sf_val.path
        else:
            states_file = str(sf_val) if sf_val else ""

        mib = total_bytes / (1024 ** 2)
        print(f"{file_label:45s} | {variant_label:34s} | {scan_type:12s} | {num_emitters:8d} | "
              f"{num_states:6d} | {mib:8.4f} | {'file: ' + states_file if states_file else ''}")
        return {"file": file_label, "variant": variant_label, "scan_type": scan_type,
                "n_emitters": num_emitters, "n_states": num_states, "mib": mib,
                "states_file": states_file}

    print(f"{'File':45s} | {'Variant':34s} | {'scanType':12s} | {'Emitters':8s} | {'States':6s} | "
          f"{'MiB':8s} | emitterStatesFile")
    print("-" * 140)

    records = []
    for i, url in enumerate(usd_files):
        stage = Usd.Stage.Open(url)
        if not stage:
            print(f"  could not open {url}")
            continue
        stage.SetEditTarget(stage.GetSessionLayer())     # variant choices never touch the asset layer
        short_name = url.replace(base_url + "/", "")

        # Profiles are variants on the asset ROOT, so list (set, choice) pairs there.
        asset_root = stage.GetDefaultPrim()
        combos = []
        if asset_root:
            vsets = asset_root.GetVariantSets()
            combos = [(vs_name, choice) for vs_name in vsets.GetNames()
                      for choice in vsets.GetVariantSet(vs_name).GetVariantNames()]
        if not combos:
            combos = [(None, None)]

        for vs_name, choice in combos:
            if vs_name:
                asset_root.GetVariantSets().GetVariantSet(vs_name).SetVariantSelection(choice)
            # Look for the lidars AFTER selecting: a variant can add, remove or change them.
            for prim in [p for p in stage.Traverse() if p.GetTypeName() == "OmniLidar"]:
                label = f"{vs_name}={choice}" if vs_name else "(none)"
                rec = inspect_lidar_prim(short_name, label, prim)
                rec.update(url=url, vset=vs_name, choice=choice, lidar_path=str(prim.GetPath()))
                records.append(rec)

    print(f"\n{len(records)} lidar profiles in {len(usd_files)} files")
    return records


# --- 5. Describe one SOLID_STATE profile in full ---------------------------------------------
# The first SOLID_STATE (file, variant) from step 4, through describe() (step 2). Compare with
# the OS1: same attribute names and types? fireTimeNs range (0..frame period?)? How many
# states, and does each one hold a whole frame? (Q4)
def describe_first_solid_state(records):
    solid = [r for r in records if "SOLID" in r["scan_type"].upper()]
    print(f"\n====== SOLID_STATE profiles: {len(solid)} ======")
    for r in solid:
        print(f"  {r['file']} | {r['variant']} | states {r['n_states']} | emitters {r['n_emitters']}")
    if not solid:
        print("  none among the files scanned: raise max_files or check the folder list above")
        return None

    # Prefer one with several states: that's the Mid-360's case.
    r = max(solid, key=lambda rec: rec["n_states"])
    print(f"\n  described in full: {r['file']} | {r['variant']} | {r['lidar_path']}")
    stage = Usd.Stage.Open(r["url"])
    stage.SetEditTarget(stage.GetSessionLayer())
    if r["vset"]:
        stage.GetDefaultPrim().GetVariantSets().GetVariantSet(r["vset"]).SetVariantSelection(r["choice"])
    prim = stage.GetPrimAtPath(r["lidar_path"])
    if not prim:
        print(f"  {r['lidar_path']} not found after selecting the variant again")
        return None
    return describe(prim)


# --- 6. emitterStatesFile across everything seen ---------------------------------------------
# Used anywhere? (Q5). For each one set: the path and, if it reads, the first 300 characters.
def emitter_states_files(records):
    used = [r for r in records if r["states_file"]]
    print(f"\n====== emitterStatesFile: set on {len(used)} of {len(records)} profiles ======")
    for r in used:
        print(f"  {r['file']} | {r['variant']} | {r['states_file']}")
        result, _, content = omni.client.read_file(r["states_file"])
        if result == omni.client.Result.OK:
            text = bytes(content).decode("utf-8", errors="replace")
            print("    first 300 characters:\n    " + text[:300].replace("\n", "\n    "))
        else:
            print(f"    could not read it: {result}")
    return len(used)


# --- 7. Summary block at the end of the report ------------------------------------------------
# Five lines to copy into build_mid360_asset.py.
def summary(os1_info, solid_info, n_files_used, n_records):
    print("\n==================== SUMMARY for build_mid360_asset.py ====================")
    for label, info in (("OS1", os1_info), ("solid-state", solid_info)):
        if not info:
            print(f"[{label}] not available")
            continue
        print(f"[{label}] 1. schema token per state : {info['emitter_schema']}:<state>   "
              f"(instances: {info['instances'][:3]}{' ...' if len(info['instances']) > 3 else ''}, "
              f"{len(info['instances'])} in total)")
        print(f"[{label}] 2. attribute name template: {info['template']}")
        print(f"[{label}] 3. value types            : "
              + ", ".join(f"{f}={t}" for f, t in sorted(info["field_types"].items())))
        print(f"[{label}] 4. authored prim settings : "
              + ", ".join(f"{k} ({t})" for k, t in sorted(info["authored"].items())))
        print(f"[{label}]    emitter data           : {info['total_bytes']:,} B = "
              f"{info['total_bytes'] / 2**20:.3f} MiB")
    print(f"5. emitterStatesFile: set on {n_files_used} of {n_records} shipped profiles")


# --- Run ---------------------------------------------------------------------------------------
_report = open(REPORT, "w")
_stdout = sys.stdout
sys.stdout = Tee(_stdout, _report)
try:
    ctx = usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.Xform.Define(stage, "/World")

    os1 = stage.DefinePrim("/World/OS1")          # untyped: the asset root's type (Xform) comes through
    os1.GetReferences().AddReference(get_assets_root_path() + OS1_ASSET)
    os1.GetVariantSets().GetVariantSet(OS1_VARIANT_SET).SetVariantSelection(OS1_VARIANT)

    os1_lidar = lidar_from_prim(os1)
    print(f"OS1 lidar prim: {os1_lidar.GetPath()} (expect /World/OS1/sensor)")
    print(f"wrapper /World/OS1 applied schemas: {os1.GetAppliedSchemas()} (expect none of the lidar's)")

    os1_info = describe(os1_lidar)
    schema_properties(os1_lidar)
    records = omni_shipped_lidars()
    solid_info = describe_first_solid_state(records)
    n_files_used = emitter_states_files(records)
    summary(os1_info, solid_info, n_files_used, len(records))
finally:
    sys.stdout = _stdout
    _report.close()
    print(f"report written to {REPORT}")
