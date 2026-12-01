# RTX lidar bench (GPU): how Isaac Sim's RTX lidar works, measured from the outside.
#
# Goal: treat the simulator's lidar like a real sensor on a test bench. Put a REPETITIVE lidar
# (Ouster OS1, shipped with Isaac Sim) in the barn, capture raw returns over >= 3 revolutions
# with per-point azimuth, elevation, range and time, save them, and analyse them on the laptop
# with analyse_frame.py (built on lidar_theory/). The question each check answers:
# "does the sim produce what the datasheet and the lidar theory say it should?"
#
# Run (VM, headless):
#   docker exec isaac-sim /isaac-sim/python.sh /isaac-sim/work/rtx_lidar_probe.py
# Output: /isaac-sim/work/rtx_lidar/os1_frame.npz  -> copy to the laptop, then:
#   python analyse_frame.py os1_frame.npz --channels <N from the profile>
#
# Marks: [VERIFIED] checked in the 6.1 container (sim_foundations/); [UNVERIFIED] from 4.x/5.x docs or
# forum posts: the script prints what 6.1 actually has, so the first run doubles as discovery.
#
# Pitfalls (each would stop the run or save wrong data without an error):
#  1. The variant API is prim.GetVariantSets().GetVariantSet(name): GetVariantSets() (plural, no
#     argument) returns the collection, GetVariantSet(name) one set. Selecting a set or variant
#     that doesn't exist fails SILENTLY, so check the names first (the Carter "Physics" variant set taught this).
#  2. One app frame is simulation_app.update() (sim_foundations/headless); app_utils has play() and stop().
#  3. A collection loop must always end: guard it with a frame limit, not only with the sensor's
#     timestamps (they can stay at 0 when per-point time is off, and the first frames can be
#     empty).
#  4. Since 6.0 the lidar renders at its own rate (10 Hz) while the app runs at 60 Hz: on frames
#     without new data the annotator can hand back the same buffer again. Skip repeated chunks,
#     or the same scan is counted twice.
#  5. Units are checked, not assumed: angles bigger than 2*pi are degrees; the timestamp scale
#     (ns / us / s) is read off by comparing the timestamps' span with the sim time that passed.
#  6. Everything after the loop (concatenate, save, sanity prints) runs ONCE, after it.
#  7. A sensor asset is a WRAPPER, not the sensor: OS1.usd's default prim /OS1 is an Xform that
#     carries the variant set "sensor" (one variant per profile) and the housing mesh; the
#     OmniLidar with the omni:sensor:* attributes is its CHILD /OS1/sensor. Reference the asset
#     onto an untyped prim, select the variant on that prim, and point Lidar(), the attribute
#     reads and the render product at <prim>/sensor.
#  8. raise SystemExit inside try/finally: simulation_app.close() in finally ends the process
#     before Python prints the exit message, so the run just stops. Print the reason first
#     (the except SystemExit at the bottom does that).
#  9. purpose = "guide" does NOT hide geometry from the RTX lidar: the scan layer's points
#     (/World/Scan, 3 cm spheres, purpose guide) returned about half of all beams on Nov 24
#     (median range 1.2 m). Hide it from sensors by DEACTIVATING the prim (SCAN=0, default).
# 10. The sensor's origin is not the mount point: the beams start at the OmniLidar prim, which
#     the asset places 36.22 mm above its base. Saving the stand height instead made every floor
#     return 16 cm "too long" (a 3.6 cm height error divided by sin(elevation)). Save the
#     OmniLidar's world position.

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True})                          # [VERIFIED]

try:
    import os

    import numpy as np

    import isaacsim.core.experimental.utils.app as app_utils
    import isaacsim.core.experimental.utils.stage as stage_utils
    import omni.replicator.core as rep 
    from isaacsim.core.simulation_manager import SimulationManager           # [VERIFIED, U2 L4]
    from isaacsim.sensors.experimental.rtx import Lidar                     # [VERIFIED, U2 L2]
    from isaacsim.storage.native import get_assets_root_path                # [VERIFIED, U2 L2]
    from pxr import Gf, Sdf, Usd, UsdGeom

    BARN = "/isaac-sim/work/barn_usd/barns/farm1_barn1/barn_sim.usda"
    OUT = "/isaac-sim/work/rtx_lidar/os1_frame.npz"
    MOUNT_POSE = (3.0, 0.31, 0.40)       # same spot and height as lidar_raycast_toy.py
    SCAN = os.environ.get("SCAN", "0") == "1"   # 1 = keep the scan layer's points in the scene
    if SCAN:
        OUT = OUT.replace(".npz", "_with_scan.npz")
    CAPTURE_S = 0.35                     # > 0.3 s = >= 3 revolutions at 10 Hz (analyse_frame check 3)
    MAX_FRAMES = 600                     # loop guard: 10 s of sim time at 60 frames/s (pitfall 3)

    # --- 1. Which lidar profiles ship with 6.1? ------------------------------------------
    # The 6.0 docs mention a SUPPORTED_LIDAR_CONFIGS table in the experimental rtx extension.
    try:                                                                     # [UNVERIFIED]
        from isaacsim.sensors.experimental.rtx import SUPPORTED_LIDAR_CONFIGS
        print("supported lidar configs:")
        for name in sorted(SUPPORTED_LIDAR_CONFIGS):
            print("  ", name, "->", SUPPORTED_LIDAR_CONFIGS[name] if isinstance(SUPPORTED_LIDAR_CONFIGS, dict) else "")
    except ImportError as e:
        print("SUPPORTED_LIDAR_CONFIGS not found in 6.1:", e)
    OS1_ASSET = "/Isaac/Sensors/Ouster/OS1/OS1.usd"          # [VERIFIED Nov 24] in the printout
    OS1_VARIANT_SET = "sensor"                               # [VERIFIED Nov 24] on the root /OS1
    OS1_VARIANT = "OS1_REV6_128ch10hz1024res"                # [VERIFIED Nov 24] the asset default; no "Ouster_" prefix

    # --- 2. Open the barn, place the lidar on a static stand ---------------------------
    ok, stage = stage_utils.open_stage(BARN)                                 # [VERIFIED]
    if not ok:
        raise SystemExit(f"could not open {BARN}")
    scan = stage.GetPrimAtPath("/World/Scan")
    if scan and not SCAN:
        scan.SetActive(False)            # pitfall 9: guide purpose alone doesn't hide it
    print(f"scan layer /World/Scan: {'present, ACTIVE' if scan and scan.IsActive() else 'deactivated or absent'}")
    stand = UsdGeom.Xform.Define(stage, "/World/LidarStand")
    UsdGeom.XformCommonAPI(stand).SetTranslate(Gf.Vec3d(*MOUNT_POSE))
    # The asset is a wrapper (pitfall 7): reference it onto an UNTYPED prim (the asset's root
    # is an Xform), select the profile there, and use the OmniLidar child as the sensor.
    asset_path = "/World/LidarStand/OS1"
    asset_prim = stage.DefinePrim(asset_path)
    asset_prim.GetReferences().AddReference(get_assets_root_path() + OS1_ASSET)
    vsets = asset_prim.GetVariantSets()
    print("variant sets on the asset:", vsets.GetNames())
    if vsets.HasVariantSet(OS1_VARIANT_SET):
        vset = vsets.GetVariantSet(OS1_VARIANT_SET)
        print(f"variants in '{OS1_VARIANT_SET}':", vset.GetVariantNames())
        if OS1_VARIANT not in vset.GetVariantNames():
            raise SystemExit(f"variant {OS1_VARIANT} not offered: pick one from the list above")
        vset.SetVariantSelection(OS1_VARIANT)
    else:
        print(f"no variant set '{OS1_VARIANT_SET}': using the asset's default profile")
    # Find the OmniLidar under the wrapper (/OS1/sensor in 6.1). A reference to a missing file
    # leaves an empty prim, silently: no OmniLidar child means the asset path is wrong.
    lidars = [p for p in Usd.PrimRange(asset_prim) if p.GetTypeName() == "OmniLidar"]
    print("OmniLidar prims in the asset:", [str(p.GetPath()) for p in lidars])
    if len(lidars) != 1:
        raise SystemExit(f"expected one OmniLidar under {asset_path}: is {OS1_ASSET} the right "
                         "asset path? Pick one from the configs printed above.")
    prim = lidars[0]
    lidar_path = str(prim.GetPath())
    lidar = Lidar(lidar_path)                                              # keep alive
    # The beams start at the OmniLidar's origin, not at the stand: /OS1/sensor sits 36.22 mm
    # above the asset's base (the OS1's optical centre). Save THAT position (pitfall 10).
    xf = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    sensor_pos = np.array(xf.ExtractTranslation())
    print(f"sensor origin (beam origin) in the world: {np.round(sensor_pos, 4).tolist()} "
          f"(stand at {MOUNT_POSE})")

    # --- 3. Read the profile like a datasheet ----------------------------------------------
    # Rotation rate, channels and their elevations, azimuth resolution, min/max range, range
    # noise, return mode, per-point time / ring (5.x forum: opt-in for Ouster). Copy the
    # relevant lines into your notes BEFORE looking at the capture: expected values.
    print("\nprofile attributes:")
    for attr in prim.GetAttributes():
        if attr.GetName().startswith("omni:sensor"):
            v = attr.Get()
            text = str(v)
            print(f"  {attr.GetName()}: {text[:120]}{' ...' if len(text) > 120 else ''}")

    # --- 4. Capture raw returns over >= 3 revolutions ---------------------------------------
    # A lidar's data doesn't come out of the prim directly: like a camera it is rendered through
    # a RENDER PRODUCT, and an ANNOTATOR attached to it turns the RTX output into numbers.
    # 4a. Discover the lidar annotators 6.1 has (the one used below must be in this list)
    names = rep.AnnotatorRegistry.get_registered_annotators()                # [UNVERIFIED]
    print("\nlidar/RTX annotators:", [n for n in names if "Lidar" in n or "RTX" in n or "Rtx" in n])
    ANNOTATOR = "IsaacCreateRTXLidarScanBuffer"                              # [VERIFIED Nov 24] registered in 6.1
    if ANNOTATOR not in names:
        raise SystemExit(f"{ANNOTATOR} not registered in 6.1: pick a scan-buffer annotator from the list")

    # Ask the RTX renderer for the generic per-point output (channels "BASIC").   [UNVERIFIED]
    attr = prim.CreateAttribute("_replicator:rendervar:GenericModelOutput:channels",
                                Sdf.ValueTypeNames.StringArray, custom=True)
    attr.Set(["BASIC"])

    # 4b. Render product + annotator
    render_product = rep.create.render_product(lidar_path, resolution=(1, 1))   # size ignored
    annotator = rep.AnnotatorRegistry.get_annotator(ANNOTATOR)
    annotator.initialize(                                                    # [UNVERIFIED] options
        outputAzimuth=True,
        outputElevation=True,
        outputDistance=True,
        outputIntensity=True,
        outputTimestamp=True,
        transformPoints=False,   # False = keep points/angles in the sensor's local frame
    )
    annotator.attach([render_product.path])

    # 4c. Play, warm up, and print ONE result before trusting any key or unit
    app_utils.play()                                                         # [VERIFIED]
    for _ in range(10):                  # first frames can be empty while the sensor starts
        simulation_app.update()                                              # pitfall 2
    first = annotator.get_data()
    print("\nfirst get_data():")
    for k, v in (first or {}).items():
        print(f"  {k}: {type(v).__name__} shape {getattr(v, 'shape', None)} dtype {getattr(v, 'dtype', None)}")
        if isinstance(v, dict):
            print(f"    keys: {list(v.keys())}")

    # 4d. Collect chunks until >= CAPTURE_S of SIM time has passed (sim time, not the sensor's
    #     timestamps: those may be zero if per-point time is off)
    chunks, prev_first_ts = [], None
    t0 = SimulationManager.get_simulation_time()
    frames = 0
    while SimulationManager.get_simulation_time() - t0 < CAPTURE_S:
        frames += 1
        if frames > MAX_FRAMES:                                              # pitfall 3
            raise SystemExit(f"no complete capture after {MAX_FRAMES} frames: check the printout above")
        simulation_app.update()
        data = annotator.get_data()
        if not data or len(data.get("distance", [])) == 0:
            continue                                     # empty frame (warm-up / no new scan)
        ts = np.asarray(data["timestamp"], dtype=np.float64)
        if prev_first_ts is not None and ts[0] == prev_first_ts:
            continue                                     # same buffer as last frame (pitfall 4)
        prev_first_ts = ts[0]
        chunks.append({k: np.asarray(data[k]) for k in
                       ("azimuth", "elevation", "distance", "intensity", "timestamp")})
    sim_span = SimulationManager.get_simulation_time() - t0
    print(f"\ncollected {len(chunks)} chunks in {frames} frames, {sim_span:.3f} s of sim time")
    if not chunks:
        raise SystemExit("no data: see the first get_data() printout")

    # 4e. Concatenate (once, after the loop: pitfall 6), check units, convert, save
    # Note: chuncks is list of dictionaries: each dictionary is one sample scan
    # chuncks = [{scan1}, {scan2},....{scanN}] where N is the number of frames
    # each scan is a dictionary: scan1 = {"azimuth": np.array(size: 128),
    #                                     "elevation": np.array(size: 128),
    #                                     "distance": np.array(size: 128),
    #                                     "intensity": np.array(size: 128),
    #                                     "timestamp": np.array(size: 128),
    #                                      }
    # concatenating each scan field from across all scans into one giant numpy array
    # az = (azimuth_scan_1(size:128), azimuth_scan_2(size:128),...azimuth_scan_N(size:128))  size of 128*N
    # el = (elevation_scan_1(size:128), elevation_scan_2(size:128),...elevation_scan_N(size:128))  size of 128*N
    az = np.concatenate([c["azimuth"] for c in chunks]).astype(np.float64)
    el = np.concatenate([c["elevation"] for c in chunks]).astype(np.float64)
    rng_m = np.concatenate([c["distance"] for c in chunks]).astype(np.float64)
    inten = np.concatenate([c["intensity"] for c in chunks]).astype(np.float32)
    ts = np.concatenate([c["timestamp"] for c in chunks]).astype(np.float64)

    # Angles: radians if every value fits within 2*pi (pitfall 5)
    if np.nanmax(np.abs(az)) <= 2 * np.pi + 1e-3:
        az, el = np.degrees(az), np.degrees(el)
        print("angles came in RADIANS -> converted to degrees")
    else:
        print("angles came in DEGREES")
    az = az % 360.0
    # Timestamps: pick the scale that makes their span match the sim time that passed
    ts_span = ts.max() - ts.min()
    if ts_span == 0:
        raise SystemExit("all timestamps equal: per-point time is OFF; find the profile attribute "
                         "that enables it (section 3 printout) and run again")
    scale = min((1e-9, "ns"), (1e-6, "us"), (1.0, "s"), key=lambda s: abs(np.log(ts_span * s[0] / sim_span)))
    t = (ts - ts.min()) * scale[0]
    print(f"timestamps in {scale[1]}: span {t.max():.3f} s vs sim time {sim_span:.3f} s")

    valid = np.isfinite(rng_m) & (rng_m > 0)             # drop no-returns
    print(f"{valid.sum()} returns kept of {len(rng_m)} beams")
    # np.savez(...) call, your file acts like a dictionary of 7 named arrays.
    # Extract arrays into normal variables
    # az = data["azimuth"]        # shape: (128*N,)     max shape:  might be small due to filtering above. 
    # el = data["elevation"]      # shape: (128*N,)
    # rng = data["range"]         # shape: (128*N,)
    # t = data["time"]            # shape: (128*N,)
    # inten = data["intensity"]   # shape: (128*N,)
    # pos = data["sensor_pos"]    # shape: (128*N,)
    # yaw = float(data["sensor_yaw"])  # .item() or float() turns 0D array -> Python float
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    np.savez(OUT, azimuth=az[valid], elevation=el[valid], range=rng_m[valid], time=t[valid],
             intensity=inten[valid], sensor_pos=sensor_pos, sensor_yaw=0.0)
    print(f"saved {OUT}")

    # 4f. Sanity checks before copying to the laptop
    print(f"\nunique elevations (~channels): {np.unique(np.round(el[valid], 2)).size}")
    print(f"azimuth {az[valid].min():.1f} .. {az[valid].max():.1f} deg (expect 0..360)")
    print(f"range percentiles 1/50/99: {np.round(np.percentile(rng_m[valid], [1, 50, 99]), 2)} m "
          "(barn-sized: ~0.4 .. ~25)")
    print(f"time span {t[valid].max():.3f} s (expect >= 0.3)")
    print("next: scp the .npz to the laptop; python analyse_frame.py os1_frame.npz --channels <N>")

    # --- 5. Checks: analyse_frame.py (laptop, self-tested Nov 23) ---------------------------
    # 1. channels as N elevation spikes  2. points per revolution = channels x columns
    # 3. coverage flat after one revolution  4. time ~0.1 s per revolution
    # 5. long-wall ranges vs the surveyed barn's ray-cast z* -> sigma

    app_utils.stop()

except SystemExit as e:                  # pitfall 8: show WHY before close() ends the process
    print(f"\nSTOP: {e}", flush=True)
    raise
finally:
    simulation_app.close()
