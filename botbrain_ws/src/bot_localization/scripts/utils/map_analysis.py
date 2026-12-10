# ---------------------------------------------------------------------------
# map_analysis.py
# ---------------------------------------------------------------------------
#
# Read-only analysis of RTAB-Map .db maps straight from SQLite — no rtabmap CLI
# or API required. Reports node/session counts, link-type breakdown, loop
# closures, trajectory length/extent and a small quality heuristic.
#
# This is the "raw" number-crunching half of the '~/analyze_map' service; the
# rtab_manager callback only resolves the filename to a path and maps the
# returned dict onto the service response.
#
# Public API:
#   analyze_db(db_path)   -> raw dict with every metric (raises sqlite3.Error /
#                            OSError on a missing, locked or corrupt database)
#   to_payload(info)      -> analyze_db() dict reshaped into the stable JSON schema
#   to_json(info)         -> to_payload() serialized to a JSON string
#   format_report(info)   -> multi-line human-readable report string
#
# Link type enum mirrors rtabmap's Link::Type:
#   0 Neighbor, 1 GlobalLoopClosure, 2 LocalSpaceClosure, 3 LocalTimeClosure,
#   4 UserClosure, 5 VirtualClosure, 6 NeighborMerged, 7 PosePrior,
#   8 Landmark, 9 Gravity
# ---------------------------------------------------------------------------

import json
import os
import sqlite3
import struct

LINK_TYPES = {
    0: "Neighbor",
    1: "GlobalLoopClosure",
    2: "LocalSpaceClosure",
    3: "LocalTimeClosure",
    4: "UserClosure",
    5: "VirtualClosure",
    6: "NeighborMerged",
    7: "PosePrior",
    8: "Landmark",
    9: "Gravity",
}

# Link types that count as loop closures for the quality heuristic.
_LOOP_CLOSURE_TYPES = (
    "GlobalLoopClosure",
    "LocalSpaceClosure",
    "LocalTimeClosure",
    "UserClosure",
)


# ---------------------------------------------------------------------------
#
#                    Private helper functions
#
# ---------------------------------------------------------------------------


def _decode_pose(blob):
    """RTAB-Map stores Transform as 12 floats (3x4 row-major). Return (x,y,z) or None."""
    if blob is None:
        return None
    try:
        if len(blob) >= 12 * 4:
            vals = struct.unpack("12f", bytes(blob)[: 12 * 4])
            return (vals[3], vals[7], vals[11])
    except struct.error:
        return None
    return None


def _trajectory_extent(poses):
    """Return (path_length_m, (extent_x, extent_y, extent_z)) for a list of (x,y,z)."""
    if not poses:
        return 0.0, (0.0, 0.0, 0.0)
    xs = [p[0] for p in poses]
    ys = [p[1] for p in poses]
    zs = [p[2] for p in poses]
    extent = (max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs))
    path = 0.0
    for i in range(1, len(poses)):
        dx = poses[i][0] - poses[i - 1][0]
        dy = poses[i][1] - poses[i - 1][1]
        dz = poses[i][2] - poses[i - 1][2]
        path += (dx * dx + dy * dy + dz * dz) ** 0.5
    return path, extent


def _get_version(cur):
    """rtabmap version string, tried from the Admin then Info table; '?' if absent."""
    for table in ("Admin", "Info"):
        try:
            cur.execute(f"SELECT version FROM {table} LIMIT 1")
            row = cur.fetchone()
            if row:
                return row[0]
        except sqlite3.OperationalError:
            pass
    return "?"


def _score_quality(nodes, global_lc, lc_ratio):
    """Small quality heuristic → (score, max_score, reasons)."""
    score = 0
    reasons = []

    if global_lc > 0:
        score += 2
        reasons.append(f"{global_lc} global loop closure(s)")
    else:
        reasons.append("no global loop closure")

    if lc_ratio >= 0.10:
        score += 2
        reasons.append(f"high LC ratio ({lc_ratio:.1%})")
    elif lc_ratio >= 0.03:
        score += 1
        reasons.append(f"moderate LC ratio ({lc_ratio:.1%})")
    else:
        reasons.append(f"low LC ratio ({lc_ratio:.1%})")

    if nodes >= 200:
        score += 1
        reasons.append(f"{nodes} keyframes")

    return score, 5, reasons


# ---------------------------------------------------------------------------
#
#                    Public API functions
#
# ---------------------------------------------------------------------------


def analyze_db(db_path):
    """
    Analyze a single RTAB-Map .db and return a dict of metrics.

    Opens the database read-only (mode=ro), so it is safe to call even while
    rtabmap has the file open.

    Args:
        db_path: Absolute path to the .db file.

    Returns:
        dict with keys:
            path, size_mb, version, nodes, map_sessions, links (name->count),
            total_links, loop_closures, global_lc, lc_ratio, path_length_m,
            extent (x, y, z), quality_score, quality_max, quality_reasons.

    Raises:
        OSError        if the file cannot be stat'ed.
        sqlite3.Error  if the file is not a readable RTAB-Map database.
    """
    info = {"path": db_path, "size_mb": os.path.getsize(db_path) / (1024 * 1024)}

    con = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
    try:
        cur = con.cursor()

        info["version"] = _get_version(cur)

        cur.execute("SELECT COUNT(*), COUNT(DISTINCT map_id) FROM Node")
        nodes, map_sessions = cur.fetchone()
        info["nodes"] = nodes
        info["map_sessions"] = map_sessions

        cur.execute("SELECT type, COUNT(*) FROM Link GROUP BY type")
        link_counts = {LINK_TYPES.get(t, f"Type{t}"): c for t, c in cur.fetchall()}
        info["links"] = link_counts
        info["total_links"] = sum(link_counts.values())

        loop_closures = sum(link_counts.get(name, 0) for name in _LOOP_CLOSURE_TYPES)
        info["loop_closures"] = loop_closures
        info["global_lc"] = link_counts.get("GlobalLoopClosure", 0)
        info["lc_ratio"] = (loop_closures / nodes) if nodes else 0.0

        cur.execute("SELECT pose FROM Node ORDER BY id")
        poses = [p for p in (_decode_pose(r[0]) for r in cur.fetchall()) if p is not None]
        path_len, extent = _trajectory_extent(poses)
        info["path_length_m"] = path_len
        info["extent"] = extent

        score, score_max, reasons = _score_quality(
            info["nodes"], info["global_lc"], info["lc_ratio"]
        )
        info["quality_score"] = score
        info["quality_max"] = score_max
        info["quality_reasons"] = reasons
    finally:
        con.close()

    return info


def format_report(info):
    """Render an analyze_db() dict as the multi-line report printed by the CLI tool."""
    ex = info["extent"]
    lines = [
        f"=== {os.path.basename(info['path'])} ===",
        f"  size:           {info['size_mb']:.1f} MB",
        f"  rtabmap ver:    {info['version']}",
        f"  nodes:          {info['nodes']}  (sessions: {info['map_sessions']})",
        f"  total links:    {info['total_links']}",
    ]
    for name, count in sorted(info["links"].items(), key=lambda kv: -kv[1]):
        lines.append(f"    - {name:22s} {count}")
    lines += [
        f"  loop closures:  {info['loop_closures']} (global: {info['global_lc']})",
        f"  LC / nodes:     {info['lc_ratio']:.2%}",
        f"  path length:    {info['path_length_m']:.1f} m",
        f"  extent x/y/z:   {ex[0]:.1f} / {ex[1]:.1f} / {ex[2]:.1f} m",
        f"  quality:        {info['quality_score']}/{info['quality_max']}",
    ]
    for r in info["quality_reasons"]:
        lines.append(f"    · {r}")
    return "\n".join(lines)


def to_payload(info):
    """
    Reshape an analyze_db() dict into the stable JSON schema returned by the
    '~/analyze_map' service. New metrics get added here — the service interface
    never changes.
    """
    ex = info["extent"]
    return {
        "map": os.path.basename(info["path"]),
        "size_mb": round(info["size_mb"], 3),
        "version": str(info["version"]),
        "nodes": int(info["nodes"]),
        "map_sessions": int(info["map_sessions"]),
        "links": {name: int(count) for name, count in info["links"].items()},
        "total_links": int(info["total_links"]),
        "loop_closures": int(info["loop_closures"]),
        "global_loop_closures": int(info["global_lc"]),
        "lc_ratio": round(info["lc_ratio"], 4),
        "path_length_m": round(info["path_length_m"], 2),
        "extent_m": {
            "x": round(ex[0], 2),
            "y": round(ex[1], 2),
            "z": round(ex[2], 2),
        },
        "quality": {
            "score": int(info["quality_score"]),
            "max": int(info["quality_max"]),
            "reasons": list(info["quality_reasons"]),
        },
        "report": format_report(info),
    }


def to_json(info):
    """Serialize an analyze_db() dict to a JSON string (the service 'data' field)."""
    return json.dumps(to_payload(info), ensure_ascii=False)
