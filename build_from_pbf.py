#!/usr/bin/env python3
"""
Builds `vietnam_traffic.db` (SQLite) and `version.json` from Geofabrik `vietnam-latest.osm.pbf`
plus `community_cameras.csv`.

Upgraded 2-pass extractor:
- Pass 1: Collects urban core cells (`place=city|town|suburb`) and residential/commercial
  landuse cells (`landuse=residential|commercial|retail`) into separate spatial grids (~440m cells).
- Pass 2: Extracts roads & cameras. For roads without an explicit `maxspeed` tag:
  - `trunk`: ONLY downgraded to KDC inside actual city/town cores (`place_cells`, never rural
    village `landuse=residential` polygons), getting 60 km/h if dual/lanes>=2 else 50 km/h.
  - `primary`: downgraded to 50/60 km/h inside `place_cells`.
  - `secondary`: downgraded to 50/60 km/h inside `place_cells` or `landuse_cells`.
  Appends `(KDC)` to `road_name` for downgraded segments.
"""

import csv
import datetime
import hashlib
import json
import math
import os
import re
import sqlite3
import sys

import osmium

# Vietnam default speed limit inference OUTSIDE urban zones when OSM has no explicit `maxspeed`
INFERRED_SPEED_BY_HIGHWAY = {
    "motorway": 100,
    "motorway_link": 60,
    "trunk": 80,
    "trunk_link": 50,
    "primary": 60,
    "primary_link": 50,
    "secondary": 60,
    "tertiary": 50,
}

# ~440m spatial grid cell size (in degrees) for fast O(1) urban/residential zone lookup
URBAN_CELL_DEG = 0.004

# Radius (in grid cells) around OSM place nodes (tightened to urban cores)
PLACE_RADIUS_CELLS = {
    "city": 4,      # ~1.7 km city core
    "town": 2,      # ~0.85 km town core (e.g. Thị trấn Hùng Sơn)
    "suburb": 2,    # ~0.85 km urban district
}

URBAN_LANDUSE = {"residential", "commercial", "retail"}


def parse_maxspeed(raw: str) -> int | None:
    if not raw:
        return None
    m = re.search(r"(\d+)", raw)
    if not m:
        return None
    val = int(m.group(1))
    if "mph" in raw.lower():
        val = round(val * 1.60934)
    return val if 10 <= val <= 160 else None


def parse_lanes(raw: str) -> int:
    if not raw:
        return 0
    m = re.search(r"(\d+)", raw)
    return int(m.group(1)) if m else 0


def calc_bearing(lat1: float, lon1: float, lat2: float, lon2: float) -> int:
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dlon = math.radians(lon2 - lon1)
    y = math.sin(dlon) * math.cos(phi2)
    x = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(dlon)
    return int((math.degrees(math.atan2(y, x)) + 360.0) % 360.0)


def encode_polyline(points: list[tuple[float, float]]) -> str:
    result = []
    prev_lat = 0
    prev_lon = 0
    for lat, lon in points:
        ilat = int(round(lat * 1e5))
        ilon = int(round(lon * 1e5))
        for diff in (ilat - prev_lat, ilon - prev_lon):
            v = ~(diff << 1) if diff < 0 else (diff << 1)
            while v >= 0x20:
                result.append(chr((0x20 | (v & 0x1F)) + 63))
                v >>= 5
            result.append(chr(v + 63))
        prev_lat, prev_lon = ilat, ilon
    return "".join(result)


class UrbanZoneCollector(osmium.SimpleHandler):
    """Pass 1: Collects urban core place cells and landuse cells into separate spatial sets."""

    def __init__(self):
        super().__init__()
        self.place_cells: set[tuple[int, int]] = set()
        self.landuse_cells: set[tuple[int, int]] = set()
        self.place_count = 0
        self.landuse_count = 0

    def _mark_disk(self, lat: float, lon: float, radius_cells: int):
        cy = int(round(lat / URBAN_CELL_DEG))
        cx = int(round(lon / URBAN_CELL_DEG))
        r2 = radius_cells * radius_cells
        for dy in range(-radius_cells, radius_cells + 1):
            for dx in range(-radius_cells, radius_cells + 1):
                if dy * dy + dx * dx <= r2:
                    self.place_cells.add((cy + dy, cx + dx))

    def node(self, n):
        place = n.tags.get("place", "").lower()
        r = PLACE_RADIUS_CELLS.get(place)
        if r is not None and n.location.valid():
            self._mark_disk(n.location.lat, n.location.lon, r)
            self.place_count += 1

    def way(self, w):
        lu = w.tags.get("landuse", "").lower()
        if lu not in URBAN_LANDUSE:
            return
        lats = []
        lons = []
        for nd in w.nodes:
            if nd.location.valid():
                lats.append(nd.location.lat)
                lons.append(nd.location.lon)
                cy = int(round(nd.location.lat / URBAN_CELL_DEG))
                cx = int(round(nd.location.lon / URBAN_CELL_DEG))
                self.landuse_cells.add((cy, cx))
        if not lats:
            return
        min_cy = int(round(min(lats) / URBAN_CELL_DEG))
        max_cy = int(round(max(lats) / URBAN_CELL_DEG))
        min_cx = int(round(min(lons) / URBAN_CELL_DEG))
        max_cx = int(round(max(lons) / URBAN_CELL_DEG))
        # Fill bounding box for reasonably sized residential polygons (<= 6x6 km)
        if (max_cy - min_cy) <= 14 and (max_cx - min_cx) <= 14:
            for cy in range(min_cy, max_cy + 1):
                for cx in range(min_cx, max_cx + 1):
                    self.landuse_cells.add((cy, cx))
        self.landuse_count += 1


class VietnamOsmExtractor(osmium.SimpleHandler):
    def __init__(
        self,
        conn: sqlite3.Connection,
        place_cells: set[tuple[int, int]],
        landuse_cells: set[tuple[int, int]],
    ):
        super().__init__()
        self.conn = conn
        self.place_cells = place_cells
        self.landuse_cells = landuse_cells
        self.cam_batch = []
        self.seg_batch = []
        self.cam_count = 0
        self.seg_count = 0
        self.explicit_seg_count = 0
        self.inferred_seg_count = 0
        self.urban_seg_count = 0

    def flush_cams(self):
        if self.cam_batch:
            self.conn.executemany(
                "INSERT INTO speed_cameras(lat, lon, type, speed_limit, bearing, road_name, user_reported) VALUES (?,?,?,?,?,?,0)",
                self.cam_batch,
            )
            self.cam_count += len(self.cam_batch)
            self.cam_batch.clear()

    def flush_segs(self):
        if self.seg_batch:
            self.conn.executemany(
                "INSERT INTO road_segments(max_speed, is_explicit, bearing, oneway, road_name, min_lat, max_lat, min_lon, max_lon, polyline) VALUES (?,?,?,?,?,?,?,?,?,?)",
                self.seg_batch,
            )
            self.seg_count += len(self.seg_batch)
            self.seg_batch.clear()

    def node(self, n):
        tags = n.tags
        hw = tags.get("highway", "")
        enf = tags.get("enforcement", "")
        if hw != "speed_camera" and enf not in ("maxspeed", "traffic_signals"):
            return
        if not n.location.valid():
            return
        spd = parse_maxspeed(tags.get("maxspeed", "")) or 60
        cam_type = 2 if enf == "traffic_signals" else 1
        raw_dir = tags.get("direction", "")
        m_dir = re.search(r"(\d+)", raw_dir)
        bearing = int(m_dir.group(1)) % 360 if m_dir else -1
        road = tags.get("name", tags.get("ref", ""))
        self.cam_batch.append((n.location.lat, n.location.lon, cam_type, spd, bearing, road))
        if len(self.cam_batch) >= 500:
            self.flush_cams()

    def way(self, w):
        tags = w.tags
        hw = tags.get("highway", "")
        if not hw:
            return
        explicit = parse_maxspeed(tags.get("maxspeed", ""))
        is_explicit = 1 if explicit is not None else 0
        base_spd = explicit if explicit is not None else INFERRED_SPEED_BY_HIGHWAY.get(hw)
        if not base_spd:
            return

        pts = []
        for nd in w.nodes:
            if nd.location.valid():
                pts.append((nd.location.lat, nd.location.lon))
        if len(pts) < 2:
            return

        oneway = 1 if tags.get("oneway", "").lower() in ("yes", "1", "true") or hw == "motorway" else 0
        lanes = parse_lanes(tags.get("lanes", ""))
        is_dual = (oneway == 1 and lanes >= 2) or lanes >= 4 or tags.get("dual_carriageway", "").lower() == "yes"

        base_name = tags.get("name", tags.get("ref", ""))
        if not base_name and explicit is None:
            base_name = hw.replace("_", " ").title()

        chunk_size = 10
        for start in range(0, len(pts) - 1, chunk_size):
            sub = pts[start : start + chunk_size + 1]
            if len(sub) < 2:
                continue
            lats = [p[0] for p in sub]
            lons = [p[1] for p in sub]
            mid_lat = (lats[0] + lats[-1]) * 0.5
            mid_lon = (lons[0] + lons[-1]) * 0.5

            max_spd = base_spd
            road_name = base_name
            if is_explicit == 0 and hw in ("trunk", "primary", "secondary"):
                cell = (int(round(mid_lat / URBAN_CELL_DEG)), int(round(mid_lon / URBAN_CELL_DEG)))
                in_kdc = False
                if hw == "trunk":
                    if cell in self.place_cells:
                        max_spd = 60 if (is_dual or lanes >= 2) else 50
                        in_kdc = True
                elif hw == "primary":
                    if cell in self.place_cells:
                        max_spd = 60 if is_dual else 50
                        in_kdc = True
                elif hw == "secondary":
                    if cell in self.place_cells or cell in self.landuse_cells:
                        max_spd = 60 if is_dual else 50
                        in_kdc = True
                if in_kdc:
                    if road_name and "(KDC)" not in road_name:
                        road_name = f"{road_name} (KDC)"
                    elif not road_name:
                        road_name = "Khu dân cư"
                    self.urban_seg_count += 1

            brg = calc_bearing(sub[0][0], sub[0][1], sub[-1][0], sub[-1][1])
            poly = encode_polyline(sub)
            self.seg_batch.append(
                (max_spd, is_explicit, brg, oneway, road_name, min(lats), max(lats), min(lons), max(lons), poly)
            )
            if is_explicit == 1:
                self.explicit_seg_count += 1
            else:
                self.inferred_seg_count += 1
        if len(self.seg_batch) >= 2000:
            self.flush_segs()


def init_db(db_path: str) -> sqlite3.Connection:
    if os.path.exists(db_path):
        os.remove(db_path)
    conn = sqlite3.connect(db_path)
    conn.executescript(
        """
        PRAGMA journal_mode = OFF;
        PRAGMA synchronous = OFF;
        CREATE TABLE meta (key TEXT PRIMARY KEY, value TEXT);

        CREATE TABLE speed_cameras (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            lat REAL NOT NULL,
            lon REAL NOT NULL,
            type INTEGER NOT NULL DEFAULT 1,
            speed_limit INTEGER NOT NULL DEFAULT 60,
            bearing INTEGER NOT NULL DEFAULT -1,
            road_name TEXT NOT NULL DEFAULT '',
            user_reported INTEGER NOT NULL DEFAULT 0
        );

        CREATE TABLE road_segments (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            max_speed INTEGER NOT NULL,
            is_explicit INTEGER NOT NULL DEFAULT 0,
            bearing INTEGER NOT NULL DEFAULT -1,
            oneway INTEGER NOT NULL DEFAULT 0,
            road_name TEXT NOT NULL DEFAULT '',
            min_lat REAL NOT NULL,
            max_lat REAL NOT NULL,
            min_lon REAL NOT NULL,
            max_lon REAL NOT NULL,
            polyline TEXT NOT NULL
        );
        """
    )
    return conn


def merge_community_cameras(conn: sqlite3.Connection, csv_path: str) -> int:
    if not os.path.exists(csv_path):
        return 0
    rows = []
    with open(csv_path, encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for r in reader:
            try:
                lat = float(r["lat"])
                lon = float(r["lon"])
                cam_type = int(r.get("type", 1) or 1)
                spd = int(r.get("speed_limit", 60) or 60)
                brg = int(r.get("bearing", -1) or -1)
                road = (r.get("road_name") or "").strip()
                rows.append((lat, lon, cam_type, spd, brg, road))
            except Exception:
                continue
    if rows:
        conn.executemany(
            "INSERT INTO speed_cameras(lat, lon, type, speed_limit, bearing, road_name, user_reported) VALUES (?,?,?,?,?,?,0)",
            rows,
        )
    return len(rows)


def main():
    pbf_path = sys.argv[1] if len(sys.argv) > 1 else "vietnam-latest.osm.pbf"
    out_db = sys.argv[2] if len(sys.argv) > 2 else "vietnam_traffic.db"
    community_csv = sys.argv[3] if len(sys.argv) > 3 else "community_cameras.csv"

    print(f"Pass 1: Collecting urban/town/residential zones from {pbf_path}...")
    urban_collector = UrbanZoneCollector()
    urban_collector.apply_file(pbf_path, locations=True, idx="flex_mem")
    print(
        f"Collected {len(urban_collector.place_cells)} place cells, "
        f"{len(urban_collector.landuse_cells)} landuse cells "
        f"(places={urban_collector.place_count}, landuse={urban_collector.landuse_count})"
    )

    conn = init_db(out_db)
    handler = VietnamOsmExtractor(
        conn, urban_collector.place_cells, urban_collector.landuse_cells
    )
    print(f"Pass 2: Extracting roads & cameras from {pbf_path}...")
    handler.apply_file(pbf_path, locations=True, idx="flex_mem")
    handler.flush_cams()
    handler.flush_segs()

    community_added = merge_community_cameras(conn, community_csv)
    total_cams = handler.cam_count + community_added

    print("Building B-Tree spatial indexes & VACUUM...")
    conn.executescript(
        """
        CREATE INDEX idx_cameras_lat_lon ON speed_cameras(lat, lon);
        CREATE INDEX idx_roads_bbox ON road_segments(min_lat, max_lat, min_lon, max_lon);
        """
    )
    version_tag = datetime.datetime.now(datetime.timezone.utc).strftime("%Y.%m.%d.%H%M")
    conn.executemany(
        "INSERT OR REPLACE INTO meta(key, value) VALUES (?, ?)",
        [
            ("version", version_tag),
            ("region", "VN"),
            ("cameras", str(total_cams)),
            ("segments", str(handler.seg_count)),
            ("explicit_segments", str(handler.explicit_seg_count)),
            ("inferred_segments", str(handler.inferred_seg_count)),
            ("urban_segments", str(handler.urban_seg_count)),
        ],
    )
    conn.commit()
    conn.execute("VACUUM;")
    conn.close()

    size_bytes = os.path.getsize(out_db)
    h = hashlib.sha256()
    with open(out_db, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    sha256_hex = h.hexdigest()

    version_meta = {
        "version": version_tag,
        "updated_at": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "cameras": total_cams,
        "segments": handler.seg_count,
        "explicit_segments": handler.explicit_seg_count,
        "inferred_segments": handler.inferred_seg_count,
        "urban_segments": handler.urban_seg_count,
        "size_bytes": size_bytes,
        "sha256": sha256_hex,
        "db_file": "vietnam_traffic.db",
    }
    with open("version.json", "w", encoding="utf-8") as f:
        json.dump(version_meta, f, indent=2, ensure_ascii=False)

    print(
        f"Built {out_db} ({size_bytes / 1024 / 1024:.2f} MB, sha256={sha256_hex[:12]}...) | "
        f"cameras={total_cams}, segments={handler.seg_count} "
        f"(explicit={handler.explicit_seg_count}, inferred={handler.inferred_seg_count}, urban_kdc={handler.urban_seg_count})"
    )


if __name__ == "__main__":
    main()
