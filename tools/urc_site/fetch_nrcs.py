#!/usr/bin/env python3
"""NRCS soil survey (SSURGO) for the URC site: map units, their components and horizons, and the map unit outlines.

    python3 -s tools/urc_site/fetch_nrcs.py        (writes rover_sim/Assets/Worlds/UrcSite/Source/nrcs_soils.json, ~0.3 MB)

Source: USDA NRCS Soil Data Access (public SQL web service, https://sdmdataaccess.sc.egov.usda.gov), the survey that URC's
Q&A (Astrobiology Q6) points teams to for the soil at the astrobiology site. Nothing in the sim reads it yet: it is the
ground truth to build a sub-surface / sample model on (claude/astrobiology.md). Outlines are converted to site metres
(x = east, z = north from the centre of the square mile, 38.418 -110.777) with a local flat-earth projection (< 1 m off
the UTM grid the terrain uses, inside the 2 km tile); the survey's own accuracy is ~1:24,000 (tens of metres).
"""
import json, math, os, re, sys, urllib.request

URL = "https://sdmdataaccess.sc.egov.usda.gov/Tabular/post.rest"
OUT = os.path.join(os.path.dirname(__file__), "../../rover_sim/Assets/Worlds/UrcSite/Source/nrcs_soils.json")
LAT0, LON0 = 38.418, -110.777
# the 2048 m terrain tile round the square mile, in lon/lat, with a little margin
BOX = "POLYGON((-110.790 38.4085,-110.764 38.4085,-110.764 38.4275,-110.790 38.4275,-110.790 38.4085))"


def query(sql):
    req = urllib.request.Request(URL, data=json.dumps({"format": "JSON+COLUMNNAME", "query": sql}).encode(),
                                 headers={"Content-Type": "application/json", "User-Agent": "simflake-urc-site/1"})
    with urllib.request.urlopen(req, timeout=120) as r:
        rows = json.load(r).get("Table", [])
    if not rows: return []
    cols = rows[0]
    return [dict(zip(cols, v)) for v in rows[1:]]


def site(lon, lat):
    return round((lon - LON0) * 111320 * math.cos(math.radians(LAT0)), 1), round((lat - LAT0) * 110990, 1)


def main():
    polys = query(f"SELECT mukey, mupolygongeo.STAsText() AS wkt FROM mupolygon "
                  f"WHERE mupolygongeo.STIntersects(geometry::STGeomFromText('{BOX}', 4326)) = 1")
    mukeys = sorted({p["mukey"] for p in polys})
    if not mukeys: sys.exit("no map units returned")
    keys = ",".join(mukeys)
    units = query(f"SELECT mukey, musym, muname, mukind FROM mapunit WHERE mukey IN ({keys})")
    comps = query(f"SELECT mukey, cokey, compname, comppct_r, majcompflag, taxclname, taxorder, drainagecl, geomdesc, "
                  f"slope_l, slope_r, slope_h, elev_r, runoff, hydgrp FROM component WHERE mukey IN ({keys})")
    cokeys = ",".join(c["cokey"] for c in comps) or "0"
    hz = query(f"SELECT h.cokey, h.hzname, h.hzdept_r, h.hzdepb_r, h.sandtotal_r, h.silttotal_r, h.claytotal_r, h.om_r, "
               f"h.dbthirdbar_r, h.ksat_r, h.wthirdbar_r, h.wfifteenbar_r, h.caco3_r, h.gypsum_r, h.ec_r, h.sar_r, "
               f"h.ph1to1h2o_r, h.cec7_r, h.fraggt10_r, h.frag3to10_r, "
               f"(SELECT TOP 1 texdesc FROM chtexturegrp t WHERE t.chkey = h.chkey AND t.rvindicator = 'Yes') AS texture "
               f"FROM chorizon h WHERE h.cokey IN ({cokeys}) ORDER BY h.cokey, h.hzdept_r")
    for c in comps: c["horizons"] = [h for h in hz if h["cokey"] == c["cokey"]]
    for u in units:
        u["components"] = sorted([c for c in comps if c["mukey"] == u["mukey"]], key=lambda c: -float(c["comppct_r"] or 0))
        rings = []
        for p in polys:
            if p["mukey"] != u["mukey"]: continue
            for ring in re.findall(r"\(\(([^()]*)\)", p["wkt"]):
                rings.append([site(*map(float, pt.split())) for pt in ring.split(",")])
        u["outlines_site_m"] = rings
    doc = {
        "source": "USDA NRCS Soil Data Access (SSURGO), queried by tools/urc_site/fetch_nrcs.py",
        "frame": "outlines in site metres: x east, z north from 38.418, -110.777 (flat earth); depths in cm; *_r = representative value",
        "units_of_fields": {"sand/silt/clay/om/caco3/gypsum/frag": "% by weight", "dbthirdbar": "g/cm3", "ksat": "um/s",
                            "wthirdbar/wfifteenbar": "% water by volume at 1/3 and 15 bar", "ec": "dS/m", "cec7": "meq/100 g"},
        "map_units": units,
    }
    with open(OUT, "w") as f: json.dump(doc, f, indent=1)
    print(f"{len(units)} map units, {len(comps)} components, {len(hz)} horizons -> {os.path.normpath(OUT)}")
    for u in units: print(f"  {u['musym']:>4} {u['muname']}: " + ", ".join(f"{c['compname']} {c['comppct_r']}%" for c in u["components"]))


if __name__ == "__main__":
    main()
