"""Build and measure complete-route catalogs using the M7 planner on the host.

The archive is a feasibility prototype, not a firmware input. It includes the
separate parking guide. Geometry is rounded to 0.25 mm before simulation.
"""
import argparse
import itertools
import json
import math
from pathlib import Path
import random
import shutil
import struct
import subprocess
import time
import zlib

from check_later_laps import CORNER_LAYOUTS, ROOT, later_lap_fixture


OUT = ROOT / "local_workspace/later-lap-catalog"
FLASH_FREE = 164152  # IDE M7 build, 786432 minus 622280 bytes
RECORD = struct.Struct("<QHffB")
ARCHIVE = struct.Struct("<4sBHHIIIII")


def section_layouts(rows):
    yield (0,) * 6
    for station, row, colour in itertools.product(range(3), rows, (1, 2)):
        places = [0] * 6
        places[station * 2 + row] = colour
        yield tuple(places)
    for near, far, first, last in itertools.product(rows, rows, (1, 2), (1, 2)):
        places = [0] * 6
        places[near], places[4 + far] = first, last
        yield tuple(places)


SECTIONS = tuple(section_layouts((0, 1)))
START_COUNT = len(tuple(section_layouts((0,))))
MAP_COUNT = 2 * START_COUNT * len(SECTIONS)**3


def full_layout(index):
    """Canonical index for normal parking start and all firmware shape cases."""
    per_direction = MAP_COUNT // 2
    direction, index = divmod(index, per_direction)
    sign = 1 if direction else -1
    start, index = divmod(index, len(SECTIONS)**3)
    first, index = divmod(index, len(SECTIONS)**2)
    second, third = divmod(index, len(SECTIONS))
    starts = tuple(section_layouts((direction,)))
    return sign, starts[start] + SECTIONS[first] + SECTIONS[second] + SECTIONS[third]


def reference_layouts():
    for sign, green, red, *_ in CORNER_LAYOUTS:
        yield sign, tuple(1 if i in green else 2 if i in red else 0 for i in range(24))
    for sign, green, red in (
        (-1, (16, 22), (0, 8, 13)),  # CW 55, as mapped in the log
        (1, (7, 13, 21), (5, 16)),   # CCW 54
        (1, (7, 13, 16, 21), (5,)),  # Same physical field with short RED effective GREEN
    ):
        yield sign, tuple(1 if i in green else 2 if i in red else 0 for i in range(24))


def one_sign_variants(sign, places):
    """Try deleting a block or moving it to the other row at the same station."""
    for seat, value in enumerate(places):
        if not value:
            continue
        removed = list(places)
        removed[seat] = 0
        yield sign, tuple(removed)
        if seat >= 6:
            removed[seat ^ 1] = value
            yield sign, tuple(removed)


def case_key(sign, places):
    return int(sign > 0) | sum(colour << (1 + 2 * i) for i, colour in enumerate(places))


def build_worker():
    source = later_lap_fixture().split("int main()")[0]
    entry = "bool buildOptimizedPath()\n{"
    assert source.count(entry) == 1
    source = source.replace(entry, r"""
const PathPoint *catalogRaceTrial=nullptr;
const PathPoint *catalogParkTrial=nullptr;
bool buildOptimizedPath()
{
    if (catalogRaceTrial)
    {
        memcpy(optimizedPath,catalogRaceTrial,sizeof(PathPoint)*pathLength);
        memcpy(parkingApproachPath,catalogParkTrial,sizeof(PathPoint)*pathLength);
        recomputeSpeedProfile(optimizedPath);
        planLaterLapSpeeds(optimizedPath,true);
        optimizedBuilt=true;
        return true;
    }""", 1)
    marker = "    recomputeSpeedProfile(optimizedPath);\n    planLaterLapSpeeds(optimizedPath,true);"
    assert source.count(marker) == 1
    source = source.replace(marker, r"""
    for (uint16_t i=0;i<pathLength;++i)
        for (PathPoint *point:{&optimizedPath[i],&parkingApproachPath[i]})
        {
            point->x=roundf(point->x*4.0f)*0.25f;
            point->y=roundf(point->y*4.0f)*0.25f;
        }
    recomputeSpeedProfile(optimizedPath);
    planLaterLapSpeeds(optimizedPath,true);""")
    source += r"""
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
template<class T> void writeValue(T value)
{
    std::cout.write(reinterpret_cast<const char *>(&value),sizeof(T));
}
int main()
{
#ifdef _WIN32
    _setmode(_fileno(stdout),_O_BINARY);
#endif
    int sign, colour, tryPrevious;
    static PathPoint previous[OBSTACLE_MAX_PATH_WAYPOINTS],original[OBSTACLE_MAX_PATH_WAYPOINTS];
    static PathPoint park[OBSTACLE_MAX_PATH_WAYPOINTS];
    uint16_t previousLength=0;
    while (std::cin>>sign>>tryPrevious)
    {
        routeTurnSign=sign;resetState();baseline();
        uint64_t key=sign>0;
        for (unsigned i=0;i<24;++i)
        {
            if (!(std::cin>>colour) || colour<0 || colour>2) return 2;
            key|=uint64_t(colour)<<(1+2*i);
            seats[i].confirmed=seats[i].injected=colour!=0;
            seats[i].red=colour==2;
        }
        learned();
        joinSameColourStraightEnds(livePath,true);roundKnownCornerPairs(livePath,true);
        float wall=0,pillar=0;
        const bool pass=driveTwoLaps(0,wall,pillar) &&
            laterLapRouteSafe(optimizedPath) && laterLapRouteSafe(parkingApproachPath);
        bool shared=false;
        if (!tryPrevious)
        {
            previousLength=pass ? pathLength : 0;
            if (pass) memcpy(previous,optimizedPath,sizeof(PathPoint)*pathLength);
        }
        else if (pass && pathLength==previousLength)
        {
            // Keep the target map's independent parking guide. Only share a
            // complete racing line already driven in the simulation.
            bool seamCompatible=true;
            for (uint16_t i=0;i<pathLength;++i)
            {
                const float d=baselinePath[i].distanceMm;
                if (d<=OBSTACLE_LATER_LAP_SEAM_KEEP_MM || loopLengthMm-d<=OBSTACLE_LATER_LAP_SEAM_KEEP_MM)
                    seamCompatible &= hypotf(previous[i].x-optimizedPath[i].x,
                                             previous[i].y-optimizedPath[i].y)<=2.0f;
            }
            if (seamCompatible && laterLapRouteSafe(previous))
            {
                const float ownTime=laterLapTargetTime(optimizedPath,true);
                const float sharedTime=laterLapTargetTime(previous,true);
                if (sharedTime<=ownTime+0.05f)
                {
                    memcpy(original,optimizedPath,sizeof(PathPoint)*pathLength);
                    memcpy(park,parkingApproachPath,sizeof(PathPoint)*pathLength);
                    // driveTwoLaps starts at lap 1 with this map's learned line.
                    resetState();
                    catalogRaceTrial=previous;catalogParkTrial=park;
                    float trialWall,trialPillar;
                    shared=driveTwoLaps(0,trialWall,trialPillar) &&
                        fminf(trialWall,trialPillar)>=50.0f;
                    catalogRaceTrial=catalogParkTrial=nullptr;
                    if (shared) { wall=trialWall;pillar=trialPillar; }
                    else memcpy(optimizedPath,original,sizeof(PathPoint)*pathLength);
                }
            }
        }
        writeValue(key);
        writeValue(uint16_t(pass ? pathLength : 0));
        writeValue(wall);writeValue(pillar);
        writeValue(uint8_t(shared ? tryPrevious : 0));
        if (!pass) continue;
        for (const auto *route:{optimizedPath,parkingApproachPath})
            for (unsigned i=0;i<pathLength;++i)
            {
                writeValue(int16_t(lroundf(route[i].x*4.0f)));
                writeValue(int16_t(lroundf(route[i].y*4.0f)));
            }
    }
    return std::cout ? 0 : 3;
}
"""
    OUT.mkdir(parents=True, exist_ok=True)
    # The host planner only needs these Arduino conveniences.
    (OUT / "Arduino.h").write_text(
        "#pragma once\n#define M_PI 3.14159265358979323846\n#include <cstddef>\n"
        "#include <cmath>\ntemplate<class T> T constrain(T v,T lo,T hi)"
        "{return v<lo?lo:(v>hi?hi:v);}\n", encoding="ascii")
    cpp, exe = OUT / "catalog-worker.cpp", OUT / "catalog-worker.exe"
    cpp.write_text(source, encoding="utf-8")
    compiler = shutil.which("g++") or shutil.which("clang++")
    if compiler is None:
        raise RuntimeError("A host C++ compiler is required")
    subprocess.run([compiler, "-std=c++17", "-O2", "-I", str(ROOT / "include"),
                    "-I", str(OUT), str(cpp), "-o", str(exe)], check=True)
    return exe


def records(raw_file):
    with raw_file.open("rb") as stream:
        while header := stream.read(RECORD.size):
            key, points, wall, pillar, shared = RECORD.unpack(header)
            data = stream.read(points * 8)
            if len(data) != points * 8:
                raise ValueError("incomplete host route")
            yield key, points, wall, pillar, shared, data


def pack(records_file, path, points, chunk_points, route_ids):
    """Deduplicate identical storage blocks across already complete trajectories."""
    extent = 4 * chunk_points
    chunks_per_line = math.ceil(points / chunk_points)
    chunk_ids, profiles = {}, bytearray()
    lookup, seen = {}, set()
    # Three bytes cover the complete field index even when no layouts merge.
    def index_bytes(index):
        return index.to_bytes(3, "little")

    for key, length, _, _, _, data in records(records_file):
        if not length or key in lookup:
            continue
        profile = route_ids[data]
        lookup[key] = profile
        if profile in seen:
            continue
        seen.add(profile)
        for line in (data[:points*4], data[points*4:]):
            for start in range(0, len(line), extent):
                chunk = line[start:start+extent].ljust(extent, b"\0")
                profiles.extend(index_bytes(chunk_ids.setdefault(chunk, len(chunk_ids))))
    directory = b"".join(struct.pack("<Q", key) + index_bytes(value)
                         for key, value in sorted(lookup.items()))
    chunks = b"".join(chunk_ids)
    payload = directory + profiles + chunks
    header = ARCHIVE.pack(b"FEL2", chunk_points, points, chunks_per_line, len(lookup),
                          len(seen), len(chunk_ids), len(payload), zlib.crc32(payload))
    path.write_bytes(header + payload)
    return len(header), len(directory), len(profiles), len(chunks)


def verify(path, raw_file):
    archive = path.read_bytes()
    magic, block, points, line_blocks, maps, profiles, blocks, size, checksum = ARCHIVE.unpack_from(archive)
    directory = ARCHIVE.size
    profile_start = directory + maps * 11
    blocks_start = profile_start + profiles * line_blocks * 6
    if (magic != b"FEL2" or size != len(archive)-directory or
            blocks_start + blocks*block*4 != len(archive) or
            zlib.crc32(archive[directory:]) != checksum):
        raise ValueError("invalid route archive")
    lookup = {struct.unpack_from("<Q", archive, i)[0]: int.from_bytes(archive[i+8:i+11], "little")
              for i in range(directory, profile_start, 11)}
    for key, count, _, _, _, data in records(raw_file):
        if not count:
            continue
        profile = lookup[key]
        if profile >= profiles or count != points:
            raise ValueError("invalid profile")
        start = profile_start + profile*line_blocks*6
        restored = bytearray()
        for line in range(2):
            encoded = bytearray()
            for i in range(line_blocks):
                offset = start + (line * line_blocks + i) * 3
                chunk = int.from_bytes(archive[offset:offset+3], "little")
                if chunk >= blocks:
                    raise ValueError("invalid chunk reference")
                pos = blocks_start + chunk*block*4
                encoded.extend(archive[pos:pos+block*4])
            restored.extend(encoded[:points*4])
        if restored != data:
            raise ValueError(f"full route altered during compression for {key}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sample", type=int, default=256, help="deterministic random pilot")
    parser.add_argument("--variants", type=int, default=0,
                        help="also try one-sign variants around this many pilot layouts")
    parser.add_argument("--start", type=int, help="first canonical map index for a sequential batch")
    parser.add_argument("--count", type=int, default=4096, help="number of maps in that batch")
    args = parser.parse_args()
    if args.start is None:
        sample = random.Random(20261126).sample(range(MAP_COUNT), args.sample)
        base = list({case_key(*case): case
                     for case in itertools.chain((full_layout(i) for i in sorted(sample)),
                                                  reference_layouts())}.values())
        neighbours = set(random.Random(55).sample(base, args.variants))
        original_keys = {case_key(*case) for case in base}
        def with_variants():
            for case in base:
                yield (*case, 0)
                if case in neighbours:
                    for variant in one_sign_variants(*case):
                        if case_key(*variant) not in original_keys:
                            deleted = variant[1].count(0) > case[1].count(0)
                            yield (*variant, 1 if deleted else 2)
        cases = with_variants()
        label = f"pilot-{args.sample}-v{args.variants}"
    else:
        if not 0 <= args.start < MAP_COUNT or args.count <= 0:
            parser.error("batch falls outside the canonical map universe")
        end = min(args.start + args.count, MAP_COUNT)
        cases = ((*full_layout(i), 0) for i in range(args.start, end))
        label = f"maps-{args.start}-{end}"
    worker = build_worker()
    inputs, raw = OUT / (label + ".txt"), OUT / (label + ".raw")
    expected = {}
    with inputs.open("w", encoding="ascii") as stream:
        for sign, places, try_previous in cases:
            key = case_key(sign, places)
            if key in expected:
                continue
            expected[key] = try_previous
            stream.write(f"{sign} {try_previous} {' '.join(map(str, places))}\n")
    print(f"Planning {len(expected):,} of {MAP_COUNT:,} map keys", flush=True)
    start = time.perf_counter()
    with inputs.open("rb") as layout, raw.open("wb") as output:
        subprocess.run([str(worker)], stdin=layout, stdout=output, check=True)
    duration = time.perf_counter() - start
    route_ids, race_routes, rejected, seen = {}, set(), [], set()
    lengths, min_wall, min_pillar = set(), float("inf"), float("inf")
    below_target = 0
    shared_routes = {1: 0, 2: 0}
    for key, points, wall, pillar, shared, data in records(raw):
        seen.add(key)
        if not points:
            rejected.append(key)
            continue
        lengths.add(points)
        min_wall, min_pillar = min(min_wall, wall), min(min_pillar, pillar)
        below_target += min(wall, pillar) < 50
        if shared:
            shared_routes[shared] += 1
        race_routes.add(data[:points * 4])
        route_ids.setdefault(data, len(route_ids))
    if seen != expected.keys() or len(lengths) != 1:
        raise ValueError("incomplete or inconsistent host route output")
    (points,) = lengths
    stats = dict(map_universe=MAP_COUNT, planned=len(seen), rejected=rejected,
                 complete_race_shapes=len(race_routes), complete_race_and_parking_profiles=len(route_ids),
                 uncompressed_route_bytes=(len(seen)-len(rejected))*points*8,
                 modeled_minimum_wall_mm=min_wall, modeled_minimum_pillar_mm=min_pillar,
                 cases_below_50_mm=below_target, planner_seconds=round(duration, 2),
                 reused_after_block_removal=shared_routes[1],
                 tried_block_removal=sum(value == 1 for value in expected.values()),
                 reused_after_row_change=shared_routes[2],
                 tried_row_change=sum(value == 2 for value in expected.values()),
                 flash_free_bytes=FLASH_FREE, points=points, formats={})
    for block in (4, 8, 16):
        path = OUT / f"{label}-block{block}.bin"
        header, index, profiles, shared = pack(raw, path, points, block, route_ids)
        verify(path, raw)
        stats["formats"][str(block)] = dict(bytes=path.stat().st_size, header=header,
                                            index=index, profiles=profiles, shared_points=shared)
    (OUT / (label + ".json")).write_text(json.dumps(stats, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(stats, indent=2))


if __name__ == "__main__":
    main()
