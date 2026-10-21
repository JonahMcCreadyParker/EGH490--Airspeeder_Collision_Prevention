"""Ordered 3D passage evidence from timestamped PX4 position estimates."""
import math


def closest_segment(point, a, b, lower=0.0, upper=1.0):
    delta = tuple(y-x for x, y in zip(a, b))
    length2 = sum(x*x for x in delta)
    fraction = sum((w-x)*d for w, x, d in zip(point, a, delta))/length2 if length2 else lower
    fraction = max(lower, min(upper, fraction))
    return math.dist(point, tuple(x+fraction*d for x, d in zip(a, delta))), fraction


def planned_passages(waypoints, plan):
    """Closest points in route order, including distinct departure/closure."""
    result, first = [], 0
    for index, point in enumerate(waypoints):
        if index == 0:
            result.append((math.dist(point, plan.points[0]), 0.0))
            continue
        if index == len(waypoints)-1:
            result.append((math.dist(point, plan.points[-1]), plan.distance[-1]))
            continue
        nearest = min(range(first, len(plan.points)), key=lambda i: math.dist(point, plan.points[i]))
        best = (math.inf, None, None)
        for i in range(max(first, nearest-1), min(len(plan.points)-1, nearest+1)):
            distance, fraction = closest_segment(point, *plan.points[i:i+2])
            if distance < best[0]:
                best = (distance, plan.distance[i]+fraction*(plan.distance[i+1]-plan.distance[i]), i)
        result.append(best[:2])
        first = best[2]
    if any(b[1] <= a[1] for a, b in zip(result, result[1:])):
        raise ValueError("Waypoint stations must increase through the lap.")
    return result


class WaypointMonitor:
    def __init__(self, centres, planned, radius_m=2.5, max_gap_s=0.2):
        if not math.isfinite(radius_m) or radius_m <= 0:
            raise ValueError("Waypoint radius must be positive and finite.")
        if not math.isfinite(max_gap_s) or max_gap_s <= 0:
            raise ValueError("Telemetry gap must be positive and finite.")
        self.centres, self.radius, self.max_gap = centres, radius_m, max_gap_s
        self.bounds = [-math.inf]+[(a[1]+b[1])/2 for a, b in zip(planned, planned[1:])]+[math.inf]
        self.results = [dict(index=i, radius_m=radius_m, centre_world_m=list(centres[i]), planned_closest_distance_m=d,
                             planned_station_m=s, measured_closest_distance_m=None,
                             sample_closest_distance_m=None, closest_timestamp_us=None,
                             evidence=None, segment_start_us=None, segment_end_us=None,
                             status="incomplete") for i, (d, s) in enumerate(planned)]
        self.cursor, self.previous = 0, None
        self.gaps, self.rejected_timestamps = 0, 0

    def break_segment(self):
        self.previous = None
        self.gaps += 1

    def observe(self, timestamp_us, point, station):
        if (not all(math.isfinite(v) for v in (*point, station)) or timestamp_us <= 0):
            self.break_segment()
            return []
        previous = self.previous
        if previous and timestamp_us <= previous[0]:
            self.rejected_timestamps += 1
            if timestamp_us < previous[0]:
                self.break_segment()
            return []
        self.previous = (timestamp_us, tuple(point), station)
        continuous = previous is not None and (timestamp_us-previous[0])/1e6 <= self.max_gap
        if previous and not continuous:
            self.gaps += 1
        events = []
        while self.cursor < len(self.centres):
            i = self.cursor
            low, high = self.bounds[i:i+2]
            result, centre = self.results[i], self.centres[i]
            if low <= station <= high:
                sample_distance = math.dist(point, centre)
                old = result["sample_closest_distance_m"]
                result["sample_closest_distance_m"] = sample_distance if old is None else min(old, sample_distance)
                self._update(result, sample_distance, timestamp_us, "sample", timestamp_us, timestamp_us)
            if continuous:
                start_us, start, start_station = previous
                delta_station = station-start_station
                lower, upper = 0.0, 1.0
                if abs(delta_station) > 1e-9:
                    limits = sorted(((low-start_station)/delta_station, (high-start_station)/delta_station))
                    lower, upper = max(0.0, limits[0]), min(1.0, limits[1])
                elif not low <= station <= high:
                    lower, upper = 1.0, 0.0
                if lower <= upper:
                    distance, fraction = closest_segment(centre, start, point, lower, upper)
                    self._update(result, distance, round(start_us+fraction*(timestamp_us-start_us)),
                                 "linear_segment_estimate", start_us, timestamp_us)
            if station <= high:
                break
            result["status"] = self._status(result, "missed")
            events.append(dict(result))
            self.cursor += 1
        return events

    def _update(self, result, distance, timestamp, evidence, start, end):
        old = result["measured_closest_distance_m"]
        if old is None or distance < old:
            result.update(measured_closest_distance_m=distance, closest_timestamp_us=timestamp,
                          evidence=evidence, segment_start_us=start, segment_end_us=end)

    def _status(self, result, fallback):
        d = result["measured_closest_distance_m"]
        return "passed" if d is not None and d <= self.radius else fallback

    def report(self, lap_completed=False):
        results = [dict(r) for r in self.results]
        for i in range(self.cursor, len(results)):
            results[i]["status"] = self._status(results[i], "missed" if lap_completed else "incomplete")
        return dict(radius_m=self.radius, all_passed=all(r["status"] == "passed" for r in results),
                    passed=sum(r["status"] == "passed" for r in results), total=len(results),
                    telemetry_gap_count=self.gaps, rejected_timestamp_count=self.rejected_timestamps,
                    max_interpolation_gap_s=self.max_gap, waypoints=results,
                    note="PX4 estimates; straight segments approximate between-sample motion. "
                         "Closest-distance timestamps are not exact sphere-entry times. "
                         "Route-station windows enforce ordered departure, guide and closure checks.")


def replay_run(folder, radius_m=2.5):
    """Re-evaluate continuous high-rate telemetry without modifying online results."""
    import csv
    import hashlib
    import json
    from pathlib import Path
    from bend_lap_geometry import load_lap
    folder = Path(folder)
    online = json.loads((folder/"waypoints.json").read_text())
    # Invalid-message segment breaks were not persisted in the original CSV.
    # Refuse an ambiguous replay rather than joining across such breaks.
    if online["telemetry_gap_count"] or online["rejected_timestamp_count"]:
        raise ValueError("This log contains discontinuities; retain the online evidence instead of replaying it.")
    metadata = json.loads((folder/"metadata.json").read_text())
    options = metadata.get("parameters", metadata)
    if "centre_world_m" in online["waypoints"][0]:
        centres = [r["centre_world_m"] for r in online["waypoints"]]
    else:
        route = Path(options["route_file"])
        expected = metadata.get("input_sha256", {}).get("route_file")
        if expected and hashlib.sha256(route.read_bytes()).hexdigest() != expected:
            raise ValueError("Route file changed since this flight.")
        centres = [(x,y,options["flight_z_m"]) for x,y,_ in load_lap(route)]
    planned = [(r["planned_closest_distance_m"],r["planned_station_m"]) for r in online["waypoints"]]
    monitor = WaypointMonitor(centres, planned, radius_m, online["max_interpolation_gap_s"])
    count = 0
    with (folder/"positions.csv").open() as f:
        for row in csv.DictReader(f):
            monitor.observe(int(row["timestamp_sample_us"]),
                            tuple(float(row[k]) for k in ("est_world_x_m","est_world_y_m","est_world_z_m")),
                            float(row["measured_station_m"]))
            count += 1
    summary = json.loads((folder/"summary.json").read_text())
    result = monitor.report(summary["lap_completed"])
    result.update(evaluation="offline replay of recorded PX4 estimated positions",
                  original_online_radius_m=online["radius_m"], source_samples=count,
                  flight_completed=summary["completed"], lap_completed=summary["lap_completed"],
                  mission_success=summary["completed"] and summary["lap_completed"] and result["all_passed"])
    name = f"waypoints_radius_{str(radius_m).replace('.', 'p')}m.json"
    destination = folder/name
    destination.write_text(json.dumps(result,indent=2)+"\n")
    return destination, result


if __name__ == "__main__":
    import argparse
    from pathlib import Path
    parser = argparse.ArgumentParser(description="Replay ordered waypoint evidence at a new radius.")
    parser.add_argument("run",type=Path)
    parser.add_argument("--radius",type=float,default=2.5)
    args = parser.parse_args()
    path, result = replay_run(args.run,args.radius)
    print(f"{result['passed']}/{result['total']} passed at {args.radius} m; {path}")
