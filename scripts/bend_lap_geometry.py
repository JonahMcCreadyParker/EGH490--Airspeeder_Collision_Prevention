"""Route geometry and Gazebo ENU / PX4 local-map conversion (standard library)."""
import bisect
import csv
import math
from pathlib import Path
import xml.etree.ElementTree as ET

A = 6378137.0
E2 = 6.6943799901413165e-3
R = 6371000.0  # PX4 MapProjection's spherical projection radius.


def ecef(lat, lon, altitude):
    lat, lon = math.radians(lat), math.radians(lon)
    n = A / math.sqrt(1-E2*math.sin(lat)**2)
    return ((n+altitude)*math.cos(lat)*math.cos(lon),
            (n+altitude)*math.cos(lat)*math.sin(lon),
            (n*(1-E2)+altitude)*math.sin(lat))


def geodetic(x, y, z):
    b = A*math.sqrt(1-E2)
    p = math.hypot(x, y)
    theta = math.atan2(z*A, p*b)
    lat = math.atan2(z+(A*A-b*b)/(b*b)*b*math.sin(theta)**3,
                     p-E2*A*math.cos(theta)**3)
    n = A/math.sqrt(1-E2*math.sin(lat)**2)
    return math.degrees(lat), math.degrees(math.atan2(y, x)), p/math.cos(lat)-n


class WorldFrame:
    def __init__(self, latitude, longitude, elevation, heading_degrees=0.0):
        self.origin = ecef(latitude, longitude, elevation)
        lat, lon = math.radians(latitude), math.radians(longitude)
        self.axes = ((-math.sin(lon), math.cos(lon), 0.0),
                     (-math.sin(lat)*math.cos(lon), -math.sin(lat)*math.sin(lon), math.cos(lat)),
                     (math.cos(lat)*math.cos(lon), math.cos(lat)*math.sin(lon), math.sin(lat)))
        # Match Gazebo's rotation from world coordinates to geographic ENU.
        heading = math.radians(heading_degrees)
        cosine, sine = math.cos(heading), math.sin(heading)
        east, north, up = self.axes

        self.axes = (
            tuple(cosine*e+sine*n for e, n in zip(east, north)),
            tuple(-sine*e+cosine*n for e, n in zip(east, north)),
            up,
        )

    @classmethod
    def from_sdf(cls, filename):
        world = ET.parse(filename).getroot().find("world")
        geo = world.find("spherical_coordinates") if world is not None else None
        if geo is None:
            raise ValueError("bend_px4.sdf needs spherical_coordinates for map alignment.")
        if geo.findtext("surface_model", "EARTH_WGS84") != "EARTH_WGS84":
            raise ValueError("This route controller requires EARTH_WGS84.")
        if geo.findtext("world_frame_orientation", "ENU") != "ENU":
            raise ValueError("This route controller requires an ENU world.")
        heading = float(geo.findtext("heading_deg", "0"))
        if not math.isfinite(heading):
            raise ValueError("World heading_deg must be finite.")
        values = [float(geo.findtext(k)) for k in ("latitude_deg", "longitude_deg", "elevation")]
        if not all(map(math.isfinite, values)) or not -85 < values[0] < 85:
            raise ValueError("Invalid or unsupported world geographic origin.")
        return cls(*values, heading)

    def to_geo(self, xyz):
        position = [self.origin[j]+sum(xyz[i]*self.axes[i][j] for i in range(3))
                    for j in range(3)]
        return geodetic(*position)

    def from_geo(self, latitude, longitude, altitude):
        delta = [a-b for a, b in zip(ecef(latitude, longitude, altitude), self.origin)]
        return tuple(sum(a*b for a, b in zip(axis, delta)) for axis in self.axes)


class LocalFrame:
    """PX4 azimuthal-equidistant XY projection and reference-altitude Down axis.

    Mathematical projection used by PX4 v1.16 src/lib/geo/geo.cpp.
    Gazebo GZBridge v1.16 treats NavSat altitude as both MSL and ellipsoid altitude.
    """
    def __init__(self, world, latitude, longitude, altitude):
        self.world = world
        self.lat, self.lon = math.radians(latitude), math.radians(longitude)
        self.alt = altitude

    def to_ned(self, xyz):
        latitude, longitude, altitude = self.world.to_geo(xyz)
        lat, lon = math.radians(latitude), math.radians(longitude)
        arg = math.sin(self.lat)*math.sin(lat)+math.cos(self.lat)*math.cos(lat)*math.cos(lon-self.lon)
        c = math.acos(max(-1.0, min(1.0, arg)))
        k = c/math.sin(c) if abs(c) > 1e-12 else 1.0
        north = R*k*(math.cos(self.lat)*math.sin(lat)-math.sin(self.lat)*math.cos(lat)*math.cos(lon-self.lon))
        east = R*k*math.cos(lat)*math.sin(lon-self.lon)
        return (north, east, self.alt-altitude)

    def from_ned(self, xyz):
        n, e, down = xyz
        c = math.hypot(n, e)/R
        if c > 1e-12:
            lat = math.asin(math.cos(c)*math.sin(self.lat)+n/R*math.sin(c)*math.cos(self.lat)/c)
            lon = self.lon+math.atan2(e/R*math.sin(c), c*math.cos(self.lat)*math.cos(c)-n/R*math.sin(self.lat)*math.sin(c))
        else:
            lat, lon = self.lat, self.lon
        return self.world.from_geo(math.degrees(lat), math.degrees(lon), self.alt-down)


def load_lap(filename):
    with Path(filename).open(newline="", encoding="utf-8-sig") as f:
        points = [tuple(float(row[k]) for k in ("x_m", "y_m", "z_m"))
                  for row in csv.DictReader(f)]
    if len(points) < 5 or not all(math.isfinite(x) for p in points for x in p):
        raise ValueError("Lap CSV needs at least four finite route vertices plus closure.")
    if math.dist(points[0], points[-1]) > 1e-3:
        raise ValueError("Lap CSV must repeat the start point at the end.")
    if any(math.dist(a[:2], b[:2]) < 0.01 for a, b in zip(points, points[1:])):
        raise ValueError("Lap CSV has repeated or nearly repeated consecutive points.")
    area = sum(a[0]*b[1]-b[0]*a[1] for a, b in zip(points, points[1:]))/2
    if area >= 0:
        raise ValueError("The lap must be clockwise in world XY coordinates.")
    if not 4000 < sum(math.dist(a, b) for a, b in zip(points, points[1:])) < 6000:
        raise ValueError("Expected the reviewed Bend lap of approximately 4.93 km.")
    return points


def rounded_lap(points, deviation=2.0):
    """Blend corners smoothly while keeping the lap start/end fixed."""
    if not math.isfinite(deviation) or deviation <= 0:
        raise ValueError("Corner deviation must be positive and finite.")

    result = [points[0][:2]]

    for a, b, c in zip(points, points[1:], points[2:]):
        before = math.dist(a[:2], b[:2])
        after = math.dist(b[:2], c[:2])

        u = tuple((b[i]-a[i])/before for i in range(2))
        v = tuple((c[i]-b[i])/after for i in range(2))

        angle = math.acos(
            max(-1.0, min(1.0, sum(x*y for x, y in zip(u, v))))
        )

        if angle > math.radians(150):
            raise ValueError("Route contains a reversal requiring repair.")

        if angle < math.radians(0.5):
            result.append(b[:2])
            continue

        trim = min(
            30.0,
            0.35*before,
            0.35*after,
            2*deviation/math.sin(angle/2),
        )

        p = tuple(b[i]-trim*u[i] for i in range(2))
        q = tuple(b[i]+trim*v[i] for i in range(2))

        controls = [
            p,
            tuple(b[i]-0.6*trim*u[i] for i in range(2)),
            tuple(b[i]-0.2*trim*u[i] for i in range(2)),
            tuple(b[i]+0.2*trim*v[i] for i in range(2)),
            tuple(b[i]+0.6*trim*v[i] for i in range(2)),
            q,
        ]

        result.append(p)
        steps = max(12, math.ceil(2*trim/0.25))

        for j in range(1, steps+1):
            t = j/steps
            weights = [
                (1-t)**5,
                5*t*(1-t)**4,
                10*t*t*(1-t)**3,
                10*t**3*(1-t)**2,
                5*t**4*(1-t),
                t**5,
            ]

            result.append(tuple(
                sum(w*control[i]
                    for w, control in zip(weights, controls))
                for i in range(2)
            ))

    result.append(points[-1][:2])
    return result


def densify(points, spacing=1.0):
    result = [tuple(points[0])]
    for a, b in zip(points, points[1:]):
        distance = math.dist(a, b)
        if distance < 1e-6:
            continue
        steps = math.ceil(distance/spacing)
        for j in range(1, steps+1):
            result.append(tuple(x+j/steps*(y-x) for x, y in zip(a, b)))
    return result


class Trajectory:
    def __init__(self, points, maximum_speed=5.0, acceleration=1.0, lateral_acceleration=1.0):
        settings = (maximum_speed, acceleration, lateral_acceleration)
        if not all(math.isfinite(v) and v > 0 for v in settings):
            raise ValueError("Trajectory limits must be positive and finite.")
        if len(points) < 2 or any(len(p) != 3 or not all(math.isfinite(v) for v in p) for p in points):
            raise ValueError("Trajectory needs at least two finite 3D points.")
        self.points = densify(points)
        if len(self.points) == 2:
            a, b = self.points
            self.points.insert(1, tuple((x+y)/2 for x, y in zip(a, b)))
        n = len(self.points)
        if n < 2 or maximum_speed <= 0 or acceleration <= 0 or lateral_acceleration <= 0:
            raise ValueError("Invalid trajectory settings.")
        self.distance = [0.0]
        for a, b in zip(self.points, self.points[1:]):
            self.distance.append(self.distance[-1]+math.dist(a, b))
        speeds = [maximum_speed]*n
        for i in range(1, n-1):
            a, b, c = self.points[i-1:i+2]
            u, v = [b[j]-a[j] for j in range(2)], [c[j]-b[j] for j in range(2)]
            denominator = math.hypot(*u)*math.hypot(*v)*math.dist(a[:2], c[:2])
            curvature = 2*abs(u[0]*v[1]-u[1]*v[0])/denominator if denominator > 1e-10 else 0
            if curvature > 1e-8:
                speeds[i] = min(speeds[i], math.sqrt(lateral_acceleration/curvature))
        speeds[0] = speeds[-1] = 0.0
        for i in range(1, n):
            speeds[i] = min(speeds[i], math.sqrt(speeds[i-1]**2+2*acceleration*(self.distance[i]-self.distance[i-1])))
        for i in range(n-2, -1, -1):
            speeds[i] = min(speeds[i], math.sqrt(speeds[i+1]**2+2*acceleration*(self.distance[i+1]-self.distance[i])))
        self.speeds = speeds
        self.times = [0.0]
        for i in range(n-1):
            self.times.append(self.times[-1]+2*(self.distance[i+1]-self.distance[i])/(speeds[i]+speeds[i+1]))
        self.duration = self.times[-1]

    def sample(self, time):
        if time >= self.duration:
            return self.points[-1], (0.0, 0.0, 0.0), self.distance[-1], len(self.points)-2
        time = max(0.0, time)
        i = max(0, min(len(self.points)-2, bisect.bisect_right(self.times, time)-1))
        elapsed, duration = time-self.times[i], self.times[i+1]-self.times[i]
        acceleration = (self.speeds[i+1]-self.speeds[i])/duration
        travelled = self.speeds[i]*elapsed+0.5*acceleration*elapsed**2
        length = self.distance[i+1]-self.distance[i]
        fraction = max(0.0, min(1.0, travelled/length))
        a, b = self.points[i:i+2]
        position = tuple(x+fraction*(y-x) for x, y in zip(a, b))
        speed = max(0.0, self.speeds[i]+acceleration*elapsed)
        velocity = tuple((y-x)/length*speed for x, y in zip(a, b))
        return position, velocity, self.distance[i]+travelled, i

    def acceleration_at(self, time, window_s=0.1):
        """Finite-window derivative of the sampled velocity feedforward."""
        if time <= 0 or time >= self.duration:
            return (0.0, 0.0, 0.0)
        low, high = max(0.0, time-window_s/2), min(self.duration, time+window_s/2)
        before, after = self.sample(low)[1], self.sample(high)[1]
        return tuple((b-a)/(high-low) for a, b in zip(before, after))

    def project_distance(self, xyz, index):
        best, station = math.inf, 0.0
        for i in range(max(0, index-80), min(len(self.points)-1, index+81)):
            a, b = self.points[i:i+2]
            delta = tuple(y-x for x, y in zip(a, b))
            length2 = sum(v*v for v in delta)
            if length2 < 1e-12:
                continue
            fraction = max(0.0, min(1.0, sum((xyz[j]-a[j])*delta[j] for j in range(3))/length2))
            error = math.dist(xyz, tuple(a[j]+fraction*delta[j] for j in range(3)))
            if error < best:
                best, station = error, self.distance[i]+fraction*(self.distance[i+1]-self.distance[i])
        return station

    def cross_track(self, xyz, index):
        best = math.inf
        for i in range(max(0, index-30), min(len(self.points)-1, index+31)):
            a, b = self.points[i:i+2]
            delta = (b[0]-a[0], b[1]-a[1])
            length2 = delta[0]**2+delta[1]**2
            if length2 < 1e-10:
                best = min(best, math.dist(xyz[:2], a[:2]))
                continue
            fraction = max(0.0, min(1.0, sum((xyz[j]-a[j])*delta[j] for j in range(2))/length2))
            best = min(best, math.hypot(*(xyz[j]-a[j]-fraction*delta[j] for j in range(2))))
        return best


def _cubic_extrema(a, b, c, d):
    """Values at all extrema of a*t**3+b*t**2+c*t+d, t in [0,1]."""
    candidates = [0.0, 1.0]
    if abs(a) < 1e-12:
        if abs(b) > 1e-12:
            candidates.append(-c/(2*b))
    else:
        discriminant = 4*b*b-12*a*c
        if discriminant >= 0:
            candidates.extend(((-2*b+math.sqrt(discriminant))/(6*a),
                               (-2*b-math.sqrt(discriminant))/(6*a)))
    return [((a*t+b)*t+c)*t+d for t in candidates if 0 <= t <= 1]


class _NaturalSpline:
    """C2 cubic interpolant in chord distance; no additional dependencies."""
    def __init__(self, knots, points):
        self.knots, self.points = knots, points
        n = len(knots)
        h = [b-a for a, b in zip(knots, knots[1:])]
        upper, rhs = [0.0], [(0.0, 0.0)]
        for i in range(1, n-1):
            lower = h[i-1]
            pivot = 2*(h[i-1]+h[i])-lower*upper[-1]
            upper.append(h[i]/pivot)
            rhs.append(tuple((6*((points[i+1][j]-points[i][j])/h[i]
                                -(points[i][j]-points[i-1][j])/h[i-1])
                              -lower*rhs[-1][j])/pivot for j in range(2)))
        second = [(0.0, 0.0)]*n
        for i in range(n-2, 0, -1):
            second[i] = tuple(rhs[i][j]-upper[i]*second[i+1][j] for j in range(2))
        self.coefficients = []
        for i, length in enumerate(h):
            # Polynomial in normalized interval t: d+c*t+b*t^2+a*t^3.
            self.coefficients.append(tuple((
                length*length*(second[i+1][j]-second[i][j])/6,
                length*length*second[i][j]/2,
                points[i+1][j]-points[i][j]-length*length*(2*second[i][j]+second[i+1][j])/6,
                points[i][j]) for j in range(2)))

    def sample_interval(self, index, t):
        return tuple(((a*t+b)*t+c)*t+d for a, b, c, d in self.coefficients[index])


def smooth_guide_lap(points, corridor_m=3.0, spacing_m=0.25):
    """Interpolate guide centres with a C2 curve inside a raw-polyline capsule.

    Refine with collinear knots until analytic cubic extrema bound each whole
    interval inside corridor_m of its original segment. This is a geometric
    route envelope, not a surveyed road/vehicle-clearance guarantee.
    """
    if not math.isfinite(corridor_m) or corridor_m <= 0:
        raise ValueError("Route corridor must be positive and finite.")
    if not math.isfinite(spacing_m) or spacing_m <= 0:
        raise ValueError("Curve spacing must be positive and finite.")
    if len(points) < 3 or any(len(p) < 2 or not all(math.isfinite(v) for v in p) for p in points):
        raise ValueError("Guide curve needs at least three finite points.")
    raw = [p[:2] for p in points]
    knots = [0.0]
    for a, b in zip(raw, raw[1:]):
        length = math.dist(a, b)
        if length < 0.01:
            raise ValueError("Repeated guide points.")
        knots.append(knots[-1]+length)
    original_knots = knots[:]
    guides = raw[:]
    for _ in range(20):
        spline = _NaturalSpline(knots, guides)
        refine = []
        for i, coefficients in enumerate(spline.coefficients):
            source = min(len(raw)-2, bisect.bisect_right(original_knots, (knots[i]+knots[i+1])/2)-1)
            a, b = raw[source:source+2]
            length = math.dist(a, b)
            u = tuple((b[j]-a[j])/length for j in range(2))
            normal = (-u[1], u[0])
            def projected(axis):
                cs = [sum(coefficients[j][k]*axis[j] for j in range(2)) for k in range(4)]
                cs[3] -= sum(a[j]*axis[j] for j in range(2))
                return _cubic_extrema(*cs)
            along, across = projected(u), projected(normal)
            overflow = max(0.0, -min(along), max(along)-length)
            bound = math.hypot(overflow, max(abs(v) for v in across))
            if bound > corridor_m:
                refine.append(i)
        if not refine:
            result = [raw[0]]
            for i in range(len(knots)-1):
                steps = max(1, math.ceil((knots[i+1]-knots[i])/spacing_m))
                result.extend(spline.sample_interval(i, j/steps) for j in range(1, steps+1))
            return result
        for i in reversed(refine):
            knots.insert(i+1, (knots[i]+knots[i+1])/2)
            guides.insert(i+1, tuple((a+b)/2 for a, b in zip(guides[i], guides[i+1])))
    raise ValueError("Unable to construct a curve inside the route envelope.")


def scaled_acceleration(plan, time, factor, limit_mps2=4.1):
    """Nominal acceleration scaled by reference rate squared and bounded.

    Tracking-factor transients remain the feedback controller's responsibility.
    Differentiating the raw error-dependent factor amplifies telemetry/control
    quantization into alternating saturated acceleration commands.
    """
    acceleration = tuple(a*factor**2 for a in plan.acceleration_at(time))
    magnitude = math.hypot(*acceleration)
    scale = min(1.0, limit_mps2/magnitude) if magnitude else 1.0
    return tuple(a*scale for a in acceleration)
