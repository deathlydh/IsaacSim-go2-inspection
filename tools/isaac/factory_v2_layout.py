"""World layout shared by the Factory V2 builder, drawing and review profile."""
from dataclasses import dataclass
import math

BOUNDS = (-17, 17, -11, 11)
HEIGHT = 6.0
SPAWN = {"position": [-12, -8.3, 0], "yaw_deg": 90}
RADIUS, TRACK_ALLOWANCE = .55, .30
PANEL = (.22, 1.68, .95)  # depth, width, height
FACE_Z = .50
STANDOFF = 1.88  # base centre to front of panel
BLOCK = ((4.7, 1.4, 0), (5.3, 5.65, 1.8))

ZONES = {
    "receiving": {"label": "RECEIVING", "bounds": [-17, -9.65, -11, 1.8]},
    "electrical": {"label": "ELECTRICAL", "bounds": [-10, -.8, 5.8, 11]},
    "water": {"label": "WATER TREATMENT", "bounds": [-3.8, 4.0, -2.45, 1.4]},
    "air": {"label": "AIR SYSTEMS", "bounds": [10.3, 17, -8.5, 8.7]},
}

INSTRUMENT_TYPES = (
    ("T", "temperature", "°C", "TEMP", -.565),
    ("G", "gas", "% LEL", "CH4", -.185),
    ("H", "humidity", "% RH", "HUMID", .195),
    ("C", "carbon_dioxide", "ppm", "CO2", .575),
)


@dataclass(frozen=True)
class Station:
    id: str
    zone: str
    mount: str
    face: tuple[float, float]
    yaw: int
    values: tuple[int, ...] = ()

    @property
    def direction(self):
        angle = math.radians(self.yaw)
        return round(math.cos(angle)), round(math.sin(angle))

    def world(self, depth, side=0):
        x, y = self.face
        dx, dy = self.direction
        return round(x + depth*dx - side*dy, 4), round(y + depth*dy + side*dx, 4)

    @property
    def stop(self):
        return self.world(-STANDOFF)

    @property
    def approach(self):
        if self.zone == "receiving":
            return -12, self.stop[1]
        if self.zone == "electrical":
            return (-6.5, 6.5) if self.id == "E02" else (-6.5, self.stop[1])
        if self.zone == "water":
            return round(self.stop[0] - 1.0, 4), self.stop[1]
        return 11.1, self.stop[1]


STATIONS = (
    Station("R01", "receiving", "Dock end wall stand", (-16.32, -8.3), 180),
    Station("R02", "receiving", "Receiving steel service pedestal", (-16.32, -5.4), 180, (30, 3, 56, 530)),
    Station("R03", "receiving", "Rack inspection pillar", (-16.32, -2.5), 180),
    Station("R04", "receiving", "Dispatch bench end frame", (-16.32, .55), 180),
    Station("E01", "electrical", "Switchboard lineup plinth A", (-8.8, 9.27), 90),
    Station("E02", "electrical", "Control panel plinth", (-6.5, 9.27), 90, (45, 2, 41, 610)),
    Station("E03", "electrical", "Switchboard lineup plinth C", (-3.9, 9.27), 90),
    Station("E04", "electrical", "Service bench end frame", (-1.55, 9.27), 90),
    Station("P01", "water", "Pump A skid instrument bridge", (-2.85, 1.60), -90, (60, 4, 48, 685)),
    Station("P02", "water", "Pump A discharge manifold interface", (-.85, 1.60), -90),
    Station("P03", "water", "Pump B skid instrument bridge", (1.25, 1.60), -90, (75, 6, 52, 720)),
    Station("P04", "water", "Water storage skid return header", (3.25, 1.60), -90),
    Station("V01", "air", "AHU inlet rack", (15.43, 5.7), 0, (25, 2, 47, 685)),
    Station("V02", "air", "Filter service door frame", (15.43, 2.4), 0),
    Station("V03", "air", "Compressor switch panel support", (15.43, -1.0), 0, (50, 8, 44, 580)),
    Station("V04", "air", "Receiver drain panel bracket", (15.43, -5.1), 0),
)

POINTS = {
    "parking": SPAWN["position"][:2], "receiving_turn": (-12, -5.4),
    "receiving_north": (-12, 1.8), "blind_corner": (-6.5, 1.8),
    "west_split": (-6.5, 3.48), "electrical_door": (-6.5, 5.9),
    "east_join": (8, 3.48), "air_crossover": (13.55, 3.48),
    "south_east": (8, -4.5), "south_west": (-6.5, -4.5),
    **{s.id: s.stop for s in STATIONS},
}
ROUTES = {
    "primary": ["parking", "receiving_turn", "R02", "receiving_turn", "receiving_north",
                "blind_corner", "west_split", "electrical_door", "E02", "electrical_door",
                "west_split", "P01", "P03", "east_join", "air_crossover", "V01", "V03",
                "air_crossover", "east_join", "west_split", "blind_corner", "receiving_north",
                "receiving_turn", "parking"],
    "bypass": ["west_split", "blind_corner", "south_west", "south_east", "east_join"],
}
REVIEW_WALK = (
    ROUTES["primary"][:19] + list(reversed(ROUTES["bypass"]))[1:]
    + ROUTES["primary"][20:]
)
SCAN_POINTS = ["receiving_north", "electrical_door", "west_split", "south_east"]
VIEWS = ("Plan", "Overview", "Receiving", "Dock", "Electrical", "Water", "Air", "Split", "Bypass", "StationDetail")


def station_profile(s):
    x, y = s.stop
    dx, dy = s.direction
    return {
        "id": s.id, "zone": s.zone, "status": "equipped" if s.values else "planned",
        "mount": s.mount, "panel_prim": f"/World/Stations/{s.id}",
        "panel_size_m": list(PANEL), "footprint_size_m": [1.15, 1.15],
        "world_face_center_m": [*s.face, FACE_Z], "world_face_normal": [-dx, -dy, 0],
        "nominal_stop_world": {"x": x, "y": y, "yaw_deg": s.yaw},
        "approach_and_exit_world_xy": s.approach,
        "camera": {"world_look_direction": [dx, dy, 0],
                   "nominal_face_distance_m": round(STANDOFF - .32715, 3)},
        "instrument_ids": [s.id + suffix for suffix, *_ in INSTRUMENT_TYPES] if s.values else [],
    }


def profile():
    return {
        "schema_version": 2, "kind": "isaac_scene_review", "site_id": "factory_v2",
        "scene": "../../scenes/factory_v2.usda",
        "coordinates": {"frame": "world", "units": "m", "up": "+Z", "yaw": "degrees CCW from +X"},
        "interior_bounds_xy_m": BOUNDS, "interior_height_m": HEIGHT, "zones": ZONES,
        "robot_spawn": SPAWN, "world_waypoints": POINTS, "routes": ROUTES,
        "review_walk": REVIEW_WALK, "scan_waypoints": SCAN_POINTS, "review_views": VIEWS,
        "stations": [station_profile(s) for s in STATIONS],
        "verified_stops": "expanded_verified_stops.json",
        "instruments": [
            {"id": s.id + suffix, "kind": kind, "unit": unit, "station_id": s.id,
             "prim": f"/World/Stations/{s.id}/{s.id + suffix}",
             "world_face_center_m": [*s.world(0, side), FACE_Z],
             **({"scale": {"min": 0, "max": 120, "sweep_deg": 270}} if kind == "temperature" else {})}
            for s in STATIONS if s.values for suffix, kind, unit, _, side in INSTRUMENT_TYPES
        ],
        "future_blockage": {"world_bounds_m": BLOCK, "location": "north pump aisle",
                            "actor_nominal_xy_m": [5, 3.48], "active": False},
        "planning_envelope": {"turn_radius_m": RADIUS, "tracking_allowance_m": TRACK_ALLOWANCE},
        "mapping": {"status": "unmapped", "source_topic": "/scan", "sensor_frame": "lidar_link"},
    }


def evaluation():
    normal = {s.id + spec[0]: value for s in STATIONS if s.values
              for spec, value in zip(INSTRUMENT_TYPES, s.values)}
    deviation = {key: 28 if key.endswith("G") else value for key, value in normal.items()}
    return {"purpose": "Simulated evidence only. Conditional values for this test bench.",
            "normal": normal, "deviation": deviation}
