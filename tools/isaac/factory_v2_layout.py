"""World layout shared by the Factory V2 builder, drawing and review profile."""
from dataclasses import dataclass
from factory_v2_extras import EXTRAS
import math

BOUNDS = (-17, 17, -11, 11)
HEIGHT = 6.0
SPAWN = {"position": [-12, -8.3, 0], "yaw_deg": 90}
RADIUS, TRACK_ALLOWANCE = .55, .30
PANEL = (.22, 1.68, .95)  # depth, width, height
FACE_Z = 1.28
PTZ_LENS_FORWARD_M = 0.20
PTZ_LENS_HEIGHT_M = 0.58
PTZ_PITCH_DEG = 20.0
STANDOFF = 2.18  # base centre to front of panel
ELECTRICAL_STANDOFF = 2.15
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
    values: tuple[int, ...]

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
        return self.world(-self.standoff)

    def instrument_side(self, suffix, nominal):
        if self.id == "V03":
            return {"T": -.51, "G": -.15, "H": .210, "C": .575}[suffix]
        return nominal

    @property
    def standoff(self):
        return ELECTRICAL_STANDOFF if self.zone == "electrical" else STANDOFF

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
    Station("R01", "receiving", "Dock end wall stand", (-16.32, -8.3), 180, (25, 1, 55, 510)),
    Station("R02", "receiving", "Receiving steel service pedestal", (-16.32, -5.4), 180, (30, 3, 56, 530)),
    Station("R03", "receiving", "Rack inspection pillar", (-16.32, -2.5), 180, (35, 2, 57, 550)),
    Station("R04", "receiving", "Dispatch bench end frame", (-16.32, .04), 180, (28, 2, 53, 520)),
    Station("E01", "electrical", "Switchboard lineup plinth A", (-8.8, 9.27), 90, (40, 1, 40, 590)),
    Station("E02", "electrical", "Control panel plinth", (-6.5, 9.27), 90, (45, 2, 41, 610)),
    Station("E03", "electrical", "Switchboard lineup plinth C", (-3.9, 9.27), 90, (50, 2, 43, 625)),
    Station("E04", "electrical", "Service bench end frame", (-1.55, 9.27), 90, (43, 3, 45, 640)),
    Station("P01", "water", "Pump A skid instrument bridge", (-2.85, 1.60), -90, (60, 4, 48, 685)),
    Station("P02", "water", "Pump A discharge manifold interface", (-.85, 1.60), -90, (55, 5, 45, 710)),
    Station("P03", "water", "Pump B skid instrument bridge", (1.25, 1.60), -90, (75, 6, 52, 720)),
    Station("P04", "water", "Water storage skid return header", (3.25, 1.60), -90, (70, 5, 55, 745)),
    Station("V01", "air", "AHU inlet rack", (15.43, 5.7), 0, (25, 2, 47, 685)),
    Station("V02", "air", "Filter service door frame", (15.43, 2.4), 0, (30, 3, 46, 660)),
    Station("V03", "air", "Compressor switch panel support", (15.43, -1.0), 0, (50, 8, 44, 580)),
    Station("V04", "air", "Receiver drain panel bracket", (15.43, -4.68), 0, (55, 6, 43, 560)),
)

WATER_Y = next(s.stop[1] for s in STATIONS if s.id == "P01")
AIR_X = next(s.stop[0] for s in STATIONS if s.id == "V01")
ELECTRICAL_Y = next(s.stop[1] for s in STATIONS if s.id == "E02")
POINTS = {
    "parking": SPAWN["position"][:2], "receiving_north": (-12, 1.8),
    "blind_corner": (-6.5, 1.8), "west_split": (-6.5, WATER_Y),
    "electrical_door": (-6.5, 5.9), "electrical_cross": (-6.5, ELECTRICAL_Y),
    "east_join": (8, WATER_Y), "air_crossover": (AIR_X, WATER_Y),
    "south_east": (8, -4.5), "south_west": (-6.5, -4.5),
    **{s.id: s.stop for s in STATIONS},
    **{s.id + "_lane": s.approach for s in STATIONS if s.zone == "receiving"},
}
receiving_leg = ["parking", "R01", "R01_lane", "R02_lane", "R02", "R02_lane",
                 "R03_lane", "R03", "R03_lane", "R04_lane", "R04", "R04_lane",
                 "receiving_north", "blind_corner", "west_split"]
electrical_leg = ["electrical_door", "E02", "E01", "E03", "E04", "electrical_cross",
                  "electrical_door", "west_split"]
plant_leg = ["P01", "P02", "P03", "P04", "east_join", "air_crossover",
             "V01", "V02", "V03", "V04", "air_crossover", "east_join"]
return_leg = ["blind_corner", "receiving_north", "parking"]
ROUTES = {
    "primary": receiving_leg + electrical_leg + plant_leg + ["west_split"] + return_leg,
    "bypass": ["west_split", "blind_corner", "south_west", "south_east", "east_join"],
}
REVIEW_WALK = receiving_leg + electrical_leg + plant_leg + list(reversed(ROUTES["bypass"]))[1:] + return_leg
SCAN_POINTS = ["receiving_north", "electrical_door", "west_split", "south_east",
               "P02", "P04", "V02"]
VIEWS = ("Plan", "Overview", "Receiving", "Dock", "Electrical", "Water", "Air", "Split", "Bypass", "StationDetail")


def station_profile(s):
    x, y = s.stop
    dx, dy = s.direction
    return {
        "id": s.id, "zone": s.zone, "status": "equipped",
        "mount": s.mount, "panel_prim": f"/World/Stations/{s.id}",
        "panel_size_m": list(PANEL), "capture_pose_id": s.id, "footprint_size_m": [1.15, 1.15],
        "world_face_center_m": [*s.face, FACE_Z], "world_face_normal": [-dx, -dy, 0],
        "nominal_stop_world": {"x": x, "y": y, "yaw_deg": s.yaw},
        "approach_and_exit_world_xy": s.approach,
        "camera": {
            "mount": "ptz_mast",
            "world_look_direction": [dx, dy, 0],
            "lens_forward_offset_m": PTZ_LENS_FORWARD_M,
            "lens_height_m": PTZ_LENS_HEIGHT_M,
            "pitch_deg": PTZ_PITCH_DEG,
            "nominal_face_distance_m": round(s.standoff - PTZ_LENS_FORWARD_M, 3),
        },
        "instrument_ids": [s.id + suffix for suffix, *_ in INSTRUMENT_TYPES]
                          + [extra.id for extra in EXTRAS if extra.station == s.id],
    }


def profile():
    return {
        "schema_version": 3, "kind": "isaac_scene_review", "site_id": "factory_v2",
        "scene": "../../scenes/factory_v2.usda",
        "coordinates": {"frame": "world", "units": "m", "up": "+Z", "yaw": "degrees CCW from +X"},
        "interior_bounds_xy_m": BOUNDS, "interior_height_m": HEIGHT, "zones": ZONES,
        "robot_spawn": SPAWN, "world_waypoints": POINTS, "routes": ROUTES,
        "review_walk": REVIEW_WALK, "scan_waypoints": SCAN_POINTS, "review_views": VIEWS,
        "stations": [station_profile(s) for s in STATIONS],
        "verified_stops": "polished_verified_stops.json",
        "instruments": [
            {"id": s.id + suffix, "kind": kind, "unit": unit, "station_id": s.id,
             "required": True, "capture_pose_id": s.id,
             "prim": f"/World/Stations/{s.id}/{s.id + suffix}",
             "world_face_center_m": [*s.world(0, s.instrument_side(suffix, side)), FACE_Z],
             **({"scale": {"min": 0, "max": 120, "sweep_deg": 270}} if kind == "temperature" else {})}
            for s in STATIONS for suffix, kind, unit, _, side in INSTRUMENT_TYPES
        ] + [extra.profile(next(s for s in STATIONS if s.id == extra.station), FACE_Z)
             for extra in EXTRAS],
        "future_blockage": {"world_bounds_m": BLOCK, "location": "north pump aisle",
                            "actor_nominal_xy_m": [5, WATER_Y], "active": False},
        "planning_envelope": {"turn_radius_m": RADIUS, "tracking_allowance_m": TRACK_ALLOWANCE},
        "mapping": {"status": "unmapped", "source_topic": "/scan", "sensor_frame": "lidar_link"},
    }


def evaluation():
    normal = {s.id + spec[0]: value for s in STATIONS if s.values
              for spec, value in zip(INSTRUMENT_TYPES, s.values)}
    deviation = {key: 28 if key.endswith("G") else value for key, value in normal.items()}
    normal.update({extra.id: extra.normal for extra in EXTRAS})
    deviation.update({extra.id: extra.deviation for extra in EXTRAS})
    return {"purpose": "Simulated evidence only. Conditional values for this test bench.",
            "normal": normal, "deviation": deviation}
