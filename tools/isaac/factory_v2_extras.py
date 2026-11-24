"""Additional inspection instruments and their simulated indications."""
from dataclasses import dataclass
import math

from factory_v2_hall import frame


@dataclass(frozen=True)
class Instrument:
    id: str
    station: str
    kind: str
    unit: str
    side: float
    z: float
    normal: object
    deviation: object
    limits: tuple = ()

    @property
    def path(self):
        return f"Stations/{self.station}/{self.id}"

    def profile(self, station, face_z):
        result = {
            "id": self.id, "station_id": self.station, "kind": self.kind,
            "unit": self.unit, "prim": "/World/" + self.path, "required": False,
            "capture_pose_id": self.station,
            "world_face_center_m": [*station.world(0, self.side), round(face_z + self.z, 4)],
        }
        if self.limits:
            result["scale"] = {"min": self.limits[0], "max": self.limits[-1]}
        if self.kind == "voltage_frequency":
            result["fields"] = {"voltage": "V", "frequency": "Hz"}
        return result


EXTRAS = (
    Instrument("P02B", "P02", "discharge_pressure", "bar", -.51, .40, 4, 8, (0, 2, 4, 6, 8, 10)),
    Instrument("P02K", "P02", "suction_vacuum", "kPa", 0, .40, -40, -80, (-100, -80, -60, -40, -20, 0)),
    Instrument("P02F", "P02", "flow", "m³/h", .51, .40, 14.6, 8.2),
    Instrument("P04L", "P04", "tank_level", "%", .63, .39, 65, 30, (0, 25, 50, 75, 100)),
    Instrument("V02D", "V02", "filter_differential_pressure", "Pa", 0, .40, 150, 375, (0, 100, 200, 300, 400, 500)),
    Instrument("E03A", "E03", "current", "A", -.47, .40, 38, 72, (0, 20, 40, 60, 80)),
    Instrument("E03M", "E03", "voltage_frequency", "V / Hz", .47, .40,
               {"voltage": 231, "frequency": 50.0}, {"voltage": 207, "frequency": 48.8}),
    Instrument("R02W", "R02", "platform_weight", "kg", .45, .40, 128.4, 236.7),
)

DIALS = {
    "discharge_pressure": ("OUTLET", "steel"),
    "suction_vacuum": ("SUCTION", "blue"),
    "filter_differential_pressure": ("FILTER", "airblue"),
    "current": ("CURRENT", "dark"),
}


def polar(angle, radius, height=0):
    return -radius * math.cos(angle), height + radius * math.sin(angle)


def arc(instrument, value):
    low, *_, high = instrument.limits
    current = instrument.kind == "current"
    start, sweep = (160, 140) if current else (225, 270)
    return math.radians(start - sweep * (value - low) / (high - low))


def dial(scene, instrument):
    key, kind = instrument.path, instrument.kind
    title, color = DIALS[kind]
    current = kind == "current"
    pivot = -.069 if current else 0
    if current:
        scene.box(key + "/Case", (.047, 0, 0), (.13, .39, .27), color)
        scene.box(key + "/Dial", (-.023, 0, 0), (.008, .36, .236), "face")
    else:
        scene.cylinder(key + "/Case", (.047, 0, 0), "X", .145, .14, color)
        scene.cylinder(key + "/Dial", (-.023, 0, 0), "X", .132, .008, "face")
    for major, value in enumerate(instrument.limits):
        angle = arc(instrument, value)
        inner = polar(angle, .136 if current else .109, pivot)
        outer = polar(angle, .152 if current else .125, pivot)
        scene.quads(f"{key}/Tick{major}", [[(-.029, y + offset, z)
                                             for (y, z), offset in zip(
                                                 (inner, inner, outer, outer), (-.002, .002, .002, -.002))]], "ink")
        y, z = polar(angle, .112 if current else .087, pivot)
        scene.label(f"{key}/Scale{major}", (-.030, y, z), str(value), .017, "ink")
    scene.label(key + "/Title", (-.030, 0, -.098 if current else -.045), title, .017, "ink")
    scene.label(key + "/Unit", (-.030, .115 if current else 0, -.082 if current else -.074), instrument.unit, .025, "ink")
    scene.cylinder(key + "/Pin", (-.034, 0, pivot), "X", .009, .013, "dark")


def connection(scene, path, yz, depth, end_z, color, lateral=0):
    """Use a real-depth takeoff and a vertical run behind the display."""
    y, z = yz
    scene.cylinder(path + "/Takeoff", (depth / 2, y, z), "X", .017, depth, color)
    scene.cylinder(path + "/Bend", (depth, y, z), "X", .027, .045, "steel")
    scene.cylinder(path + "/Run", (depth, y, (z + end_z) / 2), "Z", .017, abs(end_z - z), color)
    if lateral:
        scene.cylinder(path + "/Union", (depth, y + lateral / 2, end_z),
                       "Y", .017, abs(lateral), color)
        scene.cylinder(path + "/Tap", (depth, y + lateral, end_z), "Z", .035, .043, "steel")


def mount_instruments(scene, station_id):
    extras = [item for item in EXTRAS if item.station == station_id]
    if not extras:
        return
    panel = f"Stations/{station_id}"
    scene.box(panel + "/InstrumentRail", (.108, 0, .397), (.052, 1.57, .09), "steel")
    for item in extras:
        key, kind = item.path, item.kind
        frame(scene, key, (0, item.side, item.z))
        scene.box(key + "/Bracket", (.113, 0, 0), (.11, .23, .095), "steel")
        if kind in DIALS:
            dial(scene, item)
        elif kind == "tank_level":
            scene.box(key + "/Case", (.051, 0, 0), (.15, .27, .39), "steel")
            scene.box(key + "/SightGlass", (-.028, .048, -.006), (.006, .078, .29), "lcd")
            for value in item.limits:
                z = -.145 + value * .00278
                scene.box(f"{key}/Tick{value}", (-.034, -.008, z), (.003, .028, .004), "white")
                scene.label(f"{key}/Scale{value}", (-.035, -.058, z), str(value), .024, "white")
            scene.label(key + "/Unit", (-.035, 0, .162), "%", .028, "white")
        else:
            width = .40 if kind == "voltage_frequency" else .37
            scene.box(key + "/Case", (.045, 0, 0), (.14, width, .24), "teal")
            scene.box(key + "/Screen", (-.029, 0, 0), (.008, width - .040, .198), "lcd")
            if kind != "voltage_frequency":
                scene.label(key + "/Title", (-.035, 0, .064),
                            "FLOW" if kind == "flow" else "SCALE", .028, "white")
                scene.label(key + "/Unit", (-.035, 0, -.063), item.unit, .029, "white")
        label_heights = {"platform_weight": .145, "tank_level": -.202,
                         "voltage_frequency": -.147, "flow": -.147}
        label_height = label_heights.get(kind, -.169)
        scene.label(key + "/ID", (-.036, 0, label_height), item.id, .029, "white")
        if kind in ("discharge_pressure", "flow"):
            connection(scene, key + "/OutletPipe", (.05, .078), .70, 2.46 - .5 - item.z, "orange")
        elif kind == "suction_vacuum":
            connection(scene, key + "/SuctionPipe", (0, -.087), 3.07, .68 - item.z, "blue")
        elif kind == "filter_differential_pressure":
            for label, side, color in (("HighSide", -.22, "orange"), ("LowSide", .22, "blue")):
                # Tee from the case to a distinct visible impulse line and a cabinet bulkhead.
                scene.cylinder(f"{key}/{label}/Port", (.032, side / 2, -.048),
                               "Y", .023, abs(side), "steel")
                scene.cylinder(f"{key}/{label}/Line", (.032, side, -.010),
                               "Z", .018, .084, color)
                scene.cylinder(f"{key}/{label}/Bulkhead", (.075, side, .029),
                               "X", .019, .090, color)
                scene.cylinder(f"{key}/{label}/Nut", (.091, side, .029),
                               "X", .030, .023, "steel")
                scene.label(f"{key}/{label}/Legend", (.005, side, -.089),
                            "H" if label == "HighSide" else "L", .025, "white")
        elif kind == "tank_level":
            connection(scene, key + "/UpperTap", (.08, .145), 1.68, 1.36, "teal", -.43)
            connection(scene, key + "/LowerTap", (.08, -.145), 1.64, .19, "teal", -.43)
        else:
            connection(scene, key + "/Cable", (0, -.092), .23, -.64, "rubber")
        if kind == "platform_weight":
            scene.box(key + "/Base", (-.315, 0, -.820), (.52, .69, .14), "dark", True)
            scene.box(key + "/Deck", (-.315, 0, -.732), (.54, .70, .036), "steel")
            for i in range(7):
                scene.box(f"{key}/Grip{i}", (-.53 + .066 * i, 0, -.712), (.024, .64, .004), "rubber")


def show_indications(scene, values):
    for item in EXTRAS:
        key, value, kind = item.path, values[item.id], item.kind
        if kind in DIALS:
            pivot = -.069 if kind == "current" else 0
            angle = arc(item, value)
            y, z = polar(angle, .120 if kind == "current" else .091, pivot)
            scene.quads(key + "/Needle",
                        [[(-.038, -.006, pivot), (-.038, .006, pivot), (-.038, y, z)]], "red")
        elif kind == "tank_level":
            height = value * .00278
            scene.box(key + "/Liquid", (-.034, .048, -.145 + height / 2),
                      (.004, .061, height), "lane_blue")
            scene.box(key + "/Meniscus", (-.039, .048, -.145 + height), (.004, .069, .005), "digits")
        elif kind == "voltage_frequency":
            scene.label(key + "/Voltage", (-.035, 0, .046), f"{value['voltage']} V", .048, "digits")
            scene.label(key + "/Frequency", (-.035, 0, -.042), f"{value['frequency']:.1f} Hz", .048, "digits")
        else:
            scene.label(key + "/Reading", (-.035, 0, 0), f"{value:.1f}", .059, "digits")
