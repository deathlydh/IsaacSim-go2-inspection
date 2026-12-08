"""Additional inspection instruments and their simulated indications (smooth meshes + crisp textures)."""
from dataclasses import dataclass
import math
from pathlib import Path
import sys

from pxr import Gf, UsdGeom

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from factory_v2_hall import frame
from instrument_models import (
    beveled_bezel_x,
    smooth_cylinder_mesh,
    textured_disc_x,
    textured_plane_x,
)
from sim.instrument_simulator import (
    render_extra_analog_dial,
    render_extra_digital_screen,
    render_instrument_id_plate,
    render_tank_level_scale,
)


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
    pivot = -.069 if current else 0.0

    dial_img = render_extra_analog_dial(instrument.limits, instrument.unit, title, is_ammeter=current, size_px=1024)
    dial_mat = scene.save_texture_material(f"extra_dial_{instrument.id}", dial_img, roughness=0.62)

    if current:
        scene.box(key + "/Case", (.047, 0, 0), (.13, .39, .27), color)
        textured_plane_x(scene.stage, "/World/" + key + "/Dial", (-.020, 0.0, 0.0), .356, .234, dial_mat)
        scene.box(key + "/BezelTop", (-.022, 0, .125), (.012, .382, .016), "steel")
        scene.box(key + "/BezelBot", (-.022, 0, -.125), (.012, .382, .016), "steel")
        scene.box(key + "/BezelL", (-.022, .183, 0), (.012, .016, .266), "steel")
        scene.box(key + "/BezelR", (-.022, -.183, 0), (.012, .016, .266), "steel")
    else:
        smooth_cylinder_mesh(scene.stage, "/World/" + key + "/Case", (.047, 0.0, 0.0), "X",
                             .145, .134, scene.materials[color], segments=48, bevel=.006)
        beveled_bezel_x(scene.stage, "/World/" + key + "/Bezel", .128, .146, -.028, -.016,
                        scene.materials["steel"], segments=48)
        textured_disc_x(scene.stage, "/World/" + key + "/Dial", (-.022, 0.0, 0.0), .130, dial_mat, segments=48)
        textured_disc_x(scene.stage, "/World/" + key + "/Glass", (-.027, 0.0, 0.0), .130,
                        scene.materials["glass"], segments=48, no_shadow=True)

    smooth_cylinder_mesh(scene.stage, "/World/" + key + "/Pin", (-.025, 0.0, pivot), "X",
                         .010, .009, scene.materials["dark"], segments=24)


def connection(scene, path, yz, depth, end_z, color, lateral=0):
    """Use a real-depth takeoff and a vertical run behind the display (smooth 48-seg pipes)."""
    y, z = yz
    scene.cylinder(path + "/Takeoff", (depth / 2, y, z), "X", .017, depth, color)
    scene.cylinder(path + "/Bend", (depth, y, z), "X", .027, .045, "steel")
    scene.cylinder(path + "/Run", (depth, y, (z + end_z) / 2), "Z", .017, abs(end_z - z), color)
    if lateral:
        scene.cylinder(path + "/Union", (depth, y + lateral / 2, end_z),
                       "Y", .017, abs(lateral), color)
        scene.cylinder(path + "/Tap", (depth, y + lateral, end_z), "Z", .035, .043, "steel")


def mount_instruments(scene, station_id, face_z=1.28):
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
            scale_mat = scene.save_texture_material(f"extra_scale_{item.id}", render_tank_level_scale(), roughness=0.58)
            textured_plane_x(scene.stage, "/World/" + key + "/ScaleFace", (-.025, .020, 0.0), .24, .37, scale_mat)
            scene.box(key + "/SightGlass", (-.029, .056, -.006), (.006, .068, .285), "lcd")
        else:
            width = .40 if kind == "voltage_frequency" else .37
            scene.box(key + "/Case", (.045, 0, 0), (.14, width, .24), "teal")
            scene.box(key + "/ScreenFrame", (-.026, 0, 0), (.008, width - .028, .206), "dark")

        label_heights = {"platform_weight": .145, "tank_level": -.212,
                         "voltage_frequency": -.147, "flow": -.147}
        label_height = label_heights.get(kind, -.169)
        id_mat = scene.save_texture_material(
            f"id_{item.id}",
            render_instrument_id_plate(item.id, (140, 200, 224)),
            roughness=0.52,
        )
        textured_plane_x(scene.stage, "/World/" + key + "/ID", (-.030, 0.0, label_height), .125, .034, id_mat)

        if kind in ("discharge_pressure", "flow"):
            connection(scene, key + "/OutletPipe", (.05, .078), .70, 2.46 - face_z - item.z, "orange")
        elif kind == "suction_vacuum":
            connection(scene, key + "/SuctionPipe", (0, .087), 3.07, 1.18 - face_z - item.z, "blue")
        elif kind == "filter_differential_pressure":
            for label, side, color in (("HighSide", -.22, "orange"), ("LowSide", .22, "blue")):
                scene.cylinder(f"{key}/{label}/Port", (.032, side / 2, -.048),
                               "Y", .023, abs(side), "steel")
                scene.cylinder(f"{key}/{label}/Line", (.032, side, -.010),
                               "Z", .018, .084, color)
                scene.cylinder(f"{key}/{label}/Bulkhead", (.111, side, .029),
                               "X", .019, .160, color)
                scene.cylinder(f"{key}/{label}/Nut", (.175, side, .029),
                               "X", .030, .025, "steel")
                code = "H" if label == "HighSide" else "L"
                leg_mat = scene.save_texture_material(
                    f"extra_port_{code}",
                    render_instrument_id_plate(code, (232, 140, 40) if code == "H" else (62, 162, 220), width=180, height=120),
                    roughness=0.55,
                )
                textured_plane_x(scene.stage, f"/World/{key}/{label}/Legend", (.005, side, -.089), .046, .030, leg_mat)
        elif kind == "tank_level":
            connection(scene, key + "/UpperTap", (.08, .145), 1.68, 2.25 - face_z - item.z, "teal", -.43)
            connection(scene, key + "/LowerTap", (.08, -.145), 1.64, 1.08 - face_z - item.z, "teal", -.43)
        else:
            connection(scene, key + "/Cable", (0, -.092), .12, -.64, "rubber")
        if kind == "platform_weight":
            floor_off = -face_z - item.z
            scene.box(key + "/Base", (-.315, 0, floor_off + .080), (.52, .69, .14), "dark", True)
            scene.box(key + "/Deck", (-.315, 0, floor_off + .168), (.54, .70, .036), "steel")
            for i in range(7):
                scene.box(f"{key}/Grip{i}", (-.53 + .066 * i, 0, floor_off + .188), (.024, .64, .004), "rubber")


def show_indications(scene, values, variant_name="normal"):
    for item in EXTRAS:
        key, value, kind = item.path, values[item.id], item.kind
        if kind in DIALS:
            pivot = -.069 if kind == "current" else 0.0
            angle = arc(item, value)
            r_tip = .118 if kind == "current" else .096
            dx, dz = math.cos(angle), math.sin(angle)
            # Crisp tapered red needle mesh
            y_tip, z_tip = -r_tip * dx, pivot + r_tip * dz
            ny, nz = -dz, -dx
            scene.quads(key + "/Needle", [[
                (-.025, ny * .0048, pivot + nz * .0048),
                (-.025, -ny * .0048, pivot - nz * .0048),
                (-.025, y_tip - ny * .0014, z_tip - nz * .0014),
                (-.025, y_tip + ny * .0014, z_tip + nz * .0014),
            ]], "needle_red")
        elif kind == "tank_level":
            height = max(0.01, float(value) * .00278)
            scene.box(key + "/Liquid", (-.034, .056, -.145 + height / 2),
                      (.004, .054, height), "lane_blue")
            scene.box(key + "/Meniscus", (-.037, .056, -.145 + height), (.004, .062, .006), "led_green")
        elif kind == "voltage_frequency":
            scr_img = render_extra_digital_screen(
                "LINE POWER METER",
                [(f"{value['voltage']}", "V AC"), (f"{value['frequency']:.1f}", "Hz")],
                accent_rgb=(88, 240, 164) if variant_name == "normal" else (255, 196, 54),
            )
            mat = scene.save_texture_material(
                f"extra_oled_{item.id}_{variant_name}", scr_img, emissive=True, emissive_scale=0.55, roughness=0.40
            )
            textured_plane_x(scene.stage, "/World/" + key + "/Reading", (-.032, 0.0, 0.0), .356, .192, mat, no_shadow=True)
        else:
            title = "FLOW RATE" if kind == "flow" else "PLATFORM SCALE"
            accent = (102, 240, 255) if kind == "flow" else (88, 244, 152)
            if variant_name != "normal":
                accent = (255, 188, 48)
            scr_img = render_extra_digital_screen(title, [(f"{float(value):.1f}", item.unit)], accent_rgb=accent)
            mat = scene.save_texture_material(
                f"extra_oled_{item.id}_{variant_name}", scr_img, emissive=True, emissive_scale=0.55, roughness=0.40
            )
            textured_plane_x(scene.stage, "/World/" + key + "/Reading", (-.032, 0.0, 0.0), .326, .192, mat, no_shadow=True)
