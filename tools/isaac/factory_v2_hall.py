"""Architecture and fitted equipment for the expanded Factory V2 hall."""
from pxr import UsdGeom



def frame(scene, name, xyz, yaw=0):
    group = UsdGeom.Xform.Define(scene.stage, f"/World/{name}")
    transform = UsdGeom.XformCommonAPI(group)
    transform.SetTranslate(xyz)
    transform.SetRotate((0, 0, yaw))
    return group


def sign(scene, name, xyz, yaw, text, width, material="dark", height=.15):
    frame(scene, name, xyz, yaw)
    scene.box(name + "/Plate", (.047, 0, 0), (.1, width, height*2.1), material)
    scene.label(name + "/Legend", (-.006, 0, .002), text, height, "white")


def architecture(scene):
    box = scene.box
    box("Structure/Floor", (0, 0, -.125), (34.5, 22.5, .25), "concrete", True)
    box("Structure/Roof", (0, 0, 6.12), (34.5, 22.5, .24), "wall")
    for name, pos, size in (
        ("North", (0, 11.125, 3), (34.5, .25, 6)),
        ("West", (-17.125, 0, 3), (.25, 22.0, 6)),
        ("East", (17.125, 0, 3), (.25, 22.0, 6)),
        ("SouthWest", (-15.55, -11.125, 3), (3.4, .25, 6)),
        ("SouthEast", (3.95, -11.125, 3), (26.6, .25, 6)),
        ("DockHeader", (-11.9, -11.12, 5.25), (4.2, .25, 1.5)),
        ("DockShutter", (-11.9, -11.09, 2.25), (4.2, .18, 4.5)),
        ("ReceivingDivider", (-9.50, -5.85, 1.65), (.30, 9.90, 3.30)),
        ("ElectricalWest", (-9.10, 5.90, 1.55), (1.90, .30, 3.10)),
        ("ElectricalEast", (-2.6825, 5.90, 1.55), (4.435, .30, 3.10)),
        ("ElectricalEnd", (-.35, 8.30, 1.55), (.23, 5.10, 3.10)),
        ("ProcessGuardWall", (5.25, 5.82, .70), (4.2, .26, 1.40)),
    ):
        box("Structure/" + name, pos, size, "wall" if name != "DockShutter" else "steel", True)
    box("Structure/ElectricalHeader", (-6.575, 5.90, 2.93), (3.17, .36, .35), "dark")
    for x in (-8.13, -5.02):
        box(f"Structure/Portal_{int(abs(x)*100)}", (x, 5.90, 1.40), (.12, .36, 2.8), "dark", True)
    # Grounded columns hug the outer walls. Deep overhead ties leave all aisles clear.
    for i, x in enumerate((-15.8, -9.55, -3.25, 3.25, 9.55, 15.8)):
        for name, y in (("N", 10.73), ("S", -10.73)):
            if name == "S" and -14 < x < -9.8:
                continue
            box(f"Structure/Column{name}{i}", (x, y, 3), (.37, .48, 6), "dark", True)
            box(f"Structure/Foot{name}{i}", (x, y, .21), (.55, .54, .42), "steel")
        box(f"Structure/Tie{i}", (x, 0, 5.72), (.28, 21.6, .46), "steel")
        for j, y in enumerate((-7.3, -3.63, 0, 3.63, 7.3)):
            box(f"Structure/TieWeb{i}_{j}", (x, y, 5.48), (.12, .42, .22), "dark")
    for i, y in enumerate((-9.1, -4.5, 0, 4.5, 9.1)):
        box(f"Structure/Purlin{i}", (0, y, 5.96), (33.5, .10, .13), "dark")
    for i in range(21):
        box(f"Dock/ShutterSlat{i}", (-11.9, -10.991, .17+i*.202), (4.08, .035, .04), "dark")
    for i, x in enumerate((-14.05, -9.78)):
        box(f"Dock/Guide{i}", (x, -10.88, 2.2), (.18, .24, 4.4), "dark")
        box(f"Dock/Bollard{i}", (x, -10.45, .48), (.19, .22, .96), "yellow", True)
    for i, x in enumerate((-12.4, -6.2, 0, 6.2, 12.4)):
        box(f"FloorDetail/SeamX{i}", (x, 0, .0005), (.018, 21.95, .0010), "rubber")
    for i, y in enumerate((-7.1, -3.55, 0, 3.55, 7.1)):
        box(f"FloorDetail/SeamY{i}", (0, y, .0006), (33.95, .018, .0012), "rubber")


def rack(scene, path, x, y, width, depth, levels):
    box = scene.box
    box(path + "/Plinth", (x, y, .34), (width, depth, .68), "dark", True)
    for i, dx in enumerate((-width/2+.08, width/2-.08)):
        for j, dy in enumerate((-depth/2+.08, depth/2-.08)):
            box(f"{path}/Post{i}{j}", (x+dx, y+dy, 1.65), (.11, .11, 3.30), "orange")
    for i, z in enumerate((.68, 1.48, 2.26, 3.02)):
        box(f"{path}/Shelf{i}", (x, y, z), (width, depth, .09), "steel")
    for i, (offset, level, size, color) in enumerate(levels):
        box(f"{path}/Pallet{i}", (x+offset, y, level+.09), (size+.13, depth*.80, .10), "cardboard")
        box(f"{path}/Load{i}", (x+offset, y, level+.35), (size, depth*.72, .43), color)
        for k, dy in enumerate((-.24, .24)):
            box(f"{path}/Strap{i}{k}", (x+offset, y+dy, level+.57), (size, .045, .018), "dark")


def receiving(scene):
    box = scene.box
    box("Dock/Charger", (-12, -10, .43), (1.65, .61, .86), "teal", True)
    box("Dock/Contact", (-12, -9.66, .39), (.58, .08, .23), "dark")
    box("Dock/Ready", (-12, -9.675, .72), (.29, .035, .08), "digits")
    sign(scene, "Dock/Tag", (-12, -9.67, 1.06), -90, "GO2 CHARGE", 1.40, height=.105)
    sign(scene, "Dock/ReceivingSign", (-9.68, -.92, 1.53), 0, "RECEIVING", 1.6)
    for i, y in enumerate((3.35, 6.18, 9.15)):
        rack(scene, f"Receiving/Rack{i}", -15.95, y, 1.42, 2.3,
             [(-.16, .68, .82, "cardboard"), (.14, 2.26, .52, "blue")])
        box(f"Receiving/RackGuard{i}", (-15.15, y-1.16, .48), (.16, .17, .96), "yellow", True)
    box("Receiving/DispatchBench", (-16.48, 1.55, .50), (1.01, 1.24, 1), "steel", True)
    box("Receiving/BenchTop", (-16.45, 1.55, 1.02), (1.10, 1.33, .08), "dark")
    for i, x in enumerate((-7.0, -4.52)):
        rack(scene, f"Receiving/ServiceRack{i}", x, -8.6, 1.95, 1.24,
             [(.31, .68, .63, "teal"), (-.32, 1.48, .64, "cardboard")])
    sign(scene, "Receiving/ServiceSign", (-6.95, -7.95, 2.85), 90, "SERVICE", 1.58)


def electrical(scene):
    box = scene.box
    for i, x in enumerate((-8.8, -6.5, -3.9, -1.55)):
        path = f"Electrical/Switchboard{i}"
        box(path + "/Cabinet", (x, 9.95, 1.34), (1.66, 1.16, 2.68), "switchgear", True)
        box(path + "/Door", (x, 9.351, 1.70), (1.50, .055, 1.80), "door")
        for j, dx in enumerate((-.64, .62)):
            box(f"{path}/Hinge{j}", (x+dx, 9.30, 1.78), (.065, .068, .34), "dark")
        box(path + "/Handle", (x+.53, 9.30, 1.42), (.063, .069, .19), "dark")
        for j, color in enumerate(("digits", "yellow", "red")):
            box(f"{path}/Lamp{j}", (x-.28+j*.22, 9.31, 2.23), (.08, .045, .08), color)
        sign(scene, path + "/Tag", (x, 9.31, 2.47), 90, f"MCC-{i+1}", .76, height=.093)
        box(path + "/Cable", (x, 9.97, 3.34), (.24, .24, 1.3), "dark")
    box("Electrical/Ladder", (-5.1, 10.0, 4.08), (9.44, .66, .22), "steel")
    for i in range(12):
        box(f"Electrical/LadderRung{i}", (-9.5+i*.79, 10, 4.23), (.11, .71, .12), "dark")
    for i, x in enumerate((-9.4, -6.5, -3.9, -1.4)):
        box(f"Electrical/Hanger{i}", (x, 10, 4.94), (.097, .12, 1.65), "steel")
    sign(scene, "Electrical/PortalTag", (-6.575, 5.695, 2.94), 90, "ELECTRICAL", 2.42)


def water(scene):
    box, cyl = scene.box, scene.cylinder
    box("Water/Island/Skid", (.1, -.525, .36), (7.8, 3.85, .72), "steel", True)
    for i, x in enumerate((-1.93, .83)):
        y = -.48
        path = f"Water/Island/Pump{i+1}"
        box(path + "/Frame", (x, y, .84), (2.42, 1.12, .24), "dark")
        cyl(path + "/Motor", (x-.67, y, 1.18), "X", .31, .90, "teal")
        for j in range(7):
            cyl(f"{path}/Fin{j}", (x-.99+j*.10, y, 1.18), "X", .323, .036, "teal")
        cyl(path + "/Coupling", (x-.08, y, 1.18), "X", .20, .32, "yellow")
        cyl(path + "/Volute", (x+.27, y, 1.18), "X", .36, .40, "blue")
        cyl(path + "/Suction", (x+.48, -.99, 1.18), "Y", .14, 1.0, "blue")
        cyl(path + "/FlangeSuction", (x+.48, -.78, 1.18), "Y", .216, .094, "steel")
        cyl(path + "/Riser", (x+.27, y, 1.85), "Z", .145, 1.41, "orange")
        cyl(path + "/ValveHousing", (x+.27, y, 1.91), "Z", .23, .17, "dark")
        cyl(path + "/Handwheel", (x+.27, -.20, 1.91), "Y", .24, .10, "red")
        cyl(path + "/Discharge", (x+.27, .21, 2.46), "Y", .14, 1.38, "orange")
        cyl(path + "/FlangeOutlet", (x+.27, .51, 2.46), "Y", .202, .075, "steel")
        sign(scene, path + "/Tag", (x, .31, 1.02), -90, f"PUMP {i+1}", .77, height=.09)
    cyl("Water/Island/SuctionHeader", (.60, -1.47, 1.18), "X", .19, 5.42, "blue")
    cyl("Water/Island/DischargeHeader", (.80, .9, 2.46), "X", .20, 5.30, "orange")
    cyl("Water/Island/Tank", (3.05, -.65, 1.94), "Z", .84, 2.36, "teal")
    for j, z in enumerate((.78, 1.26, 2.66, 3.12)):
        cyl(f"Water/Island/TankRing{j}", (3.05, -.65, z), "Z", .88, .09, "steel")
    cyl("Water/Island/TankDischarge", (3.05, .10, 2.46), "Y", .2, 1.60, "orange")
    cyl("Water/Island/TankSuction", (3.06, -1.44, 1.18), "Y", .18, .72, "blue")
    cyl("Water/Island/TankLid", (3.04, -.63, 3.15), "Z", .32, .13, "dark")
    sign(scene, "Water/Island/TankTag", (2.13, -.65, 2.08), 0, "TK-01", .68, height=.11)
    for j, x in enumerate((-3.30, -.65, 2.24, 3.38)):
        box(f"Water/Island/Support{j}", (x, .94, 1.55), (.14, .18, 1.68), "dark")
        box(f"Water/Island/Saddle{j}", (x, .94, 2.32), (.23, .47, .13), "steel")
    for y, side in ((-2.34, "South"), (1.24, "North")):
        box(f"Water/Island/{side}Rail", (.05, y, 1.55), (7.55, .11, .10), "yellow")
        for j, x in enumerate((-3.64, -1.82, .15, 2.03, 3.75)):
            box(f"Water/Island/{side}Post{j}", (x, y, 1.13), (.11, .11, .88), "yellow")
    sign(scene, "Water/Island/Tag", (-3.81, -.55, 1.40), 0, "WATER TREATMENT", 1.88, height=.115)


def air_systems(scene):
    box, cyl = scene.box, scene.cylinder
    for k, (y, width) in enumerate(((5.45, 4.6), (1.8, 2.54), (-2.4, 4.55))):
        path = f"Air/Cabinet{k}"
        material = "airblue" if k < 2 else "teal"
        box(path + "/Base", (16.23, y, .39), (1.38, width, .78), "steel", True)
        box(path + "/Enclosure", (16.24, y, 1.82), (1.42, width, 2.13), material)
        for i, offset in enumerate((-width*.27, width*.27)):
            box(f"{path}/Door{i}", (15.51, y+offset, 1.75), (.08, width*.44, 1.78), "steel")
            box(f"{path}/Grille{i}", (15.46, y+offset, 1.69), (.045, width*.37, .93), "dark")
            for j in range(9):
                box(f"{path}/Louver{i}_{j}", (15.43, y+offset, 1.30+j*.085),
                    (.045, width*.35, .032), material)
            box(f"{path}/Handle{i}", (15.42, y+offset+width*.18, 2.36), (.09, .085, .20), "dark")
        label = ("AHU-01", "FILTER", "COMPRESSOR")[k]
        sign(scene, path + "/Tag", (15.44, y, 2.66), 0, label, 1.1, height=.112)
    box("Air/Duct/Riser", (16.29, 5.45, 3.48), (.90, 1.08, 1.25), "steel")
    box("Air/Duct/Elbow", (15.86, 5.45, 4.18), (1.65, 1.08, .64), "steel")
    box("Air/Duct/Trunk", (14.77, .68, 4.18), (.88, 10.72, .64), "steel")
    for i, y in enumerate((-4.53, -2.9, -1.26, .37, 2.0, 3.63, 5.26)):
        box(f"Air/Duct/Joint{i}", (14.77, y, 4.18), (.94, .075, .70), "dark")
        if i % 2 == 0:
            for j, x in enumerate((14.39, 15.15)):
                box(f"Air/Duct/Hanger{i}_{j}", (x, y, 5.22), (.07, .075, 1.59), "steel")
    box("Air/Duct/Branch", (15.33, -2.35, 4.19), (1.1, .84, .64), "steel")
    box("Air/Duct/Drop", (16.00, -2.35, 3.50), (.63, .84, 1.52), "steel")
    cyl("Air/Receiver/Shell", (16.08, -6.56, 1.42), "Z", .64, 2.42, "blue")
    box("Air/Receiver/Plinth", (16.12, -6.56, .43), (1.44, 1.58, .86), "steel", True)
    cyl("Air/Receiver/Top", (16.08, -6.56, 2.67), "Z", .42, .15, "steel")
    cyl("Air/Receiver/PipeRise", (16.08, -6.56, 2.95), "Z", .09, .61, "orange")
    cyl("Air/Receiver/Link", (16.08, -4.55, 3.18), "Y", .09, 4.14, "orange")
    cyl("Air/Receiver/CompressorUnion", (16.08, -2.50, 3.06), "Z", .105, .42, "orange")
    for i, y in enumerate((-5.60, -3.88)):
        box(f"Air/Receiver/Saddle{i}", (16.08, y, 3.42), (.39, .16, .47), "dark")
    sign(scene, "Air/Receiver/Tag", (15.42, -6.56, 1.68), 0, "AR-01", .76, height=.12)
    for i, y in enumerate((-7.7, 8.45)):
        box(f"Air/Guard{i}", (15.26, y, .54), (.21, .25, 1.08), "yellow", True)


def third_party(scene, root):
    """Place native Z-up, metre-scale USD props outside the robot corridor."""
    library = root / "assets/third_party/polyhaven"

    def place(name, asset, xyz, proxy=None, yaw=0):
        path = "Props/" + name
        group = frame(scene, path, xyz, yaw)
        source = library / asset / f"{asset}_1k.usdc"
        if not source.is_file():
            raise FileNotFoundError(source)
        group.GetPrim().GetReferences().AddReference(source.as_posix())
        if proxy is not None:
            centre, size = proxy
            shape = scene.box(path + "Collider", centre, size, "dark", True)
            UsdGeom.Imageable(shape).MakeInvisible()

    for i, y in enumerate((2.77, 3.86, 6.18)):
        place(f"ReceivingCrate{i}", "plastic_crate_02", (-15.96, y, 1.526))
    scene.box("Props/ServiceSpillTray", (-5.58, -6.66, .025), (1.45, .67, .05), "dark")
    for i, x in enumerate((-5.92, -5.25)):
        place(f"ServiceDrum{i}", "Barrel_02", (x, -6.66, .047),
              ((x, -6.66, .446), (.491, .488, .892)))
    place("DockHandTruck", "hand_truck", (-15.77, -9.71, .001),
          ((-15.77, -9.96065, .702), (.594, .693, 1.405)))
    scene.box("Electrical/AuxiliaryDistributionMount", (-7.65, 9.71, 1.56),
              (.37, .17, .61), "dark")
    place("ElectricalAuxiliaryDistribution", "power_box_01", (-7.65, 9.59, 1.56))
    scene.cylinder("Electrical/AuxiliaryDistributionConduit", (-7.65, 9.71, 2.97),
                   "Z", .022, 2.32, "steel")
    for i, y in enumerate((9.00, 10.04)):
        scene.box(f"Air/CondenserWallPlate{i}", (16.93, y, 1.40),
                  (.15, .53, .41), "steel")
    place("AirCondensingUnits", "exterior_aircon_unit", (16.60, 9.52, 1.32), yaw=-90)
    scene.box("Air/CondensingUnitsProxy", (16.61, 9.51, 1.25), (.45, 1.81, 1.32), "dark", True)
    UsdGeom.Imageable(scene.stage.GetPrimAtPath("/World/Air/CondensingUnitsProxy")).MakeInvisible()
