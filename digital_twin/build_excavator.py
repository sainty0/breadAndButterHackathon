"""Generate the RC excavator's portable URDF and self-contained OpenUSD rig."""

from dataclasses import dataclass
from math import cos, hypot, pi, radians, sin
from pathlib import Path
from xml.etree import ElementTree as ET

OUTPUT = Path(__file__).resolve().parent / "assets"
YELLOW = (0.95, 0.60, 0.12)
DARK_YELLOW = (0.74, 0.42, 0.065)
RUBBER = (0.066, 0.074, 0.085)
TREAD = (0.12, 0.13, 0.15)
BLACK = (0.085, 0.10, 0.13)
GRAY = (0.22, 0.25, 0.29)
GLASS = (0.30, 0.40, 0.48)
STEEL = (0.53, 0.58, 0.62)


@dataclass(frozen=True)
class Part:
    name: str
    points: tuple
    faces: tuple
    color: tuple


@dataclass(frozen=True)
class Link:
    name: str
    mass: float
    center: tuple
    envelope: tuple
    visuals: tuple
    colliders: tuple

    @property
    def inertia(self):
        x, y, z = self.envelope
        return tuple(self.mass * value / 12 for value in (y*y + z*z, x*x + z*z, x*x + y*y))


@dataclass(frozen=True)
class Joint:
    name: str
    parent: str
    child: str
    pivot: tuple
    axis: str
    limits: tuple
    effort: float
    speed: float


def prism(name, outline, width, color, y=0.0):
    """Extrude an XZ outline across the Y axis, correcting winding as needed."""
    area = sum(a[0]*b[1] - b[0]*a[1] for a, b in zip(outline, (*outline[1:], outline[0])))
    profile = tuple(outline if area > 0 else reversed(outline))
    count = len(profile)
    points = tuple((x, side, z) for side in (y-width/2, y+width/2) for x, z in profile)
    caps = (tuple(range(count)), tuple(reversed(range(count, 2*count))))
    sides = tuple((i, i+count, (i+1) % count+count, (i+1) % count) for i in range(count))
    return Part(name, points, caps+sides, color)


def box(name, center, size, color):
    x, y, z = center
    a, w, b = (value/2 for value in size)
    return prism(name, ((x-a, z-b), (x+a, z-b), (x+a, z+b), (x-a, z+b)), w, color, y)


def pin(name, center, diameter, width, color=STEEL):
    x, y, z = center
    outline = tuple((x+diameter/2*cos(i*pi/8), z+diameter/2*sin(i*pi/8)) for i in range(16))
    return prism(name, outline, width, color, y)


def bar(name, start, end, thickness, width, color, y=0):
    x, z = start
    a, b = end
    length = hypot(a-x, b-z)
    dx, dz = (z-b)*thickness/(2*length), (a-x)*thickness/(2*length)
    return prism(name, ((x-dx, z-dz), (a-dx, b-dz), (a+dx, b+dz), (x+dx, z+dz)), width, color, y)


def model():
    underbody = [box("Undercarriage", (0, 0, .044), (.207, .146, .041), BLACK)]
    track = ((-.100, .006), (.096, .006), (.137, .020), (.137, .052),
             (.105, .071), (-.105, .071), (-.141, .049), (-.141, .022))
    for side, sign in (("Left", 1), ("Right", -1)):
        y = sign*.078
        underbody.append(prism(side+"Track", track, .042, RUBBER, y))
        for i in range(19):
            x = -.102+i*.0113
            underbody.extend((box(f"{side}TopTread{i}", (x,y,.072), (.005,.047,.004), TREAD),
                              box(f"{side}BottomTread{i}", (x,y,.005), (.005,.047,.004), TREAD)))
        for i, (x, diameter) in enumerate(((-.108,.050),(-.060,.039),(-.02,.039),(.020,.039),(.060,.039),(.108,.051))):
            underbody.append(pin(f"{side}Wheel{i}", (x,y+sign*.021,.035), diameter,.0038,GRAY))
            underbody.append(pin(f"{side}Hub{i}", (x,y+sign*.024,.035), diameter*.38,.003,BLACK))

    turret = [
        box("SlewRing", (0,0,.005), (.144,.133,.011), BLACK),
        prism("Counterweight", ((-.154,.012),(.086,.012),(.109,.023),(.101,.047),(-.138,.049),(-.154,.038)), .150, YELLOW),
        box("RearStripe", (-.112,0,.020), (.069,.151,.010), BLACK),
        box("MotorCover", (-.098,-.031,.055), (.093,.064,.018), GRAY),
        box("MotorVents", (-.109,-.030,.065), (.034,.041,.004), BLACK),
        box("Exhaust", (-.130,-.029,.072), (.011,.010,.021), BLACK),
        prism("CabShell", ((-.007,.047),(.065,.047),(.079,.102),(.065,.120),(.005,.120),(-.010,.101)), .054, BLACK, .043),
        prism("CabSideGlass", ((.002,.064),(.062,.064),(.071,.101),(.062,.113),(.010,.113),(-.002,.101)), .0016, GLASS, .0706),
        bar("CabWindowDivider", (.030,.065),(.034,.113), .004,.0021,BLACK,.072),
        box("CabRoof", (.031,.043,.121), (.077,.059,.005), BLACK),
        box("ServiceStep", (.061,-.073,.031), (.056,.015,.009), DARK_YELLOW),
        box("FrontWindow", (.074,.043,.087), (.005,.047,.032), GLASS),
    ]
    for i in range(4):
        turret.append(box(f"VentSlat{i}", (-.120+i*.0075,-.030,.068), (.002,.034,.002), GRAY))
    for i in range(3):
        turret.append(box(f"RearChequer{i}", (-.137+i*.015,.076,.019+(i%2)*.006), (.009,.002,.007), YELLOW))

    boom_outline = ((-.016,-.011),(.034,-.010),(.101,.033),(.136,.044),(.226,.045),
                    (.241,.064),(.232,.087),(.139,.087),(.105,.079),(.067,.059),(-.014,.026))
    boom = [prism("BentBoom", boom_outline, .040, YELLOW),
            prism("BoomInset", ((.101,.047),(.139,.053),(.211,.053),(.223,.062),(.217,.074),(.139,.073),(.111,.068)), .002, BLACK, .0205),
            pin("ShoulderPin", (0,0,0), .021,.049), pin("ElbowPin", (.226,0,.065), .019,.050)]
    for y, name in ((-.025,"Right"),(.025,"Left")):
        boom.extend((bar(name+"Ram", (.019,.006),(.073,.038), .012,.010,BLACK,y),
                     bar(name+"Rod", (.068,.035),(.109,.057), .005,.006,STEEL,y),
                     bar(name+"Hose", (.012,.025),(.097,.069), .0035,.004,BLACK,y*.48),
                     bar(name+"HoseEnd", (.097,.069),(.181,.081), .0035,.004,BLACK,y*.48)))

    stick_outline = ((-.021,.013),(.013,.014),(.024,-.027),(.025,-.110),(.016,-.128),(-.010,-.123),(-.014,-.052))
    stick = (prism("Dipper", stick_outline, .032, YELLOW),
             bar("BucketRam", (.017,-.019),(.021,-.084),.012,.013,BLACK,-.002),
             bar("BucketRod", (.021,-.080),(.018,-.107),.006,.007,STEEL,-.002),
             pin("BucketPin", (.014,0,-.116),.014,.041))

    scoop_profile = ((.019,.006),(.023,-.020),(.012,-.042),(-.008,-.050),(-.037,-.047),(-.063,-.034),(-.077,-.015),(-.062,-.017),(-.050,-.022),(-.029,-.021),(-.017,-.008),(-.015,.008))
    bucket = [prism("LeftCheek", scoop_profile,.004,GRAY,.033), prism("RightCheek",scoop_profile,.004,GRAY,-.033),
              pin("BucketSpindle", (0,0,0), .012,.070), box("BucketEar", (0,0,.006), (.023,.026,.019), BLACK)]
    scoop_bottom = ((.019,.006),(.022,-.021),(.011,-.043),(-.009,-.050),(-.038,-.047),(-.063,-.034),(-.076,-.016))
    for i, (a, b) in enumerate(zip(scoop_bottom, scoop_bottom[1:])):
        bucket.append(bar(f"ScoopPanel{i}",a,b,.0045,.066,GRAY))
    for i in range(5):
        bucket.append(box(f"Tooth{i}",(-.076,-.027+i*.0135,-.023),(.014,.008,.005),STEEL))

    links = (
        Link("base_link", .50, (0,0,.038), (.28,.198,.075), tuple(underbody), (
            ((0,.078,.038),(.276,.042,.073)), ((0,-.078,.038),(.276,.042,.073)))),
        Link("upper_body", .16, (-.034,0,.043), (.26,.15,.11), tuple(turret), (
            ((-.022,0,.031),(.245,.148,.035)), ((.030,.043,.085),(.070,.052,.066)))),
        Link("boom", .075, (.108,0,.039), (.24,.042,.088), tuple(boom), (
            ((.038,0,.024),(.095,.038,.047)), ((.165,0,.063),(.135,.038,.041)))),
        Link("stick", .040, (.007,0,-.055), (.043,.033,.128), stick, (
            ((.003,0,-.054),(.039,.032,.124)),)),
        Link("bucket", .030, (-.026,0,-.026), (.10,.070,.057), tuple(bucket), (
            ((-.020,0,-.043),(.083,.064,.012)), ((.014,0,-.017),(.015,.060,.042)),
            ((-.027,.031,-.025),(.073,.004,.037)), ((-.027,-.031,-.025),(.073,.004,.037)))),
    )
    joints = (
        Joint("slew", "base_link", "upper_body", (.015,0,.076), "Z", (-170,170), 1.2, 1.8),
        Joint("boom_pitch", "upper_body", "boom", (.071,0,.046), "Y", (-60,21), 1.1, 1.6),
        Joint("stick_pitch", "boom", "stick", (.226,0,.065), "Y", (-67,57), .6, 1.8),
        Joint("bucket_curl", "stick", "bucket", (.014,0,-.116), "Y", (-70,75), .3, 2.0),
    )
    return links, joints


MARKERS = (("tether_mount", "boom", (.184,0,.071)), ("boom_imu", "boom", (.137,.021,.065)),
           ("bucket_tip", "bucket", (-.083,0,-.023)))


def xyz(values):
    return " ".join(f"{value:.9g}" for value in values)


def write_obj(part, path):
    with path.open("w") as handle:
        handle.write("# RC excavator visual geometry, x forward, z up, metres\n")
        for vertex in part.points:
            handle.write(f"v {xyz(vertex)}\n")
        for face in part.faces:
            handle.write("f " + " ".join(str(index+1) for index in face) + "\n")


def write_urdf(links, joints):
    robot = ET.Element("robot", name="rc_excavator")
    robot.append(ET.Comment("Photo-derived geometry. Masses, joint ranges and ratings are estimates."))
    meshes = OUTPUT / "meshes"
    meshes.mkdir(parents=True, exist_ok=True)
    # Combine same-colour shapes per link to keep relative OBJ dependencies small.
    for link in links:
        element = ET.SubElement(robot, "link", name=link.name)
        inertial = ET.SubElement(element, "inertial")
        ET.SubElement(inertial, "origin", xyz=xyz(link.center), rpy="0 0 0")
        ET.SubElement(inertial, "mass", value=str(link.mass))
        ixx, iyy, izz = link.inertia
        ET.SubElement(inertial, "inertia", ixx=f"{ixx:.9g}", iyy=f"{iyy:.9g}", izz=f"{izz:.9g}", ixy="0", ixz="0", iyz="0")
        groups = {}
        for part in link.visuals:
            points, faces = groups.setdefault(part.color, ([], []))
            faces.extend(tuple(index+len(points) for index in face) for face in part.faces)
            points.extend(part.points)
        for index, (color, (points, faces)) in enumerate(groups.items()):
            name = f"{link.name}_{index}"
            filename = f"{name}.obj"
            write_obj(Part(name,points,faces,color), meshes / filename)
            visual = ET.SubElement(element, "visual", name=name)
            ET.SubElement(ET.SubElement(visual,"geometry"), "mesh", filename=f"meshes/{filename}")
            material = ET.SubElement(visual, "material", name=name)
            ET.SubElement(material, "color", rgba=xyz((*color,1)))
        for index, (center, size) in enumerate(link.colliders):
            collision = ET.SubElement(element, "collision", name=f"{link.name}_collision_{index}")
            ET.SubElement(collision,"origin",xyz=xyz(center),rpy="0 0 0")
            ET.SubElement(ET.SubElement(collision,"geometry"), "box", size=xyz(size))
    for joint in joints:
        element = ET.SubElement(robot,"joint",name=joint.name,type="revolute")
        ET.SubElement(element,"parent",link=joint.parent)
        ET.SubElement(element,"child",link=joint.child)
        ET.SubElement(element,"origin",xyz=xyz(joint.pivot),rpy="0 0 0")
        ET.SubElement(element,"axis",xyz="0 0 1" if joint.axis == "Z" else "0 1 0")
        lo, hi = map(radians, joint.limits)
        ET.SubElement(element,"limit", lower=str(lo),upper=str(hi),effort=str(joint.effort),velocity=str(joint.speed))
        ET.SubElement(element,"dynamics",damping="0.025",friction="0")
    for name, parent, position in MARKERS:
        ET.SubElement(robot,"link",name=name)
        element = ET.SubElement(robot,"joint",name=f"{name}_fixed",type="fixed")
        ET.SubElement(element,"parent",link=parent)
        ET.SubElement(element,"child",link=name)
        ET.SubElement(element,"origin",xyz=xyz(position),rpy="0 0 0")
    ET.indent(robot, space="  ")
    ET.ElementTree(robot).write(OUTPUT / "rc_excavator.urdf", encoding="utf-8", xml_declaration=True)


def write_usd(links, joints):
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    layer = Sdf.Layer.CreateAnonymous()
    stage = Usd.Stage.Open(layer)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/RCExcavator")
    stage.SetDefaultPrim(root.GetPrim())
    layer.documentation = "Photo-derived RC excavator. Dimensions, masses and actuator limits are provisional."
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    positions = {"base_link": (0,0,0)}
    for joint in joints:
        positions[joint.child] = tuple(a+b for a,b in zip(positions[joint.parent], joint.pivot))
    paths = {}
    for link in links:
        path = root.GetPath().AppendChild(link.name)
        paths[link.name] = path
        xform = UsdGeom.Xform.Define(stage, path)
        xform.AddTranslateOp().Set(Gf.Vec3d(*positions[link.name]))
        UsdPhysics.RigidBodyAPI.Apply(xform.GetPrim())
        inertia = UsdPhysics.MassAPI.Apply(xform.GetPrim())
        inertia.CreateMassAttr(link.mass)
        inertia.CreateCenterOfMassAttr(Gf.Vec3f(*link.center))
        inertia.CreateDiagonalInertiaAttr(Gf.Vec3f(*link.inertia))
        geometry = UsdGeom.Scope.Define(stage,path.AppendChild("Visuals"))
        for part in link.visuals:
            mesh = UsdGeom.Mesh.Define(stage, geometry.GetPath().AppendChild(part.name))
            mesh.CreateSubdivisionSchemeAttr("none")
            mesh.CreatePointsAttr([Gf.Vec3f(*point) for point in part.points])
            mesh.CreateFaceVertexCountsAttr([len(face) for face in part.faces])
            mesh.CreateFaceVertexIndicesAttr([index for face in part.faces for index in face])
            mesh.CreateDisplayColorAttr([Gf.Vec3f(*part.color)])
            mesh.CreateExtentAttr([Gf.Vec3f(*(fn(axis) for axis in zip(*part.points))) for fn in (min,max)])
        for index, (center,size) in enumerate(link.colliders):
            cube = UsdGeom.Cube.Define(stage,path.AppendChild(f"Collider{index}"))
            cube.CreateSizeAttr(1.0)
            cube.CreatePurposeAttr("guide")
            cube.AddTranslateOp().Set(Gf.Vec3d(*center))
            cube.AddScaleOp().Set(Gf.Vec3f(*size))
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    # A world anchor isolates the test rig from track motion during tether pulls.
    physics = UsdGeom.Scope.Define(stage, root.GetPath().AppendChild("Joints"))
    anchor = UsdPhysics.FixedJoint.Define(stage, physics.GetPath().AppendChild("bench_anchor"))
    anchor.CreateBody0Rel().SetTargets([paths["base_link"]])
    for joint in joints:
        joint_prim = UsdPhysics.RevoluteJoint.Define(stage,physics.GetPath().AppendChild(joint.name))
        joint_prim.CreateBody0Rel().SetTargets([paths[joint.parent]])
        joint_prim.CreateBody1Rel().SetTargets([paths[joint.child]])
        joint_prim.CreateLocalPos0Attr(Gf.Vec3f(*joint.pivot))
        joint_prim.CreateLocalPos1Attr(Gf.Vec3f(0))
        joint_prim.CreateAxisAttr(joint.axis)
        joint_prim.CreateLowerLimitAttr(joint.limits[0])
        joint_prim.CreateUpperLimitAttr(joint.limits[1])
        joint_prim.CreateCollisionEnabledAttr(False)
        drive = UsdPhysics.DriveAPI.Apply(joint_prim.GetPrim(),"angular")
        drive.CreateTypeAttr("force")
        drive.CreateTargetPositionAttr(0)
        drive.CreateMaxForceAttr(joint.effort)
        drive.CreateStiffnessAttr(.045 if joint.child == "boom" else .028)
        drive.CreateDampingAttr(.004)
    for name,parent,position in MARKERS:
        mark = UsdGeom.Xform.Define(stage, paths[parent].AppendChild(name))
        mark.AddTranslateOp().Set(Gf.Vec3d(*position))
    (OUTPUT / "rc_excavator.usda").write_text(layer.ExportToString().rstrip() + "\n", encoding="utf-8")


if __name__ == "__main__":
    rig = model()
    write_urdf(*rig)
    write_usd(*rig)
