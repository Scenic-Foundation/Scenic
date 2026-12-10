"""Scenic world model for robosuite.

A scene needs exactly one `Table` and one or more `Robot` objects; every other
object is a `FreeObject` the robots can manipulate: a primitive (`Box`, `Ball`,
`Cylinder`), one of robosuite's mesh objects (``Bottle``, ``Can``, etc.), or any
MJCF file (`XMLObject`). Defaults match robosuite's Lift task. Robots support
the actions and behaviors from :obj:`scenic.simulators.robosuite.actions` and
:obj:`scenic.simulators.robosuite.behaviors`.

The model defines these global parameters, whose default values can be overridden
in scenarios using the ``param`` statement or on the command line using the
:option:`--param` option:

Global Parameters:
    render (bool): Whether to open robosuite's on-screen viewer. Default true.
    real_time (bool): Whether to make each step last at least its timestep, so
        the viewer plays at real speed rather than as fast as it can. Default false.

The default timestep is robosuite's 0.05 s. Use 1/f seconds for an f that
divides 500, robosuite's physics rate; Scenic warns for other timesteps.
"""

from scenic.simulators.robosuite.behaviors import *
import scenic.simulators.robosuite.meshes.robot_shapes as _robotShapes

import scenic.simulators.robosuite.utils as _utils

# robosuite is imported only when simulating: importing it prints warnings, and
# compiling a scenario doesn't need it.
def _objects():
    import robosuite.models.objects
    return robosuite.models.objects

def _simulator(**kwargs):
    from scenic.simulators.robosuite.simulator import RobosuiteSimulator
    return RobosuiteSimulator(**kwargs)

param render = 1
param real_time = 0
simulator _simulator(
    render=bool(globalParameters.render),
    real_time=bool(globalParameters.real_time),
)

class RobosuiteObject:
    """Abstract class for robosuite objects.

    Properties:
        robosuiteObject (dynamic): Set during simulations to the robosuite
            ``Robot`` for a Robot, or the ``MujocoObject`` for a FreeObject
            (None for the Table).
        isRobot (bool): Whether this object is a `Robot`. Default false.
        isTable (bool): Whether this object is the `Table`. Default false.
    """
    robosuiteObject: None
    isRobot: False
    isTable: False

class Robot(RobosuiteObject):
    """A robosuite robot, e.g. ``Panda`` or ``Sawyer``.

    Its shape is built from its collision geoms in robosuite's start pose, and
    its ``position`` is that shape's center, not robosuite's base: use
    `robotPositionFor` to place it by its base, or ``new Robot on (x, y, 0)``
    to stand it on the floor. Only the yaw is used.

    Properties:
        robosuiteName (str): The robosuite robot type, e.g. ``"Sawyer"``.
        gripper (str): The robosuite gripper type, or ``"default"`` for the
            robot's own. Pass it to `robotPositionFor` too. The Fourier
            hands aren't supported, and the Inspire hands only on their own
            ``PandaDexRH`` and ``PandaDexLH``.
        centerToRobosuiteBase (`Vector`): From ``position`` to robosuite's base
            point, in the robot's own frame. Set from the shape.
    """
    robosuiteName: "Panda"
    gripper: "default"
    isRobot: True
    shape: _robotShapes.robotShape(self.robosuiteName, self.gripper)
    centerToRobosuiteBase: _robotShapes.centerToRobosuiteBase(self.robosuiteName, self.gripper)
    # The base touches the floor, not the shape's lowest point. `on` doesn't
    # turn baseOffset with the object, so only the height is used.
    baseOffset: Vector(0, 0, self.centerToRobosuiteBase.z)

def robotPositionFor(base, yaw, robosuiteName="Panda", gripper="default"):
    """The ``position`` that puts a Robot's robosuite base point at ``base``
    when it faces ``yaw``, e.g. ``new Robot at robotPositionFor((-0.56, 0, 0),
    -90 deg), facing -90 deg`` for Lift's placement."""
    offset = _robotShapes.centerToRobosuiteBase(robosuiteName, gripper)
    return Vector(*base) - offset.rotatedBy(yaw)

class Table(RobosuiteObject):
    """The table top. Defaults are Lift's table: 0.8 x 0.8 x 0.05 m, top at z = 0.8.

    Properties:
        friction (tuple): MuJoCo (sliding, torsional, rolling) friction of the
            table top. Default is Lift's.
    """
    isTable: True
    width: 0.8
    length: 0.8
    height: 0.05
    position: (0, 0, 0.775)
    friction: (1.0, 0.005, 0.0001)

class FreeObject(RobosuiteObject):
    """Abstract class for objects the robots can move (they get a free joint).

    The object's Scenic box (position, width, length, height) is its collision
    geometry's bounding box in MuJoCo. Primitives take their RGB or RGBA
    ``color`` (default red) and the physics properties below; mesh objects
    keep their own textures and physics.

    Properties:
        friction (tuple): Primitives only. MuJoCo (sliding, torsional, rolling)
            friction; a contact uses the larger of its two objects' values.
            Default is MuJoCo's.
        density (float): Primitives only. Density in kg/m^3, which sets the
            mass. Default is robosuite's, water's.
    """

    def robosuiteModel(self, name):
        """The robosuite ``MujocoObject`` for this object, at its Scenic size."""
        raise NotImplementedError

# Primitives

class Box(FreeObject):
    """A box; Lift's cube by default."""
    width: 0.04
    length: 0.04
    height: 0.04
    color: (1, 0, 0, 1)
    friction: (1.0, 0.005, 0.0001)
    density: 1000

    def robosuiteModel(self, name):
        return _objects().BoxObject(name=name, rgba=[*self.color, 1][:4],
                                    friction=self.friction, density=self.density,
                                    size=[self.width / 2, self.length / 2, self.height / 2])

class Ball(FreeObject):
    """A ball; its diameter is its width (length and height follow it)."""
    shape: SpheroidShape()
    width: 0.04
    length: self.width
    height: self.width
    color: (1, 0, 0, 1)
    friction: (1.0, 0.005, 0.0001)
    density: 1000

    def robosuiteModel(self, name):
        return _objects().BallObject(name=name, rgba=[*self.color, 1][:4],
                                     friction=self.friction, density=self.density,
                                     size=[self.width / 2])

class Cylinder(FreeObject):
    """An upright cylinder; its diameter is its width (length follows it)."""
    shape: CylinderShape()
    width: 0.04
    length: self.width
    height: 0.08
    color: (1, 0, 0, 1)
    friction: (1.0, 0.005, 0.0001)
    density: 1000

    def robosuiteModel(self, name):
        return _objects().CylinderObject(name=name, rgba=[*self.color, 1][:4],
                                         friction=self.friction, density=self.density,
                                         size=[self.width / 2, self.height / 2])

# Objects from MJCF files

class XMLObject(FreeObject):
    """An object from an MJCF file, scaled per axis to its width, length and height.

    The file must follow robosuite's object conventions (see
    https://robosuite.ai/docs/modules/objects.html). Give the object's size
    with ``with width ...`` etc.; Scenic cannot read it from the file.

    Properties:
        xmlFile (str): Path to the MJCF file.
    """
    xmlFile: None

    def unscaledModel(self, name):
        """The object at the file's own size."""
        return _objects().MujocoXMLObject(self.xmlFile, name=name)

    def robosuiteModel(self, name):
        model = self.unscaledModel(name)
        size, _ = _utils.collisionBox(model)
        model.set_scale([self.width / size[0], self.length / size[1],
                         self.height / size[2]])
        return model

class RobosuiteXMLObject(XMLObject):
    """One of robosuite's own mesh objects, by class name.

    Default sizes below are each object's unscaled collision box.

    Properties:
        robosuiteClass (str): Class in ``robosuite.models.objects``,
            e.g. ``"BottleObject"``.
    """
    robosuiteClass: None

    def unscaledModel(self, name):
        return getattr(_objects(), self.robosuiteClass)(name=name)

class Bottle(RobosuiteXMLObject):
    robosuiteClass: "BottleObject"
    width: 0.0551
    length: 0.0585
    height: 0.16

class Can(RobosuiteXMLObject):
    robosuiteClass: "CanObject"
    width: 0.05
    length: 0.05
    height: 0.08

class Lemon(RobosuiteXMLObject):
    robosuiteClass: "LemonObject"
    width: 0.0675
    length: 0.04
    height: 0.04

class Milk(RobosuiteXMLObject):
    robosuiteClass: "MilkObject"
    width: 0.0397
    length: 0.0397
    height: 0.144

class Bread(RobosuiteXMLObject):
    robosuiteClass: "BreadObject"
    width: 0.048
    length: 0.04
    height: 0.048

class Cereal(RobosuiteXMLObject):
    robosuiteClass: "CerealObject"
    width: 0.1
    length: 0.03
    height: 0.15

class SquareNut(RobosuiteXMLObject):
    """The NutAssembly task's square nut; its handle points along +x."""
    robosuiteClass: "SquareNutObject"
    width: 0.123
    length: 0.0875
    height: 0.02

class RoundNut(RobosuiteXMLObject):
    """The NutAssembly task's round nut; its handle points along +x.

    Its ring is made of rotated boxes, which robosuite cannot scale unevenly,
    so it scales uniformly: set its width and the rest follow.
    """
    robosuiteClass: "RoundNutObject"
    width: 0.1391
    length: self.width * 0.1077 / 0.1391
    height: self.width * 0.02 / 0.1391

    def robosuiteModel(self, name):
        model = self.unscaledModel(name)
        model.set_scale(self.width / 0.1391)
        return model
