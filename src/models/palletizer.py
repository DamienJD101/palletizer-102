"""Viam 102 Palletizer Module."""

import asyncio
from typing import ClassVar, Mapping, Optional, Sequence, Tuple

from typing_extensions import Self
from viam.components.gripper import Gripper
from viam.components.sensor import Sensor
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import (
    GeometriesInFrame,
    Geometry,
    Pose,
    PoseInFrame,
    RectangularPrism,
    ResourceName,
    Vector3,
    WorldState,
)
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.services.generic import *
from viam.utils import ValueTypes, struct_to_dict
from viam.components.generic import Generic as GenericComponent
from viam.services.motion import MotionClient
from viam.services.worldstatestore import WorldStateStore


# ------------------------------------------------------------
# Work-cell resource names
# ------------------------------------------------------------

GRIPPER = "gripper-1"
PICK_STATION = "pick-station"
PALLET = "pallet"
PACK_SEQUENCER = "pack-sequencer"
MOTION = "builtin"
BOX_DETECT = "box-detect"
PALLET_EMPTY = "pallet-empty"
TRAY_DOCK = "tray-dock"


# Box dimensions and vacuum gripper depth.
BOX_W, BOX_L, BOX_H = 200.0, 150.0, 100.0
GRASP_DEPTH = 10.0


def down_pose(x, y, z) -> Pose:
    """Create a target pose with the tool pointing down."""
    return Pose(
        x=x, y=y, z=z,
        o_x=0, o_y=0, o_z=-1,
        theta=0
    )


def pose_from_map(m) -> Pose:
    """Convert a dictionary into a Pose."""
    return Pose(
        x=m["x"],
        y=m["y"],
        z=m["z"],
        o_x=m["o_x"],
        o_y=m["o_y"],
        o_z=m["o_z"],
        theta=m["theta"],
    )


class Palletizer(Generic, EasyResource):

    MODEL: ClassVar[Model] = Model(
        ModelFamily("zippytealrobot", "palletizer-102"),
        "palletizer"
    )

    # --------------------------------------------------------
    # CONSTRUCTOR
    # --------------------------------------------------------

    @classmethod
    def new(
        cls,
        config: ComponentConfig,
        dependencies: Mapping[ResourceName, ResourceBase]
    ) -> Self:
        """Create a new instance of the palletizer service."""

        self = super().new(config, dependencies)

        # Resolve required dependencies.
        self.gripper = dependencies[
            Gripper.get_resource_name(GRIPPER)]

        self.pick_station = dependencies[
            GenericComponent.get_resource_name(PICK_STATION)]

        self.pallet = dependencies[
            GenericComponent.get_resource_name(PALLET)]

        self.sequencer = dependencies[
            WorldStateStore.get_resource_name(PACK_SEQUENCER)]

        self.motion = dependencies[
            MotionClient.get_resource_name(MOTION)]

        # Store the center coordinates of placed boxes.
        self.placed = []

        # Store the cached pallet-top position.
        self._top = None

        # EXERCISE 9: Read validated attributes here.
        attrs = struct_to_dict(config.attributes)

        self.columns = int(attrs["columns"])
        self.rows = int(attrs["rows"])
        self.layers = int(attrs["layers"])
        self.box_h = attrs["box_height_mm"]

        # Optional sensor dependencies.
        self.box_detect = None

        self.pallet_empty = dependencies.get(
            Sensor.get_resource_name(PALLET_EMPTY))

        self.tray_dock = dependencies.get(
            Sensor.get_resource_name(TRAY_DOCK))

        return self

    # --------------------------------------------------------
    # CONFIGURATION VALIDATION
    # --------------------------------------------------------

    @classmethod
    def validate_config(
        cls,
        config: ComponentConfig
    ) -> Tuple[Sequence[str], Sequence[str]]:
        """Validate attributes and declare dependencies."""

        # Required dependencies.
        req_deps = [GRIPPER, PICK_STATION, PALLET,
                    PACK_SEQUENCER, MOTION]

        # Optional dependencies.
        optional_deps = [PALLET_EMPTY, TRAY_DOCK]

        # EXERCISE 9: Validate new attributes here.
        attrs = struct_to_dict(config.attributes)

        # Validate columns.
        columns = attrs.get("columns")

        if (columns is None or columns < 1
                or columns != int(columns)):
            raise ValueError(
                "columns must be a positive whole number")

        # Validate rows.
        rows = attrs.get("rows")

        if (rows is None or rows < 1
                or rows != int(rows)):
            raise ValueError(
                "rows must be a positive whole number")

        # Validate layers.
        layers = attrs.get("layers")

        if (layers is None or layers < 1
                or layers != int(layers)):
            raise ValueError(
                "layers must be a positive whole number")

        # Validate box height.
        box_h = attrs.get("box_height_mm")

        if box_h is None or box_h <= 0:
            raise ValueError(
                "box_height_mm must be greater than zero")

        return req_deps, optional_deps

    # --------------------------------------------------------
    # COMMAND DISPATCH
    # --------------------------------------------------------

    async def do_command(
        self,
        command: Mapping[str, ValueTypes],
        *,
        timeout: Optional[float] = None,
        **kwargs
    ) -> Mapping[str, ValueTypes]:
        """Route commands to their corresponding methods."""

        verb = command.get("command")

        # Status: report resources and progress.
        if verb == "status":
            return await self.status()

        # Pick: pick up a single box.
        if verb == "pick":
            return {"picked": await self.pick()}

        # Clear: empty the pallet and reset progress.
        if verb == "clear":
            await self.clear_boxes()
            self.placed = []
            await self.sequencer.do_command(
                {"reset_cursor": True})
            return {"cleared": True}

        # Route new verbs here.

        # Place: put one box in the next slot.
        if verb == "place":
            return {"slot": await self.place()}

        # Pack: fill the entire pallet.
        if verb == "pack":
            return {"placed": await self.pack()}

        # Autopack: place boxes and automatically exchange full trays.
        if verb == "autopack":
            max_boxes_to_pack = command.get("max_boxes_to_pack")

            if max_boxes_to_pack is not None:
                try:
                    max_boxes_to_pack = int(max_boxes_to_pack)
                except (TypeError, ValueError):
                    return {"error": "max_boxes_to_pack must be a number"}

            return await self.autopack(max_boxes_to_pack)
            
        # Handle unknown commands.
        self.logger.warning(f"unknown command: {verb}")
        return {"error": f"unknown command: {verb}"}

    # --------------------------------------------------------
    # STATUS
    # --------------------------------------------------------

    async def status(self):
        """Report resolved resources and packed boxes."""

        held = {
            GRIPPER: self.gripper,
            PICK_STATION: self.pick_station,
            PALLET: self.pallet,
            PACK_SEQUENCER: self.sequencer,
            MOTION: self.motion,
        }

        return {
            "resources": {
                name: "ok" if res is not None else "missing"
                for name, res in held.items()
            },
            "boxes_packed": len(self.placed),
        }

    # --------------------------------------------------------
    # PICK
    # --------------------------------------------------------

    async def pick(self, seq=0):
        """Pick the box at the pick-station and lift it."""

        # Wait for a box to become available.
        await self.wait_for_box()

        # Get the approach and grasp positions.
        home = await self.pick_home_pose()
        grasp = await self.grasp_pose()

        # Move above the pick station.
        await self.move_gripper(home, self.obstacles())

        # Draw the box if the sensor is disabled.
        if self.box_detect is None:
            await self.show_box(
                seq,
                grasp.x,
                grasp.y,
                grasp.z - self.box_h / 2
            )

        # Lower the gripper onto the box.
        await self.move_gripper(
            down_pose(
                grasp.x,
                grasp.y,
                grasp.z - GRASP_DEPTH
            )
        )

        # Activate vacuum and attach the box.
        await self.gripper.grab()
        await self.attach_box(seq)

        # Notify the pick station that the box was taken.
        await self.retry(
            "take",
            lambda: self.pick_station.do_command(
                {"take": True}
            )
        )

        # Lift the box while accounting for obstacles.
        await self.move_gripper(
            home,
            self.obstacles(held=True)
        )

        return True

    # --------------------------------------------------------
    # PLACE
    # --------------------------------------------------------

    async def place(self):
        """Pick and place the next box onto the pallet."""

        # Get the pallet position and top surface.
        cx, cy, top = await self.pallet_top()

        # Determine the next available slot.
        seq = len(self.placed)

        # Calculate the placement coordinates.
        x, y, z_tip = self.place_pose(seq, cx, cy, top)

        # Pick up the box.
        await self.pick(seq)

        # Determine the clearance height.
        minimum_height_to_clear_stack = self.clear_tip(z_tip)

        # Create the position above the destination.
        safe_pose_facing_down_above_stack = down_pose(
            x, y, minimum_height_to_clear_stack)

        # Create the final placement position.
        pose_at_slot_facing_down = down_pose(x, y, z_tip)

        # Carry the box above the slot.
        await self.move_gripper(
            safe_pose_facing_down_above_stack,
            self.obstacles(held=True))

        # Lower the box into the slot.
        await self.move_gripper(pose_at_slot_facing_down)

        # Release the vacuum.
        await self.gripper.open()

        # Calculate the center of the placed box.
        z_box = z_tip - self.box_h / 2

        # Display the box on the pallet.
        await self.show_box(seq, x, y, z_box)

        # Store the box coordinates.
        self.placed.append((x, y, z_box))

        return seq

    # --------------------------------------------------------
    # PACK
    # --------------------------------------------------------

    async def pack(self):
        """Pack the entire pallet and return the count."""

        # Remove boxes from the previous run.
        await self.clear_boxes()

        # Reset the internal record.
        self.placed = []

        # Fill every slot using the configured dimensions.
        for i in range(self.columns * self.rows * self.layers):
            await self.place()

        return len(self.placed)

    # --------------------------------------------------------
    # AUTOPACK
    # --------------------------------------------------------

    async def autopack(self, max_boxes_to_pack=None):
        """Pack multiple pallets until the requested count is reached."""

        # Calculate the capacity of a single pallet.
        boxes_per_pallet = self.columns * self.rows * self.layers

        # If no quantity is specified, pack one pallet's worth.
        if max_boxes_to_pack is None:
            max_boxes_to_pack = boxes_per_pallet

        # Track the total number of boxes packed across all pallets.
        placed = 0

        # Continue until the requested quantity is reached.
        while placed < max_boxes_to_pack:

            # TODO 1: Check whether the pallet is full.
            if not await self.pallet_has_room():

                # Exchange the full pallet for an empty one.
                await self.swap_tray()

                # Restart the loop without increasing the count.
                continue

            # TODO 2: Place one box onto the pallet.
            await self.place()

            # Increase the total number of boxes packed.
            placed += 1

        # Prepare the results.
        result = {
            "Number Packed": placed,
            "Max Boxes": max_boxes_to_pack
        }

        # Record the results in the Viam logs.
        self.logger.info(f"autopack: {result}")

        return result

    # --------------------------------------------------------
    # MOTION
    # --------------------------------------------------------

    async def move_gripper(self, pose, obstacles=None):
        """Move the gripper while accounting for obstacles."""

        destination = PoseInFrame(
            reference_frame="world",
            pose=pose
        )

        return await self.retry(
            "move",
            lambda: self.motion.move(
                component_name=GRIPPER,
                destination=destination,
                world_state=obstacles,
                extra={"timeout": 15.0},
                timeout=120,
            )
        )

    # --------------------------------------------------------
    # OBSTACLES
    # --------------------------------------------------------

    def obstacles(self, held=False):
        """Build obstacles for placed and held boxes."""

        def cuboid(label, frame, x, y, z):
            return GeometriesInFrame(
                reference_frame=frame,
                geometries=[
                    Geometry(
                        center=Pose(
                            x=x,
                            y=y,
                            z=z,
                            o_x=0,
                            o_y=0,
                            o_z=1,
                            theta=0
                        ),
                        box=RectangularPrism(
                            dims_mm=Vector3(
                                x=BOX_W,
                                y=BOX_L,
                                z=self.box_h
                            )
                        ),
                        label=label,
                    )
                ],
            )

        # Create obstacles for previously placed boxes.
        obs = [
            cuboid(f"placed-{i}", "world", x, y, z)
            for i, (x, y, z) in enumerate(self.placed)
        ]

        # Include the box carried by the gripper.
        if held:
            obs.append(
                cuboid(
                    "held",
                    GRIPPER,
                    0,
                    0,
                    self.box_h / 2
                )
            )

        return WorldState(obstacles=obs) if obs else None

    # --------------------------------------------------------
    # PALLET GEOMETRY
    # --------------------------------------------------------

    def place_pose(self, i, cx, cy, top):
        """Calculate the placement coordinates for box i."""

        # Calculate boxes per layer.
        per_layer = self.columns * self.rows

        # Determine layer and slot.
        layer, slot = i // per_layer, i % per_layer

        # Determine column and row.
        col, row = slot % self.columns, slot // self.columns

        # Center the grid on the pallet.
        x = cx + (col - (self.columns - 1) / 2) * BOX_W
        y = cy + (row - (self.rows - 1) / 2) * BOX_L

        # Calculate gripper-tip height.
        z_tip = top + (layer + 1) * self.box_h

        return x, y, z_tip

    def clear_tip(self, z_tip):
        """Calculate the height needed to clear the stack."""

        if not self.placed:
            return z_tip

        max_top = max(
            z + self.box_h / 2
            for (_, _, z) in self.placed
        )

        return max(z_tip, max_top + self.box_h + 10.0)

    async def pallet_top(self):
        """Get and cache the pallet-top coordinates."""

        if self._top is None:

            pose = await self.retry(
                "get_visual_pose",
                lambda: self.pallet.do_command(
                    {"get_visual_pose": True}
                )
            )

            attrs = await self.retry(
                "get_attributes",
                lambda: self.pallet.do_command(
                    {"get_attributes": True}
                )
            )

            self._top = (
                pose["x"],
                pose["y"],
                pose["z"] + attrs["thickness_mm"] / 2.0
            )

        return self._top

    # --------------------------------------------------------
    # CELL SENSING HELPERS
    # --------------------------------------------------------

    async def wait_for_box(self, timeout_s=60.0):
        """Wait until a box becomes available."""

        if self.box_detect is None:
            return

        waited = 0.0

        while not await self.box_waiting():

            await asyncio.sleep(1)
            waited += 1

            if waited >= timeout_s:
                raise RuntimeError(
                    f"no box arrived within {timeout_s:.0f}s"
                )

    async def box_waiting(self):
        """Check whether a box is waiting."""

        if self.box_detect is None:
            return True

        readings = await self.box_detect.get_readings()

        return bool(readings.get("box_present"))

    async def pallet_has_room(self):
        """Check whether the pallet has available space."""

        if len(self.placed) >= self.columns * self.rows * self.layers:
            return False

        if self.pallet_empty is None:
            return True

        readings = await self.pallet_empty.get_readings()

        return not bool(readings.get("pallet_full"))

    async def swap_tray(self, timeout_s=120.0):
        """Dispatch the full tray and wait for an empty one."""

        await self.clear_boxes()
        self.placed = []

        await self.sequencer.do_command(
            {"reset_cursor": True}
        )

        if self.tray_dock is None:
            return

        await self.tray_dock.do_command(
            {"dispatch": True}
        )

        waited = 0.0

        while True:

            readings = await self.tray_dock.get_readings()

            if readings.get("tray_present"):
                return

            await asyncio.sleep(1)
            waited += 1

            if waited >= timeout_s:
                raise RuntimeError(
                    f"no tray docked within {timeout_s:.0f}s"
                )

    # --------------------------------------------------------
    # RETRY AND POSITION HELPERS
    # --------------------------------------------------------

    async def retry(self, what, factory, attempts=6, delay=2.0):
        """Retry a request following a connection failure."""

        last = None

        for k in range(attempts):

            try:
                return await factory()

            except Exception as e:

                last = e

                self.logger.warn(
                    f"[retry] {what}: attempt "
                    f"{k + 1}/{attempts} ({type(e).__name__})"
                )

                await asyncio.sleep(delay)

        raise last

    async def grasp_pose(self) -> Pose:
        """Get the grasp position for the configured box height."""

        return pose_from_map(
            await self.retry(
                "grasp_pose",
                lambda: self.pick_station.do_command(
                    {
                        "get_vacuum_pose": {
                            "box_height_mm": self.box_h
                        }
                    }
                ),
            )
        )

    async def pick_home_pose(self) -> Pose:
        """Get the approach position above the box."""

        return pose_from_map(
            await self.retry(
                "pick_home_pose",
                lambda: self.pick_station.do_command(
                    {
                        "get_pick_home_pose": {
                            "box_height_mm": self.box_h
                        }
                    }
                ),
            )
        )

    # --------------------------------------------------------
    # VISUALIZATION HELPERS
    # --------------------------------------------------------

    async def _set_box(self, seq, parent, x, y, z):
        """Set the box's position in the 3D scene."""

        try:
            await self.retry(
                "set_box_transform",
                lambda: self.sequencer.do_command(
                    {
                        "set_box_transform": {
                            "seq": seq,
                            "parent": parent,
                            "x": x,
                            "y": y,
                            "z": z,
                            "o_x": 0,
                            "o_y": 0,
                            "o_z": 1,
                            "theta": 0
                        }
                    }
                ),
                attempts=2,
            )

        except Exception as e:
            self.logger.warn(
                f"[viz] set_box_transform failed: "
                f"{type(e).__name__}"
            )

    async def show_box(self, seq, x, y, z):
        """Display a box at its world coordinates."""

        await self._set_box(
            seq, "world", x, y, z
        )

    async def attach_box(self, seq):
        """Display a box attached to the gripper."""

        await self._set_box(
            seq, GRIPPER, 0, 0, self.box_h / 2
        )

    async def clear_boxes(self, count=64):
        """Remove previously rendered boxes from the scene."""

        for i in range(count):

            try:
                await self.sequencer.do_command(
                    {
                        "clear_box_transform": {
                            "seq": i
                        }
                    }
                )

            except Exception:
                pass