import math
import os
import time
from dataclasses import dataclass, field
from enum import Enum, auto

import rclpy
import tf2_geometry_msgs
import tf2_ros
from geometry_msgs.msg import PoseStamped, Quaternion
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time

from student_manipulation_msgs.srv import (ExecutePlannedTrajectory,
                                           GetSceneObjects, PlanDropObject,
                                           PlanGraspObject, PlanMoveToPose,
                                           SetGripper, SetObjectAttachment)
from student_manipulation_msgs.msg import GraspPlan, ObjectArray

from .types import (ExecutionResult, Grasp, ObjectEstimate,
                    ObjectType, Place, GRASP_OPENING_M)
from .util import _quaternion_product

import yaml
from ament_index_python.packages import get_package_share_directory

STRUCTURE_ORIGIN = (0.45, 0.25, 0.8)

JOB_TIMEOUT_S = 40.0
MAX_SWEEPS = 2
SWEEP_OFFSETS = ((-0.30, -0.4), (0.0, 0.0), (0.30, 0.4), (0.0, 0.0))

KIND_TO_MSG = {
    ObjectType.CUBE: ObjectArray.CUBE,
    ObjectType.DRAWER: ObjectArray.DRAWER,
    ObjectType.TABLE: ObjectArray.TABLE,
}

KIND_FROM_MSG = {value: key for key, value in KIND_TO_MSG.items()}

class TaskState(Enum):
    """States of one complete cube-placement run."""
    INIT = auto()

    # communicate with perception and plan
    PERCEIVE = auto()
    SWEEP = auto()
    PLAN_TASK = auto()
    CHECK_TARGET = auto()

    # approach and pick 
    COMPUTE_GRASP = auto()
    PLAN_PICK = auto()
    EXEC_PICK = auto()
    APPROACH = auto()
    CLOSE_GRIPPER = auto()
    ATTACH = auto()

    # place block on planned position
    LIFT = auto()
    PLAN_PLACE = auto()
    EXEC_PLACE = auto()
    DESCEND = auto()
    OPEN_GRIPPER = auto()
    DETACH = auto()
    RETREAT = auto()
    
    # verify result of the transfer
    VERIFY = auto()
    DONE = auto()
    FAILED = auto()

@dataclass
class Slot:
    """One target cube position, with a stable id."""
    id: str                    # e.g. "tower_a_bottom"
    label: str                 # colour expected in this slot, e.g. "red"
    pose: PoseStamped          # desired cube centre in world
    level: int = 0             # 0 = bottom of a tower


@dataclass
class Assignment:
    object_id: str             # ObjectEstimate.id to pick
    slot_id: str               # Slot.id to fill


@dataclass
class TaskPlan:
    assignments: list[Assignment] = field(default_factory=list)
    next_index: int = 0

    def current(self) -> Assignment | None:
        """Return the transfer currently being executed, if any."""
        if self.next_index >= len(self.assignments):
            return None
        return self.assignments[self.next_index]

    def advance(self) -> None:
        """Mark the current transfer as complete."""
        self.next_index += 1


def plan_task(objects: list[ObjectEstimate], slots: list[Slot],
              placed: frozenset[str] = frozenset()) -> TaskPlan:

    new_plan = TaskPlan()
    used_cubes = set(placed)
    cubes = [obj for obj in objects if obj.kind == ObjectType.CUBE]

    for slot in sorted(slots, key=lambda s: s.level):
        if slot.id in placed:   
            continue

        candidates = [cube for cube in cubes if cube.label == slot.label and cube.id not in used_cubes]
        
        if not candidates:
            continue   

        sx = slot.pose.pose.position.x
        sy = slot.pose.pose.position.y
        best = min(candidates, key=lambda o: math.hypot(
            o.pose.pose.position.x - sx,
            o.pose.pose.position.y - sy))

        new_plan.assignments.append(Assignment(best.id, slot.id))
        used_cubes.add(best.id)      

    return new_plan

transitions = {
    TaskState.INIT : TaskState.PERCEIVE, 
    TaskState.PERCEIVE : TaskState.PLAN_TASK,
    TaskState.SWEEP : TaskState.PERCEIVE,
    TaskState.PLAN_TASK : TaskState.CHECK_TARGET,
    TaskState.CHECK_TARGET : TaskState.COMPUTE_GRASP,
    TaskState.COMPUTE_GRASP : TaskState.PLAN_PICK,
    TaskState.PLAN_PICK : TaskState.EXEC_PICK,
    TaskState.EXEC_PICK : TaskState.APPROACH,
    TaskState.APPROACH : TaskState.CLOSE_GRIPPER,
    TaskState.CLOSE_GRIPPER : TaskState.ATTACH,
    TaskState.ATTACH : TaskState.LIFT,
    TaskState.LIFT : TaskState.PLAN_PLACE,
    TaskState.PLAN_PLACE : TaskState.EXEC_PLACE,
    TaskState.EXEC_PLACE : TaskState.DESCEND,
    TaskState.DESCEND : TaskState.OPEN_GRIPPER,
    TaskState.OPEN_GRIPPER : TaskState.DETACH,
    TaskState.DETACH : TaskState.RETREAT,
    TaskState.RETREAT : TaskState.VERIFY,
    TaskState.VERIFY : TaskState.DONE,
}

def next_state(state: TaskState, ok: bool) -> TaskState:
    if not ok:
        return TaskState.FAILED #TODO: refine fail treatment
    
    return transitions[state]

class TaskNode(Node):

    def __init__(self):
        sim = os.environ.get('LAB_MODE', 'sim') == 'sim'
        super().__init__('student_task',
                         parameter_overrides=[Parameter('use_sim_time', value=sim)])

        self._perceive_t0 = None
        self._scene_future = None
        self._clear_future = None
        self._sweep_poses = []
        self._sweep_index = 0
        self._sweep_attempts = 0
        self._sweep_next = TaskState.PERCEIVE
        self._sweep_reference = None

        self.state = TaskState.INIT
        self.plan = TaskPlan()

        self.grasp_client = self.create_client(PlanGraspObject, '/plan_grasp_object')
        self.grasp_plans = []
        self._grasp_future = None
        self._grasp_object_id = None

        self.pick_plan: GraspPlan | None = None
        self.pick_approach = None
        self.pick_descend = None
        self.pick_retreat = None

        self.grasp: Grasp | None = None
        self.place: Place | None = None
        self.objects: list[ObjectEstimate] = []
        self.last_result: ExecutionResult | None = None

        self.attach_client = self.create_client(SetObjectAttachment, '/set_object_attachment')
        self._attach_future = None
        self._detach_future = None

        self.move_client = self.create_client(PlanMoveToPose, '/plan_move_to_pose')
        self._mv_future = None
        self._mv_traj = None

        self.drop_client = self.create_client(PlanDropObject, '/plan_drop_object')
        self._drop_future = None
        self.place_plan = None

        self.execute_client = self.create_client(
            ExecutePlannedTrajectory, '/execute_planned_trajectory')
        self.gripper_client = self.create_client(SetGripper, '/set_gripper')
        self.scene_client = self.create_client(
            GetSceneObjects, '/scene/get_objects')
        self._pending = {}
        self._pending_started = {}

        self.slots: list[Slot] = self.build_slots()
        self.slots_by_id = {s.id: s for s in self.slots}
        self.placed: set[str] = set()

        self._gripper_ready = False

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_timer(0.02, self.tick)
        self.get_logger().info('-----FSM initialized-----')


    def tick(self) -> None:
        """Advance the FSM by one non-blocking step."""
    
        Failed = False

        match(self.state):
            case(TaskState.PERCEIVE):
                objects = self.fetch_objects()
                if objects is None or not objects:
                    if self._perceive_t0 is None:
                        self._perceive_t0 = time.monotonic()
                    if time.monotonic() - self._perceive_t0 < 5.0:
                        return
                    self._perceive_t0 = None
                    if (self._sweep_attempts < MAX_SWEEPS
                            and self.begin_sweep(TaskState.PERCEIVE)):
                        self._sweep_attempts += 1
                        self.get_logger().warning(
                            "No objects detected; sweeping.")
                        self.state = TaskState.SWEEP
                        return
                    self.get_logger().error("No object detections.")
                    Failed = True
                else:
                    self._perceive_t0 = None
                    self._sweep_attempts = 0

            case(TaskState.SWEEP):
                result = self.sweep_step()
                if result is None:
                    return
                if not result:
                    self.get_logger().warning("Sweep motion failed.")
                self.state = self._sweep_next
                self.get_logger().info(f'---[STATE]: {self.state}---')
                return

            case TaskState.PLAN_TASK:
                self.plan = self.render_plan()
            
                if self.plan.current() is None:
                    Failed = True

            case(TaskState.CHECK_TARGET):
                objects = self.fetch_objects()
                if objects is None:
                    return
                assignment = self.plan.current()
                target = next(
                    (o for o in objects if o.id == assignment.object_id),
                    None) if assignment is not None else None
                if target is not None:
                    if target.visible:
                        self.get_logger().info(
                            f"{target.id} confirmed before grasp.")
                    else:
                        self.get_logger().warning(
                            f"{target.id} not seen; using saved pose.")
                    if target.dirty:
                        self.get_logger().warning(
                            f"{target.id} moved since last check.")
                        self.clear_dirty(target.id)
                        target.dirty = False

            case TaskState.COMPUTE_GRASP:
                if not self._gripper_ready:
                    ok = self._service_step(
                        'gripper', self.gripper_client,
                        self._gripper_request(GRASP_OPENING_M))
                    if ok is None:
                        return
                    if ok:
                        self._gripper_ready = True
                        return
                    Failed = True
                else:
                    candidates = self.compute_grasp()
                    if candidates is None:
                        return
                    if not candidates:
                        Failed = True

            case TaskState.PLAN_PICK:
                Failed = not self.plan_pick()

            case TaskState.EXEC_PICK:
                ok = self._service_step(
                    'execute', self.execute_client,
                    self._trajectory_request(self.pick_approach))
                if ok is None:
                    return
                Failed = not ok

            case TaskState.APPROACH:
                ok = self._service_step(
                    'execute', self.execute_client,
                    self._trajectory_request(self.pick_descend))
                if ok is None:
                    return
                Failed = not ok

            case TaskState.CLOSE_GRIPPER:
                ok = self._service_step(
                    'gripper', self.gripper_client,
                    self._gripper_request(self.grasp.close_opening_m))
                if ok is None:
                    return
                Failed = not ok
            case(TaskState.ATTACH):
                if self._attach_future is None:
                    req = SetObjectAttachment.Request()
                    req.object_id = self.grasp.object_id
                    req.link_name = self.grasp.attach_link
                    req.attach = True
                    self._attach_future = self.attach_client.call_async(req)
                    return
                if not self._attach_future.done():
                    return
                Failed = not self._attach_future.result().success
                self._attach_future = None
            case TaskState.LIFT:
                ok = self._service_step(
                    'execute', self.execute_client,
                    self._trajectory_request(self.pick_retreat))
                if ok is None:
                    return
                Failed = not ok

            case(TaskState.PLAN_PLACE):
                if self._drop_future is None:
                    if not self.drop_client.service_is_ready():
                        return
                    assignment = self.plan.current()
                    slot = self.slots_by_id[assignment.slot_id]

                    req = PlanDropObject.Request()
                    req.grasp = self.pick_plan.grasp      
                    req.slot_id = slot.id
                    req.slot_pose = slot.pose             
                    self._drop_future = self.drop_client.call_async(req)
                    return

                if not self._drop_future.done():
                    return

                resp = self._drop_future.result()
                self._drop_future = None

                if not resp.success:
                    self.get_logger().error(f"PLAN_PLACE failed: {resp.reason}")
                    Failed = True
                else:
                    self.place_plan = resp

            case(TaskState.EXEC_PLACE):
                if self.place_plan is None:
                    self.get_logger().error("No plan found.")
                    Failed = True
                else:
                    ok = self._service_step(
                        'execute', self.execute_client,
                        self._trajectory_request(
                            self.place_plan.approach_trajectory))
                    if ok is None:
                        return
                    Failed = not ok

            case TaskState.DESCEND:
                ok = self._service_step(
                    'execute', self.execute_client,
                    self._trajectory_request(
                        self.place_plan.descend_trajectory))
                if ok is None:
                    return
                Failed = not ok

            case(TaskState.OPEN_GRIPPER):
                if self.place_plan is None:
                    self.get_logger().error("No plan found.")
                    Failed = True
                else:
                    ok = self._service_step(
                        'gripper', self.gripper_client,
                        self._gripper_request(
                            self.place_plan.release_opening_m))
                    if ok is None:
                        return
                    Failed = not ok

            case(TaskState.DETACH):
                if self._detach_future is None:
                    slot = self.slots_by_id[self.plan.current().slot_id]
                    req = SetObjectAttachment.Request()
                    req.object_id = self.grasp.object_id
                    req.link_name = self.grasp.attach_link
                    req.attach = False
                    req.world_pose = slot.pose
                    self._detach_future = self.attach_client.call_async(req)
                    return
                if not self._detach_future.done():
                    return
                Failed = not self._detach_future.result().success
                self._detach_future = None
    
            case TaskState.RETREAT:
                ok = self._service_step(
                    'execute', self.execute_client,
                    self._trajectory_request(
                        self.place_plan.retreat_trajectory))
                if ok is None:
                    return
                Failed = not ok

            case(TaskState.VERIFY):
                result = self.verify()
                if result is None:
                    return
                if not result:
                    Failed = True
                else:
                    self.finish_transfer()
                    if self.plan.current() is not None:
                        self.state = TaskState.CHECK_TARGET
                        return
                    else:
                        self.get_logger().info("All tasks completed successfully.")
                        self.state = TaskState.DONE
                        return
            case(TaskState.DONE | TaskState.FAILED):    
                return

        self.state = next_state(self.state, not Failed)
        
        self.get_logger().info(f'---[STATE]: {self.state}---')

    def _to_objects(self, message) -> list[ObjectEstimate]:
        return [
            ObjectEstimate(
                id=item.id, label=item.label, pose=item.pose,
                size=item.size,
                kind=KIND_FROM_MSG.get(item.kind, ObjectType.CUBE),
                confidence=item.confidence, visible=item.visible,
                dirty=item.dirty)
            for item in message.objects
        ]

    def fetch_objects(self) -> list[ObjectEstimate] | None:
        if self._scene_future is None:
            if not self.scene_client.service_is_ready():
                return None
            request = GetSceneObjects.Request()
            request.include_missing = True
            self._scene_future = self.scene_client.call_async(request)
            return None
        if not self._scene_future.done():
            return None
        future = self._scene_future
        self._scene_future = None
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(f'GetSceneObjects failed: {exc}')
            return None
        if not response.success:
            return None
        self.objects = self._to_objects(response.objects)
        return list(self.objects)

    def clear_dirty(self, object_id: str) -> None:
        if self._clear_future is not None:
            return
        if not self.scene_client.service_is_ready():
            return
        request = GetSceneObjects.Request()
        request.include_missing = True
        request.clear_dirty_id = object_id
        future = self.scene_client.call_async(request)
        self._clear_future = future
        future.add_done_callback(self._clear_done)

    def _clear_done(self, future) -> None:
        self._clear_future = None

    def render_plan(self) -> TaskPlan:
        """Call ``plan_task`` with the current objects and target slots."""
        return plan_task(self.objects, self.slots, self.already_placed())

    def compute_grasp(self) -> list[Grasp]:
        """Ask motion planning for grasp candidates for the current object."""
        self.grasp_plans = []
        assignment = self.plan.current()

        if assignment is None:
            self.get_logger().error("No current assignment.")
            return []

        obj = next(
            (o for o in self.objects
            if o.id == assignment.object_id),
            None
        )

        if obj is None:
            self.get_logger().error(
                f"Object {assignment.object_id} not found."
            )
            return []

        if obj.dirty:
            self.get_logger().warning(
                f"{obj.id} moved since last plan; re-planning.")
            self.clear_dirty(obj.id)
            obj.dirty = False

        if self._grasp_future is None:

            if not self.grasp_client.service_is_ready():
                return None

            request = PlanGraspObject.Request()

            request.object_id = obj.id
            request.label = obj.label
            request.pose = obj.pose
            request.size = obj.size

            request.kind = KIND_TO_MSG[obj.kind]

            self._grasp_future = self.grasp_client.call_async(request)
            self._grasp_object_id = obj.id

            return None

        if not self._grasp_future.done():
            return None

        future = self._grasp_future
        self._grasp_future = None
        self._grasp_object_id = None

        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(
                f"Call to grasp service failed; Error: {exc}"
            )
            return []

        if not response.success:
            self.get_logger().warning(
                f"Call to grasp service failed; Reason: {response.reason}"
            )
            return []


        self.grasp_plans = [p for p in response.plans if p.feasible]
        
        candidates = [
            Grasp(
                object_id=p.grasp.object_id,
                tcp_pose=p.grasp.tcp_pose,
                approach=p.grasp.approach,
                pre_offset_m=p.grasp.pre_offset_m,
                opening_m=p.grasp.opening_m,
                close_opening_m=p.grasp.close_opening_m,
                attach_link=p.grasp.attach_link
        )
            for p in self.grasp_plans
        ]

        self.get_logger().info(
            f"Found {len(candidates)} feasible grasps "
            f"for {obj.id}."
        )

        return candidates

    def _trajectory_request(self, trajectory) -> ExecutePlannedTrajectory.Request:
        request = ExecutePlannedTrajectory.Request()
        request.trajectory = trajectory
        return request

    def _gripper_request(self, opening_m: float) -> SetGripper.Request:
        request = SetGripper.Request()
        request.opening_m = opening_m
        return request

    def _service_step(self, key, client, request) -> bool | None:
        future = self._pending.get(key)
        if future is None:
            if not client.service_is_ready():
                return None
            self._pending[key] = client.call_async(request)
            self._pending_started[key] = time.monotonic()
            return None

        if not future.done():
            if time.monotonic() - self._pending_started[key] > JOB_TIMEOUT_S:
                future.cancel()
                self._pending.pop(key, None)
                self._pending_started.pop(key, None)
                self.get_logger().error(f"{key} service exceeded the time limit.")
                return False
            return None

        future = self._pending.pop(key)
        self._pending_started.pop(key, None)
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(f"{key} service failed: {exc}")
            return False

        if not response.success:
            self.get_logger().error(f"{key} failed: {response.reason}")
            return False
        return True

    def plan_pick(self) -> bool:
        if not self.grasp_plans:
            self.get_logger().error("No feasible grasp plan found.")
            return False
        plan = self.grasp_plans[0]        
        if not plan.approach_trajectory.joint_trajectory.points:
            self.get_logger().error("Trajectory to pre-grasp is empty.")
            return False

        g = plan.grasp
        self.grasp = Grasp(
            object_id=g.object_id, tcp_pose=g.tcp_pose, approach=g.approach,
            pre_offset_m=g.pre_offset_m, opening_m=g.opening_m,
            close_opening_m=g.close_opening_m, attach_link=g.attach_link)
        self.pick_plan = plan
        self.pick_approach = plan.approach_trajectory
        self.pick_descend = plan.descend_trajectory
        self.pick_retreat = plan.retreat_trajectory
        return True

    def verify(self) -> bool | None:
        """Check whether the last transfer achieved its goal."""
        assignment = self.plan.current()
        slot = self.slots_by_id[assignment.slot_id]

        objects = self.fetch_objects()
        if objects is None or not objects:
            return None

        target = slot.pose.pose.position
        best_xy = None
        best_z = None
        best_dist = None
        for cube in self.objects:
            pose = PoseStamped()
            pose.header.frame_id = cube.pose.header.frame_id
            pose.header.stamp = Time().to_msg()
            pose.pose = cube.pose.pose
            try:
                world = self.tf_buffer.transform(
                    pose, slot.pose.header.frame_id,
                    timeout=Duration(seconds=1.0))
            except Exception as exc:
                self.get_logger().warning(f"verify transform failed: {exc}")
                continue
            p = world.pose.position
            xy = math.hypot(p.x - target.x, p.y - target.y)
            dist = math.hypot(xy, p.z - target.z)
            if best_dist is None or dist < best_dist:
                best_dist = dist
                best_xy = xy
                best_z = abs(p.z - target.z)

        if best_xy is None:
            self.get_logger().error("No object detections.")
            return False

        self.get_logger().info(
            f"Error in slot: xy={best_xy:.3f} m, z={best_z:.3f} m")
        return best_xy < 0.015 and best_z < 0.01

    def already_placed(self) -> frozenset[str]:
        return frozenset(self.placed)

    def finish_transfer(self) -> None:
        """Clear the transfer state."""
        self.placed.add(self.plan.current().slot_id)  
        self.plan.advance()
        self.grasp = None
        self.grasp_plans = []
        self.pick_plan = None
        self.pick_approach = None
        self.pick_descend = None
        self.pick_retreat = None
        self.place_plan = None

    def build_slots(self) -> list[Slot]:
        """A slot per object is a target position for a cube, with a stable id and colour label."""
        path = os.path.join(get_package_share_directory('franka_sim_bringup'),
                            'config', 'cubes_target.yaml')
        with open(path) as f:
            data = yaml.safe_load(f)

        size = float(data['cube_size'])
        ox, oy, oz = STRUCTURE_ORIGIN
        slots = []
        for i, block in enumerate(data['blocks']):
            cx, cy, cz = block['center']
            pose = PoseStamped()
            pose.header.frame_id = 'world'
            pose.pose.position.x = ox + cx
            pose.pose.position.y = oy + cy
            pose.pose.position.z = oz + cz      
            pose.pose.orientation.w = 1.0
            level = round((cz - size / 2) / size)   
            slots.append(Slot(id=f'slot_{i}', label=block['color'],
                            pose=pose, level=level))
        return slots

    def move_line(self, pose, disable_joint_fallback=False,
                  cartesian=True) -> bool | None:
        """Plan and execute a straight-line motion to ``pose``.
        Return None if still in progress, True if successful, False if failed."""
        if self._mv_traj is None:
            if self._mv_future is None:
                if not self.move_client.service_is_ready():
                    return None
                req = PlanMoveToPose.Request()
                req.position.x = pose.pose.position.x
                req.position.y = pose.pose.position.y
                req.position.z = pose.pose.position.z
                req.orientation = pose.pose.orientation
                req.cartesian = cartesian
                req.disable_joint_fallback = disable_joint_fallback
                self._mv_future = self.move_client.call_async(req)
                return None
            if not self._mv_future.done():
                return None
            resp = self._mv_future.result()
            self._mv_future = None
            if not resp.success:
                self.get_logger().error(f"Planning failed: {resp.reason}")
                return False
            self._mv_traj = resp.trajectory
            return None

        ok = self._service_step(
            'execute', self.execute_client,
            self._trajectory_request(self._mv_traj))
        if ok is None:
            return None
        self._mv_traj = None
        return ok

    def begin_sweep(self, next_state) -> bool:
        self._sweep_poses = self.build_sweep_poses()
        self._sweep_index = 0
        self._sweep_next = next_state
        return bool(self._sweep_poses)

    def sweep_step(self) -> bool | None:
        if self._sweep_index >= len(self._sweep_poses):
            return True
        ok = self.move_line(self._sweep_poses[self._sweep_index],
                            cartesian=False)
        if ok is None:
            return None
        if not ok:
            return False
        self._sweep_index += 1
        return None

    def build_sweep_poses(self) -> list[PoseStamped]:
        if self._sweep_reference is None:
            try:
                transform = self.tf_buffer.lookup_transform(
                    'world', 'fr3_hand_tcp', Time())
            except Exception as exc:
                self.get_logger().warning(f"Sweep transform failed: {exc}")
                return []
            self._sweep_reference = (
                transform.transform.translation,
                transform.transform.rotation)
        translation, orientation = self._sweep_reference
        poses = []
        for lateral, twist in SWEEP_OFFSETS:
            yaw = Quaternion(x=0.0, y=0.0,
                             z=math.sin(twist / 2.0),
                             w=math.cos(twist / 2.0))
            pose = PoseStamped()
            pose.header.frame_id = 'world'
            pose.pose.position.x = translation.x
            pose.pose.position.y = translation.y + lateral
            pose.pose.position.z = translation.z
            pose.pose.orientation = _quaternion_product(yaw, orientation)
            poses.append(pose)
        return poses

def main():
    rclpy.init()
    node = TaskNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
