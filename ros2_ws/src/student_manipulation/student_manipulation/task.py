import math
import os
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from enum import Enum, auto

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

from student_manipulation_msgs.msg import GraspPlan
from student_manipulation_msgs.srv import (PlanDropObject, PlanGraspObject,
                                           PlanMoveToPose,
                                           SetObjectAttachment)

from . import execution
from .types import (ExecutionResult, Grasp, ObjectEstimate, ObjectType,
                    Place)


execution.GRIPPER_MOVE_DURATION_S = 1
JOB_TIMEOUT_S = 40.0

class TaskState(Enum):
    """States of one complete cube-placement run."""
    INIT = auto()

    # communicate with perception and plan
    PERCEIVE = auto()
    PLAN_TASK = auto()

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
    TaskState.PLAN_TASK : TaskState.COMPUTE_GRASP,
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
        
        self.state = TaskState.INIT
        self.plan = TaskPlan()

        self._pool = ThreadPoolExecutor(max_workers=1)
        self._job = None
        self._job_started = 0.0

        self.grasp_client = self.create_client(PlanGraspObject, '/plan_grasp_object')
        self.grasp_plans = []
        self._grasp_future = None
        self._grasp_object_id = None

        self.pick_plan: GraspPlan | None = None
        self.pick_approach = None
        self.pick_descend = None

        self.grasp: Grasp | None = None
        self.place: Place | None = None
        self.objects: list[ObjectEstimate] = []
        self.last_result: ExecutionResult | None = None

        self.attach_client = self.create_client(SetObjectAttachment, '/set_object_attachment')
        self._attach_future = None
        self._detach_future = None

        self.move_client = self.create_client(PlanMoveToPose, '/plan_move_to_pose')
        self._lift_future = None
        self._lift_traj = None
        self._retreat_future = None
        self._retreat_traj = None

        self.drop_client = self.create_client(PlanDropObject, '/plan_drop_object')
        self._drop_future = None
        self.place_plan = None

        self.slots: list[Slot] = self.build_slots()
        self.slots_by_id = {s.id: s for s in self.slots}
        self.placed: set[str] = set()

        self.create_timer(0.1, self.tick)
        self.get_logger().info('-----FSM initialized-----')


    def tick(self) -> None:
        """Advance the FSM by one non-blocking step."""
        self.get_logger().info(f'---[STATE]: {self.state.name}---')

        Failed = False

        match(self.state):
            case(TaskState.PERCEIVE):
                self.objects = self.perceive()

                if not self.objects:
                    Failed = True
            
            case TaskState.PLAN_TASK:
                self.plan = self.render_plan()
            
                if self.plan.current() is None:
                    Failed = True
            
            case TaskState.COMPUTE_GRASP:
                candidates = self.compute_grasp()
                if candidates is None:
                    return
                if not candidates:
                    Failed = True

            case TaskState.PLAN_PICK:
                Failed = not self.plan_pick()

            case TaskState.EXEC_PICK:
                ok = self._run(self._pick_sequence)
                if ok is None:
                    return
                Failed = not ok

            case TaskState.APPROACH:
                ok = self._run(execution.execute, self.pick_descend)
                if ok is None:
                    return
                Failed = not ok

            case TaskState.CLOSE_GRIPPER:
                ok = self._run(execution.close_gripper, self.grasp)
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
            case(TaskState.LIFT):
                if self._lift_traj is None:
                    if self._lift_future is None:
                        pre = self.pick_plan.pre_pose          
                        req = PlanMoveToPose.Request()
                        req.position.x = pre.pose.position.x
                        req.position.y = pre.pose.position.y
                        req.position.z = pre.pose.position.z
                        req.orientation = pre.pose.orientation
                        req.cartesian = True
                        self._lift_future = self.move_client.call_async(req)
                        return
                    if not self._lift_future.done():
                        return
                    resp = self._lift_future.result()
                    self._lift_future = None
                    if not resp.success:
                        Failed = True
                    else:
                        self._lift_traj = resp.trajectory
                        return
                else:
                    ok = self._run(execution.execute, self._lift_traj)
                    if ok is None:
                        return
                    self._lift_traj = None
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
                    ok = self._run(execution.execute, self.place_plan.approach_trajectory)
                    if ok is None:
                        return
                    Failed = not ok

            case(TaskState.DESCEND):
                if self.place_plan is None:
                    self.get_logger().error("No plan found.")
                    Failed = True
                else:
                    ok = self._run(execution.execute, self.place_plan.descend_trajectory)
                    if ok is None:
                        return
                    Failed = not ok

            case(TaskState.OPEN_GRIPPER):
                if self.place_plan is None:
                    self.get_logger().error("No plan found.")
                    Failed = True
                else:
                    ok = self._run(execution.set_gripper, self.place_plan.release_opening_m)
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
    
            case(TaskState.RETREAT):
                if self.place_plan is None:
                    self.get_logger().error("No plan found.")
                    Failed = True

                elif self._retreat_traj is None:
                    if self._retreat_future is None:
                        pre = self.place_plan.pre_pose
                        req = PlanMoveToPose.Request()
                        req.position.x = pre.pose.position.x
                        req.position.y = pre.pose.position.y
                        req.position.z = pre.pose.position.z
                        req.orientation = pre.pose.orientation
                        req.cartesian = True
                        self._retreat_future = self.move_client.call_async(req)
                        return
                    if not self._retreat_future.done():
                        return
                    resp = self._retreat_future.result()
                    self._retreat_future = None
                    if not resp.success:
                        self.get_logger().error(f"Retreat failed: {resp.reason}")
                        Failed = True
                    else:
                        self._retreat_traj = resp.trajectory
                        return
                    
                else:
                    ok = self._run(execution.execute, self._retreat_traj)
                    if ok is None:
                        return
                    self._retreat_traj = None
                    Failed = not ok

            case(TaskState.VERIFY):
                if not self.verify():
                    Failed = True
                else:
                    self.finish_transfer()
                    if self.plan.current() is not None:
                        self.state = TaskState.COMPUTE_GRASP   
                        return
                    else:
                        self.get_logger().info("All tasks completed successfully.")
                        self.state = TaskState.DONE
                        return
            case(TaskState.DONE):
                Failed = False
                self.get_logger().info("Task completed successfully.")
                return
            case(TaskState.FAILED):
                Failed = True
                self.logger().error("Task failed. Resetting to INIT state.")
                return

        self.state = next_state(self.state, not Failed)

    def perceive(self) -> list[ObjectEstimate]:
        """Capture one synchronized observation and return object estimates."""

        perceptionResult = []  # TODO: Call perception service and fill this list with ObjectEstimate instances

        return perceptionResult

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

        if self._grasp_future is None:

            if not self.grasp_client.service_is_ready():
                return None

            request = PlanGraspObject.Request()

            request.object_id = obj.id
            request.label = obj.label
            request.pose = obj.pose
            request.size = obj.size

            request.kind = obj.kind.value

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

    def _pick_sequence(self) -> ExecutionResult:
        """Open grasp."""
        res = execution.set_gripper(self.grasp.opening_m)
        if not res.ok:
            return res
        return execution.execute(self.pick_approach)

    def _run(self, fn, *args) -> bool | None:
        """Run fn(*args) in a thread without blocking the tick.
        None = in progress, True = success, False = failure."""
        if self._job is None:
            self._job = self._pool.submit(fn, *args)
            self._job_started = time.monotonic()
            return None

        if not self._job.done():
            if time.monotonic() - self._job_started > JOB_TIMEOUT_S:
                self.get_logger().error("Execution exceeded the time limit.")
                return False
            return None

        job, self._job = self._job, None
        try:
            res = job.result()
        except Exception as exc:
            self.get_logger().error(f"Execution failed with exception: {exc}")
            return False

        self.last_result = res
        if not res.ok:
            self.get_logger().error(f"Execution failed: {res.reason}")
        return res.ok


    def plan_pick(self) -> bool:
        """Picks the first feasible grasp plan and stores it in ``self.pick_plan``."""
        plan = next((p for p in self.grasp_plans if p.feasible), None)
        if plan is None:
            self.get_logger().error("No feasible grasp plan found.")
            return False

        approach = plan.approach_trajectory
        descend = getattr(plan, 'descend_trajectory', None) 

        if not approach.joint_trajectory.points:
            self.get_logger().error("Trajectory to pre-grasp is empty.")
            return False
        if descend is None or not descend.joint_trajectory.points:
            self.get_logger().error("Plan without descent trajectory.")
            return False

        g = plan.grasp
        self.grasp = Grasp(
            object_id=g.object_id, tcp_pose=g.tcp_pose, approach=g.approach,
            pre_offset_m=g.pre_offset_m, opening_m=g.opening_m,
            close_opening_m=g.close_opening_m, attach_link=g.attach_link)
        self.pick_plan = plan
        self.pick_approach = approach
        self.pick_descend = descend

        self.get_logger().info(f"Grasp chosen for {self.grasp.object_id}.")
        return True
    
    def step_motion(self) -> None:
        """Plan and execute one motion segment, then update ``last_result``."""
        if self._job is None:
            self._job = self._pool.submit(execution.execute, trajectory) #TODO: change to service call when implemented
            return None

        if not self._job.done():
            return None

        job, self._job = self._job, None
        res = job.result()
        self.last_result = res           
        if not res.ok:
            self.get_logger().error(f"Motion failed: {res.reason}")
        return res.ok

    def verify(self) -> bool:
        """Check whether the last transfer achieved its goal."""
        assignment = self.plan.current()
        slot = self.slots_by_id[assignment.slot_id]

        cube = next((o for o in self.perceive()
                    if o.id == assignment.object_id), None)
        if cube is None:
            self.get_logger().error(f"{assignment.object_id} was not seen.")
            return False

        p = cube.pose.pose.position
        s = slot.pose.pose.position
        erro_xy = math.hypot(p.x - s.x, p.y - s.y)
        erro_z = abs(p.z - s.z)
        self.get_logger().info(f"Error in slot: xy={erro_xy:.3f} m, z={erro_z:.3f} m")
        return erro_xy < 0.015 and erro_z < 0.01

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
        self.place_plan = None

    def build_slots(self) -> list[Slot]:
        # TODO: Implement the logic to build and return a list of Slot instances based on the task requirements. This could involve reading from a configuration file, defining them programmatically, or any other method suitable for your application.
        return []

def main():
    rclpy.init()
    node = TaskNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()