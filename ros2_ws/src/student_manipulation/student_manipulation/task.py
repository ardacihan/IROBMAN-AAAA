import os
from dataclasses import dataclass, field
from enum import Enum, auto

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter

from .types import ExecutionResult, Grasp, ObjectEstimate, Place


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


def next_state(state: TaskState, ok: bool) -> TaskState:
    if not ok:
        return TaskState.FAILED

    match(state):
        case(TaskState.INIT):
            return TaskState.PERCEIVE
        case(TaskState.PERCEIVE):
            return TaskState.PLAN_TASK
        case(TaskState.PLAN_TASK):
            return TaskState.COMPUTE_GRASP 
        case(TaskState.COMPUTE_GRASP):
            return TaskState.PLAN_PICK 
        case(TaskState.PLAN_PICK):
            return TaskState.EXEC_PICK 
        case(TaskState.EXEC_PICK):
            return TaskState.APPROACH 
        case(TaskState.APPROACH):
            return TaskState.CLOSE_GRIPPER 
        case(TaskState.CLOSE_GRIPPER):
            return TaskState.ATTACH 
        case(TaskState.ATTACH):
            return TaskState.LIFT 
        case(TaskState.LIFT):
            return TaskState.PLAN_PLACE 
        case(TaskState.PLAN_PLACE):
            return TaskState.EXEC_PLACE
        case(TaskState.EXEC_PLACE):
            return TaskState.DESCEND 
        case(TaskState.DESCEND):
            return TaskState.OPEN_GRIPPER
        case(TaskState.OPEN_GRIPPER):
            return TaskState.DETACH 
        case(TaskState.DETACH):
            return TaskState.RETREAT 
        case(TaskState.RETREAT):
            return TaskState.VERIFY
        case(TaskState.VERIFY):
            return TaskState.DONE 


class TaskNode(Node):

    def __init__(self):
        # Simulation time in the simulator container, wall-clock time on the real robot.
        sim = os.environ.get('LAB_MODE', 'sim') == 'sim'
        super().__init__('student_task',
                         parameter_overrides=[Parameter('use_sim_time', value=sim)])
        self.state = TaskState.INIT
        self.plan = TaskPlan()
        self.grasp: Grasp | None = None
        self.place: Place | None = None
        self.objects: list[ObjectEstimate] = []
        self.last_result: ExecutionResult | None = None
        self.create_timer(0.1, self.tick)
        self.get_logger().info('FSM initialized.')

    def tick(self) -> None:
        """Advance the FSM by one non-blocking step."""
        self.get_logger().info(f'[STATE]: {self.state.name}')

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
            
            case(TaskState.COMPUTE_GRASP):
                candidates = self.compute_grasp()

                if candidates:
                    self.grasp = candidates[0]
                    
            case(TaskState.PLAN_PICK):
                self.plan = self.render_plan()
            
            case(TaskState.EXEC_PICK):  

            case(TaskState.APPROACH):

            case(TaskState.CLOSE_GRIPPER):
  
            case(TaskState.ATTACH):
   
            case(TaskState.LIFT):
   
            case(TaskState.PLAN_PLACE):

            case(TaskState.EXEC_PLACE):
   
            case(TaskState.DESCEND):
             
            case(TaskState.OPEN_GRIPPER):
               
            case(TaskState.DETACH):
              
            case(TaskState.RETREAT):
        
            case(TaskState.VERIFY):
              
            case(TaskState.DONE | TaskState.FAILED):
                return

        self.state = next_state(self.state, not Failed)

    def perceive(self) -> list[ObjectEstimate]:
        """Capture one synchronized observation and return object estimates."""

        perceptionResult = []  # TODO: Call perception service and fill this list with ObjectEstimate instances

        return perceptionResult

    def sync_scene(self) -> None:
        """Update the motion-planning scene from ``self.objects``."""




    def render_plan(self) -> TaskPlan:
        """Call ``plan_task`` with the current objects and target slots."""
        return plan_task(self.objects, self.slots, self.already_placed())

    def compute_grasp(self) -> list[Grasp]:
        """Ask motion planning for grasp candidates for the current object."""

        raise NotImplementedError

    def compute_place(self) -> Place:
        """Ask motion planning for the place goal of the current assignment."""
        raise NotImplementedError

    def step_motion(self) -> None:
        """Plan and execute one motion segment, then update ``last_result``."""
        raise NotImplementedError

    def verify(self) -> bool:
        """Check whether the last transfer achieved its goal."""
        raise NotImplementedError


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
