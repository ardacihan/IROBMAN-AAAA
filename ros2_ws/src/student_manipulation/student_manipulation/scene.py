"""MoveIt planning-scene mirroring and attach/detach state.

Mirrors perception objects into the MoveIt world and remembers which objects
are attached to the robot. Shares the planner's client lock so scene updates
never interleave with planning requests.
"""
import math
import time
from copy import deepcopy
from dataclasses import dataclass
from enum import Enum
from functools import partial
from threading import Event, Lock, Thread

import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Vector3
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject,
                             PlanningScene)
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from student_manipulation_msgs.msg import ObjectArray
from student_manipulation_msgs.msg import ObjectEstimate as ObjectEstimateMsg
from student_manipulation_msgs.srv import GetSceneObjects, SetObjectAttachment

from .types import (CUBE_SIZE_M, ROBOT_ATTACH_LINK,
                    ROBOT_TCP_OFFSET_FROM_HAND_M, ROBOT_TOUCH_LINKS)
from .util import _dimensions, _moved, _to_collision_object

SCENE_UPDATE_TIMEOUT_S = 5.0

ASSOCIATION_GATE_M = 0.05
MISSING_AFTER_S = 2.0
LOST_AFTER_S = 30.0
MOVE_EPS_M = 0.02
DROP_EPS_M = 0.02
JUMP_EPS_M = 0.10


class TrackState(Enum):
    TRACKED = 'tracked'
    MISSING = 'missing'
    LOST = 'lost'


@dataclass
class TrackedObject:
    id: str
    label: str
    kind: int
    size: Vector3
    pose: PoseStamped
    first_seen: float
    last_seen: float
    last_moved: float
    seen_count: int = 1
    missed_count: int = 0
    attached: bool = False
    state: TrackState = TrackState.TRACKED
    drop_detected: bool = False
    dirty: bool = False


class ObjectMemory:
    def __init__(self, logger):
        self._logger = logger
        self._lock = Lock()
        self._active: set[tuple[str, str]] = set()
        self.objects: dict[str, TrackedObject] = {}

    def update(self, message) -> None:
        now = time.monotonic()
        with self._lock:
            unmatched = set(self.objects)
            for estimate in message.objects:
                if estimate.kind not in {ObjectArray.CUBE,
                                         ObjectArray.DRAWER}:
                    continue
                track = self._match(estimate, unmatched)
                if track is None:
                    self._create(estimate, now)
                else:
                    self._refresh(track, estimate, now)
                    unmatched.discard(track.id)
            for object_id in unmatched:
                self._miss(self.objects[object_id], now)

    def _match(self, estimate, candidates):
        best = None
        best_distance = ASSOCIATION_GATE_M
        for object_id in candidates:
            candidate = self.objects[object_id]
            if candidate.kind != estimate.kind:
                continue
            if candidate.label != estimate.label:
                continue
            distance = math.dist(
                (candidate.pose.pose.position.x,
                 candidate.pose.pose.position.y,
                 candidate.pose.pose.position.z),
                (estimate.pose.pose.position.x,
                 estimate.pose.pose.position.y,
                 estimate.pose.pose.position.z))
            if distance < best_distance:
                best_distance = distance
                best = candidate
        return best

    def _create(self, estimate, now) -> None:
        object_id = estimate.id
        if object_id in self.objects:
            index = len(self.objects)
            while f'{object_id}_{index}' in self.objects:
                index += 1
            object_id = f'{object_id}_{index}'
        self.objects[object_id] = TrackedObject(
            id=object_id, label=estimate.label, kind=estimate.kind,
            size=estimate.size, pose=estimate.pose,
            first_seen=now, last_seen=now, last_moved=now)

    def _refresh(self, track, estimate, now) -> None:
        previous = track.pose.pose.position
        current = estimate.pose.pose.position
        distance = math.dist(
            (previous.x, previous.y, previous.z),
            (current.x, current.y, current.z))
        if track.state != TrackState.TRACKED:
            track.dirty = True
        if distance > MOVE_EPS_M:
            track.last_moved = now
            if not track.attached:
                track.dirty = True
                if distance > JUMP_EPS_M:
                    self._logger.warning(
                        f'{track.id} moved {distance:.3f} m unexpectedly')
        if track.attached:
            drop = previous.z - current.z
            if drop > DROP_EPS_M and not track.drop_detected:
                track.drop_detected = True
                track.dirty = True
                self._logger.warning(f'{track.id} dropped {drop:.3f} m')
            elif drop < -DROP_EPS_M:
                track.drop_detected = False
        track.label = estimate.label
        track.size = estimate.size
        track.pose = estimate.pose
        track.last_seen = now
        track.seen_count += 1
        track.missed_count = 0
        track.state = TrackState.TRACKED

    def _miss(self, track, now) -> None:
        track.missed_count += 1
        if track.attached:
            return
        age = now - track.last_seen
        if age > LOST_AFTER_S:
            track.state = TrackState.LOST
        elif age > MISSING_AFTER_S:
            track.state = TrackState.MISSING

    def set_attached(self, object_id, attached, pose=None) -> None:
        now = time.monotonic()
        with self._lock:
            track = self.objects.get(object_id)
            if track is None:
                return
            track.attached = attached
            track.drop_detected = False
            track.last_seen = now
            track.state = TrackState.TRACKED
            if pose is not None:
                track.pose = pose
                track.last_moved = now

    def watchdog(self) -> list[str]:
        now = time.monotonic()
        current = {}
        with self._lock:
            for track in self.objects.values():
                age = now - track.last_seen
                if track.attached:
                    if track.drop_detected:
                        current[(track.id, 'dropped')] = f'{track.id} dropped'
                    continue
                if age > LOST_AFTER_S:
                    track.state = TrackState.LOST
                    current[(track.id, 'lost')] = (
                        f'{track.id} lost ({age:.1f} s)')
                elif age > MISSING_AFTER_S:
                    track.state = TrackState.MISSING
                    current[(track.id, 'missing')] = (
                        f'{track.id} missing ({age:.1f} s)')
                else:
                    track.state = TrackState.TRACKED
            alerts = [message for key, message in current.items()
                      if key not in self._active]
            self._active = set(current)
        return alerts

    def snapshot(self) -> dict[str, TrackedObject]:
        with self._lock:
            return deepcopy(self.objects)

    def get(self, object_id):
        with self._lock:
            return deepcopy(self.objects.get(object_id))

    def clear_dirty(self, object_id) -> None:
        with self._lock:
            track = self.objects.get(object_id)
            if track is not None:
                track.dirty = False

    def to_message(self, include_missing=True) -> ObjectArray:
        now = time.monotonic()
        message = ObjectArray()
        with self._lock:
            for track in self.objects.values():
                visible = now - track.last_seen <= MISSING_AFTER_S
                if not include_missing and not visible:
                    continue
                estimate = ObjectEstimateMsg()
                estimate.id = track.id
                estimate.label = track.label
                estimate.pose = deepcopy(track.pose)
                estimate.size = deepcopy(track.size)
                estimate.kind = track.kind
                estimate.confidence = 1.0 if visible else 0.0
                estimate.visible = visible
                estimate.dirty = track.dirty
                message.objects.append(estimate)
        return message


class SceneManager:
    """World mirror plus attach/detach bookkeeping."""

    def __init__(self, logger, client_node, client_lock):
        self._logger = logger
        self._client = client_node.create_client(
            ApplyPlanningScene, '/apply_planning_scene')
        self._client_lock = client_lock
        self._lock = Lock()
        self._sync_done = Event()
        self._sync_done.set()
        self.collision_objects: dict[str, CollisionObject] = {}
        self.attached: set[str] = set()
        # Last pose pushed to MoveIt per world object (jitter filter).
        self._published: dict[str, Pose] = {}
        # Objects whose attach/detach is in flight; the sync must skip them.
        self._transitioning: set[str] = set()
        self.memory = ObjectMemory(logger)

    def wait_for_sync(self) -> None:
        """Block until an in-flight scene update has finished."""
        self._sync_done.wait(SCENE_UPDATE_TIMEOUT_S)

    def sync(self, message: ObjectArray) -> None:
        """Perception signal: mirror object poses into the MoveIt world."""
        self.memory.update(message)
        message = self.memory.to_message()
        if not self._client_lock.acquire(blocking=False):
            return  # planning or a scene update is running; next message
        try:
            if (not self._client.service_is_ready()
                    or not self._sync_done.is_set()):
                return
            scene = PlanningScene()
            scene.is_diff = True
            sent: dict[str, CollisionObject] = {}
            with self._lock:
                frozen = self.attached | self._transitioning
                seen = set()
                for estimate in message.objects:
                    if (estimate.kind not in {ObjectArray.CUBE,
                                              ObjectArray.DRAWER}
                            or estimate.id in frozen):
                        continue
                    seen.add(estimate.id)
                    last = self._published.get(estimate.id)
                    if last is not None and not _moved(last,
                                                       estimate.pose.pose):
                        continue
                    sent[estimate.id] = _to_collision_object(
                        estimate.id, estimate.pose.pose, estimate.pose.header,
                        _dimensions(estimate.size))
                removed = [object_id for object_id in self._published
                           if object_id not in seen]
            scene.world.collision_objects = list(sent.values())
            for object_id in removed:
                stale_object = CollisionObject()
                stale_object.id = object_id
                stale_object.operation = CollisionObject.REMOVE
                scene.world.collision_objects.append(stale_object)
            if not scene.world.collision_objects:
                return

            request = ApplyPlanningScene.Request()
            request.scene = scene
            self._sync_done.clear()
            future = self._client.call_async(request)
            future.add_done_callback(
                partial(self._commit_sync, sent, removed))
        finally:
            self._client_lock.release()

    def _commit_sync(self, sent: dict[str, CollisionObject],
                     removed: list[str], future) -> None:
        """Record a sync as applied only if MoveIt accepted it."""
        try:
            if future.exception() is not None or not future.result().success:
                self._logger.warning('scene sync was not applied; '
                                     'will retry on the next message')
                return
            with self._lock:
                frozen = self.attached | self._transitioning
                for object_id, collision_object in sent.items():
                    if object_id in frozen:
                        continue
                    self.collision_objects[object_id] = collision_object
                    self._published[object_id] = collision_object.pose
                for object_id in removed:
                    self._published.pop(object_id, None)
                    self.collision_objects.pop(object_id, None)
        finally:
            self._sync_done.set()

    def _apply_scene_update(self, scene: PlanningScene) -> bool:
        """Apply a diff from the caller thread and wait for the result."""
        if not self._client_lock.acquire(timeout=SCENE_UPDATE_TIMEOUT_S):
            return False
        try:
            if not self._client.service_is_ready():
                return False
            request = ApplyPlanningScene.Request()
            request.scene = scene
            future = self._client.call_async(request)
        finally:
            self._client_lock.release()
        done = Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(SCENE_UPDATE_TIMEOUT_S):
            future.cancel()
            return False
        if future.exception() is not None:
            return False
        success = future.result().success
        if not success:
            self._logger.warning('MoveIt rejected the planning scene update')
        return success

    def attach(self, object_id: str,
               link_name: str = ROBOT_ATTACH_LINK) -> tuple[bool, str]:
        """Attach the object at the grasp point; the cube sits at the TCP.

        Internal state changes only after MoveIt accepted the update.
        """
        with self._lock:
            if object_id in self.attached:
                return False, f'{object_id} is already attached'
            collision_object = self.collision_objects.get(object_id)
            if collision_object is None:
                return False, f'unknown object {object_id}'
            attached_object = AttachedCollisionObject()
            attached_object.link_name = link_name
            attached_object.touch_links = ROBOT_TOUCH_LINKS
            attached_object.object = deepcopy(collision_object)
            attached_object.object.header.frame_id = link_name
            attached_object.object.pose = Pose()
            # The cube centre is the fingertip point, one finger length along
            # the hand z axis (the tcp frame coincides with the hand frame).
            attached_object.object.pose.position.z = ROBOT_TCP_OFFSET_FROM_HAND_M
            attached_object.object.pose.orientation.w = 1.0
            self._transitioning.add(object_id)

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached_object]
        ok = False
        try:
            ok = self._apply_scene_update(scene)
        finally:
            with self._lock:
                if ok:
                    self.attached.add(object_id)
                    self.memory.set_attached(object_id, True)
                    self._published.pop(object_id, None)
                self._transitioning.discard(object_id)
        return (True, '') if ok else (
            False, 'MoveIt rejected or timed out the attach update')

    def detach(self, object_id: str, world_pose: PoseStamped | None = None,
               link_name: str = ROBOT_ATTACH_LINK) -> tuple[bool, str]:
        """Detach the object and optionally re-add it at ``world_pose``."""
        with self._lock:
            if object_id not in self.attached:
                return False, f'{object_id} is not attached'
            attached_object = AttachedCollisionObject()
            attached_object.link_name = link_name
            attached_object.object.id = object_id
            attached_object.object.operation = CollisionObject.REMOVE

            scene = PlanningScene()
            scene.is_diff = True
            scene.robot_state.is_diff = True
            scene.robot_state.attached_collision_objects = [attached_object]
            placed = None
            if world_pose is not None:
                previous = self.collision_objects.get(object_id)
                dimensions = (list(previous.primitives[0].dimensions)
                              if previous is not None and previous.primitives
                              else [CUBE_SIZE_M] * 3)
                placed = _to_collision_object(
                    object_id, world_pose.pose, world_pose.header, dimensions)
                scene.world.collision_objects = [placed]
            self._transitioning.add(object_id)

        ok = False
        try:
            ok = self._apply_scene_update(scene)
        finally:
            with self._lock:
                if ok:
                    self.attached.discard(object_id)
                    self.memory.set_attached(object_id, False, world_pose)
                    if placed is not None:
                        self.collision_objects[object_id] = placed
                        self._published[object_id] = placed.pose
                    else:
                        # Next perception message re-adds it where it is.
                        self._published.pop(object_id, None)
                self._transitioning.discard(object_id)
        return (True, '') if ok else (
            False, 'MoveIt rejected or timed out the detach update')


class SceneManagerNode(Node):
    def __init__(self):
        super().__init__('scene_manager')
        self.declare_parameter('input_topic', '/objects')
        self._client_lock = Lock()
        self._client_node = Node('scene_manager_clients')
        self._client_executor = SingleThreadedExecutor()
        self._client_executor.add_node(self._client_node)
        self._client_thread = Thread(target=self._spin_clients, daemon=True)
        self._client_thread.start()
        self.scene = SceneManager(self.get_logger(), self._client_node,
                                  self._client_lock)
        self.create_subscription(
            ObjectArray, self.get_parameter('input_topic').value,
            self.scene.sync, 10)
        self.create_service(GetSceneObjects, '/scene/get_objects',
                            self._srv_get_objects)
        self.create_service(SetObjectAttachment, '/set_object_attachment',
                            self._srv_set_object_attachment)
        self.create_timer(1.0, self._watchdog)

    def _spin_clients(self):
        try:
            self._client_executor.spin()
        except ExternalShutdownException:
            pass

    def _srv_get_objects(self, request, response):
        self.scene.wait_for_sync()
        if request.clear_dirty_id:
            self.scene.memory.clear_dirty(request.clear_dirty_id)
        response.success = True
        response.objects = self.scene.memory.to_message(
            request.include_missing)
        return response

    def _srv_set_object_attachment(self, request, response):
        link_name = request.link_name or ROBOT_ATTACH_LINK
        if request.attach:
            ok, reason = self.scene.attach(request.object_id, link_name)
        else:
            world_pose = (request.world_pose
                          if request.world_pose.header.frame_id else None)
            ok, reason = self.scene.detach(
                request.object_id, world_pose, link_name)
        response.success = ok
        response.reason = reason
        return response

    def _watchdog(self):
        for alert in self.scene.memory.watchdog():
            self.get_logger().warning(f'scene watchdog: {alert}')

    def destroy_node(self):
        self._client_executor.shutdown(timeout_sec=1.0)
        self._client_thread.join(timeout=1.0)
        if rclpy.ok():
            self._client_node.destroy_node()
        super().destroy_node()


def main():
    rclpy.init()
    node = SceneManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
