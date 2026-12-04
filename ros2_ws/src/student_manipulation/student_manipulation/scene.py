"""MoveIt planning-scene mirroring and attach/detach state.

Mirrors perception objects into the MoveIt world and remembers which objects
are attached to the robot. Shares the planner's client lock so scene updates
never interleave with planning requests.
"""
from copy import deepcopy
from functools import partial
from threading import Event, Lock

from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject,
                             PlanningScene)
from moveit_msgs.srv import ApplyPlanningScene
from student_manipulation_msgs.msg import ObjectArray

from .types import (CUBE_SIZE_M, ROBOT_ATTACH_LINK,
                    ROBOT_TCP_OFFSET_FROM_HAND_M, ROBOT_TOUCH_LINKS)
from .util import _dimensions, _moved, _to_collision_object

SCENE_UPDATE_TIMEOUT_S = 5.0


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

    def wait_for_sync(self) -> None:
        """Block until an in-flight scene update has finished."""
        self._sync_done.wait(SCENE_UPDATE_TIMEOUT_S)

    def sync(self, message: ObjectArray) -> None:
        """Perception signal: mirror object poses into the MoveIt world."""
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
                    if placed is not None:
                        self.collision_objects[object_id] = placed
                        self._published[object_id] = placed.pose
                    else:
                        # Next perception message re-adds it where it is.
                        self._published.pop(object_id, None)
                self._transitioning.discard(object_id)
        return (True, '') if ok else (
            False, 'MoveIt rejected or timed out the detach update')
