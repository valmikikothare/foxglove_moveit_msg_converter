import {
  ExtensionContext,
  Immutable,
  MessageEvent,
} from "@foxglove/extension";
import {
  SceneUpdate,
  Time,
  SceneEntityDeletionType,
  SceneEntity,
  Pose,
  Vector3,
} from "@foxglove/schemas";
import { mat4, vec3, quat } from "gl-matrix";

// Helper interfaces for the ROS message structures to ensure type safety.
// These are simplified versions of the full message definitions.
// You might need to add more fields if your PlanningScene messages use them.
type Header = {
  stamp: Time;
  frame_id: string;
};

type ColorRGBA = {
  r: number;
  g: number;
  b: number;
  a: number;
};

type SolidPrimitive = {
  type: number; // BOX=1, SPHERE=2, CYLINDER=3, CONE=4, PLANE=5
  dimensions: number[];
};

type MeshTriangle = {
  vertex_indices: [number, number, number];
};

type Mesh = {
  triangles: MeshTriangle[];
  vertices: Vector3[];
};

type CollisionObject = {
  header: Header;
  pose: Pose;
  id: string;
  type: undefined;
  primitives: SolidPrimitive[];
  primitive_poses: Pose[];
  meshes: Mesh[];
  mesh_poses: Pose[];
  planes: undefined[];
  plane_poses: Pose[];
  subframe_names: string[];
  subframe_poses: Pose[];
  operation: number; // ADD=0, REMOVE=1, APPEND=2, MOVE=3
};

type ObjectColor = {
  id: string;
  color: ColorRGBA;
};

type PlanningSceneWorld = {
  collision_objects: CollisionObject[];
  octomap: undefined;
};

type PlanningScene = {
  name: string;
  robot_state: undefined;
  robot_model_name: string;
  fixed_frame_transforms: undefined;
  allowed_collision_matrix: undefined;
  link_padding: undefined[];
  link_scale: undefined[];
  object_colors: ObjectColor[];
  world: PlanningSceneWorld;
  is_diff: boolean;
};

// Constants for msg definitions
const PRIMITIVE_TYPES = {
  BOX: 1,
  SPHERE: 2,
  CYLINDER: 3,
  CONE: 4, // Note: Foxglove SceneUpdate does not have a native cone primitive.
};

const PRIMITIVE_DIMS = {
  BOX_X: 0,
  BOX_Y: 1,
  BOX_Z: 2,
  SPHERE_RADIUS: 0,
  CYLINDER_HEIGHT: 0,
  CYLINDER_RADIUS: 1,
  CONE_HEIGHT: 0,
  CONE_RADIUS: 1,
};

const COLLISION_OBJECT_OPERATIONS = {
  ADD: 0,
  REMOVE: 1,
  APPEND: 2,
  MOVE: 3,
};

// Default color for objects without a specified color
const DEFAULT_COLOR: ColorRGBA = { r: 0.5, g: 0.5, b: 0.5, a: 1.0 };

function tf_from_pose(pose: Pose): mat4 {
  const t = vec3.fromValues(pose.position.x, pose.position.y, pose.position.z);
  const r = quat.fromValues(
    pose.orientation.x,
    pose.orientation.y,
    pose.orientation.z,
    pose.orientation.w,
  );
  const tf = mat4.create();
  mat4.fromRotationTranslation(tf, r, t);
  return tf;
}

function pose_from_tf(tf: mat4): Pose {
  const t = vec3.create();
  const r = quat.create();
  const s = vec3.create();
  mat4.decompose(r, t, s, tf);
  const pose: Pose = {
    position: { x: t[0], y: t[1], z: t[2] },
    orientation: { x: r[0], y: r[1], z: r[2], w: r[3] },
  };
  return pose;
}

function matmul(a: mat4, b: mat4): mat4 {
  const c = mat4.create();
  mat4.multiply(c, a, b);
  return c;
}

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerMessageConverter({
    type: "schema",
    fromSchemaName: "moveit_msgs/msg/PlanningScene",
    toSchemaName: "foxglove.SceneUpdate",
    converter: (
      msg: PlanningScene,
      event: Immutable<MessageEvent<PlanningScene>>,
    ): SceneUpdate => {
      const sceneUpdate: SceneUpdate = {
        deletions: [],
        entities: [],
      };

      // If the message is NOT a differential update, it represents the entire
      // current scene. We should clear all previously rendered entities.
      if (!msg.is_diff) {
        sceneUpdate.deletions.push({
          timestamp: event.receiveTime,
          type: SceneEntityDeletionType.ALL,
          id: "",
        });
      }

      // Create a map for quick color lookups
      const colorMap = new Map<string, ColorRGBA>();
      for (const objColor of msg.object_colors) {
        colorMap.set(objColor.id, objColor.color);
      }

      // Process each collision object in the message
      for (const co of msg.world.collision_objects) {
        // If the operation is REMOVE, add the object's ID to the deletions list
        // and skip further processing for this object.
        if (co.operation === COLLISION_OBJECT_OPERATIONS.REMOVE) {
          sceneUpdate.deletions.push({
            timestamp: event.receiveTime,
            type: SceneEntityDeletionType.MATCHING_ID,
            id: co.id,
          });
          continue;
        }

        // For ADD, APPEND, or MOVE, we create or update a scene entity.
        const entityColor = colorMap.get(co.id) ?? DEFAULT_COLOR;
        const entity: SceneEntity = {
          timestamp: co.header.stamp,
          frame_id: co.header.frame_id,
          id: co.id,
          lifetime: { sec: 0, nsec: 0 }, // Persist indefinitely
          frame_locked: true,
          arrows: [],
          cubes: [],
          spheres: [],
          cylinders: [],
          lines: [],
          triangles: [],
          texts: [],
          models: [],
          metadata: [],
        };

        // Convert primitives (boxes, spheres, cylinders)
        const frame_tf = tf_from_pose(co.pose);
        co.primitives.forEach((primitive, i) => {
          const old_tf = tf_from_pose(co.primitive_poses[i]!);
          const new_tf = matmul(frame_tf, old_tf);
          const new_pose = pose_from_tf(new_tf);

          switch (primitive.type) {
            case PRIMITIVE_TYPES.BOX:
              entity.cubes.push({
                pose: new_pose,
                size: {
                  x: primitive.dimensions[PRIMITIVE_DIMS.BOX_X]!,
                  y: primitive.dimensions[PRIMITIVE_DIMS.BOX_Y]!,
                  z: primitive.dimensions[PRIMITIVE_DIMS.BOX_Z]!,
                },
                color: entityColor,
              });
              break;
            case PRIMITIVE_TYPES.SPHERE: {
              const radius =
                primitive.dimensions[PRIMITIVE_DIMS.SPHERE_RADIUS]!;
              entity.spheres.push({
                pose: new_pose,
                size: { x: radius * 2, y: radius * 2, z: radius * 2 }, // size is diameter
                color: entityColor,
              });
              break;
            }
            case PRIMITIVE_TYPES.CYLINDER: {
              const height =
                primitive.dimensions[PRIMITIVE_DIMS.CYLINDER_HEIGHT]!;
              const cylRadius =
                primitive.dimensions[PRIMITIVE_DIMS.CYLINDER_RADIUS]!;
              entity.cylinders.push({
                pose: new_pose,
                size: { x: cylRadius * 2, y: cylRadius * 2, z: height }, // size is diameter, height
                color: entityColor,
                bottom_scale: 1,
                top_scale: 1,
              });
              break;
            }
            // Cones are not natively supported in SceneUpdate primitives.
            // They would need to be converted to meshes for visualization.
          }
        });

        // Convert meshes
        co.meshes.forEach((mesh, i) => {
          const old_tf = tf_from_pose(co.mesh_poses[i]!);
          const new_tf = matmul(frame_tf, old_tf);
          const new_pose = pose_from_tf(new_tf);

          const indices = mesh.triangles.flatMap((tri) => tri.vertex_indices);
          entity.triangles.push({
            pose: new_pose,
            points: mesh.vertices,
            indices,
            colors: [], // Use a single color for the whole mesh
            color: entityColor,
          });
        });

        // Only add the entity to the update if it contains something to draw
        if (
          entity.cubes.length > 0 ||
          entity.spheres.length > 0 ||
          entity.cylinders.length > 0 ||
          entity.triangles.length > 0
        ) {
          sceneUpdate.entities.push(entity);
        }
      }

      return sceneUpdate;
    },
  });
}
