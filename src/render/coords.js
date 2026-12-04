/**
 * Mapping between the 2D physics ground plane and the Three.js world.
 *
 *   physics (x, y, theta)  <->  Three.js position (x, height, -y), rotation.y = theta
 *
 * With this mapping a positive (counter-clockwise) physics heading is a positive rotation
 * about +Y in Three.js, and an object's local +X axis is its "forward" direction.
 */

export function groundToWorld(x, y, height = 0) {
  return { x, y: height, z: -y }
}

export function worldToGround(worldX, worldZ) {
  return { x: worldX, y: -worldZ }
}

/** Places a THREE.Object3D at a physics pose. */
export function applyPose(object3d, pose, height = 0) {
  object3d.position.set(pose.x, height, -pose.y)
  object3d.rotation.set(0, pose.theta, 0)
}
