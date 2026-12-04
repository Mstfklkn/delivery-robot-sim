/**
 * Differential-drive kinematics (pure functions, no Three.js dependency).
 *
 * Pose convention: { x, y, theta } in metres/radians on the ground plane, theta measured
 * counter-clockwise from +x. The pose refers to the midpoint of the drive axle, which is
 * the robot's centre of rotation.
 *
 *   v     = (vRight + vLeft) / 2          linear velocity   (m/s)
 *   omega = (vRight - vLeft) / wheelBase  angular velocity  (rad/s, CCW positive)
 *
 * Wheel velocities are wheel *surface* speeds (m/s), i.e. wheelRadius * wheelAngularSpeed.
 */

function assertFinite(name, value) {
  if (typeof value !== 'number' || !Number.isFinite(value)) {
    throw new Error(`${name} must be a finite number (got ${String(value)})`)
  }
}

/** Wraps an angle into the interval (-PI, PI]. */
export function normalizeAngle(angle) {
  const twoPi = 2 * Math.PI
  const wrapped = angle - twoPi * Math.floor((angle + Math.PI) / twoPi)
  // floor-based wrap yields [-PI, PI); map -PI to +PI to get (-PI, PI]
  return wrapped <= -Math.PI ? wrapped + twoPi : wrapped
}

/** Converts left/right wheel surface speeds into body linear and angular velocity. */
export function computeBodyVelocity(vLeft, vRight, wheelBase) {
  assertFinite('vLeft', vLeft)
  assertFinite('vRight', vRight)
  if (!Number.isFinite(wheelBase) || wheelBase <= 0) {
    throw new Error(`wheelBase must be a positive number (got ${String(wheelBase)})`)
  }
  return {
    v: (vRight + vLeft) / 2,
    omega: (vRight - vLeft) / wheelBase,
  }
}

/**
 * Integrates a pose over dt assuming constant v and omega during the step.
 * Uses the exact circular-arc solution, so the result does not depend on how a time
 * interval is subdivided (only on the velocity profile).
 * @returns {{x:number, y:number, theta:number}} a new pose object
 */
export function integratePose(pose, v, omega, dt) {
  if (!Number.isFinite(dt) || dt < 0) throw new Error(`dt must be a non-negative number (got ${String(dt)})`)
  assertFinite('v', v)
  assertFinite('omega', omega)

  const { x, y, theta } = pose
  const dTheta = omega * dt

  // Straight-line limit: avoids dividing by ~0 and is accurate to O(dTheta^2)
  if (Math.abs(dTheta) < 1e-9) {
    const midTheta = theta + dTheta / 2
    return {
      x: x + v * dt * Math.cos(midTheta),
      y: y + v * dt * Math.sin(midTheta),
      theta: normalizeAngle(theta + dTheta),
    }
  }

  const radius = v / omega
  const nextTheta = theta + dTheta
  return {
    x: x + radius * (Math.sin(nextTheta) - Math.sin(theta)),
    y: y - radius * (Math.cos(nextTheta) - Math.cos(theta)),
    theta: normalizeAngle(nextTheta),
  }
}

/** Moves `current` toward `target` by at most `maxDelta` (>= 0). */
export function rampToward(current, target, maxDelta) {
  const diff = target - current
  if (Math.abs(diff) <= maxDelta) return target
  return current + Math.sign(diff) * maxDelta
}

/**
 * One differential-drive step: wheel speeds -> body velocity -> new pose.
 * @returns {{pose:{x:number,y:number,theta:number}, v:number, omega:number}}
 */
export function stepDifferentialDrive(pose, vLeft, vRight, wheelBase, dt) {
  const { v, omega } = computeBodyVelocity(vLeft, vRight, wheelBase)
  return { pose: integratePose(pose, v, omega, dt), v, omega }
}
