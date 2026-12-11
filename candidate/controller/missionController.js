/**
 * ATLAS-6R pick-and-place mission controller (Level 1).
 *
 * Pipeline: sense -> plan to a hover pose -> straight descent -> grasp (with
 * retry) -> lift -> plan to the destination hover -> correct using the true
 * held pose -> descend -> release -> retract.
 *
 * Nothing about any scenario is hardcoded; everything is read from the tools.
 */

import { planPath, isFree, moveTime } from '../strategies/pathPlanner.js';

const SPEED = 1.0;
const HOVER_HEIGHTS = [0.12, 0.09, 0.16, 0.06, 0.22];
const MAX_GRASP_ATTEMPTS = 3;
const RELEASE_GAP = 0.004; // release 4 mm above the resting height

class MissionError extends Error {}

function expect(result, step) {
  if (!result.ok) throw new MissionError(`${step}: ${result.code} - ${result.message}`);
  return result;
}

/** Joint waypoints along a straight Cartesian line, or null if blocked. */
function checkLine(tools, fromJoints, fromPos, toPos, yaw) {
  const length = Math.hypot(...toPos.map((v, i) => v - fromPos[i]));
  const steps = Math.max(2, Math.ceil(length / 0.015));
  let joints = fromJoints;
  for (let k = 1; k <= steps; k++) {
    const position = fromPos.map((v, i) => v + ((toPos[i] - v) * k) / steps);
    const ik = tools.solveIK({ position, yaw }, { seedJoints: joints });
    if (!ik.ok || !isFree(tools, joints, ik.data.joints)) return null;
    joints = ik.data.joints;
  }
  return joints;
}

/** Hover poses above `target` from which a vertical descent is possible. */
function approachOptions(tools, target, yaws, seedJoints) {
  const spec = tools.getRobotSpec();
  const options = [];
  for (const yaw of yaws) {
    for (const height of HOVER_HEIGHTS) {
      const hover = [target[0], target[1], target[2] + height];
      const ik = tools.solveIK({ position: hover, yaw }, { seedJoints });
      if (!ik.ok) continue;
      for (const { joints } of ik.data.allSolutions) {
        if (!checkLine(tools, joints, hover, target, yaw)) continue;
        options.push({ yaw, hover, joints, cost: moveTime(spec, seedJoints, joints) });
        break;
      }
      if (options.at(-1)?.yaw === yaw) break; // best hover height found for this yaw
    }
  }
  return options.sort((a, b) => a.cost - b.cost);
}

/** Plan and execute a transit to the cheapest reachable hover pose. */
function travelTo(tools, options, step) {
  const plan = planPath(tools, tools.getJointPositions().data, options);
  if (!plan) throw new MissionError(`${step}: no collision-free path found`);
  tools.setPlannedPath(plan.path.map((q) => tools.computeFK(q).data.tcp.position));
  for (const joints of plan.path) expect(tools.moveJoints(joints, { speedScale: SPEED }), step);
  return plan.goal;
}

function moveStraight(tools, position, yaw, step) {
  expect(tools.moveToPose({ position, yaw }, { mode: 'linear', speedScale: SPEED }), step);
}

/** Yaw values that grip the same faces of the module (180 deg, or 90 deg if square). */
function graspYaws(object) {
  const square = Math.abs(object.size[0] - object.size[1]) < 0.002;
  const turns = square ? [0, 1, -1, 2] : [0, 2];
  return turns.map((k) => {
    const a = object.yaw + (k * Math.PI) / 2;
    return Math.atan2(Math.sin(a), Math.cos(a));
  });
}

function pick(tools, objectId, log) {
  for (let attempt = 1; attempt <= MAX_GRASP_ATTEMPTS; attempt++) {
    // Re-read the object every attempt: it is the freshest information we have.
    const object = expect(tools.getObjectPose(objectId), 'sense object').data;
    const joints = tools.getJointPositions().data;
    const options = approachOptions(tools, object.position, graspYaws(object), joints);
    if (!options.length) throw new MissionError('pick: module is not reachable from above');

    const approach = travelTo(tools, options, 'approach module');
    moveStraight(tools, object.position, approach.yaw, 'descend to module');

    const grasp = tools.closeGripper();
    const held = tools.inspectGripper().data.holdingObjectId === objectId;
    if (grasp.ok && held) return approach;

    log.push(`grasp attempt ${attempt} failed: ${grasp.code}`);
    tools.openGripper();
    moveStraight(tools, approach.hover, approach.yaw, 'back off after failed grasp');
  }
  throw new MissionError(`pick: failed after ${MAX_GRASP_ATTEMPTS} attempts`);
}

/**
 * Where the TCP must go so the *module* lands on the destination. While the
 * module is held its pose reading is noise-free, so we can measure the grasp
 * offset exactly instead of trusting the noisy pre-grasp reading.
 */
function releaseTarget(tools, objectId, destination) {
  const held = expect(tools.getObjectPose(objectId), 'sense held module').data.position;
  const tcp = tools.getEndEffectorPose().data.position;
  return [0, 1, 2].map(
    (i) => destination.position[i] + (tcp[i] - held[i]) + (i === 2 ? RELEASE_GAP : 0)
  );
}

function place(tools, objectId, destination, pickYaw) {
  const quarterTurns = [0, 1, -1, 2].map((k) => pickYaw + (k * Math.PI) / 2);
  const yaws = quarterTurns.map((a) => Math.atan2(Math.sin(a), Math.cos(a)));
  const joints = tools.getJointPositions().data;
  const options = approachOptions(tools, destination.position, yaws, joints);
  if (!options.length) throw new MissionError('place: destination is not reachable from above');

  const approach = travelTo(tools, options, 'carry to destination');

  // Measure the offset at the final yaw, line up above the target, then go down.
  const target = releaseTarget(tools, objectId, destination);
  moveStraight(tools, [target[0], target[1], approach.hover[2]], approach.yaw, 'align above destination');
  moveStraight(tools, target, approach.yaw, 'lower module');
  expect(tools.openGripper(), 'release');
  moveStraight(tools, [target[0], target[1], approach.hover[2]], approach.yaw, 'retract');
}

/**
 * @param {ReturnType<import('../../packages/robot-tools/index.js').createRobotTools>} tools
 * @param {{ scenarioId?: string, seed?: number }} [context]
 */
export async function runMission(tools, context = {}) {
  const env = tools.scanEnvironment().data;
  const { destination } = env;
  const objectId = destination.targetObjectId;
  const log = [];

  try {
    const approach = pick(tools, objectId, log);
    // Lift straight up before planning, so the module clears the platform.
    moveStraight(tools, approach.hover, approach.yaw, 'lift module');
    place(tools, objectId, destination, approach.yaw);
  } catch (error) {
    if (!(error instanceof MissionError)) throw error;
    log.push(error.message);
  }

  return {
    controller: 'lazy-astar-pick-and-place',
    scenarioId: env.scenarioId,
    seed: context.seed ?? env.seed,
    log,
    missionStatus: tools.getMissionStatus().data,
  };
}

export default runMission;
