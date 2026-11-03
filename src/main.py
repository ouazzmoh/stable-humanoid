#!/usr/bin/env python3

import qpsolvers
from loop_rate_limiters import RateLimiter

import pinocchio as pin
# import pink
from pink import Configuration
from pink.tasks import FrameTask, PostureTask
from com_task import ComTask
import meshcat_shapes
import argparse
from typing import List, NamedTuple, Optional, Tuple


import numpy as np
import matplotlib.pyplot as plt
import h5py as h5
from visuals import plot_foot_steps
from robot import Robot
from config import SimulationConfig
from jvrc_posture import JVRC_Q_REF
from perturbation import Perturbation
from footstep_planner import FootstepPlanner
from controller import MPC


from utils import get_file_path, group_not_none
from move_foot import (
    move_foot,
    get_foot_curve,
    get_com_positions,
    get_orientations_array,
)

try:
    from robot_descriptions.loaders.pinocchio import load_robot_description
except ModuleNotFoundError:
    raise ModuleNotFoundError(
        "Examples need robot_descriptions, " "try `pip install robot_descriptions`"
    )


CONFIG = SimulationConfig()


class PinocchioScene(NamedTuple):
    """The loaded robot, its visualizer, and the pink configuration on it."""

    robot: object
    viz: "pin.visualize.MeshcatVisualizer"
    configuration: Configuration


class CopReference(NamedTuple):
    """The centre-of-pressure bounds the MPC tracks, sampled on `t`."""

    t: np.ndarray
    zk_min_x: np.ndarray
    zk_max_x: np.ndarray
    zk_min_y: np.ndarray
    zk_max_y: np.ndarray
    theta_ref: np.ndarray


class MpcResult(NamedTuple):
    """CoP and CoM trajectories, in the order `MPC.run_MPC` returns them."""

    cop_x: np.ndarray
    com_x: np.ndarray
    cop_y: np.ndarray
    com_y: np.ndarray


def build_scene(q_ref: np.ndarray = JVRC_Q_REF) -> PinocchioScene:
    """Load the JVRC model, attach a Meshcat visualizer and build the
    pink Configuration at the reference posture.

    Does not open the viewer -- that happens in the IK replay.
    """
    robot = load_robot_description(
        "jvrc_description", root_joint=pin.JointModelFreeFlyer()
    )
    viz = pin.visualize.MeshcatVisualizer(
        robot.model, robot.collision_model, robot.visual_model
    )
    robot.setVisualizer(viz, init=False)
    robot.q0 = q_ref
    return PinocchioScene(
        robot, viz, Configuration(robot.model, robot.data, robot.q0)
    )


def resolve_com_height(config: SimulationConfig,
                       configuration: Optional[Configuration]) -> float:
    """The CoM height the MPC's linear model is linearised around.

    Derived from the loaded robot by default, so it tracks the model and the
    reference posture. `config.com_height` overrides it for callers that have
    no Pinocchio model to ask.
    """
    if config.com_height is not None:
        return config.com_height
    if configuration is None:
        raise ValueError(
            "com_height is None and no pink.Configuration was supplied"
        )
    return pin.centerOfMass(
        configuration.model, configuration.data, configuration.q
    )[2] + config.com_height_offset


def build_mpc_robot(config: SimulationConfig,
                    scene: Optional[PinocchioScene]) -> Robot:
    """The simplified robot the MPC plans against."""
    h = resolve_com_height(
        config, scene.configuration if scene is not None else None
    )
    return Robot(h, config.foot_dimensions,
                 spacing_x=config.spacing[0], spacing_y=config.spacing[1])


def plan_footsteps(config: SimulationConfig,
                   robot_mpc: Robot,
                   trajectory_type: str) -> Tuple[FootstepPlanner, CopReference]:
    """Plan the footsteps and sample their CoP bounds onto the control grid.

    The returned CopReference must be fully materialised here, before any MPC
    is built -- see the ordering note on `run_mpc`.
    """
    step_planner = FootstepPlanner(
        robot_mpc,
        config.simulation_time,
        config.duration_double_init,
        config.duration_step,
        trajectory_type=trajectory_type,
        average_speed=config.average_speed,
        stop_at=config.stop_at,
    )
    zk_min_x, zk_max_x, zk_min_y, zk_max_y, theta_ref = \
        step_planner.footsteps_to_array(
            0, config.simulation_time, config.T_control
        )
    t = np.arange(0, config.simulation_time, config.T_control)
    return step_planner, CopReference(
        t, zk_min_x, zk_max_x, zk_min_y, zk_max_y, theta_ref
    )


def plot_cop_reference(reference: CopReference) -> None:
    """The planned CoP reference against time."""
    plt.plot(reference.t, (reference.zk_min_x + reference.zk_max_x) / 2,
             label="zk_ref_x")
    plt.plot(reference.t, (reference.zk_min_y + reference.zk_max_y) / 2,
             label="zk_ref_y")
    plt.xlabel("time (s)")
    plt.ylabel("cop_reference (m)")
    plt.title("footstep references in time")
    plt.legend()
    plt.show()


def run_mpc(config: SimulationConfig,
            robot_mpc: Robot,
            step_planner: FootstepPlanner,
            trajectory_type: str,
            *,
            debug: bool = False,
            store: bool = False,
            filename: Optional[str] = None,
            perturbations: Optional[List[Perturbation]] = None) -> MpcResult:
    """Solve the walking MPC, updating `robot_mpc` in place as it goes.

    Note MPC.__init__ mutates `step_planner`: it calls
    `extend_time(prediction_time)`, pushing the last step's end_time out so
    the MPC's prediction horizon can look past simulation_time and still find
    a step. That extension lands outside the [0, simulation_time) window
    `plan_footsteps` samples, so it does not change the CoP reference today --
    but `extend_time` is not idempotent, so build at most one MPC per planner,
    and keep sampling the reference before getting here.
    """
    controller = MPC(
        simulation_time=config.simulation_time,
        prediction_time=config.prediction_time,
        T_control=config.T_control,
        T_pred=config.T_pred,
        robot=robot_mpc,
        footstep_planner=step_planner,
        alpha=config.alpha,
        beta=config.beta,
        gamma=config.gamma,
        xk_init=config.xk_init,
        yk_init=config.yk_init,
        g=config.g,
        write_hdf5=store,
        debug=debug,
        perturbations=perturbations,
        name=trajectory_type.title() + "Walk",
    )
    return MpcResult(*controller.run_MPC(filename=filename))


def plot_mpc_results(config: SimulationConfig,
                     reference: CopReference,
                     result: MpcResult) -> None:
    """CoP and CoM against time in x and y, then the trajectory in the plane."""
    t = reference.t

    plt.plot(t, result.cop_x, label="cop")
    plt.plot(t, result.com_x, label="com")
    plt.plot(t, reference.zk_min_x, linewidth=0.7)
    plt.plot(t, reference.zk_max_x, linewidth=0.7)
    plt.title("x movement")
    plt.xlabel("time (s)")
    plt.ylabel("x (m)")
    # plt.ylim(0,2)
    plt.legend()
    plt.show()

    plt.plot(t, result.cop_y, label="cop")
    plt.plot(t, result.com_y, label="com")
    plt.plot(t, reference.zk_min_y, linewidth=0.7)
    plt.plot(t, reference.zk_max_y, linewidth=0.7)
    # plt.ylim((-0.8, 0.8))
    plt.title("y movement")
    plt.xlabel("time (s)")
    plt.ylabel("x (m)")
    plt.legend()
    plt.show()

    fig, ax = plt.subplots()
    ax.plot(result.cop_x, result.cop_y, label="cop", color="green")
    ax.plot(result.com_x, result.com_y, label="com", color="red")
    # Plot footsteps
    plot_foot_steps(ax,
                    (reference.zk_min_x + reference.zk_max_x) / 2,
                    (reference.zk_min_y + reference.zk_max_y) / 2,
                    reference.theta_ref,
                    config.foot_dimensions,
                    config.spacing[1])
    # Display the plot
    plt.legend()
    ax.set_xlabel("x(m)")
    ax.set_ylabel("y(m)")
    # ax.set_ylim((-0.03, 0.03))
    plt.title("Trajectory of robot")
    plt.show()


class IkTasks(NamedTuple):
    """The pink tasks driving the replay, plus the handles we steer."""

    all: list
    left_foot: FrameTask
    right_foot: FrameTask
    com: ComTask
    pelvis: FrameTask
    posture: PostureTask


class SupportPhases(NamedTuple):
    """Per-step footholds and the CoM path between them, split by support foot."""

    left_foot_unique: list
    right_foot_unique: list
    left_foot_orientation: list
    right_foot_orientation: list
    corresp_com_left: list
    corresp_com_right: list


def split_support_phases(robot_mpc: Robot) -> SupportPhases:
    """Group the MPC's offline trajectories into one entry per footstep."""
    left_foot = robot_mpc.offline_left_foot_trajectory
    right_foot = robot_mpc.offline_right_foot_trajectory
    com = robot_mpc.offline_com_trajectory

    left_indices = group_not_none(left_foot)
    right_indices = group_not_none(right_foot)

    corresp_com_left = []
    corresp_com_right = []
    for k in range(len(left_indices) - 1):
        corresp_com_left.append(com[left_indices[k][1] : left_indices[k + 1][0]])
    for k in range(len(right_indices) - 1):
        corresp_com_right.append(com[right_indices[k][1] : right_indices[k + 1][0]])

    return SupportPhases(
        left_foot_unique=[left_foot[i[0]][:-1] for i in left_indices],
        right_foot_unique=[right_foot[i[0]][:-1] for i in right_indices],
        left_foot_orientation=[left_foot[i[0]][-1] for i in left_indices],
        right_foot_orientation=[right_foot[i[0]][-1] for i in right_indices],
        corresp_com_left=corresp_com_left,
        corresp_com_right=corresp_com_right,
    )


def build_ik_tasks(scene: PinocchioScene) -> IkTasks:
    """The five tasks the replay solves, targeted at the current posture."""
    robot, _, configuration = scene

    left_foot_task = FrameTask("l_ankle", position_cost=100.0, orientation_cost=1.0)
    pelvis_task = FrameTask(
        "PELVIS_S",
        position_cost=[0.0, 0.0, 1.0],
        orientation_cost=[100.0, 100.0, 0.0],  # 3.0 before
    )
    right_foot_task = FrameTask("r_ankle", position_cost=100.0, orientation_cost=1.0)
    com_task = ComTask(position_cost=[1.0, 10.0, 1.0])
    posture_task = PostureTask(
        cost=1e-1,  # 1e-1
    )
    posture_task.set_target(robot.q0)
    tasks = [
        left_foot_task,
        posture_task,
        pelvis_task,
        right_foot_task,
        com_task,
    ]
    # setting the target of the tasks
    pelvis_task.set_target_from_configuration(configuration)
    com_task.set_target_from_configuration(configuration)
    left_foot_task.set_target(configuration.get_transform_frame_to_world("l_ankle"))

    right_foot_task.set_target(configuration.get_transform_frame_to_world("r_ankle"))

    return IkTasks(tasks, left_foot_task, right_foot_task,
                   com_task, pelvis_task, posture_task)


def step_one_foot(config: SimulationConfig,
                  scene: PinocchioScene,
                  ik: IkTasks,
                  foot_task: FrameTask,
                  src: np.ndarray,
                  target_xy,
                  com_start,
                  com_end,
                  orientation_start: float,
                  orientation_end: float,
                  solver: str,
                  rate: RateLimiter,
                  *,
                  time: float,
                  iteration: int,
                  file,
                  store: bool) -> np.ndarray:
    """Swing one foot through a single-support phase.

    Returns the foot's new world translation, to be the next swing's source.
    """
    _, viz, configuration = scene
    frames = int(config.ik_frequency)

    dst = np.array([*target_xy, src[2]])
    curve = get_foot_curve(src, dst, dz=config.foot_clearance_dz)
    com = get_com_positions(com_start, com_end, frames)
    orientation = get_orientations_array(orientation_start, orientation_end, frames)
    move_foot(
        configuration,
        ik.all,
        foot_task,
        ik.com,
        curve,
        com,
        orientation,
        solver,
        rate,
        visualizer=viz,
        time=time,
        file=file,
        store_qp=store,
        iteration=iteration,
    )
    return configuration.get_transform_frame_to_world(foot_task.body).translation


def replay_with_ik(config: SimulationConfig,
                   scene: PinocchioScene,
                   robot_mpc: Robot,
                   *,
                   store: bool = False,
                   filename: Optional[str] = None) -> None:
    """Replay the planned trajectory on the full robot via inverse kinematics.

    Reads the offline trajectories the MPC accumulated on `robot_mpc`, splits
    them into single-support phases and drives one foot at a time along a
    Bezier swing while the CoM tracks its planned path.
    """
    _, viz, configuration = scene

    viz.initViewer(open=True)
    viz.loadViewerModel()
    viz.display(configuration.q)

    phases = split_support_phases(robot_mpc)
    ik = build_ik_tasks(scene)

    # Select QP solver
    solver = qpsolvers.available_solvers[0]
    if "quadprog" in qpsolvers.available_solvers:
        solver = "quadprog"
    viewer = viz.viewer
    # visualizing the frames of joints and their targets in meshcat
    meshcat_shapes.frame(viewer["r_ankle"], opacity=1.0)
    meshcat_shapes.frame(viewer["r_ankle_target"], opacity=0.5)
    meshcat_shapes.frame(viewer["l_ankle"], opacity=1.0)
    meshcat_shapes.frame(viewer["l_ankle_target"], opacity=0.5)
    meshcat_shapes.frame(viewer["com"], opacity=1.0, axis_length=1.0)
    rate = RateLimiter(frequency=config.ik_frequency)

    # the first position of each foot
    src_r = configuration.get_transform_frame_to_world("r_ankle").copy().translation
    src_l = configuration.get_transform_frame_to_world("l_ankle").copy().translation

    time = 0.0
    file = None
    if store:
        if filename is None:
            raise ValueError("Please provide a filename to store the data")
        filepath = get_file_path(filename)  # where to save the data
        file = h5.File(filepath, "a")

    i_store = 0
    for i in range(len(phases.right_foot_unique) - 1):
        src_l = step_one_foot(
            config, scene, ik, ik.left_foot, src_l,
            phases.left_foot_unique[i + 1],
            phases.corresp_com_left[i][0], phases.corresp_com_left[i][-1],
            phases.left_foot_orientation[i], phases.left_foot_orientation[i + 1],
            solver, rate,
            time=time, iteration=i_store, file=file, store=store,
        )
        i_store += int(config.ik_frequency)
        time += 1.0

        src_r = step_one_foot(
            config, scene, ik, ik.right_foot, src_r,
            phases.right_foot_unique[i + 1],
            phases.corresp_com_right[i][0], phases.corresp_com_right[i][-1],
            phases.right_foot_orientation[i], phases.right_foot_orientation[i + 1],
            solver, rate,
            time=time, iteration=i_store, file=file, store=store,
        )
        i_store += int(config.ik_frequency)
        time += 1.0

    if store:
        file.close()


def move(trajectory_type: str,
         debug: bool = False,
         store: bool = False,
         perturbations: Optional[List[Perturbation]] = None,
         filename: Optional[str] = None):
    """Run one walking simulation end to end.

    Args:
        trajectory_type: in forward, upwards, upwards_turning
        debug: if True, will plot intermediate trajectories for the feet during
               some prediction horizons
        store: if True, will store the MPC problems and inverse kinematics
               problems in hdf5 files, useful for benchmarking
        perturbations: pushes to apply to the robot while it walks
        filename: name of the hdf5 file to store the data, only relevant if
                  store is True
    """
    scene = build_scene()
    robot_mpc = build_mpc_robot(CONFIG, scene)

    # Sample the CoP reference before building the MPC: MPC.__init__ mutates
    # the planner (see run_mpc), and extend_time is not idempotent.
    step_planner, reference = plan_footsteps(CONFIG, robot_mpc, trajectory_type)
    plot_cop_reference(reference)

    result = run_mpc(CONFIG, robot_mpc, step_planner, trajectory_type,
                     debug=debug, store=store, filename=filename,
                     perturbations=perturbations)
    plot_mpc_results(CONFIG, reference, result)

    replay_with_ik(CONFIG, scene, robot_mpc, store=store, filename=filename)


# A sideways shove, applied once the robot is well into its stride. Off by
# default: enabling it legitimately changes the resulting trajectory.
DEFAULT_PERTURBATIONS = [Perturbation(0, 0.6, 6)]


def main(trajectory_type, debug, store, filename, perturbations=None):
    move(trajectory_type=trajectory_type, debug=debug, store=store,
         filename=filename, perturbations=perturbations)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Stable Walking Humanoid Robot")
    # Main argument
    parser.add_argument("trajectory_type", type=str, help="trajectory types in forward, upwards, "
                                                          "upwards_turning")
    # Optional arguments
    parser.add_argument("--debug", action="store_true", help="Show intermediate plots")
    parser.add_argument("--store", action="store_true", help="Store the QP data")
    parser.add_argument("--filename", type=str, help="Filename to store the QP data")
    parser.add_argument("--perturb", action="store_true",
                        help="Apply a lateral push mid-walk (changes the trajectory)")

    args = parser.parse_args()
    print(args)
    if args.trajectory_type not in ["forward", "upwards", "upwards_turning"]:
        raise ValueError("Please provide a valid trajectory type : forward, upwards, upwards_turning")

    main(args.trajectory_type, args.debug, args.store, args.filename,
         perturbations=DEFAULT_PERTURBATIONS if args.perturb else None)
