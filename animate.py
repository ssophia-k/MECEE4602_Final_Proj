"""
Videos of the robot positioning process, open loop vs closed loop side by side.

How it works
------------
RecordingModel is a Model that saves a frame after every small step:
  - motor rotations are split into small steps (the arm settles at each one,
    so the motion is a sequence of physically consistent rest poses),
  - each lock / unlock / camera measurement is held for a moment so you can see it.
The controllers run unchanged; they don't know they're being recorded.
Both sides use a robot with the SAME seed, so they face identical locking noise.

Run:  python animate.py                       (default demo: target D, 250 g, k = 10, seed 18)
      python animate.py --target E --seed 5    (any other run)
"""
import argparse
import os

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FFMpegWriter, FuncAnimation
from matplotlib.patches import Circle

import parameters as P
from camera import Camera
from controllers import ClosedLoopController, OpenLoopController
from model import Model

DEG = np.pi / 180
FPS = 30
ROTATION_STEP = 1.0 * DEG          # motor angle per frame while rotating
HOLD_LOCK = 12                     # frames to hold after a lock / unlock
HOLD_MEASURE = 8                   # frames to hold after a camera measurement
HOLD_END = 3 * FPS                 # frames to hold the final pose

# colors matching the slides
LINK = "#22314a"
ACTIVE = "#3d7a72"                 # motor (active joint)
LOCKED = "#e8352a"
UNLOCKED_FACE = "white"
PAYLOAD = "#b5763f"
TARGET = "#3d7a72"
ERROR = "#e8352a"
TEXT, TEXT_2 = "#191919", "#666666"


# ====================================================================== recording
class RecordingModel(Model):
    """A Model that records a frame (positions, lock flags, label) after each small step."""

    def __init__(self, *args, **kwargs):
        self.frames = []
        self.phase = ""
        super().__init__(*args, **kwargs)

    def record(self, label, n=1, measuring=False):
        frame = dict(positions=self.joint_positions().copy(), locked=list(self.state.locked),
                     label=label, phase=self.phase, locks=self.state.lock_count, measuring=measuring)
        self.frames.extend([frame] * n)

    def rotate_motor(self, angle):
        start = self.state.q[0]
        n_steps = max(1, int(np.ceil(abs(angle - start) / ROTATION_STEP)))
        for angle_i in np.linspace(start, angle, n_steps + 1)[1:]:
            super().rotate_motor(angle_i)
            self.record(f"Rotate motor to {np.rad2deg(angle):.1f}°")

    def lock(self, joint):
        super().lock(joint)
        self.record(f"Lock joint {joint}", HOLD_LOCK)

    def unlock(self, joint):
        super().unlock(joint)
        self.record(f"Unlock joint {joint}", HOLD_LOCK)

    def unlock_all(self):
        super().unlock_all()
        self.record("Unlock all joints", HOLD_LOCK)


class RecordingCamera(Camera):
    """A Camera that marks measurement moments in the robot's recording."""

    def measure(self, robot):
        robot.phase = "Measuring & correcting"
        robot.record("Camera measurement", HOLD_MEASURE, measuring=True)
        return super().measure(robot)


def record_run(controller, target, payload, stiffness, seed, phase):
    robot = RecordingModel(payload=payload, lock_stiffness=stiffness,
                           lock_noise_std=P.true_lock_noise_std, seed=seed)
    robot.phase = phase
    robot.record("Start: all joints unlocked", HOLD_LOCK)
    result = controller.run(target, robot)
    robot.record(f"Done: error {1000 * result.error:.2f} mm, {result.lock_count} lock cycles",
                 HOLD_END)
    return robot.frames, result


# ====================================================================== drawing
def setup_panel(ax, inset, title, target):
    ax.set_title(title, loc="left", fontsize=14, color=TEXT, weight="bold")
    ax.axhline(0, color="#888888", lw=4, zorder=1)                     # ceiling
    ax.plot(*target, marker="D", ms=9, color=TARGET, zorder=2)
    ax.annotate("target", target, xytext=(10, 8), textcoords="offset points", color=TARGET)
    ax.set_xlim(-0.12, 0.37)
    ax.set_ylim(-0.37, 0.03)
    ax.set_aspect("equal")
    ax.axis("off")

    link_line, = ax.plot([], [], "-", color=LINK, lw=5, solid_capstyle="round", zorder=3)
    motor = ax.scatter([0], [0], s=180, color=ACTIVE, zorder=5)
    joints = ax.scatter([0, 0], [0, 0], s=150, zorder=5, linewidths=2)
    payload = ax.scatter([0], [0], s=150, color=PAYLOAD, zorder=5)
    status = ax.text(0.0, -0.02, "", transform=ax.transAxes, fontsize=11, color=TEXT)
    detail = ax.text(0.0, -0.08, "", transform=ax.transAxes, fontsize=10, color=TEXT_2)

    # zoom around the target (mm offsets), in its own axes next to the arm
    inset.set_xlim(-10, 10)
    inset.set_ylim(-10, 10)
    inset.set_aspect("equal")
    inset.set_xticks([-10, 0, 10]); inset.set_yticks([-10, 0, 10])
    inset.tick_params(labelsize=8, colors=TEXT_2)
    inset.set_title("zoom around target [mm]", fontsize=9, color=TEXT_2, loc="left")
    inset.annotate("1 mm\ntolerance", (0.75, -0.75), xytext=(14, -26), textcoords="offset points",
                   fontsize=7, color=TEXT_2)
    inset.add_patch(Circle((0, 0), 1000 * P.cl_tolerance, fill=False, ls="--", color=TEXT_2, lw=1))
    inset.plot(0, 0, marker="D", ms=7, color=TARGET)
    inset_ee = inset.scatter([0], [0], s=60, color=PAYLOAD, zorder=3)
    inset_error, = inset.plot([], [], color=ERROR, lw=1.5)
    camera_flash = inset.text(0.5, 1.12, "", transform=inset.transAxes, ha="center",
                              fontsize=10, color=ACTIVE, weight="bold")
    off_scale = inset.text(0.5, -0.2, "", transform=inset.transAxes, ha="center",
                           fontsize=8, color=TEXT_2)
    return dict(link_line=link_line, joints=joints, payload=payload, status=status,
                detail=detail, inset_ee=inset_ee, inset_error=inset_error, flash=camera_flash,
                off_scale=off_scale)


def draw_frame(artists, frame, target):
    pts = frame["positions"]
    artists["link_line"].set_data(pts[:, 0], pts[:, 1])
    artists["joints"].set_offsets(pts[1:3])
    artists["joints"].set_facecolors([LOCKED if l else UNLOCKED_FACE for l in frame["locked"]])
    artists["joints"].set_edgecolors([LOCKED if l else ACTIVE for l in frame["locked"]])
    artists["payload"].set_offsets([pts[3]])

    offset_mm = 1000 * (pts[3] - target)
    shown = np.clip(offset_mm, -9.5, 9.5)                  # keep the dot inside the zoom
    artists["inset_ee"].set_offsets([shown])
    artists["inset_error"].set_data([0, shown[0]], [0, shown[1]])
    artists["flash"].set_text("● camera measuring" if frame["measuring"] else "")
    artists["off_scale"].set_text("ee outside zoom" if np.any(np.abs(offset_mm) > 9.5) else "")

    artists["status"].set_text(frame["label"])
    artists["detail"].set_text(f"{frame['phase']}    lock cycles: {frame['locks']}    "
                               f"distance to target: {np.linalg.norm(offset_mm):.2f} mm")


def make_video(target_name="D", payload=0.25, stiffness=None, seed=18, out=None):
    stiffness = P.true_lock_stiffness if stiffness is None else stiffness
    target = np.array(P.targets[target_name])
    out = out or f"videos/open_vs_closed_target_{target_name}_seed{seed}.mp4"

    ol_frames, ol_result = record_run(OpenLoopController(), target, payload, stiffness, seed,
                                      "Assumes rigid locks, no measurement")
    cl_frames, cl_result = record_run(ClosedLoopController(camera=RecordingCamera(seed=10_000 + seed)),
                                      target, payload, stiffness, seed, "Open-loop sequence")
    n_frames = max(len(ol_frames), len(cl_frames))
    print(f"open loop: {len(ol_frames)} frames, error {1000 * ol_result.error:.2f} mm")
    print(f"closed loop: {len(cl_frames)} frames, error {1000 * cl_result.error:.2f} mm, "
          f"corrections {cl_result.levels}")

    fig = plt.figure(figsize=(14, 6.2))
    grid = fig.add_gridspec(2, 4, width_ratios=[3, 1.25, 3, 1.25], height_ratios=[1, 1.15],
                            left=0.02, right=0.98, top=0.86, bottom=0.12, wspace=0.12, hspace=0.3)
    ax_ol, zoom_ol = fig.add_subplot(grid[:, 0]), fig.add_subplot(grid[0, 1])
    ax_cl, zoom_cl = fig.add_subplot(grid[:, 2]), fig.add_subplot(grid[0, 3])
    fig.suptitle(f"Target {target_name}: payload {1000 * payload:.0f} g, lock stiffness {stiffness:g} N·m/rad, "
                 f"same robot and locking noise on both sides",
                 x=0.02, ha="left", fontsize=12, color=TEXT)
    ol_artists = setup_panel(ax_ol, zoom_ol, "Open loop (rigid, paper's approach)", target)
    cl_artists = setup_panel(ax_cl, zoom_cl, "Closed loop", target)

    # legend for the joint colors (bottom, in the empty space)
    handles = [plt.Line2D([], [], marker="o", ls="", ms=10, color=ACTIVE, label="Active joint (motor)"),
               plt.Line2D([], [], marker="o", ls="", ms=10, color=LOCKED, label="Locked joint"),
               plt.Line2D([], [], marker="o", ls="", ms=10, markerfacecolor="white",
                          markeredgecolor=ACTIVE, markeredgewidth=2, label="Unlocked joint")]
    fig.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.5, 0.02), ncol=3,
               frameon=False, fontsize=10)

    def update(i):
        draw_frame(ol_artists, ol_frames[min(i, len(ol_frames) - 1)], target)
        draw_frame(cl_artists, cl_frames[min(i, len(cl_frames) - 1)], target)
        return []

    os.makedirs(os.path.dirname(out), exist_ok=True)
    animation = FuncAnimation(fig, update, frames=n_frames, blit=False)
    writer = FFMpegWriter(fps=FPS, codec="libx264",
                          extra_args=["-preset", "veryfast", "-crf", "23", "-pix_fmt", "yuv420p"])
    animation.save(out, writer=writer, dpi=110)
    plt.close(fig)
    print(f"saved {out}  ({n_frames / FPS:.1f} s)")
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--target", default="D")
    parser.add_argument("--payload", type=float, default=0.25, help="kg")
    parser.add_argument("--stiffness", type=float, default=None, help="N*m/rad")
    parser.add_argument("--seed", type=int, default=18)
    args = parser.parse_args()
    make_video(args.target, args.payload, args.stiffness, args.seed)