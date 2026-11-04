"""Read-only RGB-D capture: named SAM3 grasp or depth-only table placement."""

import argparse
import os
import sys
import time
from functools import lru_cache
from pathlib import Path

import numpy as np
from arm_only_observe import CAN_CHANNEL
from arm_only_timing import Timings

ROOT = Path(__file__).resolve().parents[2]


def validate_name(name):
    name = name.strip()
    if not name:
        raise ValueError("--object must name the target, for example 'red cube'")
    return name


class NoTargetDetected(RuntimeError):
    """No confident target; distinct from ambiguous or invalid detections."""


def select_detection(masks, scores):
    scores = np.asarray(scores, dtype=float)
    indices = np.flatnonzero(np.isfinite(scores) & (scores >= .5))
    if len(indices) == 0:
        raise NoTargetDetected("no confident target detected")
    if len(indices) != 1:
        raise RuntimeError(f"expected one unambiguous target, detected {len(indices)}; use a more specific name")
    mask = np.asarray(masks[int(indices[0])], dtype=bool).squeeze()
    if mask.ndim != 2 or int(mask.sum()) < 100:
        raise RuntimeError("target mask is too small")
    return mask, float(scores[indices[0]])


def wait_for_synced_rgbd(pipeline, align, timeout=6., max_delta_ms=40., warmup=12, consecutive=3):
    """Discard startup/clock-transition pairs; never accept a larger time skew."""
    deadline = time.monotonic() + timeout
    seen = rejected = stable = 0
    previous = None
    reason = "no complete frames"
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise RuntimeError(f"RGB-D synchronization timeout: {reason}; seen={seen}, rejected={rejected}, limit={max_delta_ms}ms")
        try:
            frames = pipeline.wait_for_frames(timeout_ms=max(1, min(1000, int(remaining * 1000))))
        except RuntimeError as error:
            reason, stable = str(error), 0
            continue
        seen += 1
        color, depth = frames.get_color_frame(), frames.get_depth_frame()
        if not color or not depth:
            reason, stable = "missing color or depth frame", 0
            rejected += 1
            continue
        color_domain = str(color.get_frame_timestamp_domain())
        depth_domain = str(depth.get_frame_timestamp_domain())
        stamps = (float(color.get_timestamp()), float(depth.get_timestamp()))
        delta = abs(stamps[0] - stamps[1])
        if color_domain != depth_domain or not np.isfinite(stamps).all() or delta > max_delta_ms:
            reason = f"domains={color_domain}/{depth_domain}, delta={delta:.3f}ms"
            stable = 0
            rejected += 1
            continue
        if previous is not None:
            if previous[0] != color_domain:
                stable = 0
            elif stamps[0] <= previous[1] or stamps[1] <= previous[2]:
                reason, stable = "repeated or nonmonotonic RGB-D timestamps", 0
                rejected += 1
                continue
        previous = (color_domain, *stamps)
        if seen <= warmup:
            stable = 0
            continue
        stable += 1
        if stable < consecutive:
            continue
        aligned = align.process(frames)
        color, depth = aligned.get_color_frame(), aligned.get_depth_frame()
        if not color or not depth:
            reason, stable = "alignment produced incomplete frames", 0
            rejected += 1
            continue
        aligned_delta = abs(color.get_timestamp() - depth.get_timestamp())
        if (color.get_frame_timestamp_domain() != depth.get_frame_timestamp_domain()
                or not np.isfinite(aligned_delta) or aligned_delta > max_delta_ms):
            reason, stable = f"aligned pair delta={aligned_delta:.3f}ms", 0
            rejected += 1
            continue
        return color, depth, dict(delta_ms=float(aligned_delta), timestamp_domain=color_domain,
                                 color_timestamp_ms=stamps[0], depth_timestamp_ms=stamps[1],
                                 seen_frames=seen, rejected_pairs=rejected)


def read_arm():
    from pyAgxArm import AgxArmFactory, create_agx_arm_config

    robot = AgxArmFactory.create_arm(create_agx_arm_config(
        robot="piper", comm="can", channel=CAN_CHANNEL, bitrate=1000000, auto_connect=True))
    try:
        robot.connect(start_read_thread=True)
        time.sleep(.7)
        joints, flange = robot.get_joint_angles(), robot.get_flange_pose()
        if not robot.is_ok() or joints is None or flange is None:
            raise RuntimeError("missing arm feedback for camera transform")
        return np.asarray(joints.msg, dtype=float), np.asarray(flange.msg, dtype=float)
    finally:
        robot.disconnect()


@lru_cache(maxsize=1)
def load_sam3_processor():
    import torch

    sys.path.insert(0, str(ROOT / "skills/grab_skill/sam3"))
    from sam3 import build_sam3_image_model
    from sam3.model.sam3_image_processor import Sam3Processor

    device = "cuda" if torch.cuda.is_available() else "cpu"
    model = build_sam3_image_model(device=device,
        checkpoint_path="/home/dell/.cache/modelscope/hub/models/facebook/sam3/sam3.pt", load_from_HF=False)
    return Sam3Processor(model, confidence_threshold=.5)


def segment_named_object(rgb, name):
    import torch
    from PIL import Image

    name = validate_name(name)
    processor = load_sam3_processor()
    with torch.inference_mode():
        state = processor.set_image(Image.fromarray(rgb))
        state = processor.set_text_prompt(state=state, prompt=name)
    return select_detection(state["masks"].cpu().numpy(), state["scores"].cpu().numpy())


def capture_rgbd():
    """Capture a synchronized USB3 RGB-D snapshot without touching CAN."""
    import pyrealsense2 as rs

    pipeline, config = rs.pipeline(), rs.config()
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    started = False
    try:
        profile = pipeline.start(config)
        started = True
        device = profile.get_device()
        if device.get_info(rs.camera_info.usb_type_descriptor).startswith("2"):
            raise RuntimeError("RealSense is on USB 2; connect it to USB 3 before grabbing")
        align = rs.align(rs.stream.color)
        color, depth, sync = wait_for_synced_rgbd(pipeline, align)
        print(f"RGB-D ready: delta={sync['delta_ms']:.3f}ms, domain={sync['timestamp_domain']}, rejected={sync['rejected_pairs']}", flush=True)
        rgb = np.asanyarray(color.get_data())[:, :, ::-1].copy()
        depth_m = np.asanyarray(depth.get_data()).astype(np.float32) * device.first_depth_sensor().get_depth_scale()
        intr = color.profile.as_video_stream_profile().intrinsics
        return dict(rgb=rgb, depth_m=depth_m,
            intrinsics=np.array([intr.fx, intr.fy, intr.ppx, intr.ppy]), captured_at=time.time()), sync
    finally:
        if started:
            pipeline.stop()


def capture_object(name, output, *, table_depth=False):
    from PIL import Image

    name = validate_name(name)
    timing = Timings(output)
    endpoint = remote = None
    if not table_depth:
        with timing.stage("sam3_ready"):
            url = os.environ.get("DOG_PIPER_SAM3_URL")
            if url:
                from arm_only_sam3_remote import RemoteSam3
                remote = RemoteSam3(url)
                remote.ready()
            else:
                from arm_only_sam3 import ensure_ready
                endpoint = ensure_ready()
    with timing.stage("arm_before"):
        before, flange = read_arm()
    with timing.stage("rgbd_capture"):
        scene, sync = capture_rgbd()
    rgb, depth_m, intrinsics, captured_at = (scene[key] for key in
        ("rgb", "depth_m", "intrinsics", "captured_at"))
    with timing.stage("arm_after"):
        after, after_flange = read_arm()
    if np.max(np.abs(after - before)) > np.deg2rad(.5):
        raise RuntimeError("arm moved during observation; capture again")

    from arm_only_camera import flange_pose_error, flange_transform, flange_to_camera
    position_error, angle_error = flange_pose_error(flange, after_flange)
    if position_error > .002 or angle_error > np.deg2rad(.5):
        raise RuntimeError("flange moved during observation")
    transform = flange_transform(flange) @ flange_to_camera()
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    # Preserve calibration and raw depth even when segmentation fails. A raw
    # observation has no mask and cannot be consumed as a valid motion plan.
    raw = output.with_name(output.stem + "_raw.npz")
    with timing.stage("save_raw"):
        Image.fromarray(rgb).save(output.with_suffix(".png"))
        np.savez_compressed(raw, rgb=rgb,
            depth_m=depth_m, intrinsics=intrinsics,
            T_camera=transform, joints_rad=after, captured_at=captured_at, object_name=name)
    if table_depth:
        mask = np.isfinite(depth_m) & (depth_m > .05) & (depth_m < 1.5)
        score = 0.0  # Not a semantic confidence; support is fitted by the planner.
    else:
        with timing.stage("sam3_segment"):
            if remote is not None:
                mask, score = remote.segment(rgb, name)
                print(f"SAM3 remote: {remote.metrics}", flush=True)
            else:
                from arm_only_sam3 import segment
                mask, score = segment(raw, name, socket_path=endpoint)
        if mask.shape != depth_m.shape:
            raise RuntimeError("SAM3 mask does not match the captured RGB-D shape")
    with timing.stage("save_observation"):
        np.savez_compressed(output, rgb=rgb, depth_m=depth_m, mask=mask,
            intrinsics=intrinsics, T_camera=transform,
            joints_rad=after, captured_at=captured_at, object_name=name, score=score,
            rgbd_delta_ms=sync["delta_ms"], timestamp_domain=sync["timestamp_domain"],
            rgb_timestamp_ms=sync["color_timestamp_ms"], depth_timestamp_ms=sync["depth_timestamp_ms"],
            sam3_backend="depth_only" if table_depth else ("remote" if remote is not None else "local"))
        Image.fromarray(mask.astype(np.uint8) * 255).save(output.with_name(output.stem + "_mask.png"))
    print(f"Depth table observation={output}" if table_depth else
          f"SAM3 target={name!r} score={score:.3f} observation={output}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--object")
    target.add_argument("--table-depth", action="store_true", help="capture depth for placement; never load SAM3")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    capture_object("depth_table" if args.table_depth else validate_name(args.object),
                   args.output, table_depth=args.table_depth)


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as error:
        print(f"Object observation failed: {error}", file=sys.stderr)
        raise SystemExit(1) from None
