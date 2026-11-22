"""Render the merged main scene with the Juyoung v5 launcher in slow motion."""
import argparse
import csv
import math
from pathlib import Path

import imageio_ffmpeg
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import launch

ROOT = Path(__file__).resolve().parent
DEFAULT_DIR = ROOT / "experiments" / "juyoung-v5-apply-2026-11-14"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trace", type=Path, default=DEFAULT_DIR / "main-v5-animated-trace.csv")
    parser.add_argument("--output", type=Path, default=DEFAULT_DIR / "main-v5-launcher-slow.mp4")
    parser.add_argument("--playback", type=float, default=0.2,
                        help="video seconds per simulated second; lower is slower")
    parser.add_argument("--end-time", type=float, default=2.8,
                        help="last simulated time included in the clip")
    args_cli = parser.parse_args()
    if not 0 < args_cli.playback <= 1:
        parser.error("--playback must be greater than 0 and at most 1")
    args_cli.output.parent.mkdir(parents=True, exist_ok=True)

    with args_cli.trace.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    times = np.asarray([float(row["time_s"]) for row in rows])
    ball_xyz = np.asarray([[float(row[k]) for k in ("ball_x_m", "ball_y_m", "ball_z_m")]
                           for row in rows])
    target_tilt = np.radians(np.asarray([float(row["target_tilt_deg"]) for row in rows]))
    first_contact = next((float(row["contact_sample_time_s"]) for row in rows
                          if row["ball_target_contact"] == "True"), None)
    toppled_at = next((float(row["time_s"]) for row in rows if row["toppled"] == "True"), None)

    sim_args = launch.arguments(["--headless", "--juyoung-v5-launcher"])
    model = launch.load_model(sim_args)
    model.vis.global_.offwidth = 1280
    model.vis.global_.offheight = 720
    model.vis.headlight.ambient[:] = (0.45, 0.45, 0.45)
    model.vis.headlight.diffuse[:] = (0.8, 0.8, 0.8)
    model.geom_rgba[model.geom("ball_geom").id] = (0.08, 0.52, 0.98, 1.0)
    for name, color in (("launcher_lever_visual", (0.96, 0.34, 0.06, 1.0)),
                        ("launcher_sear_visual", (0.95, 0.72, 0.12, 1.0))):
        body_id = model.body(name).id
        model.geom_rgba[model.body_geomadr[body_id]] = color
    data = mujoco.MjData(model)
    ball_adr = model.joint("ball_free").qposadr[0]
    target_adr = model.joint("target_hinge").qposadr[0]

    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(camera)
    camera.lookat[:] = (-0.02, 0.0, 0.32)
    camera.distance = 0.70
    camera.azimuth = 90
    camera.elevation = -12

    font = ImageFont.load_default()
    total_frames = math.ceil(args_cli.end_time / args_cli.playback * 30)
    writer = imageio_ffmpeg.write_frames(
        str(args_cli.output), (1280, 720), fps=30, codec="libx264", quality=8,
        pix_fmt_out="yuv420p", output_params=["-movflags", "+faststart"])
    writer.send(None)
    try:
        with mujoco.Renderer(model, height=720, width=1280) as renderer:
            for frame in range(total_frames):
                sim_time = min(args_cli.end_time, frame / 30 * args_cli.playback)
                index = min(int(np.searchsorted(times, sim_time)), len(times) - 1)
                if index and abs(times[index - 1] - sim_time) < abs(times[index] - sim_time):
                    index -= 1
                data.qpos[ball_adr:ball_adr + 3] = ball_xyz[index]
                data.qpos[ball_adr + 3:ball_adr + 7] = (1, 0, 0, 0)
                data.qpos[target_adr] = target_tilt[index]
                data.time = sim_time
                launch.animate_launcher(model, data, sim_args)
                lever_deg, plunger_m, _ = launch.launcher_pose(sim_time, sim_args)
                mujoco.mj_forward(model, data)

                if sim_time < sim_args.launch_delay - 0.03:
                    camera.lookat[:] = (-0.02, 0.0, 0.32)
                    camera.distance = 0.70
                    camera.azimuth = 90
                else:
                    camera.lookat[:] = (0.62, 0.0, 0.30)
                    camera.distance = 2.1
                    camera.azimuth = 90
                    camera.elevation = -20
                renderer.update_scene(data, camera=camera)
                image = Image.fromarray(renderer.render())
                draw = ImageDraw.Draw(image, "RGBA")
                draw.rectangle((0, 0, 1280, 88), fill=(13, 22, 34, 238))
                draw.text((28, 16), "JUYOUNG V5 LAUNCHER  |  MAIN SCENE", font=font, fill="white")
                draw.text((28, 49), f"SLOW PLAYBACK  {args_cli.playback:.1f}x", font=font,
                          fill=(153, 223, 196))
                if sim_time < sim_args.launch_delay:
                    draw.rounded_rectangle((985, 112, 1255, 310), radius=12,
                                           fill=(13, 22, 34, 225), outline=(106, 142, 172, 220), width=2)
                    draw.text((1002, 126), "V5 MECHANISM", font=font, fill="white")
                    draw.text((1002, 151), f"lever {lever_deg:+5.1f} deg", font=font,
                              fill=(255, 166, 92))
                    pivot = (1123, 232)
                    angle = math.radians(lever_deg)
                    tip = (int(pivot[0] + 58 * math.cos(angle)),
                           int(pivot[1] - 58 * math.sin(angle)))
                    draw.line((pivot, tip), fill=(255, 128, 45), width=8)
                    draw.ellipse((pivot[0] - 7, pivot[1] - 7, pivot[0] + 7, pivot[1] + 7),
                                 fill=(245, 220, 190))
                    stroke_mm = max(0.0, min(50.0, -plunger_m * 1000.0))
                    draw.text((1002, 258), f"plunger {stroke_mm:4.0f} / 50 mm", font=font,
                              fill=(128, 217, 255))
                    draw.rectangle((1002, 280, 1238, 292), outline=(150, 177, 197), width=1)
                    draw.rectangle((1003, 281, 1003 + int(234 * stroke_mm / 50), 291),
                                   fill=(43, 174, 219))
                if sim_time < 0.10:
                    status = "LOAD: lever pulls plunger back"
                elif sim_time < 1.10:
                    status = "COCKED: ball held at muzzle"
                elif sim_time < 1.437:
                    status = "LEVER RETURN"
                elif sim_time < 1.557:
                    status = "SEAR CATCH"
                elif sim_time < sim_args.launch_delay:
                    status = "RELEASE"
                elif first_contact is not None and sim_time < first_contact:
                    status = "BALL IN FLIGHT"
                elif toppled_at is not None and sim_time >= toppled_at:
                    status = "TOPPLE CONFIRMED"
                else:
                    status = "TARGET IMPACT"
                draw.rectangle((0, 625, 1280, 720), fill=(13, 22, 34, 238))
                tilt_deg = abs(math.degrees(float(target_tilt[index])))
                draw.text((28, 644), f"{status}   |   sim {sim_time:4.2f}s   |   target tilt {tilt_deg:4.1f} deg",
                          font=font, fill="white")
                draw.text((28, 675), "40 mm ball appearance; main scene retains its 100 g impact mass.",
                          font=font, fill=(190, 213, 232))
                writer.send(np.asarray(image))
    finally:
        writer.close()

    print(f"video={args_cli.output.resolve()}")
    print(f"playback={args_cli.playback}x; duration_s={total_frames / 30:.2f}; "
          f"contact_s={first_contact}; toppled_at_s={toppled_at}")


if __name__ == "__main__":
    main()
