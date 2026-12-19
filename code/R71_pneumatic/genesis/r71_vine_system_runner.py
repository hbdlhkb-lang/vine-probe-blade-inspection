#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Runner for r71_genesis_vine_system: builds the scene and runs solver-driven growth + real imaging."""
from __future__ import annotations
import argparse, csv, json, math, os, time
import numpy as np

import r71_genesis_vine_system as V
import r71_retraction_motor as M


def obstacle_specs():
    return [
        {"kind": "bolt", "x": 0.62, "y": V.LOWER_Y + 0.004, "z": 0.0, "r": 0.004},
        {"kind": "bracket", "x": 1.10, "y": V.LOWER_Y + 0.006, "z": 0.008, "r": 0.006},
        {"kind": "bolt", "x": 1.65, "y": V.LOWER_Y + 0.003, "z": -0.006, "r": 0.0035},
    ]


def build_scene(gs, args, verts0, faces0, obstacles):
    vis = gs.options.VisOptions(
        background_color=(0.04, 0.06, 0.09),
        ambient_light=(0.28, 0.30, 0.34),
        shadow=True,
        lights=[
            gs.options.vis.PointLight(pos=(x, 0.22, 0.10),
                                      color=(1.0, 0.93, 0.82), intensity=2.4)
            for x in (0.25, 0.85, 1.45)
        ],
    )
    scene = gs.Scene(
        # 场景布局：x=生长方向，y=上下（下壁在 LOWER_Y），z=腹板方向。
        # 重力必须沿 -y，否则整间“叶片内腔”会沿 z 坠出视野。
        sim_options=gs.options.SimOptions(dt=args.dt, gravity=(0.0, -9.81, 0.0)),
        vis_options=vis,
        show_viewer=False,
    )
    floor_s = gs.surfaces.DiffuseSurface(color=(0.22, 0.25, 0.27), roughness=0.9)
    wall_s = gs.surfaces.DiffuseSurface(color=(0.35, 0.28, 0.20), roughness=0.95)
    scene.add_entity(
        morph=gs.morphs.Box(pos=(1.5, V.LOWER_Y - 0.01, 0.0), size=(3.2, 0.02, 0.60), fixed=True),
        material=gs.materials.Rigid(), surface=floor_s,
    )
    for z in (-V.WEB_Z, V.WEB_Z):
        scene.add_entity(
            morph=gs.morphs.Box(pos=(1.5, 0.0, z), size=(3.2, 0.30, 0.006), fixed=True),
            material=gs.materials.Rigid(), surface=wall_s,
        )
    ob_s = gs.surfaces.DiffuseSurface(color=(0.85, 0.30, 0.18), roughness=0.6,
                                      double_sided=True)
    for ob in obstacles:
        scene.add_entity(
            morph=gs.morphs.Sphere(pos=(ob["x"], ob["y"], ob["z"]), radius=ob["r"], fixed=True),
            material=gs.materials.Rigid(), surface=ob_s,
        )
    # 成像靶标：给尖端相机提供可辨识的高对比特征（不是预设轨迹）
    target_s = gs.surfaces.DiffuseSurface(color=(0.06, 0.10, 0.16), roughness=0.8,
                                          double_sided=True)
    scene.add_entity(
        morph=gs.morphs.Box(pos=(1.25, 0.0, 0.0), size=(0.006, 0.07, 0.07), fixed=True),
        material=gs.materials.Rigid(), surface=target_s,
    )
    for i, (yy, zz, col) in enumerate([
        (-0.018, -0.018, (0.95, 0.15, 0.12)),
        (-0.018,  0.018, (0.15, 0.75, 0.25)),
        ( 0.018, -0.018, (0.95, 0.80, 0.15)),
        ( 0.018,  0.018, (0.20, 0.45, 0.95)),
    ]):
        scene.add_entity(
            morph=gs.morphs.Box(pos=(1.246, yy, zz), size=(0.004, 0.012, 0.012), fixed=True),
            material=gs.materials.Rigid(),
            surface=gs.surfaces.DiffuseSurface(color=col, roughness=0.7,
                                                double_sided=True),
        )
    import trimesh
    tmp_obj = os.path.join(args.out, "vine_mesh.obj")
    mesh = trimesh.Trimesh(vertices=np.asarray(verts0, float),
                           faces=np.asarray(faces0, int), process=False)
    # 顶点色写进 OBJ，Genesis 动态网格据此取藤蔓膜的银/暖白色，而不是默认蓝。
    vc = np.zeros((len(verts0), 4), dtype=np.uint8)
    vc[:, :3] = (230, 214, 170)   # 暖银白膜色
    vc[:, 3] = 255
    mesh.visual.vertex_colors = vc
    obj_str = trimesh.exchange.obj.export_obj(mesh, include_color=True)
    with open(tmp_obj, "w", encoding="utf-8") as fh:
        fh.write(obj_str)
    vine_s = gs.surfaces.DiffuseSurface(color=(0.93, 0.72, 0.18), roughness=0.75,
                                        double_sided=True)
    vine = scene.add_entity(
        spec=gs.entities.Kinematic(
            morph=gs.morphs.Mesh(file=tmp_obj),
            material=gs.materials.Kinematic(),
            surface=vine_s,
            dynamic_vertices=gs.surfaces.DynamicVertices(is_batched=True),
        ),
    )
    spool = scene.add_entity(
        spec=gs.entities.Kinematic(
            morph=gs.morphs.Cylinder(pos=(0.0, 0.0, 0.0), radius=0.03, height=0.02,
                                     euler=(90.0, 0.0, 0.0)),
            material=gs.materials.Kinematic(),
            surface=gs.surfaces.DiffuseSurface(color=(0.45, 0.48, 0.52), roughness=0.5),
        ),
    )
    cam_tip = scene.add_camera(res=(320, 240), pos=(0.30, 0.0, 0.0),
                               lookat=(0.60, 0.0, 0.0), fov=70)
    cam_over = scene.add_camera(res=(480, 320), pos=(1.2, 0.55, 0.75),
                                lookat=(0.9, 0.0, 0.0), fov=60)
    # 侧视展示相机：跟随尖端，从外上方斜看一段圆管本体 + 前端圆口。
    # 只用于展示“圆管伸出”的形态，不参与尖端成像任务（module 2）。
    cam_side = scene.add_camera(res=(640, 480), pos=(0.0, 0.16, 0.14),
                                lookat=(0.3, 0.0, 0.0), fov=55)
    scene.build()
    return scene, vine, spool, cam_tip, cam_over, cam_side


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=3.0)
    ap.add_argument("--dt", type=float, default=0.02)
    ap.add_argument("--out", default="D:/Genesis/r71_out/system_v1")
    ap.add_argument("--no-render", action="store_true")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    import genesis as gs
    gs.init(backend=gs.gpu, precision="32", logging_level="warning")
    obstacles = obstacle_specs()
    nodes = V.initial_centerline()
    gas = V.GasState(V.V0 * V.P_ATM / (V.R_AIR * V.T_GAS), V.V0, V.P_ATM)
    verts0, faces0 = V.build_vine_mesh(nodes, grown_x=V.L_INITIAL)
    scene, vine, spool, cam_tip, cam_over, cam_side = build_scene(gs, args, verts0, faces0, obstacles)

    from PIL import Image
    frames_dir = os.path.join(args.out, "frames")
    os.makedirs(frames_dir, exist_ok=True)
    rows = []
    trajectory_nodes = []  # full 9-node path for downstream geometry audit
    n_steps = int(args.duration / args.dt)
    t0 = time.time()
    grown_x = V.L_INITIAL
    retract = 0.0
    # 真实卷筒回收电机状态(与生长解耦):从最终部属长度收回到 L_INITIAL。
    # 回收触发点仍按时间分段(工程演示),但一旦触发,回收速度/电流/转矩
    # 全部由电机动力学方程解出,不再是预设的 0.5 m/s。
    RETRACT_START = int(0.8 * n_steps)
    motor = None
    motor_tel = {"u_V": 0.0, "i_A": 0.0, "tau_m_Nm": 0.0,
                 "v_retract_mps": 0.0, "t_line": 0.0}

    for step in range(n_steps + 1):
        t = step * args.dt
        gas, dl, q_lmin, phase = V.advance_gas(gas, args.dt)

        retract_step = 0.0
        if step > RETRACT_START:
            # 回收阶段:关泵停止生长(生长量置零),由电机动力学决定回拉量。
            dl = 0.0
            phase = "RETRACTING"
            if motor is None:
                # 电机接管时的部署长度 = 当前已生长长度
                motor = M.MotorState(theta=0.0, omega=0.0,
                                     deployed=float(grown_x - retract),
                                     v_prev=0.0, integ=0.0)
            deployed_before = motor.deployed
            motor, mt = M.step_motor(motor, M.U_MAX, args.dt,
                                     target=V.L_INITIAL, deployed_min=V.L_INITIAL)
            retract_step = deployed_before - motor.deployed
            retract += retract_step
            motor_tel = mt
        net_dl = dl - retract_step
        if abs(net_dl) > 1e-9:
            nodes, qinfo = V.solve_centerline(nodes, net_dl, args.dt, obstacles)
        else:
            qinfo = {"qp_ok": True, "status": 0, "message": "pressurizing", "contact_proxy": 0.0}
        if retract_step > 0:
            # 回收把气体排出，体积随部署长度减小；压力保持求解得到的当前值。
            gas.volume = max(V.V0, gas.volume - V.A_GAS * retract_step)
            gas.mass = gas.p_abs * gas.volume / (V.R_AIR * V.T_GAS)
        grown_x += dl
        verts, faces = V.build_vine_mesh(nodes, grown_x=grown_x, retract=retract)
        vine.set_vverts(verts)
        lip = V.ring_frame_center(verts, int(V.N_PATH * 0.45) + 1)
        tang = V.tip_tangent(nodes)
        cam_in = lip - 0.020 * tang          # 相机在开口尖端内侧，沿切线向前看
        cam_look = lip + 0.060 * tang
        cam_tip.set_pose(pos=tuple(float(v) for v in cam_in),
                         lookat=tuple(float(v) for v in cam_look))
        # 侧视展示相机：从尖端侧上方斜看管体，圆口与圆柱壁都进入画面。
        # 位置由求解出的尖端 + 切线给出，随生长前移，不是预设轨迹。
        side_pos = tip3 = nodes[-1]
        side_pos = np.asarray(tip3) + np.array([0.05, 0.115, 0.175])
        side_look = np.asarray(tip3) - 0.16 * tang
        cam_side.set_pose(pos=tuple(float(v) for v in side_pos),
                          lookat=tuple(float(v) for v in side_look))
        # 卷筒转角 = 电机状态积分出的真实角(由电机动力学解出,非预设)。
        ang = motor.theta if motor is not None else (retract / M.R_SPOOL)
        spool.set_quat((0.0, 0.0, math.sin(ang * 0.5), math.cos(ang * 0.5)))
        scene.step()
        if (not args.no_render) and (step % 10 == 0):
            rgb, depth, seg, normal = cam_tip.render(rgb=True, depth=True,
                                                      segmentation=True, normal=True)
            Image.fromarray((rgb * 255).astype(np.uint8)).save(
                os.path.join(frames_dir, f"tip_{step:04d}.png"))
            if step % 40 == 0:
                rgbo = cam_over.render(rgb=True)[0]
                Image.fromarray((rgbo * 255).astype(np.uint8)).save(
                    os.path.join(frames_dir, f"over_{step:04d}.png"))
            rgbs = cam_side.render(rgb=True)[0]
            Image.fromarray((rgbs * 255).astype(np.uint8)).save(
                os.path.join(frames_dir, f"side_{step:04d}.png"))
        trajectory_nodes.append(np.asarray(nodes, dtype=float).copy())
        chain_len = float(np.sum(np.linalg.norm(np.diff(nodes, axis=0), axis=1)))
        rows.append({
            "step": step, "time_s": round(t, 4),
            "p_gauge_Pa": round(gas.p_g, 1), "phase": phase,
            "Q_free_L_min": round(q_lmin, 3),
            "grown_length_m": round(grown_x, 4),
            "deployed_length_m": round(max(V.L_INITIAL, grown_x - retract), 4),
            "centerline_len_m": round(chain_len, 4),
            "tip_x_mm": round(float(nodes[-1, 0]) * 1000, 3),
            "tip_y_mm": round(float(nodes[-1, 1]) * 1000, 3),
            "tip_z_mm": round(float(nodes[-1, 2]) * 1000, 3),
            "qp_ok": int(qinfo["qp_ok"]),
            "contact_proxy": round(float(qinfo["contact_proxy"]), 4),
            "retract_m": round(retract, 4),
            "motor_u_V": round(float(motor_tel["u_V"]), 3),
            "motor_i_A": round(float(motor_tel["i_A"]), 3),
            "motor_tau_Nm": round(float(motor_tel["tau_m_Nm"]), 5),
            "motor_v_mps": round(float(motor_tel["v_retract_mps"]), 5),
            "tension_N": round(float(motor_tel["t_line"]), 4),
        })
        if step % 25 == 0:
            print(f"t={t:5.2f}s p={gas.p_g/1000:5.2f}kPa L={grown_x:5.3f}m "
                  f"tipx={nodes[-1,0]*1000:6.1f}mm qp={qinfo['qp_ok']} {phase}", flush=True)

    with open(os.path.join(args.out, "telemetry.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
    np.savez_compressed(os.path.join(args.out, "centerline_trajectory.npz"),
                        nodes=np.asarray(trajectory_nodes, dtype=float))
    report = {
        "track": "S-v2",
        "centerline_trajectory_npz": "centerline_trajectory.npz",
        "model": "Genesis 1.6 solver-driven vine structure + real camera imaging",
        "structure": "swept double-wall tube (OD50/ID48.5), open tip, fold lip, inner tail",
        "driver": "gas closure + constrained QP centerline (non-prescribed)",
        "retraction": "lumped DC-motor + spool + line tension dynamics (voltage/current/torque solved, not fixed 0.5 m/s)",
        "not_claimed": "no point-wise material eversion; retraction is lumped DC-motor dynamics (not material-level dynamics), trigger remains time-phased; line-tension parameters await bench calibration; no spool-layer build-up or gear backlash",
        "duration_s": args.duration, "dt_s": args.dt,
        "final_grown_length_m": grown_x,
        "final_retract_m": retract,
        "final_deployed_length_m": max(V.L_INITIAL, grown_x - retract),
        "final_length_m": max(V.L_INITIAL, grown_x - retract),
        "final_tip_x_mm": float(nodes[-1, 0]) * 1000,
        "qp_all_ok": all(r["qp_ok"] for r in rows),
        "frames": len([f for f in os.listdir(frames_dir) if f.startswith("tip_")]),
        "side_frames": len([f for f in os.listdir(frames_dir) if f.startswith("side_")]),
        "tube_radius_m": V.R_OUT,
        "tube_inner_radius_m": V.R_IN,
        "tube_axial_rings": V.N_PATH,
        "tube_radial_segments": V.NR,
        "wall_seconds": round(time.time() - t0, 1),
        "obstacles": obstacles,
    }
    with open(os.path.join(args.out, "report.json"), "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2, ensure_ascii=False)
    print("DONE", json.dumps({k: report[k] for k in ("final_length_m", "qp_all_ok", "frames", "wall_seconds")}), flush=True)


if __name__ == "__main__":
    main()
