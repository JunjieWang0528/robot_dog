#!/usr/bin/env python3
"""Offline replay: compare ACT predictions with recorded expert actions."""
from __future__ import annotations

import argparse
import json
import os
import pickle
import sys

import h5py
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import torch

# DETR builds the ACT model by parsing sys.argv, so keep a dummy training argv.
_ORIG_ARGV = sys.argv[:]
sys.argv = [
    "imitate_episodes.py",
    "--ckpt_dir",
    "/tmp/act_offline_eval",
    "--policy_class",
    "ACT",
    "--task_name",
    "sim_go2_d1_tabletop",
    "--batch_size",
    "8",
    "--seed",
    "0",
    "--num_epochs",
    "1",
    "--lr",
    "1e-5",
    "--kl_weight",
    "10",
    "--chunk_size",
    "100",
    "--hidden_dim",
    "512",
    "--dim_feedforward",
    "3200",
]

from constants import SIM_TASK_CONFIGS
from policy import ACTPolicy
from utils import find_episode_path

JOINT_NAMES = [
    "d1_Joint1",
    "d1_Joint2",
    "d1_Joint3",
    "d1_Joint4",
    "d1_Joint5",
    "d1_Joint6",
    "d1_Joint_L",
    "d1_Joint_R",
]


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--ckpt_dir",
        default="/ssd1/wjj/act_train/ckpt/go2_d1_tabletop",
    )
    parser.add_argument("--ckpt_name", default="policy_best.ckpt")
    parser.add_argument(
        "--out_dir",
        default="/ssd1/wjj/act_train/eval/go2_d1_offline",
    )
    parser.add_argument("--chunk_size", type=int, default=100)
    parser.add_argument("--plot_episode", type=int, default=0)
    return parser.parse_args(_ORIG_ARGV[1:])


def load_policy(ckpt_path, camera_names, state_dim, chunk_size):
    policy_config = {
        "lr": 1e-5,
        "num_queries": chunk_size,
        "kl_weight": 10,
        "hidden_dim": 512,
        "dim_feedforward": 3200,
        "lr_backbone": 1e-5,
        "backbone": "resnet18",
        "enc_layers": 4,
        "dec_layers": 7,
        "nheads": 8,
        "camera_names": camera_names,
        "state_dim": state_dim,
    }
    policy = ACTPolicy(policy_config)
    status = policy.load_state_dict(torch.load(ckpt_path, map_location="cuda"))
    print("load status:", status)
    policy.cuda()
    policy.eval()
    return policy


def predict_chunk(policy, qpos, image, stats):
    qpos_norm = (qpos - stats["qpos_mean"]) / stats["qpos_std"]
    image = image.astype(np.float32) / 255.0
    qpos_t = torch.from_numpy(qpos_norm).float().cuda().unsqueeze(0)
    image_t = torch.from_numpy(image).float().cuda()
    image_t = torch.einsum("h w c -> c h w", image_t).unsqueeze(0).unsqueeze(0)
    with torch.inference_mode():
        chunk_norm = policy(qpos_t, image_t).squeeze(0).cpu().numpy()
    return chunk_norm * stats["action_std"] + stats["action_mean"]


def eval_episode(policy, dataset_path, stats, camera_name, chunk_size):
    with h5py.File(dataset_path, "r") as root:
        qpos = root["/observations/qpos"][()]
        action = root["/action"][()]
        images = root[f"/observations/images/{camera_name}"][()]

    horizon = qpos.shape[0]
    pred_first = np.zeros_like(action)
    chunk_l1 = []
    for t in range(horizon):
        chunk = predict_chunk(policy, qpos[t], images[t], stats)
        pred_first[t] = chunk[0]
        valid = min(chunk_size, horizon - t)
        chunk_l1.append(np.mean(np.abs(chunk[:valid] - action[t : t + valid])))

    first_abs = np.abs(pred_first - action)
    return {
        "horizon": int(horizon),
        "first_step_mae": float(first_abs.mean()),
        "first_step_mae_per_joint": first_abs.mean(axis=0).tolist(),
        "chunk_mae": float(np.mean(chunk_l1)),
        "expert": action,
        "pred_first": pred_first,
    }


def plot_episode(expert, pred, out_path, episode_id):
    t = np.arange(expert.shape[0])
    fig, axes = plt.subplots(4, 2, figsize=(12, 10), sharex=True)
    for i, ax in enumerate(axes.flat):
        ax.plot(t, expert[:, i], label="expert", linewidth=1.5)
        ax.plot(t, pred[:, i], label="pred", linewidth=1.2)
        ax.set_title(JOINT_NAMES[i])
        ax.grid(True, alpha=0.3)
    axes[0, 0].legend()
    fig.suptitle(f"episode_{episode_id:03d} first-step action replay")
    fig.tight_layout()
    fig.savefig(out_path, dpi=140)
    plt.close(fig)


def main():
    args = parse_args()
    os.makedirs(args.out_dir, exist_ok=True)

    task = SIM_TASK_CONFIGS["sim_go2_d1_tabletop"]
    stats_path = os.path.join(args.ckpt_dir, "dataset_stats.pkl")
    ckpt_path = os.path.join(args.ckpt_dir, args.ckpt_name)
    with open(stats_path, "rb") as f:
        stats = pickle.load(f)

    policy = load_policy(
        ckpt_path,
        task["camera_names"],
        task["state_dim"],
        args.chunk_size,
    )

    reports = []
    all_first = []
    all_chunk = []
    plot_payload = None
    for episode_id in range(task["num_episodes"]):
        path = find_episode_path(task["dataset_dir"], episode_id)
        result = eval_episode(
            policy, path, stats, task["camera_names"][0], args.chunk_size
        )
        reports.append(
            {
                "episode": episode_id,
                "horizon": result["horizon"],
                "first_step_mae": result["first_step_mae"],
                "chunk_mae": result["chunk_mae"],
                "first_step_mae_per_joint": result["first_step_mae_per_joint"],
            }
        )
        all_first.append(result["first_step_mae"])
        all_chunk.append(result["chunk_mae"])
        print(
            f"episode_{episode_id:03d} T={result['horizon']} "
            f"first_mae={result['first_step_mae']:.4f} "
            f"chunk_mae={result['chunk_mae']:.4f}"
        )
        if episode_id == args.plot_episode:
            plot_payload = result

    if plot_payload is not None:
        plot_path = os.path.join(
            args.out_dir, f"episode_{args.plot_episode:03d}_replay.png"
        )
        plot_episode(
            plot_payload["expert"],
            plot_payload["pred_first"],
            plot_path,
            args.plot_episode,
        )
        print("saved plot", plot_path)

    summary = {
        "ckpt": ckpt_path,
        "num_episodes": task["num_episodes"],
        "mean_first_step_mae": float(np.mean(all_first)),
        "mean_chunk_mae": float(np.mean(all_chunk)),
        "mean_first_step_mae_per_joint": np.mean(
            [r["first_step_mae_per_joint"] for r in reports], axis=0
        ).tolist(),
        "joint_names": JOINT_NAMES,
        "episodes": reports,
        "note": "MAE is in radians. first_step uses predicted chunk[0]; chunk uses up to 100 future expert actions.",
    }
    summary_path = os.path.join(args.out_dir, "summary.json")
    with open(summary_path, "w") as f:
        json.dump(summary, f, indent=2)
    print("==== summary ====")
    print(f"mean first-step MAE: {summary['mean_first_step_mae']:.4f} rad")
    print(f"mean chunk MAE:      {summary['mean_chunk_mae']:.4f} rad")
    for name, mae in zip(JOINT_NAMES, summary["mean_first_step_mae_per_joint"]):
        print(f"  {name}: {mae:.4f}")
    print("saved", summary_path)


if __name__ == "__main__":
    main()
