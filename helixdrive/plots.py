"""Plots for MIL/SIL/HIL runs (matplotlib, optional dependency)."""
from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

STATE_NAMES = ["IDLE", "CAL_ADC", "ALIGN", "RUN", "FAULT"]


def _axes(title: str):
    fig, ax = plt.subplots(3, 1, figsize=(9, 7.5), sharex=True, constrained_layout=True)
    fig.suptitle(title)
    return fig, ax


def plot_run(log: dict, path: Path, title: str) -> None:
    fig, ax = _axes(title)
    t = log["t"]
    ax[0].plot(t, log["p_ref"], "--", label="trajectory p_ref")
    ax[0].plot(t, log["q_true"], label="joint q (plant)")
    ax[0].set_ylabel("joint angle [rad]")
    ax[0].legend(loc="best")
    ax[1].plot(t, log["iq_ref"], "--", label="iq_ref")
    ax[1].plot(t, log["iq"], lw=0.6, label="iq")
    ax[1].set_ylabel("q-axis current [A]")
    ax[1].legend(loc="best")
    ax[2].step(t, log["state"], where="post")
    ax[2].set_yticks(range(5), STATE_NAMES)
    ax[2].set_xlabel("time [s]")
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_compare(a: dict, b: dict, path: Path, title: str, labels=("HIL (QEMU)", "SIL (host)")) -> None:
    fig, ax = _axes(title)
    t = a["t"]
    ax[0].plot(t, a["p_ref"], "k--", lw=0.8, label="trajectory")
    ax[0].plot(t, a["q_true"], label=labels[0])
    ax[0].plot(t, b["q_true"], ":", label=labels[1])
    ax[0].set_ylabel("joint angle [rad]")
    ax[0].legend(loc="best")
    ax[1].plot(t, a["iq"], lw=0.6, label=labels[0])
    ax[1].plot(t, b["iq"], lw=0.6, alpha=0.7, label=labels[1])
    ax[1].set_ylabel("iq [A]")
    ax[1].legend(loc="best")
    ax[2].semilogy(t, np.abs(a["q_true"] - b["q_true"]) + 1e-12)
    ax[2].set_ylabel("|q difference| [rad]")
    ax[2].set_xlabel("time [s]")
    fig.savefig(path, dpi=130)
    plt.close(fig)
