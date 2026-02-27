
import argparse
import pandas as pd
import matplotlib.pyplot as plt

def load_csv(path):
    with open(path, "r") as f:
        lines = f.readlines()

    header_idx = None
    for i, line in enumerate(lines):
        if line.startswith("time_ms"):
            header_idx = i
            break

    if header_idx is None:
        raise RuntimeError("CSV header not found")

    return pd.read_csv(path, skiprows=header_idx)

def main():
    parser = argparse.ArgumentParser(description="Plot motor control run")
    parser.add_argument("file", help="CSV run file")
    args = parser.parse_args()

    df = load_csv(args.file)

    fig, ax1 = plt.subplots()

    ax1.plot(df["time_ms"], df["rpmFilt"], label="RPM")
    ax1.plot(df["time_ms"], df["target"], label="Target", linestyle="--")
    ax1.set_xlabel("Time (ms)")
    ax1.set_ylabel("RPM")
    ax1.legend(loc="upper left")

    if "pwm" in df.columns:
        ax2 = ax1.twinx()
        ax2.plot(df["time_ms"], df["pwm"], color="gray", alpha=0.4)
        ax2.set_ylabel("PWM")

    plt.title(args.file)
    plt.tight_layout()
    plt.show()

if __name__ == "__main__":
    main()
