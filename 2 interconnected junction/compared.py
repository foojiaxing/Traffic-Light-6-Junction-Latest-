import pandas as pd
import matplotlib
matplotlib.use('TkAgg')  # Use interactive backend
import matplotlib.pyplot as plt

# === Load Summary Results ===
fixed_summary = pd.read_csv("fixed_results.csv")
fuzzy_summary = pd.read_csv("fuzzy_results_0.3.csv")

# Extract average red light waiting time
avg_fixed_red_wait = float(fixed_summary[fixed_summary["Metric"] == "Average Red Light Waiting Time (s)"]["Value"].values[0])
avg_fuzzy_red_wait = float(fuzzy_summary[fuzzy_summary["Metric"] == "Average Red Light Waiting Time (s)"]["Value"].values[0])

# === Load Per-Step Average Waiting Time Data ===
fixed_avg_df = pd.read_csv("fixed_avg_wait_by_step.csv")
fuzzy_avg_df = pd.read_csv("fuzzy_avg_wait_by_step_0.3.csv")

# === Plot Bar Chart: Average Red Light Waiting Time ===
plt.figure(figsize=(6, 4))
plt.bar(["Fixed-Time", "Fuzzy Logic"], [avg_fixed_red_wait, avg_fuzzy_red_wait], color=["orange", "green"])
plt.title("Average Vehicle Waiting Time at Red Lights")
plt.ylabel("Average Red Light Waiting Time (s)")
plt.tight_layout()
plt.savefig("comparison_red_light_bar_chart.png")
plt.show()

# === Plot Line Graph: Average Waiting Time per Step ===
plt.figure(figsize=(10, 5))
plt.plot(fixed_avg_df["Step"], fixed_avg_df["AvgWaitingTime"], label="Fixed-Time", color="orange")
plt.plot(fuzzy_avg_df["Step"], fuzzy_avg_df["AvgWaitingTime"], label="Fuzzy Logic", color="green")
plt.title("Average Vehicle Waiting Time per Step")
plt.xlabel("Simulation Step")
plt.ylabel("Average Waiting Time (s)")
plt.legend()
plt.grid(True)
plt.tight_layout()
plt.savefig("comparison_avg_wait_line_graph.png")
plt.show()

