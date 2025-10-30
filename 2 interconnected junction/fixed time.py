import traci
import pandas as pd
import numpy as np

# === SUMO GUI settings ===
SUMO_BINARY = "sumo-gui"
CONFIG_FILE = "6 junction.sumocfg"
MAX_STEPS = 1000
CONTROLLED_TLS = ["clusterJ11_J13_J21_J22", "clusterJ15_J17_J8_J9"]

# === Start SUMO ===
sumo_cmd = [SUMO_BINARY, "-c", CONFIG_FILE, "--start"]
traci.start(sumo_cmd)

step = 0
waiting_times = []
vehicle_speeds = []
avg_wait_log = []
red_light_wait_times = []

signal_changes = {tl: 0 for tl in CONTROLLED_TLS}

try:
    while step < MAX_STEPS:
        traci.simulationStep()

        veh_ids = traci.vehicle.getIDList()
        avg_wait = 0

        if veh_ids:
            waits = [traci.vehicle.getWaitingTime(v) for v in veh_ids]
            avg_wait = np.mean(waits)
            waiting_times.extend(waits)
            vehicle_speeds.extend([traci.vehicle.getSpeed(v) for v in veh_ids])
        avg_wait_log.append((step, avg_wait))

        for tl in CONTROLLED_TLS:
            logic = traci.trafficlight.getAllProgramLogics(tl)[0]
            phase_index = traci.trafficlight.getPhase(tl)
            state = logic.phases[phase_index].state
            lanes = traci.trafficlight.getControlledLanes(tl)

            red_lanes = [lane for i, lane in enumerate(lanes) if state[i] == 'r']
            for lane in red_lanes:
                vehicle_ids = traci.lane.getLastStepVehicleIDs(lane)
                for v in vehicle_ids:
                    red_light_wait_times.append(traci.vehicle.getWaitingTime(v))

            # Automatically advance phase
            phase_duration = logic.phases[phase_index].duration
            if step % phase_duration == 0:
                traci.trafficlight.setPhase(tl, (phase_index + 1) % len(logic.phases))
                signal_changes[tl] += 1

        step += 1

finally:
    traci.close()

# === Save Outputs ===

# Per-step log
pd.DataFrame(avg_wait_log, columns=["Step", "AvgWaitingTime"]).to_csv("fixed_avg_wait_by_step.csv", index=False)

# Summary
summary_df = pd.DataFrame({
    "Metric": [
        "Total Waiting Time (s)",
        "Average Vehicle Waiting Time (s)",
        "Average Red Light Waiting Time (s)",
        "Average Vehicle Speed (km/h)",
        "Number of Signal Changes (J11...J22)",
        "Number of Signal Changes (J15...J9)"
    ],
    "Value": [
        sum(waiting_times),
        np.mean(waiting_times),
        np.mean(red_light_wait_times),
        np.mean(vehicle_speeds) * 3.6,
        signal_changes["clusterJ11_J13_J21_J22"],
        signal_changes["clusterJ15_J17_J8_J9"]
    ]
})

summary_df.to_csv("fixed_results.csv", index=False)

print("✅ Fixed-time controller run complete with red light wait time included.")

