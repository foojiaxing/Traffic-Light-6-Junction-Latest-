import traci
import numpy as np
import pandas as pd
import skfuzzy as fuzz
from skfuzzy import control as ctrl

# === SUMO GUI settings ===
SUMO_BINARY = "sumo-gui"
CONFIG_FILE = "6 junction.sumocfg"
MAX_STEPS = 1000
DECISION_INTERVAL = 60
threshold_values = [0.3, 0.35, 0.4, 0.45, 0.5, 0.6]

CONTROLLED_TLS = ["clusterJ11_J13_J21_J22", "clusterJ15_J17_J8_J9"]

# === Fuzzy Logic Setup ===
N_r = ctrl.Antecedent(np.arange(0, 31, 1), 'N_r')
N_g = ctrl.Antecedent(np.arange(0, 31, 1), 'N_g')
W_max = ctrl.Antecedent(np.arange(0, 151, 1), 'W_max')
urgency = ctrl.Consequent(np.arange(0, 1.1, 0.1), 'urgency')

N_r['low'] = fuzz.trimf(N_r.universe, [0, 0, 10])
N_r['moderate'] = fuzz.trimf(N_r.universe, [5, 15, 25])
N_r['high'] = fuzz.trimf(N_r.universe, [20, 30, 30])

N_g['low'] = fuzz.trimf(N_g.universe, [0, 0, 10])
N_g['moderate'] = fuzz.trimf(N_g.universe, [5, 15, 25])
N_g['high'] = fuzz.trimf(N_g.universe, [20, 30, 30])

W_max['low'] = fuzz.trimf(W_max.universe, [0, 0, 30])
W_max['moderate'] = fuzz.trimf(W_max.universe, [20, 50, 100])
W_max['high'] = fuzz.trimf(W_max.universe, [80, 150, 150])

urgency['low'] = fuzz.trimf(urgency.universe, [0, 0, 0.5])
urgency['medium'] = fuzz.trimf(urgency.universe, [0.25, 0.5, 0.75])
urgency['high'] = fuzz.trimf(urgency.universe, [0.5, 1.0, 1.0])

rules = [
    ctrl.Rule(N_r['high'] & W_max['high'], urgency['high']),
    ctrl.Rule(N_r['moderate'] & W_max['moderate'], urgency['medium']),
    ctrl.Rule(N_r['low'] & W_max['low'], urgency['low']),
    ctrl.Rule(N_r['high'] & N_g['low'], urgency['high']),
    ctrl.Rule(N_r['moderate'] & N_g['moderate'], urgency['medium']),
    ctrl.Rule(N_r['low'] & N_g['high'], urgency['low']),
]

urgency_ctrl = ctrl.ControlSystem(rules)
urgency_sim = ctrl.ControlSystemSimulation(urgency_ctrl)

def fuzzyControllerFunction(Nr, Ng, Wmax):
    global urgency_sim
    try:
        urgency_sim = ctrl.ControlSystemSimulation(urgency_ctrl)
        Nr = min(max(Nr, 0), 30)
        Ng = min(max(Ng, 0), 30)
        Wmax = min(max(Wmax, 0), 150)
        urgency_sim.input['N_r'] = Nr
        urgency_sim.input['N_g'] = Ng
        urgency_sim.input['W_max'] = Wmax
        urgency_sim.compute()
        return urgency_sim.output['urgency']
    except Exception as e:
        print(f"⚠️ FIS ERROR: {e} → Nr={Nr}, Ng={Ng}, Wmax={Wmax}")
        return 0.0

# === Batch Simulation for Multiple FIS Thresholds ===
for FIS_THRESHOLD in threshold_values:
    print(f"🚦 Running with FIS_THRESHOLD = {FIS_THRESHOLD}")
    sumo_cmd = [SUMO_BINARY, "-c", CONFIG_FILE, "--start"]
    traci.start(sumo_cmd)

    step = 0
    last_switch_time = {tl: -DECISION_INTERVAL for tl in CONTROLLED_TLS}
    signal_changes = {tl: 0 for tl in CONTROLLED_TLS}
    waiting_times = []
    vehicle_speeds = []
    avg_wait_log = []
    fuzzy_log = []
    red_light_wait_times = []  # ← new for red light waiting time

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

            if step % DECISION_INTERVAL == 0:
                for tl in CONTROLLED_TLS:
                    lanes = traci.trafficlight.getControlledLanes(tl)
                    logic = traci.trafficlight.getAllProgramLogics(tl)[0]
                    phase_index = traci.trafficlight.getPhase(tl)
                    state = logic.phases[phase_index].state

                    red_lanes = [lane for i, lane in enumerate(lanes) if state[i] == 'r']
                    green_lanes = [lane for i, lane in enumerate(lanes) if state[i] == 'g']

                    N_r = sum(traci.lane.getLastStepVehicleNumber(l) for l in red_lanes)
                    N_g = sum(traci.lane.getLastStepVehicleNumber(l) for l in green_lanes)

                    red_waits = []
                    for l in red_lanes:
                        for v in traci.lane.getLastStepVehicleIDs(l):
                            wt = traci.vehicle.getWaitingTime(v)
                            red_waits.append(wt)
                            red_light_wait_times.append(wt)

                    W_max = max(red_waits) if red_waits else 0

                    output = fuzzyControllerFunction(N_r, N_g, W_max)
                    fuzzy_log.append((step, tl, N_r, N_g, W_max, round(output, 3)))

                    if output >= FIS_THRESHOLD and (step - last_switch_time[tl]) >= DECISION_INTERVAL:
                        traci.trafficlight.setPhase(tl, (phase_index + 1) % len(logic.phases))
                        signal_changes[tl] += 1
                        last_switch_time[tl] = step
                        print(f"[{step}] 🔄 Toggled {tl} | Output={output:.2f}")
                    else:
                        print(f"[{step}] ❌ No toggle for {tl} | Output={output:.2f}")

            step += 1

    finally:
        traci.close()

    # === Save CSVs ===
    pd.DataFrame(avg_wait_log, columns=["Step", "AvgWaitingTime"]).to_csv(f"fuzzy_avg_wait_by_step_{FIS_THRESHOLD}.csv", index=False)
    pd.DataFrame(fuzzy_log, columns=["Step", "TLS", "N_r", "N_g", "W_max", "Output"]).to_csv(f"fuzzy_decisions_{FIS_THRESHOLD}.csv", index=False)

    summary_df = pd.DataFrame({
        "Metric": [
            "Total Waiting Time (s)",
            "Average Vehicle Waiting Time (s)",
            "Average Red Light Waiting Time (s)",  # ← new
            "Average Vehicle Speed (km/h)",
            "FIS Threshold",
            "Fuzzy Logic Controller Wait Time (s)",
            "Number of Signal Changes (J11...J22)",
            "Number of Signal Changes (J15...J9)"
        ],
        "Value": [
            sum(waiting_times),
            np.mean(waiting_times),
            np.mean(red_light_wait_times) if red_light_wait_times else 0,  # ← new
            np.mean(vehicle_speeds) * 3.6,
            FIS_THRESHOLD,
            sum(waiting_times),
            signal_changes["clusterJ11_J13_J21_J22"],
            signal_changes["clusterJ15_J17_J8_J9"]
        ]
    })
    summary_df.to_csv(f"fuzzy_results_{FIS_THRESHOLD}.csv", index=False)

    print(f"✅ Done for FIS_THRESHOLD = {FIS_THRESHOLD}")



