import math
import sys
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

sys.dont_write_bytecode = True

import streamlit as st
from streamlit.runtime.scriptrunner import get_script_run_ctx

import uav_program as core


# ΠΑΡΑΜΕΤΡΟΙ ΤΩΝ 30 ΑΡΧΙΚΩΝ ΔΟΚΙΜΩΝ
# ΑΡΙΘΜΟΣ, ΠΛΗΘΟΣ UAV, ΜΠΑΤΑΡΙΑ (MJ), ΕΦΕΔΡΕΙΑ (%), ΑΝΕΜΟΣ ΑΝΑ ΖΩΝΗ (m/s), ΚΑΤΕΥΘΥΝΣΗ, ΒΑΡΟΣ ΕΝΕΡΓΕΙΑΣ, ΔΙΑΧΩΡΙΣΜΟΣ (m)
TRIALS = {
    1: (8, 3.6, 20.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    2: (8, 3.6, 20.0, (1.0, 2.0, 3.0), 90.0, 0.5, 5.0),
    3: (8, 3.6, 20.0, (1.5, 3.0, 4.5), 90.0, 0.5, 5.0),
    4: (8, 3.6, 20.0, (2.5, 5.0, 7.5), 90.0, 0.5, 5.0),
    5: (8, 3.6, 20.0, (3.0, 6.0, 9.0), 90.0, 0.5, 5.0),
    6: (8, 3.6, 20.0, (3.2, 6.4, 9.6), 90.0, 0.5, 5.0),
    7: (8, 3.6, 20.0, (2.0, 4.0, 6.0), 0.0, 0.5, 5.0),
    8: (8, 3.6, 20.0, (2.0, 4.0, 6.0), 180.0, 0.5, 5.0),
    9: (8, 3.6, 20.0, (2.0, 4.0, 6.0), 270.0, 0.5, 5.0),
    10: (8, 3.6, 20.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    11: (8, 3.6, 20.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    12: (8, 3.6, 20.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    13: (8, 3.6, 20.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    14: (8, 3.6, 20.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    15: (8, 3.6, 20.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    16: (8, 3.6, 20.0, (2.0, 4.0, 6.0), 90.0, 0.0, 5.0),
    17: (8, 3.6, 20.0, (2.0, 4.0, 6.0), 90.0, 0.25, 5.0),
    18: (8, 3.6, 20.0, (2.0, 4.0, 6.0), 90.0, 0.75, 5.0),
    19: (8, 3.6, 20.0, (2.0, 4.0, 6.0), 90.0, 1.0, 5.0),
    20: (8, 3.0, 20.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    21: (8, 3.3, 20.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    22: (8, 3.9, 20.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    23: (8, 4.2, 20.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    24: (8, 4.5, 20.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    25: (8, 3.6, 10.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    26: (8, 3.6, 15.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    27: (8, 3.6, 25.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    28: (8, 3.6, 30.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    29: (6, 3.6, 20.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
    30: (7, 3.6, 20.0, (2.0, 4.0, 6.0), 90.0, 0.5, 5.0),
}


# ΣΕΙΡΑ ΕΠΙΣΚΕΨΗΣ ΜΕ ΤΗ ΜΕΘΟΔΟ ΤΟΥ ΠΛΗΣΙΕΣΤΕΡΟΥ ΓΕΙΤΟΝΑ
def nearest_order(scenario: core.Scenario) -> tuple[str, ...]:
    remaining = list(scenario.targets)
    current = scenario.base
    order = []
    while remaining:
        # ΣΕ ΙΣΗ ΟΡΙΖΟΝΤΙΑ ΑΠΟΣΤΑΣΗ ΠΡΟΗΓΕΙΤΑΙ Ο ΜΙΚΡΟΤΕΡΟΣ ΚΩΔΙΚΟΣ ΣΤΟΧΟΥ
        target = min(remaining, key=lambda node: (
            math.hypot(node.x_m - current.x_m, node.y_m - current.y_m),
            node.node_id,
        ))
        order.append(target.node_id)
        remaining.remove(target)
        current = target
    return tuple(order)


# ΚΟΙΝΟΣ ΔΙΑΧΩΡΙΣΜΟΣ ΔΙΑΔΡΟΜΩΝ ΚΑΙ ΕΛΕΓΧΟΣ ΤΗΣ ΑΠΟΣΤΟΛΗΣ
def nearest_mission(scenario: core.Scenario, separation_m: float) -> dict:
    order = nearest_order(scenario)
    edges = core.build_edge_table(scenario)
    splits = core.dp_split(order, scenario, edges, scenario.available_uav_count)
    mission = dict(scenario=scenario, separation_m=separation_m, search=None,
                   plan=None, validation=None, minimum_distance_m=None)
    if not splits:
        mission['failure_reason'] = 'Δεν βρέθηκε εφικτή κατανομή'
        return mission

    # Η ΕΠΙΛΟΓΗ ΓΙΝΕΤΑΙ ΠΡΙΝ ΑΠΟ ΤΙΣ ΚΑΘΥΣΤΕΡΗΣΕΙΣ ΑΝΑΧΩΡΗΣΗΣ
    split = core.choose_split(splits, scenario.ga)
    plan = core.schedule_routes(split.routes, scenario, separation_m,
                                core.DELAY_STEP_S, core.MAXIMUM_ITERATIONS)
    report = core.validate_plan(plan, scenario, separation_m)
    # Ο ΠΛΗΣΙΕΣΤΕΡΟΣ ΓΕΙΤΟΝΑΣ ΔΕΝ ΧΡΗΣΙΜΟΠΟΙΕΙ ΣΠΟΡΟ ΟΥΤΕ ΠΛΗΘΥΣΜΟ
    search = SimpleNamespace(best_split_solution=split, best_fitness=core._fitness(split, scenario.ga),
                             feasible=True, seed=None, evaluation_count=None, runtime_s=None)
    mission.update(search=search, plan=plan, validation=report)
    return mission


def trial_zip(trial: int) -> tuple[dict, bytes]:
    fleet, battery, reserve, wind, direction, weight, separation = TRIALS[trial]
    parameters = deepcopy(core.DEFAULTS)
    parameters['available_uav_count'] = fleet
    parameters['uav']['battery_capacity_j'] = battery * 1e6
    parameters['reserve_fraction'] = reserve / 100
    parameters['wind']['zone_speeds_mps'] = list(wind)
    parameters['wind']['direction_to_deg'] = direction
    parameters['ga']['lambda_energy'] = weight
    mission = nearest_mission(core.make_scenario(parameters), separation)
    if mission['plan'] is not None:
        mission['minimum_distance_m'] = core.minimum_distance(mission['plan'].planned_routes)
    mission['executed_at'] = core.executed_now()
    summary, routes = core.result_tables(mission)
    record = summary[0]

    # ΟΙ ΠΑΡΑΜΕΤΡΟΙ ΑΝΑΖΗΤΗΣΗΣ ΤΟΥ GA ΑΦΟΡΟΥΝ ΜΟΝΟ ΤΗΝ ΑΡΧΙΚΗ ΔΟΚΙΜΗ
    for field in ('ga_seed', 'ga_evaluations', 'ga_evaluation_budget', 'ga_runtime_s'):
        record.pop(field)
    record['method'] = 'Πλησιέστερος γείτονας'
    record['nn_fitness'] = record.pop('ga_fitness')
    record['lambda_energy'] = record.pop('ga_lambda_energy')
    return record, core.results_zip(summary, routes)


def main() -> None:
    st.set_page_config(page_title='Πλησιέστερος γείτονας')
    st.title('Πλησιέστερος γείτονας')
    trial = st.selectbox('Επιλογή δοκιμής', list(TRIALS), format_func=lambda i: f'Δοκιμή {i:02}',
                         on_change=lambda: st.session_state.pop('result', None))
    fleet, battery, reserve, wind, direction, weight, separation = TRIALS[trial]
    speeds = ' / '.join(f'{v:g}' for v in wind)
    st.write(f'{fleet} διαθέσιμα UAV · Άνεμος {speeds} m/s προς {direction:g}° · λ = {weight:.2f}')
    if st.button('Εκτέλεση δοκιμής', type='primary', width='stretch'):
        st.session_state.pop('result', None)
        with st.spinner('Υπολογισμός διαδρομών…'):
            st.session_state.result = trial_zip(trial)
    if 'result' in st.session_state:
        record, data = st.session_state.result
        if record['failure_reason']:
            st.warning(record['failure_reason'])
        else:
            a, b, c = st.columns(3)
            a.metric('UAV', record['used_uav_count'])
            b.metric('Συνολική ενέργεια', f"{record['total_energy_mj']:.2f} MJ")
            c.metric('Τελικός χρόνος', f"{record['final_makespan_s']:.2f} s")
        name = f'ΠΓ_ΔΟΚΙΜΗ_{trial:02}.zip'
        st.download_button('Λήψη CSV (ZIP)', data, file_name=name, mime='application/zip',
                           on_click='ignore', width='stretch', type='primary')
        st.caption(f'Όνομα αρχείου: {name}')


# ΕΚΚΙΝΗΣΗ ΜΕ F5 ΑΠΟ ΤΟ IDLE
if __name__ == '__main__':
    if get_script_run_ctx(suppress_warning=True) is None:
        from streamlit.web import cli
        sys.argv = ['streamlit', 'run', str(Path(__file__).resolve()),
                    '--server.address=127.0.0.1', '--browser.serverAddress=127.0.0.1',
                    '--server.headless=false', '--browser.gatherUsageStats=false']
        cli.main()
    else:
        main()
