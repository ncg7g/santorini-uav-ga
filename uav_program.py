import sys
sys.dont_write_bytecode = True

import argparse
from collections import Counter, namedtuple
from collections.abc import Mapping, Callable
import csv
from datetime import datetime
import io
import math
from pathlib import Path
import random
import time
from zipfile import ZipFile, ZIP_DEFLATED

from pyproj import Transformer

# ΔΕΔΟΜΕΝΑ ΣΤΟΧΩΝ ΚΑΙ ΠΑΡΑΜΕΤΡΟΙ ΠΡΟΣΟΜΟΙΩΣΗΣ
MAX_UAV_COUNT = 8
DEFAULTS = {'scenario_id': 'santorini-post-earthquake-31-baseline-v1',
 'input_crs': 'EPSG:4326',
 'projected_crs': 'EPSG:32635',
 'available_uav_count': MAX_UAV_COUNT,
 'service_time_s': 90.0,
 'reserve_fraction': 0.2,
 'uav': {'battery_capacity_j': 3600000.0,
         'cruise_airspeed_mps': 12.0,
         'cruise_power_w': 800.0,
         'hover_power_w': 900.0,
         'climb_energy_j_per_m': 120.0,
         'descent_energy_j_per_m': 40.0,
         'climb_rate_mps': 3.0,
         'descent_rate_mps': 2.0,
         'surveillance_height_m_agl': 60.0,
         'maximum_operational_wind_mps': 10.0,
         'minimum_groundspeed_mps': 1.0},
 'wind': {'direction_to_deg': 90.0, 'zone_speeds_mps': [2.0, 4.0, 6.0]},
 'ga': {'seed': 12345,
        'population_size': 50,
        'evaluation_budget': 1000,
        'crossover_probability': 0.8,
        'mutation_probability': 0.2,
        'tournament_size': 3,
        'lambda_energy': 0.5,
        'energy_reference_j': 23040000.0,
        'makespan_reference_s': 3600.0},
 'base': {'base_id': 'B00',
          'name': 'Airport_Base',
          'longitude_deg': 25.474,
          'latitude_deg': 36.398,
          'ground_elevation_m_msl': 44.19603}}

TARGET_DATA = (('T01', 'Riva_Port_Thirasia', 25.3436111111, 36.4569444444, 2.214781),
 ('T02', 'Thirasia_Manolas', 25.345, 36.434, 157.8866),
 ('T03', 'Oia_Desalination_Agios_Vasileios_Site', 25.3894939143, 36.4606248947, 154.61862),
 ('T04', 'Oia_Castle_Agios_Nikolaos', 25.3729387, 36.4600133, 87.28767),
 ('T05', 'Oia_Rural_Clinic', 25.378, 36.4625, 131.0702),
 ('T06', 'Monitoring_Area_Imerovigli', 25.423, 36.4325, 348.92474),
 ('T07', 'Fira_Cable_Car_Upper_Entrance', 25.4302777778, 36.42, 225.80539),
 ('T08', 'General_Hospital_of_Thira', 25.4417167, 36.4076348, 181.96922),
 ('T09', 'Monitoring_Area_Fira_North', 25.433, 36.416, 209.19696),
 ('T10', 'Athinios_Road_Turn_2', 25.4322222222, 36.3852777778, 104.01295),
 ('T11', 'Athinios_Port', 25.428, 36.386, 1.5742735),
 ('T12', 'Monitoring_Area_Messaria', 25.445, 36.402, 157.99059),
 ('T13', 'ASP_Thiras_Monolithos', 25.48, 36.4135, 1.4619853),
 ('T14', 'Monitoring_Area_Kamari', 25.4855, 36.376, 1.1798525),
 ('T15', 'Monitoring_Area_Profitis_Ilias', 25.4666, 36.3666, 262.24014),
 ('T16', 'Pyrgos_Kallistis_Regional_Clinic', 25.4495, 36.3835, 329.44733),
 ('T17', 'Monitoring_Area_Emporio', 25.444, 36.3585, 93.45085),
 ('T18', 'Monitoring_Area_Perissa', 25.4725, 36.35333333333334, 4.6662064),
 ('T19', 'Monitoring_Area_Red_Beach_Akrotiri', 25.394, 36.3485, 0.0),
 ('T20', 'Akrotiri_Lighthouse', 25.3573138889, 36.35765, 96.25425),
 ('T21', 'Monitoring_Area_Nea_Kameni', 25.395, 36.405, 110.37614),
 ('T22', 'Monitoring_Area_Palea_Kameni_Springs', 25.38, 36.398, 47.49652),
 ('T23', 'Vlychada_Fishing_Shelter', 25.433, 36.338, 8.018201),
 ('T24', 'Assembly_Oia_Foinikia', 25.379444, 36.467222, 77.345505),
 ('T25', 'Assembly_Imerovigli_Vourvoulos', 25.44, 36.440278, 73.175575),
 ('T26', 'Assembly_Fira_Karterados', 25.451944, 36.418611, 94.894875),
 ('T27', 'Assembly_Messaria_Monolithos_Kamari', 25.464722, 36.396111, 77.31951),
 ('T28', 'Assembly_Pyrgos_Kallistis_Megalochori', 25.449167, 36.376389, 286.13226),
 ('T29', 'Assembly_Emporio_Perissa', 25.433611, 36.361667, 123.02354),
 ('T30', 'Assembly_Akrotiri', 25.405, 36.358333, 65.372795),
 ('T31', 'Assembly_Thirasia', 25.344722, 36.436944, 157.59059))

SEPARATION_M = 5.0
DELAY_STEP_S = 10.0
MAXIMUM_ITERATIONS = 1000

# ΑΠΛΕΣ ΕΓΓΡΑΦΕΣ ΓΙΑ ΤΑ ΔΕΔΟΜΕΝΑ ΚΑΙ ΤΑ ΑΠΟΤΕΛΕΣΜΑΤΑ
Node = namedtuple("Node", "node_id name longitude_deg latitude_deg ground_elevation_m_msl service_time_s x_m y_m")
UAVSpec = namedtuple("UAVSpec", "battery_capacity_j cruise_airspeed_mps cruise_power_w hover_power_w climb_energy_j_per_m descent_energy_j_per_m climb_rate_mps descent_rate_mps surveillance_height_m_agl maximum_operational_wind_mps minimum_groundspeed_mps")
WindConfig = namedtuple("WindConfig", "direction_to_deg zone_speeds_mps")
GAConfig = namedtuple("GAConfig", "seed population_size evaluation_budget crossover_probability mutation_probability tournament_size lambda_energy energy_reference_j makespan_reference_s")
Scenario = namedtuple("Scenario", "scenario_id base targets input_crs projected_crs available_uav_count uav_spec reserve_fraction wind ga")
WindZone = namedtuple("WindZone", "zone_index x_min_m x_max_m wind_speed_mps")
HorizontalLeg = namedtuple("HorizontalLeg", "start_fraction end_fraction length_m zone_index groundspeed_mps time_s feasible infeasible_reason")
Edge = namedtuple("Edge", "start_node_id end_node_id horizontal_distance_m climb_m descent_m horizontal_time_s vertical_time_s service_time_s total_time_s horizontal_energy_j vertical_energy_j service_energy_j total_energy_j minimum_groundspeed_mps wind_zone_indices feasible infeasible_reason")
Route = namedtuple("Route", "target_ids total_time_s total_energy_j usable_energy_j energy_margin_j feasible infeasible_reason")
SplitSolution = namedtuple("SplitSolution", "routes total_energy_j preliminary_makespan_s used_uav_count split_positions")
SearchResult = namedtuple("SearchResult", "method seed best_giant_tour best_split_solution best_fitness feasible evaluation_count feasible_evaluation_count runtime_s best_fitness_history")
Segment = namedtuple("Segment", "phase_kind start_time_s end_time_s start_position_m end_position_m start_node_id end_node_id")
ConflictEvent = namedtuple("ConflictEvent", "first_route_id second_route_id first_segment_index second_segment_index closest_time_s minimum_distance_m")
PlannedRoute = namedtuple("PlannedRoute", "route_id uav_id route departure_time_s completion_time_s segments")
MissionPlan = namedtuple("MissionPlan", "success planned_routes iterations final_makespan_s remaining_conflicts failure_reason")
ValidationReport = namedtuple("ValidationReport", "valid errors used_uav_count total_energy_j final_makespan_s")
SplitLabel = namedtuple("SplitLabel", "total_energy_j preliminary_makespan_s previous route")
WindZones = tuple[WindZone, WindZone, WindZone]
NUMERICAL_TOLERANCE, RELATIVE_TOLERANCE, TIME_ABS_TOLERANCE_S = 1e-9, 1e-12, 1e-8


# ΕΛΕΓΧΟΣ ΠΑΡΑΜΕΤΡΩΝ ΚΑΙ ΠΡΟΒΟΛΗ ΣΥΝΤΕΤΑΓΜΕΝΩΝ ΣΕ ΜΕΤΡΑ
def make_scenario(parameters: dict | None = None) -> Scenario:
    from copy import deepcopy
    raw = deepcopy(DEFAULTS if parameters is None else parameters)
    integer_fields = [(raw, 'available_uav_count'), *[(raw['ga'], name) for name in
        ('seed', 'population_size', 'evaluation_budget', 'tournament_size')]]
    for group, name in integer_fields:
        if type(group[name]) is not int:
            raise ValueError('Τα πλήθη και ο σπόρος του αλγορίθμου πρέπει να είναι ακέραιοι.')
    for group in (raw['uav'], raw['ga']):
        for value in group.values():
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError('Οι αριθμητικές παράμετροι πρέπει να είναι πεπερασμένες.')
    reserve = raw['reserve_fraction']
    if isinstance(reserve, bool) or not math.isfinite(reserve) or not 0 <= reserve < 1:
        raise ValueError('Η εφεδρεία πρέπει να βρίσκεται από 0 έως κάτω του 100 τοις εκατό.')
    if not 1 <= raw['available_uav_count'] <= MAX_UAV_COUNT:
        raise ValueError(f'Τα διαθέσιμα UAV πρέπει να είναι από 1 έως {MAX_UAV_COUNT}.')
    if raw['service_time_s'] != 90.0:
        raise ValueError('Ο χρόνος επιτήρησης πρέπει να είναι 90 s.')
    positive = ('battery_capacity_j', 'cruise_airspeed_mps', 'cruise_power_w',
        'hover_power_w', 'climb_rate_mps', 'descent_rate_mps',
        'maximum_operational_wind_mps', 'minimum_groundspeed_mps')
    if any(raw['uav'][name] <= 0 for name in positive):
        raise ValueError('Η χωρητικότητα, οι ισχείς και οι ταχύτητες πρέπει να είναι θετικές.')
    if any(raw['uav'][name] < 0 for name in
        ('climb_energy_j_per_m', 'descent_energy_j_per_m', 'surveillance_height_m_agl')):
        raise ValueError('Το ύψος και οι ενεργειακές χρεώσεις δεν μπορούν να είναι αρνητικά.')
    speeds = raw['wind']['zone_speeds_mps']
    if len(speeds) != 3 or any(isinstance(x, bool) or not math.isfinite(x) or x < 0 for x in speeds):
        raise ValueError('Χρειάζονται τρεις μη αρνητικές εντάσεις ανέμου.')
    direction = raw['wind']['direction_to_deg']
    if isinstance(direction, bool) or not math.isfinite(direction):
        raise ValueError('Η κατεύθυνση ανέμου πρέπει να είναι πεπερασμένη.')
    ga = GAConfig(**raw['ga'])
    if ga.population_size < 2 or ga.evaluation_budget < ga.population_size or not 2 <= ga.tournament_size <= ga.population_size:
        raise ValueError('Ελέγξτε τον πληθυσμό, τις αξιολογήσεις και το μέγεθος τουρνουά.')
    if any(not 0 <= x <= 1 for x in (ga.crossover_probability, ga.mutation_probability, ga.lambda_energy)):
        raise ValueError('Οι πιθανότητες και το βάρος ενέργειας πρέπει να βρίσκονται από 0 έως 1.')
    if ga.energy_reference_j <= 0 or ga.makespan_reference_s <= 0:
        raise ValueError('Οι τιμές αναφοράς πρέπει να είναι θετικές.')
    if raw['input_crs'] != 'EPSG:4326' or raw['projected_crs'] != 'EPSG:32635':
        raise ValueError('Τα συστήματα συντεταγμένων της μελέτης είναι σταθερά.')
    base = raw['base']
    records = [(base['base_id'], base['name'], base['longitude_deg'],
        base['latitude_deg'], base['ground_elevation_m_msl']), *TARGET_DATA]
    transformer = Transformer.from_crs('EPSG:4326', 'EPSG:32635', always_xy=True)
    xs, ys = transformer.transform([r[2] for r in records], [r[3] for r in records])
    nodes = tuple(Node(*record, 0.0 if i == 0 else 90.0, float(x), float(y))
        for i, (record, x, y) in enumerate(zip(records, xs, ys)))
    return Scenario(raw['scenario_id'], nodes[0], nodes[1:], raw['input_crs'],
        raw['projected_crs'], raw['available_uav_count'], UAVSpec(**raw['uav']),
        reserve, WindConfig(direction % 360.0, tuple(speeds)), ga)


# ΧΡΟΝΟΣ ΚΑΙ ΕΝΕΡΓΕΙΑ ΜΕ ΟΛΟΚΛΗΡΩΣΗ ΣΤΙΣ ΤΡΕΙΣ ΖΩΝΕΣ ΑΝΕΜΟΥ

def build_wind_zones(scenario: Scenario) -> WindZones:
    nodes = (scenario.base, *scenario.targets)
    x_min_m = min((node.x_m for node in nodes))
    x_max_m = max((node.x_m for node in nodes))
    if not x_max_m > x_min_m:
        raise ValueError('Οι ζώνες ανέμου απαιτούν θετικό εύρος συντεταγμένων x.')
    width_m = (x_max_m - x_min_m) / 3.0
    boundary_1_m = x_min_m + width_m
    boundary_2_m = x_min_m + 2.0 * width_m
    speeds = scenario.wind.zone_speeds_mps
    return (WindZone(0, x_min_m, boundary_1_m, speeds[0]), WindZone(1, boundary_1_m, boundary_2_m, speeds[1]), WindZone(2, boundary_2_m, x_max_m, speeds[2]))


def zone_for_x(x_m: float, zones: WindZones) -> WindZone:
    if x_m < zones[0].x_min_m or x_m > zones[2].x_max_m:
        raise ValueError('Η συντεταγμένη x βρίσκεται έξω από τις ζώνες ανέμου.')
    if x_m < zones[0].x_max_m:
        return zones[0]
    if x_m < zones[1].x_max_m:
        return zones[1]
    return zones[2]


def wind_vector(speed_mps: float, direction_to_deg: float) -> tuple[float, float]:
    angle_rad = math.radians(direction_to_deg)
    return (speed_mps * math.sin(angle_rad), speed_mps * math.cos(angle_rad))


def _parts(start: Node, end: Node, zones: WindZones, distance_m: float) -> tuple[tuple[float, float, float, WindZone], ...]:
    delta_x_m = end.x_m - start.x_m
    cuts = [0.0, 1.0]
    if delta_x_m != 0.0:
        for boundary_m in (zones[0].x_max_m, zones[1].x_max_m):
            fraction = (boundary_m - start.x_m) / delta_x_m
            if 0.0 < fraction < 1.0:
                cuts.append(fraction)
    cuts.sort()
    parts = []
    for lower, upper in zip(cuts, cuts[1:]):
        middle_fraction = (lower + upper) / 2.0
        middle_x_m = start.x_m + middle_fraction * delta_x_m
        parts.append((lower, upper, (upper - lower) * distance_m, zone_for_x(middle_x_m, zones)))
    return tuple(parts)


def _groundspeed(scenario: Scenario, track_x: float, track_y: float, zone: WindZone) -> tuple[float, str]:
    uav = scenario.uav_spec
    if zone.wind_speed_mps > uav.maximum_operational_wind_mps:
        return (math.inf, 'Η ένταση ανέμου υπερβαίνει το λειτουργικό όριο.')
    wind_x, wind_y = wind_vector(zone.wind_speed_mps, scenario.wind.direction_to_deg)
    along_wind_mps = wind_x * track_x + wind_y * track_y
    cross_x = wind_x - along_wind_mps * track_x
    cross_y = wind_y - along_wind_mps * track_y
    crosswind_mps = math.hypot(cross_x, cross_y)
    if crosswind_mps > uav.cruise_airspeed_mps:
        return (math.inf, 'Ο πλευρικός άνεμος δεν αντισταθμίζεται με τη διαθέσιμη ταχύτητα πλεύσης.')
    along_air_mps = math.sqrt(max(0.0, uav.cruise_airspeed_mps ** 2 - crosswind_mps ** 2))
    groundspeed_mps = along_air_mps + along_wind_mps
    if groundspeed_mps < uav.minimum_groundspeed_mps:
        return (groundspeed_mps, 'Η ταχύτητα ως προς το έδαφος είναι κάτω από το ελάχιστο όριο.')
    return (groundspeed_mps, '')


def horizontal_legs(scenario: Scenario, start: Node, end: Node, zones: WindZones | None=None) -> tuple[HorizontalLeg, ...]:
    if start.node_id == end.node_id:
        raise ValueError('Η κατευθυνόμενη ακμή απαιτεί δύο διαφορετικούς κόμβους.')
    selected_zones = zones if zones is not None else build_wind_zones(scenario)
    delta_x_m = end.x_m - start.x_m
    delta_y_m = end.y_m - start.y_m
    distance_m = math.hypot(delta_x_m, delta_y_m)
    parts = _parts(start, end, selected_zones, distance_m)
    if distance_m == 0.0:
        return tuple((HorizontalLeg(lower, upper, length, zone.zone_index, math.inf, 0.0, True, '') for lower, upper, length, zone in parts))
    track_x = delta_x_m / distance_m
    track_y = delta_y_m / distance_m
    legs = []
    for lower, upper, length_m, zone in parts:
        groundspeed_mps, reason = _groundspeed(scenario, track_x, track_y, zone)
        legs.append(HorizontalLeg(start_fraction=lower, end_fraction=upper, length_m=length_m, zone_index=zone.zone_index, groundspeed_mps=groundspeed_mps, time_s=math.inf if reason else length_m / groundspeed_mps, feasible=not reason, infeasible_reason=reason))
    return tuple(legs)


def node_level(scenario: Scenario, node: Node) -> float:
    if node.node_id == scenario.base.node_id:
        return node.ground_elevation_m_msl
    return node.ground_elevation_m_msl + scenario.uav_spec.surveillance_height_m_agl


def calculate_edge(scenario: Scenario, start: Node, end: Node, zones: WindZones | None=None) -> Edge:
    if start.node_id == end.node_id:
        raise ValueError('Η κατευθυνόμενη ακμή απαιτεί δύο διαφορετικούς κόμβους.')
    selected_zones = zones if zones is not None else build_wind_zones(scenario)
    uav = scenario.uav_spec
    distance_m = math.hypot(end.x_m - start.x_m, end.y_m - start.y_m)
    legs = horizontal_legs(scenario, start, end, selected_zones)
    zone_indices = tuple(dict.fromkeys((leg.zone_index for leg in legs)))
    level_change_m = node_level(scenario, end) - node_level(scenario, start)
    climb_m = max(0.0, level_change_m)
    descent_m = max(0.0, -level_change_m)
    vertical_time_s = climb_m / uav.climb_rate_mps + descent_m / uav.descent_rate_mps
    vertical_energy_j = climb_m * uav.climb_energy_j_per_m + descent_m * uav.descent_energy_j_per_m
    service_time_s = end.service_time_s
    service_energy_j = uav.hover_power_w * service_time_s
    horizontal_time_s = 0.0
    minimum_groundspeed_mps = math.inf
    infeasible_reason = ''
    for leg in legs:
        minimum_groundspeed_mps = min(minimum_groundspeed_mps, leg.groundspeed_mps)
        if not leg.feasible:
            infeasible_reason = f'Ζώνη ανέμου {leg.zone_index}: {leg.infeasible_reason}'
            horizontal_time_s = math.inf
            break
        horizontal_time_s += leg.time_s
    feasible = not infeasible_reason
    horizontal_energy_j = uav.cruise_power_w * horizontal_time_s if feasible else math.inf
    total_time_s = horizontal_time_s + vertical_time_s + service_time_s if feasible else math.inf
    total_energy_j = horizontal_energy_j + vertical_energy_j + service_energy_j if feasible else math.inf
    return Edge(start_node_id=start.node_id, end_node_id=end.node_id, horizontal_distance_m=distance_m, climb_m=climb_m, descent_m=descent_m, horizontal_time_s=horizontal_time_s, vertical_time_s=vertical_time_s, service_time_s=service_time_s, total_time_s=total_time_s, horizontal_energy_j=horizontal_energy_j, vertical_energy_j=vertical_energy_j, service_energy_j=service_energy_j, total_energy_j=total_energy_j, minimum_groundspeed_mps=minimum_groundspeed_mps, wind_zone_indices=zone_indices, feasible=feasible, infeasible_reason=infeasible_reason)


def build_edge_table(scenario: Scenario) -> dict[tuple[str, str], Edge]:
    nodes = (scenario.base, *scenario.targets)
    zones = build_wind_zones(scenario)
    return {(start.node_id, end.node_id): calculate_edge(scenario, start, end, zones) for start in nodes for end in nodes if start.node_id != end.node_id}


# ΔΙΑΧΩΡΙΣΜΟΣ ΤΗΣ ΣΕΙΡΑΣ ΣΤΟΧΩΝ ΣΕ ΕΦΙΚΤΕΣ ΔΙΑΔΡΟΜΕΣ

def _tolerance(first: float, second: float) -> float:
    return NUMERICAL_TOLERANCE + RELATIVE_TOLERANCE * max(abs(first), abs(second), 1.0)


def _infeasible_route(target_ids: tuple[str, ...], usable_energy_j: float, reason: str) -> Route:
    return Route(target_ids=target_ids, total_time_s=math.inf, total_energy_j=math.inf, usable_energy_j=usable_energy_j, energy_margin_j=-math.inf, feasible=False, infeasible_reason=reason)


def evaluate_route(target_ids: tuple[str, ...], scenario: Scenario, edge_table: Mapping[tuple[str, str], Edge]) -> Route:
    usable_energy_j = scenario.uav_spec.battery_capacity_j * (1.0 - scenario.reserve_fraction)
    if not target_ids:
        return _infeasible_route(target_ids, usable_energy_j, 'Η διαδρομή δεν μπορεί να είναι κενή.')
    if any((not isinstance(target_id, str) for target_id in target_ids)):
        return _infeasible_route(target_ids, usable_energy_j, 'Οι κωδικοί στόχων πρέπει να είναι κείμενο.')
    known_ids = {target.node_id for target in scenario.targets}
    if scenario.base.node_id in target_ids:
        return _infeasible_route(target_ids, usable_energy_j, 'Η σειρά στόχων δεν πρέπει να περιλαμβάνει τη βάση.')
    unknown_ids = sorted(set(target_ids) - known_ids)
    if unknown_ids:
        return _infeasible_route(target_ids, usable_energy_j, f'Άγνωστοι κωδικοί στόχων: {unknown_ids}')
    if len(set(target_ids)) != len(target_ids):
        return _infeasible_route(target_ids, usable_energy_j, 'Οι κωδικοί στόχων πρέπει να είναι μοναδικοί.')
    node_ids = (scenario.base.node_id, *target_ids, scenario.base.node_id)
    route_edges: list[Edge] = []
    for start_id, end_id in zip(node_ids, node_ids[1:]):
        edge = edge_table.get((start_id, end_id))
        if edge is None:
            return _infeasible_route(target_ids, usable_energy_j, f'Δεν υπάρχει κατευθυνόμενη ακμή {start_id}->{end_id}.')
        if not edge.feasible:
            return _infeasible_route(target_ids, usable_energy_j, f'Μη εφικτή ακμή {start_id}->{end_id}: {edge.infeasible_reason}')
        if not math.isfinite(edge.total_time_s) or not math.isfinite(edge.total_energy_j):
            return _infeasible_route(target_ids, usable_energy_j, f'Η ακμή {start_id}->{end_id} έχει μη πεπερασμένα μεγέθη.')
        route_edges.append(edge)
    total_time_s = math.fsum((edge.total_time_s for edge in route_edges))
    total_energy_j = math.fsum((edge.total_energy_j for edge in route_edges))
    energy_margin_j = usable_energy_j - total_energy_j
    feasible = total_energy_j <= usable_energy_j + _tolerance(total_energy_j, usable_energy_j)
    reason = '' if feasible else 'Η ενέργεια της διαδρομής υπερβαίνει τη χρησιμοποιήσιμη ενέργεια της μπαταρίας.'
    return Route(target_ids=target_ids, total_time_s=total_time_s, total_energy_j=total_energy_j, usable_energy_j=usable_energy_j, energy_margin_j=energy_margin_j, feasible=feasible, infeasible_reason=reason)


def _validated_targets(target_ids: tuple[str, ...], scenario: Scenario) -> tuple[str, ...]:
    if not isinstance(target_ids, tuple):
        raise ValueError('Οι κωδικοί στόχων πρέπει να δίνονται ως πλειάδα.')
    if not target_ids:
        raise ValueError('Η σειρά στόχων δεν μπορεί να είναι κενή.')
    if any((not isinstance(target_id, str) for target_id in target_ids)):
        raise ValueError('Οι κωδικοί στόχων πρέπει να είναι κείμενο.')
    if scenario.base.node_id in target_ids:
        raise ValueError('Η σειρά στόχων δεν πρέπει να περιλαμβάνει τη βάση.')
    unknown_ids = sorted(set(target_ids) - {node.node_id for node in scenario.targets})
    if unknown_ids:
        raise ValueError(f'Άγνωστος κωδικός στόχου: {unknown_ids[0]}')
    if len(set(target_ids)) != len(target_ids):
        raise ValueError('Υπάρχει επαναλαμβανόμενος κωδικός στόχου.')
    return target_ids


def _validated_max_routes(max_routes: int, scenario: Scenario) -> int:
    if isinstance(max_routes, bool) or not isinstance(max_routes, int):
        raise ValueError('Το μέγιστο πλήθος διαδρομών πρέπει να είναι ακέραιο.')
    if max_routes < 1:
        raise ValueError('Το μέγιστο πλήθος διαδρομών πρέπει να είναι τουλάχιστον 1.')
    if max_routes > scenario.available_uav_count:
        raise ValueError('Το πλήθος διαδρομών δεν μπορεί να υπερβαίνει τα διαθέσιμα UAV.')
    return max_routes


def _dominates(first: SplitLabel, second: SplitLabel) -> bool:
    energy_tolerance = _tolerance(first.total_energy_j, second.total_energy_j)
    time_tolerance = _tolerance(first.preliminary_makespan_s, second.preliminary_makespan_s)
    no_worse = first.total_energy_j <= second.total_energy_j + energy_tolerance and first.preliminary_makespan_s <= second.preliminary_makespan_s + time_tolerance
    strictly_better = first.total_energy_j < second.total_energy_j - energy_tolerance or first.preliminary_makespan_s < second.preliminary_makespan_s - time_tolerance
    return no_worse and strictly_better


def _same_objectives(first: SplitLabel, second: SplitLabel) -> bool:
    energy_close = abs(first.total_energy_j - second.total_energy_j) <= _tolerance(first.total_energy_j, second.total_energy_j)
    time_close = abs(first.preliminary_makespan_s - second.preliminary_makespan_s) <= _tolerance(first.preliminary_makespan_s, second.preliminary_makespan_s)
    return energy_close and time_close


def _routes(label: SplitLabel) -> tuple[Route, ...]:
    routes: list[Route] = []
    current: SplitLabel | None = label
    while current is not None and current.route is not None:
        routes.append(current.route)
        current = current.previous
    return tuple(reversed(routes))


def _split_positions(routes: tuple[Route, ...]) -> tuple[int, ...]:
    positions = []
    covered_count = 0
    for route in routes[:-1]:
        covered_count += len(route.target_ids)
        positions.append(covered_count)
    return tuple(positions)


def _tie_key(label: SplitLabel) -> tuple[int, tuple[int, ...], tuple[str, ...]]:
    routes = _routes(label)
    flattened = tuple((target_id for route in routes for target_id in route.target_ids))
    return (len(routes), _split_positions(routes), flattened)


def _label_key(label: SplitLabel) -> tuple:
    return (label.total_energy_j, label.preliminary_makespan_s, _tie_key(label))


# ΔΙΑΤΗΡΟΥΝΤΑΙ ΟΙ ΛΥΣΕΙΣ ΠΟΥ ΔΕΝ ΥΣΤΕΡΟΥΝ ΤΑΥΤΟΧΡΟΝΑ ΣΕ ΕΝΕΡΓΕΙΑ ΚΑΙ ΧΡΟΝΟ
def _nondominated(labels: list[SplitLabel]) -> tuple[SplitLabel, ...]:
    ordered = sorted(labels, key=_label_key)
    kept: list[SplitLabel] = []
    for candidate in ordered:
        if any((_dominates(other, candidate) for other in kept)):
            continue
        equivalent = next((other for other in kept if _same_objectives(other, candidate)), None)
        if equivalent is not None:
            if _tie_key(candidate) < _tie_key(equivalent):
                kept.remove(equivalent)
            else:
                continue
        kept = [other for other in kept if not _dominates(candidate, other)]
        kept.append(candidate)
    return tuple(sorted(kept, key=_label_key))


def _solution(label: SplitLabel) -> SplitSolution:
    routes = _routes(label)
    return SplitSolution(routes=routes, total_energy_j=label.total_energy_j, preliminary_makespan_s=label.preliminary_makespan_s, used_uav_count=len(routes), split_positions=_split_positions(routes))


def dp_split(giant_tour: tuple[str, ...], scenario: Scenario, edge_table: Mapping[tuple[str, str], Edge], max_routes: int) -> tuple[SplitSolution, ...]:
    _validated_targets(giant_tour, scenario)
    _validated_max_routes(max_routes, scenario)
    target_count = len(giant_tour)
    maximum_routes = min(max_routes, target_count)
    route_cache = {(start, end): evaluate_route(giant_tour[start:end], scenario, edge_table) for start in range(target_count) for end in range(start + 1, target_count + 1)}
    states: dict[tuple[int, int], tuple[SplitLabel, ...]] = {(0, 0): (SplitLabel(0.0, 0.0, None, None),)}
    for route_count in range(1, maximum_routes + 1):
        for covered_count in range(route_count, target_count + 1):
            candidates: list[SplitLabel] = []
            for previous_count in range(route_count - 1, covered_count):
                route = route_cache[previous_count, covered_count]
                if not route.feasible:
                    continue
                for previous in states.get((previous_count, route_count - 1), ()):
                    candidates.append(SplitLabel(total_energy_j=previous.total_energy_j + route.total_energy_j, preliminary_makespan_s=max(previous.preliminary_makespan_s, route.total_time_s), previous=previous, route=route))
            if candidates:
                states[covered_count, route_count] = _nondominated(candidates)
    final_labels = [label for route_count in range(1, maximum_routes + 1) for label in states.get((target_count, route_count), ())]
    return tuple((_solution(label) for label in _nondominated(final_labels)))


# ΤΟ ΚΡΙΤΗΡΙΟ ΣΥΝΔΥΑΖΕΙ ΕΝΕΡΓΕΙΑ ΚΑΙ ΧΡΟΝΟ ΜΕ ΤΙΜΕΣ ΑΝΑΦΟΡΑΣ
def _fitness(solution: SplitSolution, config: GAConfig) -> float:
    return config.lambda_energy * solution.total_energy_j / config.energy_reference_j + (1.0 - config.lambda_energy) * solution.preliminary_makespan_s / config.makespan_reference_s


def choose_split(solutions: tuple[SplitSolution, ...], ga_config: GAConfig) -> SplitSolution:
    if not solutions:
        raise ValueError('Το σύνολο των λύσεων δεν μπορεί να είναι κενό.')

    def key(solution: SplitSolution) -> tuple:
        flattened = tuple((target_id for route in solution.routes for target_id in route.target_ids))
        return (_fitness(solution, ga_config), solution.used_uav_count, solution.split_positions, flattened, solution.total_energy_j, solution.preliminary_makespan_s)
    return min(solutions, key=key)


# Ο ΓΕΝΕΤΙΚΟΣ ΑΛΓΟΡΙΘΜΟΣ ΚΡΑΤΑ ΤΙΣ ΚΑΛΥΤΕΡΕΣ ΣΕΙΡΕΣ ΣΤΟΧΩΝ
def insertion_mutation(tour: list[int], rng: random.Random) -> None:
    source = rng.randrange(len(tour))
    destination = rng.choice([i for i in range(len(tour)) if i != source])
    tour.insert(destination, tour.pop(source))


def ordered_crossover(first: list[int], second: list[int], rng: random.Random) -> None:
    size = len(first)
    lower, upper = sorted(rng.sample(range(size), 2))
    holes_first, holes_second = [True] * size, [True] * size
    for i in range(size):
        if i < lower or i > upper:
            holes_first[second[i]] = False
            holes_second[first[i]] = False
    next_first = next_second = upper + 1
    for i in range(size):
        index = (i + upper + 1) % size
        if not holes_first[first[index]]:
            first[next_first % size] = first[index]
            next_first += 1
        if not holes_second[second[index]]:
            second[next_second % size] = second[index]
            next_second += 1
    for i in range(lower, upper + 1):
        first[i], second[i] = second[i], first[i]


def run_ga(target_ids: tuple[str, ...], max_routes: int, scenario: Scenario,
           edge_table: Mapping[tuple[str, str], Edge],
           progress: Callable[[int, int], None] | None = None) -> SearchResult:
    ordered_ids = tuple(sorted(_validated_targets(target_ids, scenario)))
    _validated_max_routes(max_routes, scenario)
    config = scenario.ga
    rng = random.Random(config.seed)
    started = time.perf_counter()
    history = []
    feasible_count = 0
    best_seen = math.inf

    def evaluate(tour):
        nonlocal feasible_count, best_seen
        solutions = dp_split(tuple(ordered_ids[i] for i in tour), scenario, edge_table, max_routes)
        split = choose_split(solutions, config) if solutions else None
        score = _fitness(split, config) if split is not None else math.inf
        feasible_count += int(split is not None and math.isfinite(score))
        best_seen = min(best_seen, score)
        history.append(best_seen)
        if progress and (len(history) % 10 == 0 or len(history) == config.evaluation_budget):
            progress(len(history), config.evaluation_budget)
        return (tour, score, split)

    initial = [rng.sample(range(len(ordered_ids)), len(ordered_ids)) for _ in range(config.population_size)]
    population = [evaluate(tour) for tour in initial]
    while len(history) < config.evaluation_budget:
        parents = [min([rng.choice(population) for _ in range(config.tournament_size)],
            key=lambda item: item[1]) for _ in range(2)]
        children = [parent[0][:] for parent in parents]
        before = tuple(tuple(child) for child in children)
        if len(ordered_ids) >= 2 and rng.random() < config.crossover_probability:
            ordered_crossover(children[0], children[1], rng)
        for child in children:
            if len(child) >= 2 and rng.random() < config.mutation_probability:
                insertion_mutation(child, rng)
        if before == tuple(tuple(child) for child in children) and len(children[0]) >= 2:
            insertion_mutation(children[0], rng)
        for child in children[:config.evaluation_budget - len(history)]:
            population.append(evaluate(child))
        population.sort(key=lambda item: (item[1], tuple(item[0])))
        population = population[:config.population_size]
    best = min(population, key=lambda item: (item[1], tuple(item[0])))
    return SearchResult('GA', config.seed, tuple(ordered_ids[i] for i in best[0]),
        best[2], best[1], best[2] is not None and math.isfinite(best[1]), len(history),
        feasible_count, time.perf_counter() - started, tuple(history))


# ΣΥΝΕΧΗΣ ΕΛΕΓΧΟΣ ΑΠΟΣΤΑΣΗΣ ΚΑΙ ΚΑΘΥΣΤΕΡΗΣΗ ΑΝΑΧΩΡΗΣΕΩΝ

def _is_finite_number(value: object) -> bool:
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)


def _flight_level_m(scenario: Scenario, node_id: str) -> float:
    node = scenario.base if node_id == scenario.base.node_id else next((target for target in scenario.targets if target.node_id == node_id))
    return node_level(scenario, node)


def _vertical_duration_s(start_z_m: float, end_z_m: float, scenario: Scenario) -> float:
    change_m = end_z_m - start_z_m
    if change_m > 0.0:
        return change_m / scenario.uav_spec.climb_rate_mps
    if change_m < 0.0:
        return -change_m / scenario.uav_spec.descent_rate_mps
    return 0.0


def build_trajectory(route: Route, route_id: str, uav_id: str, departure_time_s: float, scenario: Scenario) -> PlannedRoute:
    if not isinstance(route_id, str) or not route_id.strip():
        raise ValueError('Ο κωδικός διαδρομής πρέπει να είναι μη κενό κείμενο.')
    if not isinstance(uav_id, str) or not uav_id.strip():
        raise ValueError('Ο κωδικός UAV πρέπει να είναι μη κενό κείμενο.')
    if not _is_finite_number(departure_time_s):
        raise ValueError('Ο χρόνος αναχώρησης πρέπει να είναι πεπερασμένος.')
    if not isinstance(route, Route) or not route.feasible:
        raise ValueError('Η διαδρομή πρέπει να είναι εφικτή εγγραφή Route.')
    if not _is_finite_number(route.total_time_s) or not _is_finite_number(route.total_energy_j):
        raise ValueError('Η διαδρομή πρέπει να έχει πεπερασμένο χρόνο και ενέργεια.')
    if not route.target_ids:
        raise ValueError('Η διαδρομή πρέπει να περιλαμβάνει τουλάχιστον έναν στόχο.')
    nodes = {scenario.base.node_id: scenario.base}
    nodes.update(((target.node_id, target) for target in scenario.targets))
    if scenario.base.node_id in route.target_ids:
        raise ValueError('Οι στόχοι της διαδρομής δεν πρέπει να περιλαμβάνουν τη βάση.')
    if len(set(route.target_ids)) != len(route.target_ids):
        raise ValueError('Οι κωδικοί στόχων της διαδρομής πρέπει να είναι μοναδικοί.')
    unknown_ids = sorted(set(route.target_ids) - nodes.keys())
    if unknown_ids:
        raise ValueError(f'Άγνωστοι κωδικοί στόχων διαδρομής: {unknown_ids}')
    segments: list[Segment] = []
    elapsed_time_s = 0.0

    def add_segment(phase: str, duration_s: float, start_position: tuple[float, float, float], end_position: tuple[float, float, float], start_node_id: str, end_node_id: str) -> None:
        nonlocal elapsed_time_s
        if duration_s <= 0.0:
            return
        start_time_s = departure_time_s + elapsed_time_s
        elapsed_time_s += duration_s
        segments.append(Segment(phase_kind=phase, start_time_s=start_time_s, end_time_s=departure_time_s + elapsed_time_s, start_position_m=start_position, end_position_m=end_position, start_node_id=start_node_id, end_node_id=end_node_id))
    node_ids = (scenario.base.node_id, *route.target_ids, scenario.base.node_id)
    for start_id, end_id in zip(node_ids, node_ids[1:]):
        start, end = (nodes[start_id], nodes[end_id])
        start_level_m = _flight_level_m(scenario, start_id)
        end_level_m = _flight_level_m(scenario, end_id)
        returning_to_base = end_id == scenario.base.node_id
        # ΑΝΟΔΟΣ ΣΤΗΝ ΑΝΑΧΩΡΗΣΗ, ΚΑΘΟΔΟΣ ΣΤΟΝ ΠΡΟΟΡΙΣΜΟ
        vertical_before_horizontal = end_level_m > start_level_m
        vertical_after_horizontal = end_level_m < start_level_m
        horizontal_level_m = end_level_m if vertical_before_horizontal else start_level_m
        if vertical_before_horizontal:
            vertical_time_s = _vertical_duration_s(start_level_m, end_level_m, scenario)
            add_segment('CLIMB', vertical_time_s, (start.x_m, start.y_m, start_level_m), (start.x_m, start.y_m, end_level_m), start_id, end_id)
        for leg in horizontal_legs(scenario, start, end):
            if not leg.feasible or not math.isfinite(leg.time_s):
                raise ValueError(f'Η διαδρομή περιλαμβάνει μη εφικτή οριζόντια ακμή {start_id}->{end_id}.')
            delta_x_m, delta_y_m = (end.x_m - start.x_m, end.y_m - start.y_m)
            add_segment('CRUISE', leg.time_s, (start.x_m + leg.start_fraction * delta_x_m, start.y_m + leg.start_fraction * delta_y_m, horizontal_level_m), (start.x_m + leg.end_fraction * delta_x_m, start.y_m + leg.end_fraction * delta_y_m, horizontal_level_m), start_id, end_id)
        if vertical_after_horizontal:
            vertical_time_s = _vertical_duration_s(start_level_m, end_level_m, scenario)
            add_segment('DESCENT', vertical_time_s, (end.x_m, end.y_m, start_level_m), (end.x_m, end.y_m, end_level_m), start_id, end_id)
        if not returning_to_base:
            if not math.isclose(end.service_time_s, 90.0, rel_tol=0.0, abs_tol=NUMERICAL_TOLERANCE):
                raise ValueError('Ο χρόνος επιτήρησης κάθε στόχου πρέπει να είναι ακριβώς 90 δευτερόλεπτα.')
            position = (end.x_m, end.y_m, end_level_m)
            add_segment('SERVICE', end.service_time_s, position, position, end_id, end_id)
    if not math.isclose(elapsed_time_s, route.total_time_s, rel_tol=RELATIVE_TOLERANCE, abs_tol=TIME_ABS_TOLERANCE_S):
        raise ValueError('Η διάρκεια της τροχιάς διαφέρει από τον συνολικό χρόνο της διαδρομής.')
    return PlannedRoute(route_id=route_id.strip(), uav_id=uav_id.strip(), route=route, departure_time_s=float(departure_time_s), completion_time_s=departure_time_s + elapsed_time_s, segments=tuple(segments))


def position_at(segment: Segment, time_s: float) -> tuple[float, float, float]:
    if not isinstance(segment, Segment):
        raise ValueError('Το τμήμα πρέπει να είναι εγγραφή Segment.')
    if not _is_finite_number(time_s):
        raise ValueError('Ο χρόνος πρέπει να είναι πεπερασμένος.')
    duration_s = segment.end_time_s - segment.start_time_s
    if duration_s <= 0.0:
        raise ValueError('Η διάρκεια του τμήματος πρέπει να είναι θετική.')
    if time_s < segment.start_time_s - NUMERICAL_TOLERANCE or time_s > segment.end_time_s + NUMERICAL_TOLERANCE:
        raise ValueError('Ο χρόνος βρίσκεται έξω από το χρονικό διάστημα του τμήματος.')
    bounded_time_s = min(max(time_s, segment.start_time_s), segment.end_time_s)
    fraction = (bounded_time_s - segment.start_time_s) / duration_s
    return tuple((start + fraction * (end - start) for start, end in zip(segment.start_position_m, segment.end_position_m)))


def _segment_velocity(segment: Segment) -> tuple[float, float, float]:
    duration_s = segment.end_time_s - segment.start_time_s
    if duration_s <= 0.0:
        raise ValueError('Η διάρκεια του τμήματος πρέπει να είναι θετική.')
    return tuple(((end - start) / duration_s for start, end in zip(segment.start_position_m, segment.end_position_m)))


def closest_approach(first_segment: Segment, second_segment: Segment) -> tuple[float, float] | None:
    overlap_start_s = max(first_segment.start_time_s, second_segment.start_time_s)
    overlap_end_s = min(first_segment.end_time_s, second_segment.end_time_s)
    if overlap_end_s < overlap_start_s:
        return None
    first_position = position_at(first_segment, overlap_start_s)
    second_position = position_at(second_segment, overlap_start_s)
    relative_position = tuple((a - b for a, b in zip(first_position, second_position)))
    relative_velocity = tuple((a - b for a, b in zip(_segment_velocity(first_segment), _segment_velocity(second_segment))))
    speed_squared = sum((value * value for value in relative_velocity))
    if speed_squared <= NUMERICAL_TOLERANCE ** 2:
        closest_time_s = overlap_start_s
    else:
        projected_time_s = -sum((position * velocity for position, velocity in zip(relative_position, relative_velocity))) / speed_squared
        closest_time_s = overlap_start_s + min(max(projected_time_s, 0.0), overlap_end_s - overlap_start_s)
    first_closest = position_at(first_segment, closest_time_s)
    second_closest = position_at(second_segment, closest_time_s)
    distance_m = math.sqrt(sum(((a - b) ** 2 for a, b in zip(first_closest, second_closest))))
    return (closest_time_s, distance_m)


def find_conflicts(planned_routes: tuple[PlannedRoute, ...], minimum_separation_m: float) -> tuple[ConflictEvent, ...]:
    separation_m = _finite_positive(minimum_separation_m, 'minimum_separation_m')
    if not isinstance(planned_routes, tuple):
        raise ValueError('Οι προγραμματισμένες διαδρομές πρέπει να δίνονται ως πλειάδα.')
    if any((not isinstance(route, PlannedRoute) for route in planned_routes)):
        raise ValueError('Απαιτούνται εγγραφές PlannedRoute για τις προγραμματισμένες διαδρομές.')
    ordered = tuple(sorted(planned_routes, key=lambda route: route.route_id))
    route_ids = tuple((route.route_id for route in ordered))
    if len(set(route_ids)) != len(route_ids):
        raise ValueError('Οι κωδικοί διαδρομών πρέπει να είναι μοναδικοί.')
    conflicts = []
    for first_index, first in enumerate(ordered):
        for second in ordered[first_index + 1:]:
            for first_segment_index, first_segment in enumerate(first.segments):
                for second_segment_index, second_segment in enumerate(second.segments):
                    closest = closest_approach(first_segment, second_segment)
                    if closest is None:
                        continue
                    closest_time_s, distance_m = closest
                    if distance_m + NUMERICAL_TOLERANCE < separation_m:
                        conflicts.append(ConflictEvent(first.route_id, second.route_id, first_segment_index, second_segment_index, closest_time_s, distance_m))
    return tuple(sorted(conflicts, key=lambda event: (event.closest_time_s, event.first_route_id, event.second_route_id, event.first_segment_index, event.second_segment_index, event.minimum_distance_m)))


def _finite_positive(value: object, label: str) -> float:
    if not _is_finite_number(value) or float(value) <= 0.0:
        raise ValueError(f'Η παράμετρος {label} πρέπει να είναι θετικός πεπερασμένος αριθμός.')
    return float(value)


def _route_sort_key(route: Route) -> tuple:
    return (route.target_ids, route.total_time_s, route.total_energy_j, route.usable_energy_j, route.energy_margin_j, route.infeasible_reason)


def _make_plan(success: bool, planned_routes: tuple[PlannedRoute, ...], iterations: int, conflicts: tuple[ConflictEvent, ...], reason: str) -> MissionPlan:
    return MissionPlan(success=success, planned_routes=planned_routes, iterations=iterations, final_makespan_s=max((route.completion_time_s for route in planned_routes)), remaining_conflicts=conflicts, failure_reason=reason)


def schedule_routes(routes: tuple[Route, ...], scenario: Scenario, minimum_separation_m: float, delay_step_s: float, maximum_iterations: int) -> MissionPlan:
    if not isinstance(routes, tuple) or not routes:
        raise ValueError('Οι διαδρομές πρέπει να δίνονται ως μη κενή πλειάδα.')
    if len(routes) > scenario.available_uav_count:
        raise ValueError('Το πλήθος διαδρομών υπερβαίνει τα διαθέσιμα UAV.')
    for route in routes:
        if not isinstance(route, Route) or not route.feasible:
            raise ValueError('Απαιτούνται μόνο εφικτές εγγραφές Route.')
        if not route.target_ids or not _is_finite_number(route.total_time_s) or (not _is_finite_number(route.total_energy_j)):
            raise ValueError('Κάθε διαδρομή πρέπει να έχει στόχους και πεπερασμένα μεγέθη.')
    separation_m = _finite_positive(minimum_separation_m, 'minimum_separation_m')
    delay_s = _finite_positive(delay_step_s, 'delay_step_s')
    if type(maximum_iterations) is not int or maximum_iterations < 0:
        raise ValueError('Το μέγιστο πλήθος επαναλήψεων πρέπει να είναι μη αρνητικός ακέραιος.')
    ordered_routes = tuple(sorted(routes, key=_route_sort_key))
    route_ids = tuple((f'R{index:02d}' for index in range(1, len(routes) + 1)))
    uav_ids = tuple((f'U{index:02d}' for index in range(1, len(routes) + 1)))
    departures = [0.0] * len(routes)
    for iterations in range(maximum_iterations + 1):
        planned = tuple((build_trajectory(route, route_id, uav_id, departure, scenario) for route, route_id, uav_id, departure in zip(ordered_routes, route_ids, uav_ids, departures, strict=True)))
        conflicts = find_conflicts(planned, separation_m)
        if not conflicts:
            return _make_plan(True, planned, iterations, (), '')
        if iterations == maximum_iterations:
            return _make_plan(False, planned, iterations, conflicts, 'Εξαντλήθηκε το όριο επαναλήψεων χωρίς επίλυση όλων των παραβιάσεων διαχωρισμού.')
        delayed_route_id = max(conflicts[0].first_route_id, conflicts[0].second_route_id)
        departures[route_ids.index(delayed_route_id)] += delay_s
    raise RuntimeError('Μη αναμενόμενη κατάσταση κατά τον χρονικό διαχωρισμό.')


def _numbers_match(first: object, second: object) -> bool:
    return _is_finite_number(first) and _is_finite_number(second) and math.isclose(float(first), float(second), rel_tol=RELATIVE_TOLERANCE, abs_tol=NUMERICAL_TOLERANCE)


# Ο ΤΕΛΙΚΟΣ ΕΛΕΓΧΟΣ ΞΑΝΑΥΠΟΛΟΓΙΖΕΙ ΔΙΑΔΡΟΜΕΣ ΚΑΙ ΤΡΟΧΙΕΣ
def validate_plan(plan: MissionPlan, scenario: Scenario, minimum_separation_m: float) -> ValidationReport:
    _finite_positive(minimum_separation_m, 'Ελάχιστη απόσταση')
    errors = []
    if type(plan.iterations) is not int or plan.iterations < 0:
        errors.append('Μη έγκυρο πλήθος επαναλήψεων χρονικού διαχωρισμού.')
    if not plan.success or plan.failure_reason or plan.remaining_conflicts:
        errors.append('Ο χρονικός διαχωρισμός δεν ολοκληρώθηκε επιτυχώς.')
    planned = plan.planned_routes
    if not planned or len(planned) > scenario.available_uav_count:
        errors.append('Μη έγκυρο πλήθος διαδρομών.')
    targets = [target for item in planned for target in item.route.target_ids]
    if Counter(targets) != Counter(node.node_id for node in scenario.targets):
        errors.append('Οι στόχοι δεν καλύπτονται ακριβώς μία φορά.')
    if len({item.route_id for item in planned}) != len(planned) or len({item.uav_id for item in planned}) != len(planned):
        errors.append('Οι αναγνωριστικοί κωδικοί πρέπει να είναι μοναδικοί.')
    allowed = {f'U{i:02d}' for i in range(1, scenario.available_uav_count + 1)}
    edges = build_edge_table(scenario)
    rebuilt = []
    energy = []
    for item in planned:
        if item.uav_id not in allowed or not _is_finite_number(item.departure_time_s) or item.departure_time_s < 0:
            errors.append('Μη έγκυρο UAV ή χρόνος αναχώρησης.')
            continue
        route = evaluate_route(item.route.target_ids, scenario, edges)
        if not route.feasible:
            errors.append('Μία διαδρομή δεν είναι ενεργειακά ή κινηματικά εφικτή.')
            continue
        if item.route.feasible != route.feasible or item.route.infeasible_reason != route.infeasible_reason:
            errors.append('Η αποθηκευμένη εφικτότητα διαφέρει από τον επανυπολογισμό.')
        for name in ('total_time_s', 'total_energy_j', 'usable_energy_j', 'energy_margin_j'):
            if not _numbers_match(getattr(route, name), getattr(item.route, name)):
                errors.append('Τα αποθηκευμένα μεγέθη διαφέρουν από τον επανυπολογισμό.')
        expected = build_trajectory(route, item.route_id, item.uav_id, item.departure_time_s, scenario)
        if expected.segments != item.segments or not _numbers_match(expected.completion_time_s, item.completion_time_s):
            errors.append('Η αποθηκευμένη τροχιά διαφέρει από τον επανυπολογισμό.')
        rebuilt.append(expected)
        energy.append(route.total_energy_j)
    complete = len(rebuilt) == len(planned) and bool(planned)
    if complete and find_conflicts(tuple(rebuilt), minimum_separation_m):
        errors.append('Παραβίαση της ελάχιστης απόστασης ασφαλείας.')
    final_time = max(item.completion_time_s for item in rebuilt) if complete else math.inf
    total_energy = math.fsum(energy) if complete else math.inf
    if not _numbers_match(plan.final_makespan_s, final_time):
        errors.append('Ο τελικός χρόνος δεν συμφωνεί με τις τροχιές.')
    return ValidationReport(not errors, tuple(sorted(set(errors))), len(planned), total_energy, final_time)


def minimum_distance(planned_routes: tuple[PlannedRoute, ...]) -> float | None:
    distances = [closest[1] for i, first in enumerate(planned_routes)
        for second in planned_routes[i + 1:] for a in first.segments for b in second.segments
        if (closest := closest_approach(a, b)) is not None]
    return min(distances) if distances else None


def executed_now() -> str:
    from zoneinfo import ZoneInfo, ZoneInfoNotFoundError
    try:
        return datetime.now(ZoneInfo('Europe/Athens')).isoformat(timespec='seconds')
    except ZoneInfoNotFoundError:
        raise ValueError('Απαιτείται το πακέτο tzdata για πραγματικές ημερομηνίες Europe/Athens.')


def run_mission(parameters: dict | None = None, separation_m: float = SEPARATION_M,
                delay_step_s: float = DELAY_STEP_S, maximum_iterations: int = MAXIMUM_ITERATIONS,
                progress: Callable[[int, int], None] | None = None) -> dict:
    _finite_positive(separation_m, 'Ελάχιστη απόσταση')
    _finite_positive(delay_step_s, 'Βήμα καθυστέρησης')
    if type(maximum_iterations) is not int or maximum_iterations < 0:
        raise ValueError('Οι επαναλήψεις διαχωρισμού πρέπει να είναι μη αρνητικός ακέραιος.')
    scenario = make_scenario(parameters)
    edges = build_edge_table(scenario)
    search = run_ga(tuple(node.node_id for node in scenario.targets), scenario.available_uav_count,
        scenario, edges, progress)
    result = dict(scenario=scenario, search=search, plan=None, validation=None,
        separation_m=separation_m, minimum_distance_m=None,
        executed_at=executed_now())
    if search.feasible:
        plan = schedule_routes(search.best_split_solution.routes, scenario, separation_m,
            delay_step_s, maximum_iterations)
        report = validate_plan(plan, scenario, separation_m)
        result.update(plan=plan, validation=report,
            minimum_distance_m=minimum_distance(plan.planned_routes))
    return result


def _validated_tables(result: dict) -> tuple[list[dict], list[dict]]:
    report = result['validation']
    if report is None or not report.valid:
        raise ValueError('Εξαγωγή επιτρέπεται μόνο για επικυρωμένο αποτέλεσμα.')
    plan, scenario, search = result['plan'], result['scenario'], result['search']
    edges = build_edge_table(scenario)
    distance = result['minimum_distance_m']
    summary = [dict(executed_at=result['executed_at'], target_count=len(scenario.targets),
        available_uav_count=scenario.available_uav_count, used_uav_count=report.used_uav_count,
        total_energy_mj=report.total_energy_j / 1_000_000,
        preliminary_makespan_s=search.best_split_solution.preliminary_makespan_s,
        final_makespan_s=report.final_makespan_s, minimum_separation_m=result['separation_m'],
        measured_minimum_distance_m=distance if distance is not None else '',
        safety_status='Επικυρωμένο', ga_seed=search.seed, ga_evaluations=search.evaluation_count,
        ga_fitness=search.best_fitness, delay_iterations=plan.iterations)]
    routes = []
    for item in plan.planned_routes:
        ids = (scenario.base.node_id, *item.route.target_ids, scenario.base.node_id)
        routes.append(dict(uav_id=item.uav_id, route_id=item.route_id,
            node_sequence=' - '.join(ids), target_count=len(item.route.target_ids),
            horizontal_distance_m=math.fsum(edges[a, b].horizontal_distance_m for a, b in zip(ids, ids[1:])),
            departure_s=item.departure_time_s, completion_s=item.completion_time_s,
            duration_s=item.route.total_time_s, energy_mj=item.route.total_energy_j / 1_000_000,
            reserve_margin_mj=item.route.energy_margin_j / 1_000_000))
    return summary, routes


# Η ΣΤΡΟΓΓΥΛΟΠΟΙΗΣΗ ΓΙΝΕΤΑΙ ΜΟΝΟ ΚΑΤΑ ΤΗΝ ΠΑΡΟΥΣΙΑΣΗ ΚΑΙ ΤΗΝ ΕΞΑΓΩΓΗ
def validated_result(result: dict) -> bool:
    report, plan = result.get('validation'), result.get('plan')
    return report is not None and report.valid and plan is not None and plan.success


def result_tables(result: dict) -> tuple[list[dict], list[dict]]:
    scenario = result['scenario']
    search, plan, report = (result.get(name) for name in ('search', 'plan', 'validation'))
    split = search.best_split_solution if search is not None else None
    valid = validated_result(result)
    routes = []
    if valid:
        original_summary, routes = _validated_tables(result)
        measurements = original_summary[0]
    else:
        measurements = dict(
            used_uav_count=report.used_uav_count if report is not None else
                (len(plan.planned_routes) if plan is not None else
                 (split.used_uav_count if split is not None else None)),
            total_energy_mj=report.total_energy_j / 1e6 if report is not None and
                math.isfinite(report.total_energy_j) else
                (split.total_energy_j / 1e6 if split is not None else None),
            preliminary_makespan_s=split.preliminary_makespan_s if split is not None else None,
            final_makespan_s=report.final_makespan_s if report is not None and
                math.isfinite(report.final_makespan_s) else
                (plan.final_makespan_s if plan is not None else None),
            delay_iterations=plan.iterations if plan is not None else None)

    reasons = []
    if not valid:
        if result.get('failure_reason'):
            reasons.append(str(result['failure_reason']))
        if plan is not None and plan.failure_reason:
            reasons.append(plan.failure_reason)
        if report is not None:
            reasons.extend(report.errors)
        if search is not None and not search.feasible:
            reasons.append('Δεν βρέθηκε εφικτή λύση στις '
                f'{search.evaluation_count} αξιολογήσεις που πραγματοποιήθηκαν.')
        if not reasons:
            reasons.append('Δεν ολοκληρώθηκε η επικύρωση της εκτέλεσης.')

    # Η ΣΕΙΡΑ ΤΩΝ ΠΕΔΙΩΝ ΕΙΝΑΙ ΣΤΑΘΕΡΗ. ΟΙ ΑΓΝΩΣΤΕΣ ΜΕΤΡΗΣΕΙΣ ΜΕΝΟΥΝ ΚΕΝΕΣ.
    summary = dict(
        executed_at=result['executed_at'],
        target_count=len(scenario.targets),
        available_uav_count=scenario.available_uav_count,
        used_uav_count=measurements.get('used_uav_count'),
        total_energy_mj=measurements.get('total_energy_mj'),
        preliminary_makespan_s=measurements.get('preliminary_makespan_s'),
        final_makespan_s=measurements.get('final_makespan_s'),
        minimum_separation_m=float(result['separation_m']),
        measured_minimum_distance_m=result.get('minimum_distance_m'),
        safety_status='Επικυρωμένο' if valid else 'Μη επικυρωμένο',
        ga_seed=search.seed if search is not None else scenario.ga.seed,
        ga_evaluations=search.evaluation_count if search is not None else None,
        ga_fitness=search.best_fitness if search is not None else None,
        delay_iterations=measurements.get('delay_iterations'),
        ga_runtime_s=search.runtime_s if search is not None else None,
        ga_evaluation_budget=scenario.ga.evaluation_budget,
        ga_lambda_energy=float(scenario.ga.lambda_energy),
        battery_capacity_mj=scenario.uav_spec.battery_capacity_j / 1e6,
        reserve_percent=scenario.reserve_fraction * 100.0,
        wind_zone_1_mps=float(scenario.wind.zone_speeds_mps[0]),
        wind_zone_2_mps=float(scenario.wind.zone_speeds_mps[1]),
        wind_zone_3_mps=float(scenario.wind.zone_speeds_mps[2]),
        wind_direction_to_deg=float(scenario.wind.direction_to_deg),
        failure_reason='; '.join(dict.fromkeys(reasons)))
    summary = {name: None if isinstance(value, float) and not math.isfinite(value)
        else value for name, value in summary.items()}
    return [summary], routes


def csv_text(rows: list[dict]) -> str:
    stream = io.StringIO(newline='')
    writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
    writer.writeheader()
    for row in rows:
        writer.writerow({name: f'{value:.2f}' if isinstance(value, float) else value
            for name, value in row.items()})
    return stream.getvalue()


def results_zip(summary: list[dict], routes: list[dict]) -> bytes:
    buffer = io.BytesIO()
    with ZipFile(buffer, 'w', compression=ZIP_DEFLATED) as archive:
        files = [('summary.csv', summary)]
        if routes:
            files.append(('routes.csv', routes))
        for name, rows in files:
            archive.writestr(name, csv_text(rows).encode('utf-8-sig'))
    return buffer.getvalue()


# Ο ΑΥΤΟΕΛΕΓΧΟΣ ΧΡΗΣΙΜΟΠΟΙΕΙ ΓΝΩΣΤΕΣ ΦΥΣΙΚΕΣ ΠΕΡΙΠΤΩΣΕΙΣ ΚΑΙ ΠΡΑΓΜΑΤΙΚΟΥΣ ΣΤΟΧΟΥΣ
def _self_test_geometry() -> None:
    def close_position(first, second):
        assert all(math.isclose(a, b, rel_tol=0, abs_tol=1e-7) for a, b in zip(first, second)), (first, second)

    def check_continuity(planned):
        assert planned.segments
        assert planned.segments[0].start_time_s == planned.departure_time_s
        for segment in planned.segments:
            assert segment.end_time_s > segment.start_time_s
            assert all(math.isfinite(v) for v in (*segment.start_position_m, *segment.end_position_m))
        for first, second in zip(planned.segments, planned.segments[1:]):
            assert first.end_time_s == second.start_time_s
            close_position(first.end_position_m, second.start_position_m)
        assert planned.segments[-1].end_time_s == planned.completion_time_s
        assert math.isclose(planned.completion_time_s - planned.departure_time_s,
                            planned.route.total_time_s, rel_tol=0, abs_tol=1e-8)

    def check_charges(planned, scenario):
        uav = scenario.uav_spec
        amounts = []
        for segment in planned.segments:
            duration = segment.end_time_s - segment.start_time_s
            if segment.phase_kind == 'CLIMB':
                height = segment.end_position_m[2] - segment.start_position_m[2]
                assert math.isclose(duration, height / uav.climb_rate_mps, abs_tol=1e-8)
                amounts.append(height * uav.climb_energy_j_per_m)
            elif segment.phase_kind == 'DESCENT':
                height = segment.start_position_m[2] - segment.end_position_m[2]
                assert math.isclose(duration, height / uav.descent_rate_mps, abs_tol=1e-8)
                amounts.append(height * uav.descent_energy_j_per_m)
            elif segment.phase_kind == 'CRUISE':
                amounts.append(duration * uav.cruise_power_w)
            elif segment.phase_kind == 'SERVICE':
                assert math.isclose(duration, 90, abs_tol=1e-8)
                close_position(segment.start_position_m, segment.end_position_m)
                amounts.append(duration * uav.hover_power_w)
            else:
                raise AssertionError(segment.phase_kind)
        assert math.isclose(math.fsum(amounts), planned.route.total_energy_j, rel_tol=0, abs_tol=1e-6)

        # ΚΑΘΕ ΑΚΜΗ ΣΥΜΦΩΝΕΙ ΜΕ ΤΙΣ ΦΑΣΕΙΣ ΜΕΤΑΚΙΝΗΣΗΣ ΚΑΙ ΕΠΙΤΗΡΗΣΗΣ
        nodes = {n.node_id: n for n in (scenario.base, *scenario.targets)}
        ids = (scenario.base.node_id, *planned.route.target_ids, scenario.base.node_id)
        for start_id, end_id in zip(ids, ids[1:]):
            edge = calculate_edge(scenario, nodes[start_id], nodes[end_id])
            parts = [s for s in planned.segments if
                (s.start_node_id == start_id and s.end_node_id == end_id) or
                (s.phase_kind == 'SERVICE' and s.start_node_id == end_id)]
            assert math.isclose(math.fsum(s.end_time_s-s.start_time_s for s in parts), edge.total_time_s, abs_tol=1e-8)
            edge_energy = []
            for s in parts:
                duration = s.end_time_s-s.start_time_s
                if s.phase_kind == 'CLIMB': edge_energy.append((s.end_position_m[2]-s.start_position_m[2])*uav.climb_energy_j_per_m)
                elif s.phase_kind == 'DESCENT': edge_energy.append((s.start_position_m[2]-s.end_position_m[2])*uav.descent_energy_j_per_m)
                elif s.phase_kind == 'CRUISE': edge_energy.append(duration*uav.cruise_power_w)
                else: edge_energy.append(duration*uav.hover_power_w)
            assert math.isclose(math.fsum(edge_energy), edge.total_energy_j, abs_tol=1e-6)


    def make_route(scenario, ids):
        route = evaluate_route(ids, scenario, build_edge_table(scenario))
        assert route.feasible
        return build_trajectory(route, 'R01', 'U01', 17.0, scenario)

    def pair_segments(planned, start, end):
        return [s for s in planned.segments if s.start_node_id == start and s.end_node_id == end]

    def check_pair(scenario, start, end, phase, vertical_node):
        planned = make_route(scenario, (start, end))
        nodes = {node.node_id: node for node in (scenario.base, *scenario.targets)}
        transition = pair_segments(planned, start, end)
        cruises = [segment for segment in transition if segment.phase_kind == 'CRUISE']
        verticals = [segment for segment in transition if segment.phase_kind != 'CRUISE']
        assert cruises and len(verticals) == 1
        vertical = verticals[0]
        node = nodes[vertical_node]
        assert vertical.phase_kind == phase
        assert vertical.start_position_m[:2] == (node.x_m, node.y_m)
        assert vertical.end_position_m[:2] == (node.x_m, node.y_m)
        level = max(node_level(scenario, nodes[start]), node_level(scenario, nodes[end]))
        assert all(s.start_position_m[2] == s.end_position_m[2] == level for s in cruises)
        assert transition[0] == vertical if phase == 'CLIMB' else transition[-1] == vertical
        service = next(s for s in planned.segments if s.phase_kind == 'SERVICE' and s.start_node_id == end)
        assert service.start_time_s == transition[-1].end_time_s
        close_position(service.start_position_m, transition[-1].end_position_m)
        # Η ΑΠΟΓΕΙΩΣΗ ΠΡΟΣΑΡΜΟΖΕΙ ΤΟ ΥΨΟΣ ΠΑΝΩ ΑΠΟ ΤΗ ΒΑΣΗ ΠΡΙΝ ΑΠΟ ΤΗΝ ΟΡΙΖΟΝΤΙΑ ΠΤΗΣΗ.
        takeoff = pair_segments(planned, scenario.base.node_id, start)
        assert takeoff[0].phase_kind == 'CLIMB'
        assert takeoff[0].start_position_m[:2] == (scenario.base.x_m, scenario.base.y_m)
        assert takeoff[0].end_position_m[:2] == (scenario.base.x_m, scenario.base.y_m)
        assert all(s.phase_kind == 'CRUISE' for s in takeoff[1:])
        landing = pair_segments(planned, end, scenario.base.node_id)
        assert all(s.phase_kind == 'CRUISE' for s in landing[:-1])
        assert landing[-1].phase_kind == 'DESCENT'
        assert landing[-1].start_position_m[:2] == (scenario.base.x_m, scenario.base.y_m)
        assert landing[-1].end_position_m == (scenario.base.x_m, scenario.base.y_m,
                                            scenario.base.ground_elevation_m_msl)
        check_continuity(planned)
        check_charges(planned, scenario)
        return planned

    def run_geometry_tests():
        scenario = make_scenario()
        descent = check_pair(scenario, 'T16', 'T19', 'DESCENT', 'T19')
        ascent = check_pair(scenario, 'T19', 'T16', 'CLIMB', 'T19')
        # ΙΣΑ ΕΠΙΠΕΔΑ ΣΕ ΤΟΠΙΚΟ ΔΟΚΙΜΑΣΤΙΚΟ ΑΝΤΙΓΡΑΦΟ, ΧΩΡΙΣ ΑΛΛΑΓΗ ΤΩΝ ΣΤΟΧΩΝ ΤΗΣ ΕΦΑΡΜΟΓΗΣ.
        reference = next(n for n in scenario.targets if n.node_id == 'T19')
        equal = scenario._replace(targets=tuple(n._replace(ground_elevation_m_msl=reference.ground_elevation_m_msl)
            if n.node_id == 'T16' else n for n in scenario.targets))
        planned = make_route(equal, ('T16', 'T19'))
        transition = pair_segments(planned, 'T16', 'T19')
        assert transition and all(s.phase_kind == 'CRUISE' for s in transition)
        check_continuity(planned)
        check_charges(planned, equal)
        assert math.isclose(sum(abs(s.end_position_m[2] - s.start_position_m[2])
            for s in descent.segments), 2 * (329.44733 + 60 - scenario.base.ground_elevation_m_msl), abs_tol=1e-9)
        print('Επιτυχία: κάθοδος T16 προς T19, άνοδος T19 προς T16, ίσα επίπεδα, βάση, συνέχεια και χρεώσεις.')
        return descent, ascent, planned
    run_geometry_tests()


def _self_test_exports() -> None:
    # ΕΛΕΓΧΟΣ ΣΧΗΜΑΤΟΣ, ΤΡΕΧΟΥΣΩΝ ΠΑΡΑΜΕΤΡΩΝ ΚΑΙ ΛΗΨΗΣ ΣΤΗ ΜΝΗΜΗ
    scenario = make_scenario()
    small = scenario._replace(targets=scenario.targets[6:10],
        ga=scenario.ga._replace(population_size=10, evaluation_budget=30))
    edges = build_edge_table(small)
    search = run_ga(tuple(n.node_id for n in small.targets), small.available_uav_count, small, edges)
    plan = schedule_routes(search.best_split_solution.routes, small, SEPARATION_M, DELAY_STEP_S, MAXIMUM_ITERATIONS)
    report = validate_plan(plan, small, SEPARATION_M)
    assert report.valid and len(plan.planned_routes) <= small.available_uav_count
    result = dict(scenario=small, search=search, plan=plan, validation=report,
        separation_m=SEPARATION_M, minimum_distance_m=minimum_distance(plan.planned_routes), executed_at=executed_now())
    summary, routes = result_tables(result)
    expected = ('executed_at,target_count,available_uav_count,used_uav_count,total_energy_mj,'
        'preliminary_makespan_s,final_makespan_s,minimum_separation_m,measured_minimum_distance_m,'
        'safety_status,ga_seed,ga_evaluations,ga_fitness,delay_iterations,ga_runtime_s,ga_evaluation_budget,'
        'ga_lambda_energy,battery_capacity_mj,reserve_percent,wind_zone_1_mps,wind_zone_2_mps,wind_zone_3_mps,'
        'wind_direction_to_deg,failure_reason').split(',')
    assert list(summary[0]) == expected and len(routes[0]) == 10
    assert summary[0]['ga_runtime_s'] == search.runtime_s
    assert summary[0]['ga_evaluation_budget'] == small.ga.evaluation_budget
    assert Counter(t for p in plan.planned_routes for t in p.route.target_ids) == Counter(n.node_id for n in small.targets)
    assert all(p.route.total_energy_j <= p.route.usable_energy_j + 1e-8 for p in plan.planned_routes)
    with ZipFile(io.BytesIO(results_zip(summary, routes))) as archive:
        assert archive.namelist() == ['summary.csv', 'routes.csv'] and archive.testzip() is None
        assert all(archive.read(n).startswith(b'\xef\xbb\xbf') for n in archive.namelist())
        row = next(csv.DictReader(io.StringIO(archive.read('summary.csv').decode('utf-8-sig'))))
        assert row['executed_at'] == result['executed_at']
        assert row['ga_runtime_s'] == f'{search.runtime_s:.2f}'
    failed = dict(result, search=None, plan=None, validation=None, minimum_distance_m=None,
        failure_reason='Δοκιμαστική διακοπή')
    summary, routes = result_tables(failed)
    assert not routes and summary[0]['failure_reason'] == 'Δοκιμαστική διακοπή'
    assert all(summary[0][n] is None for n in ('ga_evaluations', 'ga_runtime_s', 'final_makespan_s', 'total_energy_mj'))
    with ZipFile(io.BytesIO(results_zip(summary, routes))) as archive:
        assert archive.namelist() == ['summary.csv']
    # ΕΛΕΓΧΟΣ ΑΠΑΡΑΙΤΗΤΩΝ ΑΡΧΕΙΩΝ ΧΩΡΙΣ ΠΕΡΙΟΡΙΣΜΟ ΤΩΝ ΥΠΟΛΟΙΠΩΝ
    folder = Path(__file__).resolve().parent
    required_files = ('uav_program.py', 'uav_interface.py', 'START_PROGRAM.bat')
    missing_files = [name for name in required_files if not (folder / name).is_file()]
    assert not missing_files, f'Λείπουν απαραίτητα αρχεία: {", ".join(missing_files)}'

    print('Επιτυχία: σχήμα 24/10, πραγματικός χρόνος GA, εφεδρεία, πλήθη, ZIP και αποτυχία.')


def self_test() -> None:
    def check(condition, message):
        if not condition:
            raise AssertionError(message)

    scenario = make_scenario()
    check(len(scenario.targets) == 31 and len(build_edge_table(scenario)) == 992, 'Πλήθος στόχων και ακμών')
    calm = scenario._replace(wind=WindConfig(90.0, (0.0, 0.0, 0.0)))
    start, end = calm.base, calm.targets[0]
    edge = calculate_edge(calm, start, end)
    expected_time = math.hypot(end.x_m - start.x_m, end.y_m - start.y_m) / 12.0
    check(math.isclose(edge.horizontal_time_s, expected_time, abs_tol=1e-9), 'Χρόνος πτήσης χωρίς άνεμο')
    check(math.isclose(edge.horizontal_energy_j, 800 * expected_time, abs_tol=1e-8), 'Ενέργεια πλεύσης')
    check(edge.service_energy_j == 900 * 90, 'Ενέργεια επιτήρησης')
    change = end.ground_elevation_m_msl + 60 - start.ground_elevation_m_msl
    check(math.isclose(edge.vertical_time_s, max(change, 0) / 3 + max(-change, 0) / 2), 'Κατακόρυφος χρόνος')
    check(math.isclose(edge.vertical_energy_j, max(change, 0) * 120 + max(-change, 0) * 40), 'Κατακόρυφη ενέργεια')
    zone = WindZone(0, 0, 1, 4)
    check(math.isclose(_groundspeed(scenario, 1, 0, zone)[0], 16), 'Ούριος άνεμος')
    check(math.isclose(_groundspeed(scenario, -1, 0, zone)[0], 8), 'Αντίθετος άνεμος')
    check(math.isclose(_groundspeed(scenario, 0, 1, zone)[0], math.sqrt(128)), 'Πλευρικός άνεμος')
    check(bool(_groundspeed(scenario, 1, 0, zone._replace(wind_speed_mps=11))[1]), 'Όριο ανέμου')
    first = Segment('CRUISE', 0, 10, (-5, 0, 0), (5, 0, 0), 'A', 'B')
    second = Segment('CRUISE', 0, 10, (0, -5, 0), (0, 5, 0), 'C', 'D')
    check(closest_approach(first, second) == (5.0, 0.0), 'Συνεχής διασταύρωση τροχιών')
    parallel = second._replace(start_position_m=(-5, 5, 0), end_position_m=(5, 5, 0))
    check(closest_approach(first, parallel)[1] == 5, 'Ελάχιστη απόσταση ασφαλείας')
    later = second._replace(start_time_s=11, end_time_s=21)
    check(closest_approach(first, later) is None, 'Μη επικαλυπτόμενοι χρόνοι')
    small = scenario._replace(targets=scenario.targets[6:10],
        ga=scenario.ga._replace(population_size=10, evaluation_budget=30))
    edges = build_edge_table(small)
    ids = tuple(node.node_id for node in small.targets)
    solutions = dp_split(ids, small, edges, small.available_uav_count)
    check(bool(solutions), 'Εφικτός διαχωρισμός διαδρομών')
    split = choose_split(solutions, small.ga)
    check(Counter(x for route in split.routes for x in route.target_ids) == Counter(ids), 'Κάλυψη στόχων')
    check(all(route.total_energy_j <= route.usable_energy_j + 1e-8 for route in split.routes), 'Ενεργειακή εφεδρεία')
    search = run_ga(ids, small.available_uav_count, small, edges)
    repeated = run_ga(ids, small.available_uav_count, small, edges)
    check(search.best_giant_tour == repeated.best_giant_tour and search.best_fitness_history == repeated.best_fitness_history,
        'Αναπαραγωγιμότητα γενετικού αλγορίθμου')
    plan = schedule_routes(search.best_split_solution.routes, small, 5, 10, 1000)
    check(validate_plan(plan, small, 5).valid, 'Ανεξάρτητος έλεγχος σχεδίου')
    check(not find_conflicts(plan.planned_routes, 5), 'Απόσταση ασφαλείας μετά τον χρονικό διαχωρισμό')
    routes = (evaluate_route((ids[0],), small, edges), evaluate_route(ids[1:], small, edges))
    overlap = tuple(build_trajectory(route, f'R{i:02d}', f'U{i:02d}', 0, small) for i, route in enumerate(routes, 1))
    check(bool(find_conflicts(overlap, 5)), 'Ανίχνευση ταυτόχρονης αναχώρησης')
    delayed = schedule_routes(routes, small, 5, 10, 1000)
    check(delayed.success and delayed.iterations > 0 and not find_conflicts(delayed.planned_routes, 5), 'Επίλυση σύγκρουσης')
    check(not schedule_routes(routes, small, 5, 10, 0).success, 'Όριο επαναλήψεων διαχωρισμού')
    check(csv_text([dict(value=1.234567)]).splitlines()[1] == '1.23', 'Δύο δεκαδικά στην εξαγωγή')
    _self_test_geometry()
    _self_test_exports()
    print('Ο αυτοέλεγχος ολοκληρώθηκε επιτυχώς.')


def main() -> int:
    parser = argparse.ArgumentParser(description='Υπολογισμός αποστολής UAV')
    parser.add_argument('--self-test', action='store_true', help='Εκτέλεση ενσωματωμένου αυτοελέγχου')
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return 0
    result = run_mission()
    if result['validation'] is None or not result['validation'].valid:
        print('Δεν βρέθηκε επικυρωμένο σχέδιο εντός των επιλεγμένων ορίων.')
        return 1
    print(f"Στόχοι: {len(result['scenario'].targets)}")
    print(f"UAV: {result['validation'].used_uav_count}")
    print(f"Συνολική ενέργεια: {result['validation'].total_energy_j / 1_000_000:.2f} MJ")
    print(f"Τελικός χρόνος: {result['validation'].final_makespan_s:.2f} s")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
