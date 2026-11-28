import csv
import json
import statistics
from pathlib import Path
from mas import Settings, make_scenario, FaultSimulation
from mas.scenarios import lower_initial_batteries

FAULTS = ('forged_grant', 'station_outage', 'duplicate_award')
METRICS = ('completion_rate', 'mean_delivery_ticks', 'messages', 'emergency_recoveries',
           'fault_injections', 'detected', 'unsafe_actions', 'redundant_acks',
           'reroutes', 'offline_avoided', 'outage_requests', 'unauthorized_energy',
           'unfinished', 'charger_violations', 'station_interruptions',
           'timeout_detections', 'mean_detection_delay')


def conduct(directory='results_lr4', seeds=range(10), trace_seed=0):
    out = Path(directory)
    traces = out / 'traces'
    out.mkdir(parents=True, exist_ok=True)
    traces.mkdir(parents=True, exist_ok=True)
    records = []
    for seed in seeds:
        cfg = Settings(width=18, height=18, n_robots=10, n_stations=2,
                       n_orders=26, arrivals=90, max_ticks=800, seed=seed,
                       battery_capacity=100, charging_rate=5, obstacles=.08,
                       scenario='lr4_faults')
        scenario = lower_initial_batteries(make_scenario(cfg), cfg.battery_capacity)
        for fault in ('none',) + FAULTS:
            for protected in ((False,) if fault == 'none' else (False, True)):
                trace = seed == trace_seed
                sim = FaultSimulation(cfg, 'central', scenario, charge_policy='priority',
                                      fault=fault, protected=protected, trace=trace)
                record = sim.run()
                records.append(record)
                if trace:
                    filename = f'{fault}_{"protected" if protected else "unprotected"}.json'
                    (traces / filename).write_text(json.dumps(sim.events, ensure_ascii=False, indent=2), encoding='utf-8')
                print(f'seed={seed:02d} {fault:16} {"protected" if protected else "unprotected":12} '
                      f'orders={record["completed"]}/{record["orders"]} '
                      f'fault={record["fault_injections"]} unsafe={record["unsafe_actions"]} '
                      f'detected={record["detected"]}')
    with (out / 'runs.csv').open('w', newline='', encoding='utf-8-sig') as f:
        writer = csv.DictWriter(f, fieldnames=records[0])
        writer.writeheader()
        writer.writerows(records)
    summary = []
    for fault in ('none',) + FAULTS:
        for protected in ((False,) if fault == 'none' else (False, True)):
            group = [r for r in records if r['fault']==fault and r['protected']==protected]
            row = {'fault':fault, 'protected':protected, 'n':len(group)}
            for metric in METRICS:
                values = [float(r[metric]) for r in group if r[metric] is not None]
                row[metric+'_mean'] = round(statistics.mean(values), 3) if values else None
                row[metric+'_sd'] = round(statistics.stdev(values), 3) if len(values)>1 else 0
            row['fault_triggered_runs'] = sum(r['fault_injections']>0 for r in group)
            summary.append(row)
    with (out / 'summary.csv').open('w', newline='', encoding='utf-8-sig') as f:
        writer = csv.DictWriter(f, fieldnames=summary[0])
        writer.writeheader()
        writer.writerows(summary)
    (out/'config.json').write_text(json.dumps({'seeds':list(seeds),
        'faults':list(FAULTS), 'policies':['unprotected','protected'],
        'assignment':'central', 'charging_policy':'priority',
        'trace_seed':trace_seed, 'station_outage':'C1 fails at tick 20 after operating normally; no prior knowledge for robots',
        'station_failure_tick':20, 'probe_timeout_ticks':9, 'probe_interval_ticks':6,
        'duplicate_delay_ticks':3,
        'observer':'restores both charging state and unauthorized battery gain',
        'settings':dict(width=18,height=18,n_robots=10,n_stations=2,n_orders=26,
                        arrivals=90,max_ticks=800,battery_capacity=100,charging_rate=5,obstacles=.08),
        'initial_batteries':'48 to 64 percent of capacity'}, indent=2), encoding='utf-8')
    return records, summary

if __name__=='__main__':
    conduct()
