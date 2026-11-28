import argparse
import csv
import json
from pathlib import Path
from mas import Settings, make_scenario, FaultSimulation
from mas.scenarios import lower_initial_batteries


def main():
    parser = argparse.ArgumentParser(description='MAS laboratory work 4: fault injection and protection')
    parser.add_argument('--fault', choices=('all','forged_grant','station_outage','duplicate_award'), default='all')
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--assignment', choices=('central','contract'), default='central')
    parser.add_argument('--policy', choices=('fifo','priority'), default='priority')
    parser.add_argument('--output', default='results_lr4/manual')
    args = parser.parse_args()
    folder = Path(args.output)
    folder.mkdir(parents=True, exist_ok=True)
    cfg = Settings(width=18, height=18, n_robots=10, n_stations=2,
                   n_orders=26, arrivals=90, max_ticks=800,
                   battery_capacity=100, charging_rate=5,
                   obstacles=.08, seed=args.seed, scenario='lr4_manual')
    scenario = lower_initial_batteries(make_scenario(cfg), cfg.battery_capacity)
    faults = ('forged_grant','station_outage','duplicate_award') if args.fault == 'all' else (args.fault,)
    records = []
    for fault in faults:
        for protected in (False, True):
            sim = FaultSimulation(cfg, args.assignment, scenario, charge_policy=args.policy,
                                  fault=fault, protected=protected, trace=True)
            row = sim.run()
            records.append(row)
            name = fault + ('_protected' if protected else '_unprotected')
            (folder / (name + '.json')).write_text(json.dumps(sim.events, ensure_ascii=False, indent=2), encoding='utf-8')
            print(f'{fault:16} {"protected" if protected else "unprotected":12} '
                  f'orders={row["completed"]}/{row["orders"]} '
                  f'injected={row["fault_injections"]} detected={row["detected"]} '
                  f'unsafe={row["unsafe_actions"]} redundant_ack={row["redundant_acks"]} '
                  f'avoided={row["offline_avoided"]} reroutes={row["reroutes"]}')
    with (folder / 'results.csv').open('w', newline='', encoding='utf-8-sig') as f:
        writer = csv.DictWriter(f, records[0])
        writer.writeheader()
        writer.writerows(records)

if __name__ == '__main__':
    main()
