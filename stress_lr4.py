import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mas import Settings, make_scenario, FaultSimulation
from mas.scenarios import lower_initial_batteries


def run():
    total=0
    for seed in range(5):
        cfg=Settings(width=15+seed,height=15+seed,n_robots=6+seed,
                     n_stations=2,n_orders=12+2*seed,arrivals=55,
                     max_ticks=450,seed=100+seed,battery_capacity=100,
                     charging_rate=5,obstacles=0.05)
        scenario=lower_initial_batteries(make_scenario(cfg),cfg.battery_capacity)
        for mode in ('central','contract'):
            for policy in ('fifo','priority'):
                for fault in ('forged_grant','station_outage','duplicate_award'):
                    for protected in (False,True):
                        sim=FaultSimulation(cfg,mode,scenario,charge_policy=policy,
                                            fault=fault,protected=protected,trace=False)
                        result=sim.run()
                        sim.assert_invariants()
                        assert result['charger_violations']==0
                        assert 0<=result['completed']<=result['orders']
                        assert result['fault_injections']==1
                        total+=1
    print('Passed:',total,'stress runs')


if __name__=='__main__':run()
