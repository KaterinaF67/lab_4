import unittest
from mas import Settings, make_scenario, FaultSimulation
from mas.scenarios import lower_initial_batteries


class FailureAnalysisTests(unittest.TestCase):
    def pair(self, fault, seed=1):
        cfg=Settings(width=18,height=18,n_robots=10,n_stations=2,n_orders=26,
                     arrivals=90,max_ticks=800,seed=seed,battery_capacity=100,
                     charging_rate=5,obstacles=.08)
        scenario=lower_initial_batteries(make_scenario(cfg),cfg.battery_capacity)
        first=FaultSimulation(cfg,'central',scenario,fault=fault,protected=False,trace=True)
        second=FaultSimulation(cfg,'central',scenario,fault=fault,protected=True,trace=True)
        self.assertEqual(first.scenario,second.scenario)
        return first,second

    def test_forged_grant_is_accepted_without_defense(self):
        baseline,protected=self.pair('forged_grant')
        x=baseline.run()
        y=protected.run()
        self.assertEqual(x['fault_injections'],1)
        self.assertGreater(x['unsafe_actions'],0)
        self.assertEqual(y['unsafe_actions'],0)
        self.assertGreater(y['detected'],0)
        self.assertTrue(any(e['type']=='blocked_forged_grant' for e in protected.events))
        self.assertGreater(x['unauthorized_energy'], 0)
        self.assertEqual(y['unauthorized_energy'], 0)
        self.assertTrue(any(e['type']=='observer_state_rollback' for e in baseline.events))

    def test_duplicate_award_produces_extra_ack(self):
        baseline,protected=self.pair('duplicate_award')
        x=baseline.run()
        y=protected.run()
        self.assertEqual(x['redundant_acks'],1)
        self.assertEqual(y['redundant_acks'],0)
        self.assertGreater(y['detected'],0)
        injected = next(e for e in baseline.events if e['type']=='fault_injected')
        repeated = next(e for e in baseline.events if e['type']=='redundant_ack_due')
        self.assertGreaterEqual(repeated['tick'] - injected['tick'], 3)
        self.assertEqual(x['charger_violations'],0)
        self.assertEqual(y['charger_violations'],0)

    def test_station_outage_detected_after_failure(self):
        baseline, protected = self.pair('station_outage')
        self.assertEqual(baseline.disabled_stations, set())
        self.assertEqual(protected.disabled_stations, set())
        self.assertTrue(all(not known for known in protected.known_offline.values()))
        for _ in range(20):
            baseline.step()
            protected.step()
        self.assertFalse(baseline.fault_injected)
        self.assertFalse(protected.fault_injected)
        baseline.step()
        protected.step()
        self.assertEqual(baseline.fault_injections, 1)
        self.assertEqual(protected.fault_injections, 1)
        self.assertTrue(all(not known for known in protected.known_offline.values()))
        for _ in range(60):
            baseline.step()
            protected.step()
        self.assertGreater(protected.detected, 0)
        self.assertGreater(baseline.outage_requests, 0)
        self.assertTrue(any(e['type']=='station_timeout_detected' and e['tick'] > 20
                            for e in protected.events))
        self.assertTrue(any(e['type']=='station_probe_answered' and e['tick'] < 20
                            for e in protected.events))

    def test_timeout_reassigns_waiting_robot(self):
        baseline, protected = self.pair('station_outage', seed=0)
        result = protected.run()
        self.assertGreater(result['reroutes'], 0)
        self.assertGreater(result['timeout_detections'], 0)
        self.assertTrue(any(e['type']=='station_rerouted' and e['to_station']=='C2'
                            for e in protected.events))
        self.assertEqual(result['charger_violations'], 0)

    def test_no_advance_outage_knowledge(self):
        _, protected = self.pair('station_outage', seed=0)
        for _ in range(20):
            protected.step()
        self.assertEqual(protected.disabled_stations, set())
        self.assertEqual(protected.offline_avoided, 0)
        self.assertTrue(all(not known for known in protected.known_offline.values()))

    def test_fault_records_are_reproducible(self):
        a,_=self.pair('station_outage',seed=2)
        b,_=self.pair('station_outage',seed=2)
        self.assertEqual(a.run(),b.run())
        self.assertEqual(a.events,b.events)

    def test_delay_duplicate_is_blocked_after_another_tick(self):
        a, b = self.pair('duplicate_award', seed=2)
        first = a.run()
        second = b.run()
        self.assertEqual(first['redundant_acks'], 1)
        self.assertEqual(second['redundant_acks'], 0)
        self.assertEqual(second['detected'], 1)

    def test_unknown_fault_rejected(self):
        with self.assertRaises(ValueError):
            FaultSimulation(Settings(),'central',fault='unlisted')

    def test_no_fault_matches_base_results(self):
        from mas import Simulation
        cfg = Settings(width=18, height=18, n_robots=10, n_stations=2,
                       n_orders=26, arrivals=90, max_ticks=800, seed=1,
                       battery_capacity=100, charging_rate=5, obstacles=.08)
        scenario = lower_initial_batteries(make_scenario(cfg), cfg.battery_capacity)
        original = Simulation(cfg, 'central', scenario, charge_policy='priority').run()
        extended = FaultSimulation(cfg, 'central', scenario, charge_policy='priority',
                                   fault='none', protected=False).run()
        for key, value in original.items():
            self.assertEqual(value, extended[key], key)
        self.assertEqual(extended['fault_injections'], 0)

    def test_outage_with_one_station_still_safe(self):
        cfg=Settings(width=14,height=14,n_robots=5,n_stations=1,n_orders=8,
                     seed=7,max_ticks=200)
        result=FaultSimulation(cfg,'central',fault='station_outage',protected=True).run()
        self.assertEqual(result['charger_violations'],0)

    def test_all_episodes_obey_resource_invariants(self):
        for seed in (0,3):
            for fault in ('forged_grant','station_outage','duplicate_award'):
                a,b=self.pair(fault,seed=seed)
                for sim in (a,b):
                    result=sim.run()
                    self.assertEqual(result['charger_violations'],0)
                    sim.assert_invariants()
                    self.assertGreater(result['fault_injections'],0)


if __name__=='__main__':
    unittest.main()
