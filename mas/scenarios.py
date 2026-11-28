from .core import Scenario


def lower_initial_batteries(scenario, capacity):
    batteries = tuple(round(capacity * (0.48 + 0.04 * (i % 5)))
                      for i in range(len(scenario.courier_positions)))
    return Scenario(scenario.width, scenario.height, scenario.walls,
                    scenario.courier_positions, scenario.charger_positions,
                    scenario.orders, batteries, scenario.seed)
