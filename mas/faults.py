import math
from .core import Simulation, Message


class FaultSimulation(Simulation):
    def __init__(self, cfg, mode, scenario=None, charge_policy='priority',
                 fault='none', protected=False, trace=True):
        if fault not in ('none', 'forged_grant', 'station_outage', 'duplicate_award'):
            raise ValueError('unknown fault scenario')
        super().__init__(cfg, mode, scenario, trace=trace, charge_policy=charge_policy)
        self.fault = fault
        self.protected = protected
        self.fault_injected = False
        self.fault_injections = 0
        self.detected = 0
        self.unsafe_actions = 0
        self.redundant_acks = 0
        self.reroutes = 0
        self.offline_avoided = 0
        self.outage_requests = 0
        self.unauthorized_energy = 0
        self.delayed_duplicate_due = None
        self.processed_awards = set()
        self.outage_station = 'C1'
        self.outage_tick = 20
        self.probe_timeout = 9
        self.probe_interval = 6
        self.disabled_stations = set()
        self.known_offline = {rid: set() for rid in self.couriers}
        self.probe_sent = {}
        self.last_probe = {}
        self.outage_detection_delays = []
        self.station_interruptions = 0

    def inject_outage(self):
        station = self.chargers[self.outage_station]
        self.disabled_stations.add(station.id)
        self.fault_injected = True
        self.fault_injections += 1
        self.event('fault_injected', scenario=self.fault, station=station.id,
                   at=self.clock)
        if station.occupant is not None:
            occupant = self.couriers[station.occupant]
            if occupant.state == 'CHARGING':
                occupant.state = 'WAIT_CHARGE'
                self.station_interruptions += 1
                self.event('charging_interrupted', station=station.id, robot=occupant.id)
            station.occupant = None
        self.in_flight = [m for m in self.in_flight
                          if not (m.kind == 'CHARGE_GRANT' and m.sender == station.id)]

    def check_station_timeout(self, robot):
        if robot.charger_id is None:
            self.probe_sent.pop(robot.id, None)
            return
        station_id = robot.charger_id
        if robot.state not in ('TO_CHARGER', 'WAIT_CHARGE', 'CHARGING'):
            self.probe_sent.pop(robot.id, None)
            return
        outstanding = self.probe_sent.get(robot.id)
        if outstanding and outstanding[0] != station_id:
            self.probe_sent.pop(robot.id, None)
            outstanding = None
        if outstanding and self.clock - outstanding[1] >= self.probe_timeout:
            self.probe_sent.pop(robot.id, None)
            if station_id not in self.known_offline[robot.id]:
                self.known_offline[robot.id].add(station_id)
                self.detected += 1
                timeout = self.clock - outstanding[1]
                self.outage_detection_delays.append(timeout)
                self.event('station_timeout_detected', robot=robot.id,
                           station=station_id, no_reply_ticks=timeout,
                           after_failure_ticks=self.clock - self.outage_tick)
            station = self.chargers[station_id]
            if robot.id in station.queue:
                station.queue.remove(robot.id)
            station.queued_at.pop(robot.id, None)
            station.battery_at_request.pop(robot.id, None)
            if station.occupant == robot.id:
                station.occupant = None
            robot.charger_id = None
            robot.route = []
            robot.target = None
            robot.state = 'IDLE'
            if self.request_charging(robot):
                self.reroutes += 1
                self.event('station_rerouted', robot=robot.id,
                           from_station=station_id, to_station=robot.charger_id)
            elif robot.battery < self.cfg.energy_per_step + self.cfg.reserve:
                self.emergency_recovery(robot, 'no reachable working station after timeout')
            return
        if outstanding is None and self.clock - self.last_probe.get(robot.id, -100) >= self.probe_interval:
            self.send('CHARGE_PING', robot.id, station_id)
            self.probe_sent[robot.id] = (station_id, self.clock)
            self.last_probe[robot.id] = self.clock
            self.event('station_probe_sent', robot=robot.id, station=station_id)

    def deliver(self):
        if self.fault == 'station_outage' and not self.fault_injected and self.clock >= self.outage_tick:
            self.inject_outage()
        super().deliver()
        if self.fault == 'duplicate_award' and not self.fault_injected:
            for rid, inbox in self.mailbox.items():
                for message in inbox:
                    if message.kind == 'TASK_AWARD':
                        clone = Message(self.next_message_id, message.kind, message.sender,
                                        message.receiver, message.task_id,
                                        message.sent_at, self.clock + 3, dict(message.payload))
                        self.next_message_id += 1
                        self.in_flight.append(clone)
                        self.delayed_duplicate_due = clone.delivered_at
                        self.fault_injected = True
                        self.fault_injections += 1
                        self.event('fault_injected', scenario=self.fault, robot=rid,
                                   task=message.task_id, duplicate_arrives=clone.delivered_at)
                        return
        if self.fault == 'forged_grant' and not self.fault_injected:
            for robot in self.couriers.values():
                if (robot.state == 'WAIT_CHARGE' and robot.charger_id in self.chargers
                        and self.chargers[robot.charger_id].occupant != robot.id):
                    forged = Message(self.next_message_id, 'CHARGE_GRANT',
                                     robot.charger_id, robot.id, None, self.clock,
                                     self.clock, {'injected': True})
                    self.next_message_id += 1
                    self.mailbox[robot.id].insert(0, forged)
                    self.fault_injected = True
                    self.fault_injections += 1
                    self.event('fault_injected', scenario=self.fault,
                               robot=robot.id, station=robot.charger_id)
                    return

    def request_charging(self, robot):
        if self.fault != 'station_outage' or not self.protected:
            return super().request_charging(robot)
        stations = sorted(self.chargers.values(), key=lambda c:
                          (min((self.grid.distance(robot.position, p)
                                for p in self.service_positions(c)), default=math.inf), c.id))
        skipped = []
        for station in stations:
            if station.id in self.known_offline[robot.id]:
                skipped.append(station.id)
                continue
            stop = self.charger_stop(robot, station)
            if stop is None:
                continue
            path = self.grid.path(robot.position, stop)
            if path is None or robot.battery < len(path) * self.cfg.energy_per_step:
                continue
            robot.charger_id = station.id
            self.set_route(robot, stop, 'TO_CHARGER')
            if skipped:
                self.offline_avoided += 1
                self.event('known_offline_station_skipped', robot=robot.id,
                           skipped=skipped, chosen=station.id)
            return True
        return False

    def agent_step(self, robot):
        if self.fault == 'station_outage' and self.protected:
            inbox = self.mailbox.get(robot.id, [])
            if inbox:
                filtered = []
                for message in inbox:
                    if message.kind == 'CHARGE_PONG':
                        outstanding = self.probe_sent.get(robot.id)
                        if outstanding and message.sender == outstanding[0]:
                            self.probe_sent.pop(robot.id, None)
                            self.event('station_probe_answered', robot=robot.id,
                                       station=message.sender)
                        continue
                    filtered.append(message)
                self.mailbox[robot.id] = filtered
            self.check_station_timeout(robot)
        before_battery = robot.battery
        unauthorized_grant = False
        if self.fault in ('forged_grant', 'duplicate_award'):
            inbox = self.mailbox.get(robot.id, [])
            filtered = []
            for message in inbox:
                if self.fault == 'forged_grant' and message.kind == 'CHARGE_GRANT':
                    valid = (message.sender in self.chargers
                             and self.chargers[message.sender].occupant == robot.id)
                    if not valid and self.protected:
                        self.detected += 1
                        self.event('blocked_forged_grant', robot=robot.id, sender=message.sender)
                        continue
                    if not valid and robot.state == 'WAIT_CHARGE' and robot.charger_id == message.sender:
                        unauthorized_grant = True
                if self.fault == 'duplicate_award' and message.kind == 'TASK_AWARD':
                    generation = self.orders[message.task_id].attempts
                    signature = (robot.id, message.sender, message.task_id, generation)
                    if signature in self.processed_awards:
                        if self.protected:
                            self.detected += 1
                            self.event('blocked_duplicate_award', robot=robot.id,
                                       task=message.task_id, message_id=message.id)
                            continue
                        self.redundant_acks += 1
                        self.event('redundant_ack_due', robot=robot.id,
                                   task=message.task_id, message_id=message.id)
                    self.processed_awards.add(signature)
                filtered.append(message)
            if inbox:
                self.mailbox[robot.id] = filtered
        super().agent_step(robot)
        if self.fault == 'station_outage' and self.protected:
            self.check_station_timeout(robot)
        if unauthorized_grant and not self.protected and robot.state == 'CHARGING':
            station = self.chargers.get(robot.charger_id)
            if station is None or station.occupant != robot.id:
                gained = max(0, robot.battery - before_battery)
                self.unauthorized_energy += gained
                self.unsafe_actions += 1
                self.event('unsafe_forged_grant_accepted', robot=robot.id,
                           station=robot.charger_id, unauthorized_energy=gained)
                robot.battery = before_battery
                robot.state = 'WAIT_CHARGE'
                self.event('observer_state_rollback', robot=robot.id,
                           removed_energy=gained)

    def station_step(self, station):
        if self.fault == 'station_outage':
            if station.id in self.disabled_stations:
                messages = self.mailbox.pop(station.id, [])
                self.outage_requests += sum(m.kind == 'CHARGE_REQUEST' for m in messages)
                if messages:
                    self.event('station_offline_messages', station=station.id,
                               discarded=len(messages))
                return
            messages = self.mailbox.get(station.id, [])
            rest = []
            for message in messages:
                if message.kind == 'CHARGE_PING':
                    self.send('CHARGE_PONG', station.id, message.sender)
                else:
                    rest.append(message)
            self.mailbox[station.id] = rest
        super().station_step(station)

    def run(self):
        result = super().run()
        result.update(fault=self.fault, protected=self.protected,
                      fault_injections=self.fault_injections,
                      detected=self.detected, unsafe_actions=self.unsafe_actions,
                      redundant_acks=self.redundant_acks, reroutes=self.reroutes, offline_avoided=self.offline_avoided,
                      outage_requests=self.outage_requests,
                      unauthorized_energy=self.unauthorized_energy,
                      trace_events=len(self.events),
                      outage_tick=self.outage_tick if self.fault == 'station_outage' else None,
                      station_interruptions=self.station_interruptions,
                      timeout_detections=len(self.outage_detection_delays),
                      mean_detection_delay=round(sum(self.outage_detection_delays)/len(self.outage_detection_delays), 3)
                                           if self.outage_detection_delays else None)
        return result
