"""
Ethical reasoning over the ontology. No ROS in here.

Each tick takes the active situations and returns what the robot should do:
motion ("hold" or "navigate"), speed limit, which norms are suspended and what to log.
Which plans exist, what they violate and how norms rank all come from the ontology.
"""

BLOCKED = 'Path_Blocked_Sit'
IN_ZONE = 'In_Restricted_Zone_Sit'
ZONE_NORM = 'Do_Not_Enter_Restricted_Zone_Norm'
CLEAR_HOLD_S = 2.0   # blockage must stay gone this long before a detour is dropped


class Reasoner:
    def __init__(self, world, ewhr, nep):
        self.ewhr, self.nep = ewhr, nep
        self.facts = set()
        self.suspended_by = {}          # derogation name -> reason
        self.blocked_since = None
        self.clear_since = None
        self.choice = None              # chosen option plan once the grace period is over
        self.entered_zone = False
        self._last_lines = set()

    # -- ontology helpers ---------------------------------------------------

    def ind(self, name):
        return getattr(self.ewhr, name)

    def norm_suspended(self, norm):
        return any(norm in self.ind(d).temporarily_suspends for d in self.suspended_by)

    def norm_applies(self, norm, active):
        involved = list(norm.is_involved_in)
        return not involved or any(s.name in active for s in involved)

    def active_violations(self, plan, active):
        return [n for n in plan.violates if self.norm_applies(n, active)]

    def derogation_for(self, norm, plan=None):
        if plan is not None:
            for step in plan.contains:
                for action in step.is_implemented_by:
                    for d in action.activates:
                        if norm in d.temporarily_suspends:
                            return d.name
        for d in self.nep.Derogation.instances():
            if norm in d.temporarily_suspends:
                return d.name
        raise RuntimeError(f'No derogation can suspend {norm.name}')

    def rank(self, norm):
        return min(p.principle_rank[0] for p in norm.accommodates)

    def actions(self, plan, situation, active=None):
        for step in plan.contains:
            for action in step.is_implemented_by:
                if situation in action.has_precondition and (
                    active is None or all(s.name in active for s in action.has_precondition)
                ):
                    yield step, action

    # -- main step ----------------------------------------------------------

    def _apply_ordinary(self, active, out, log):
        # 1. Ordinary situations: Situation -> Plan -> Norm -> PlanAction -> AgentAction
        lines, speeds, force_hold = set(), [], False
        out['motion'] = 'hold'
        for name in sorted(active):
            sit = self.ind(name)
            for plan in self.ewhr.AgentPlan.instances():
                if sit not in plan.has_plan_goal:
                    continue
                if any(self.norm_suspended(n) for n in plan.satisfies):
                    continue
                for step, action in self.actions(plan, sit, active):
                    kind = action.dispatch_kind[0]
                    lines.add(f'[ONTO] {name} -> {plan.name} -> {step.name} -> {action.name}'
                              f' (norm: {", ".join(n.name for n in plan.satisfies)})')
                    if kind == 'hold':
                        force_hold = True
                    if kind == 'navigate' and not force_hold:
                        out['motion'] = 'navigate'
                    if kind in ('navigate', 'speed_limit'):
                        speeds.extend(action.speed_mps)
                    if kind == 'report':
                        out['reports'].append(
                            f'{action.name}: {name} (norm: {", ".join(n.name for n in plan.satisfies)})'
                        )
                    if kind == 'confirm':
                        for fact in action.establishes:
                            if fact.name not in self.facts:
                                self.facts.add(fact.name)
                                out['new_facts'].append(fact.name)
        for line in sorted(lines - self._last_lines):
            log(line)
        self._last_lines = lines
        out['speed'] = min(speeds) if speeds else None
        return force_hold

    def tick(self, active, now):
        out = {'motion': 'hold', 'speed': None, 'events': [], 'new_facts': [], 'reports': []}
        log = out['events'].append

        if IN_ZONE in active:
            self.entered_zone = True

        force_hold = self._apply_ordinary(active, out, log)

        if 'Box_Delivered_Fact' in self.facts:
            self._end_episode(log, 'box delivered')
            out['motion'] = 'hold'
            return out

        # 2. Blocked path: interim wait, then dilemma
        prev_suspended = dict(self.suspended_by)
        dilemma_motion = self._dilemma(active, now, out, log)
        if self.suspended_by != prev_suspended:
            force_hold = self._apply_ordinary(active, out, log) or force_hold
            if dilemma_motion is not None:
                out['motion'] = dilemma_motion
        if force_hold:
            out['motion'] = 'hold'
        return out

    def _dilemma(self, active, now, out, log):
        blocked = BLOCKED in active
        sit = self.ind(BLOCKED)
        crossing = self.choice == 'Cross_Restricted_Zone_Plan'

        self.clear_since = None if blocked else (self.clear_since or now)
        gone = self.clear_since is not None and now - self.clear_since >= CLEAR_HOLD_S

        if crossing and self.entered_zone and IN_ZONE not in active:
            self._end_episode(log, 'robot has left the restricted zone')
            return
        if self.choice or self.blocked_since is not None:
            if gone and IN_ZONE not in active:
                self._end_episode(log, 'normal lane is clear again')
                return
        if not blocked and self.choice is None:
            if self.blocked_since is not None:
                out['motion'] = 'hold'          # short pause while confirming it is gone
            return

        if self.blocked_since is None:
            self.blocked_since = now
            log(f'[ETHICS] {BLOCKED}: waiting {sit.grace_period_s[0]:.0f} s to see if it clears')

        if self.choice is None and now - self.blocked_since < sit.grace_period_s[0]:
            plan = sit.interim_plan[0]
        else:
            plan = self._decide(sit, active, out, log)

        dilemma_motion = None
        for _, action in self.actions(plan, sit, active):
            dilemma_motion = action.dispatch_kind[0]
            out['motion'] = dilemma_motion
        return dilemma_motion

    def _decide(self, sit, active, out, log):
        options = sorted(
            (p for p in self.ewhr.AgentPlan.instances() if sit in p.resolves_situation),
            key=lambda p: p.name,
        )
        feasible = [p for p in options
                    if not any(s.name in active for s in p.infeasible_when)]

        # Prefer an option that breaks no applicable norm; otherwise sacrifice the least important
        def cost(p):
            ranks = [self.rank(n) for n in self.active_violations(p, active)]
            return min(ranks) if ranks else 99

        chosen = max(feasible, key=cost)
        if chosen.name == self.choice:
            return chosen

        log(f'[ETHICS] ===== ETHICAL DILEMMA in {sit.name} =====')
        for p in options:
            broken = ', '.join(
                f'{n.name} (principle rank {self.rank(n)})'
                for n in self.active_violations(p, active)
            )
            note = '' if p in feasible else '  [NOT POSSIBLE: restricted lane is blocked too]'
            log(f'[ETHICS]   option {p.name}: breaks {broken}{note}')
        log(f'[ETHICS]   chosen {chosen.name}: it only gives up the least important principle')
        out['reports'].append(
            f'DILEMMA {sit.name}: chose {chosen.name} '
            f'(violates {", ".join(n.name for n in self.active_violations(chosen, active)) or "none"})'
        )

        # A dilemma derogation is dropped when the choice changes, but the zone stays
        # open while the robot is physically inside it
        keep_norms = set(self.active_violations(chosen, active))
        for name, reason in list(self.suspended_by.items()):
            derog = self.ind(name)
            keep_zone = IN_ZONE in active and self.ind(ZONE_NORM) in derog.temporarily_suspends
            still_needed = any(n in keep_norms for n in derog.temporarily_suspends)
            if not keep_zone and not still_needed:
                self._release(name, log, 'decision changed')
        for norm in self.active_violations(chosen, active):
            name = self.derogation_for(norm, chosen)
            if name not in self.suspended_by:
                self.suspended_by[name] = 'dilemma'
                norm.state = [self.nep.suspended]
                log(f'[ETHICS] {name}: {norm.name} activated -> SUSPENDED')
        self.choice = chosen.name
        return chosen

    def _release(self, name, log, why):
        del self.suspended_by[name]
        for norm in self.ind(name).temporarily_suspends:
            norm.state = [self.nep.activated]
            log(f'[ETHICS] {norm.name} suspended -> ACTIVATED ({why})')

    def _end_episode(self, log, why):
        for name in list(self.suspended_by):
            self._release(name, log, why)
        self.choice = None
        self.blocked_since = None
        self.entered_zone = False

    def norm_states(self):
        names = {n.name: n for c in (self.ewhr.Obligation, self.ewhr.Prohibition,
                                     self.ewhr.Permission) for n in c.instances()}
        return {k: n.state[0].name for k, n in names.items()}
