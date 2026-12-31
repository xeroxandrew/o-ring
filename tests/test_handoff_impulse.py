import unittest

from cloud import handoff_contact as contact, handoff_impulse as impulse


class TestImpulse(unittest.TestCase):
    def test_grids_and_sweep_control(self):
        baseline = impulse.GRIDS["baseline"]
        self.assertEqual(len(set(baseline)), 15)
        for case in contact.CASES:
            levels = [level for c, level, us in baseline if c == case and us == 300]
            self.assertEqual(set(levels), {(192, f, phase) for f in (8, 16) for phase in ("aligned", "half")})
        plan = [dict(seed=1007 if c == contact.CASES[0] else 0, factor=f, phase=p, floor_us=t)
                for c, (_, f, p), t in baseline]
        runs, sweep = impulse._panels(plan)
        self.assertEqual(len(runs), 12)
        self.assertEqual([r["floor_us"] for r in sweep], [300, 75, 26, 13])

    def trial(self, seed, factor):
        a, b = impulse.WINDOWS[seed]
        steps = contact.FIRST+(b-5333)*factor
        event = dict(pad=0, before=dict(step=steps-1, pad_n=[0]*4, edges=[[]]*4),
                     current=dict(step=steps, pad_n=[.1, 0, 0, 0], edges=[[0], [], [], []]),
                     after=None, switched=True, delta_n=.1)
        q = dict(start_s=a*contact.BASE, cutoff_s=b*contact.BASE, end_s=b*contact.BASE,
                 duration_s=(b-a)*contact.BASE, full_steps=steps, full_end_s=b*contact.BASE,
                 steps=steps, window_steps=(b-a)*factor, complete=True,
                 peak_pad_n=.1, events=dict(jump_switch=event, full_peak=event))
        for name in ("pad_ns", "reset_pad_ns", "switch_pad_ns", "pad_z_ns", "reset_pad_z_ns"):
            q[name] = [.1*contact.BASE/factor, 0, 0, 0]
        return dict(impulse=q, seed=seed, steps=steps, factor=factor, dt_s=contact.BASE/factor,
                    elapsed_s=b*contact.BASE, events=dict(peak_pad=steps))

    def test_common_cutoffs(self):
        for seed in (1007, 1008, 2007):
            for factor in (8, 16):
                trial = self.trial(seed, factor)
                impulse._validate(trial)
                trial["impulse"]["window_steps"] -= 1
                with self.assertRaises(ValueError):
                    impulse._validate(trial)

    def test_progressive_response_is_the_same_on_all_starts(self):
        plan = impulse.GRIDS["verify"]
        self.assertEqual(len(set(plan)), 24)
        self.assertEqual({response for _, _, response in plan}, {"progressive"})
        for case in contact.CASES:
            levels = [level for c, level, _ in plan if c == case]
            self.assertEqual(len(levels), 8)
            self.assertTrue(set(impulse.DENSE).issubset(levels))
        trial = dict(self.trial(1007, 16), progressive=True)
        q = trial["impulse"]
        q.update(floor_priority=1, floor_solimp=[.95, .9995, 2e-6, .5, 4], floor_tau_s=.0003*.95/.9995)
        impulse._validate(trial)
        q["floor_tau_s"] = .0003
        with self.assertRaises(ValueError):
            impulse._validate(trial)

    def test_guard_before_cutoff_is_partial(self):
        trial = self.trial(1007, 8)
        dt = trial["dt_s"]
        trial["elapsed_s"] -= dt
        trial["steps"] -= 1
        trial["events"]["peak_pad"] = 0
        q = trial["impulse"]
        q.update(events=dict(full_peak=None), complete=False)
        for key in ("steps", "window_steps", "full_steps"):
            q[key] -= 1
        for key in ("duration_s", "end_s", "full_end_s"):
            q[key] -= dt
        impulse._validate(trial)
        q["complete"] = True
        with self.assertRaises(ValueError):
            impulse._validate(trial)

    def test_switch_and_integral_consistency(self):
        trial = self.trial(2007, 16)
        trial["impulse"]["events"]["jump_switch"]["current"]["edges"] = [[]]*4
        with self.assertRaises(ValueError):
            impulse._validate(trial)
        for value in (1, float("nan"), -1):
            trial = self.trial(1008, 16)
            trial["impulse"]["switch_pad_ns"][0] = value
            with self.assertRaises(ValueError):
                impulse._validate(trial)
