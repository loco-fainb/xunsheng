"""Truth-free confirmation rules shared by a pilot and its log replay."""

from bisect import bisect_right
from dataclasses import dataclass
import math
import statistics

from .window_metrics import active_metrics


class ActionTimeline:
    """Track outstanding actions and half-open execution intervals by decision id."""

    def __init__(self):
        self.expected = set()
        self.starts = {}
        self.ends = {}

    def expect(self, key):
        """Allow a decision to arrive after its execution messages."""
        self.expected.add(key)

    def record(self, key, action, status, stamp):
        """Store RUNNING and terminal events by simulation timestamp."""
        self.expect(key)
        if status == 1:
            self.starts[key] = (action, stamp)
        elif status in (2, 3, 4):
            self.ends[key] = stamp

    @property
    def complete(self):
        return self.expected <= self.ends.keys() and all(
            self.ends[key] >= start for key, (_, start) in self.starts.items()
        )

    def listening(self, stamp):
        """Return whether a listening action was running at the sample time."""
        return any(
            action in ('LISTEN', 'WAIT') and start <= stamp < self.ends.get(key, math.inf)
            for key, (action, start) in self.starts.items()
        )

    @classmethod
    def from_events(cls, events):
        """Rebuild the timeline independently from logged execution messages."""
        timeline = cls()
        for event in events:
            if event['event'] == 'decision' and 'decision_id' in event:
                timeline.expect(event['decision_id'])
            if event['event'] == 'execution':
                timeline.record(
                    event['decision_id'], event['action'], event['status'], event['stamp_ns']
                )
        return timeline


def trial_confirmation_settings(config, moving_source):
    """Resolve the motion-specific time limit before saving the trial settings."""
    settings = dict(config['confirmation'])
    if moving_source and 'moving_max_support_age_s' in config:
        age = float(config['moving_max_support_age_s'])
        if not 0 < age <= settings['max_support_age_s']:
            raise ValueError('moving support age must be positive and no longer than static')
        settings['max_support_age_s'] = age
    return settings


@dataclass(frozen=True)
class ConfirmationRules:
    """Thresholds in metres, probabilities and simulation seconds."""

    radius_m: float
    posterior_threshold: float
    evidence_threshold: float
    consecutive_windows: int
    max_window_gap_s: float
    max_linear_speed_mps: float
    max_angular_speed_rps: float
    minimum_viewpoints: int = 1
    viewpoint_separation_m: float = 0.0
    minimum_bearing_change_rad: float = 0.0
    max_support_age_s: float = 0.0
    require_robot_posterior: bool = False

    def __post_init__(self):
        """Validate the optional two-bearing cross-check."""
        if not 0 <= self.minimum_bearing_change_rad <= math.pi:
            raise ValueError('invalid bearing change')
        if not math.isfinite(self.max_support_age_s) or self.max_support_age_s < 0:
            raise ValueError('invalid support age')
        if self.minimum_bearing_change_rad:
            if self.minimum_viewpoints != 2 or not self.viewpoint_separation_m > 0:
                raise ValueError('directional support requires two separated viewpoints')
        elif self.max_support_age_s:
            raise ValueError('support age requires the directional gate')


class Confirmation:
    """Require fresh, consecutive evidence for the same nearby region."""

    def __init__(self, rules):
        """Initialize the stateful gate with immutable thresholds."""
        self.rules = rules
        self._supports = []
        self.reset()

    def reset(self):
        """Discard the current streak."""
        self.count = 0
        self._center = None
        self._last_id = None
        self._last_time = None

    def _bearing_pair(self, center, window, supporting):
        """Pair this window with a recent, separated view of the same region."""
        stamp = window['stamp_ns']
        pose = window['pose']
        if self.rules.max_support_age_s:
            self._supports = [
                item for item in self._supports
                if 0 < stamp - item[0] <= self.rules.max_support_age_s * 1e9
            ]
        if not supporting:
            return 0, None
        bearings = window.get('peak_bearings_rad', ())
        yaw = window.get('observer_yaw_rad')
        confidences = window['peak_confidences']
        if yaw is None or not bearings or len(bearings) != len(confidences):
            return 0, None
        peak = max(range(len(confidences)), key=confidences.__getitem__)
        bearing = yaw + bearings[peak]
        if not math.isfinite(bearing):
            return 0, None
        changes = [
            abs(math.remainder(bearing - direction, math.tau))
            for _, region, previous, direction in self._supports
            if math.dist(center, region) <= self.rules.radius_m
            and math.dist(pose, previous) >= self.rules.viewpoint_separation_m
        ]
        self._supports.append((stamp, tuple(center), tuple(pose), bearing))
        change = max(changes, default=None)
        paired = change is not None and change >= self.rules.minimum_bearing_change_rad
        return 2 if paired else 1, change

    def _viewpoint_count(self, center, pose, supporting):
        """Record and count spatially independent support for one region."""
        if self.rules.minimum_viewpoints <= 1:
            return 1
        matching = [
            support_pose for support_center, support_pose in self._supports
            if math.dist(center, support_center) <= self.rules.radius_m
        ]
        if supporting and all(
            math.dist(pose, previous) >= self.rules.viewpoint_separation_m
            for previous in matching
        ):
            self._supports.append((tuple(center), tuple(pose)))
            matching.append(tuple(pose))
        return len(matching)

    def observe(self, window):
        """Update once per observation and return auditable gate values."""
        index = window['observation_id']
        timestamp = window['stamp_ns']
        if self._last_time is not None and timestamp <= self._last_time:
            self._supports.clear()
        if self._last_id is not None and (
            index != self._last_id + 1
            or not 0 < (timestamp - self._last_time) / 1e9
            <= self.rules.max_window_gap_s
        ):
            self.reset()
        positions = window['positions']
        probabilities = window['probabilities']
        center_index = max(
            range(len(positions)), key=probabilities.__getitem__
        )
        center = positions[center_index]
        peak_confidence = max(window['peak_confidences'], default=0)
        evidence = window['quality'] * peak_confidence
        eligible = (
            window['eligible']
            and window['detected']
            and evidence >= self.rules.evidence_threshold
            and window['linear_speed'] <= self.rules.max_linear_speed_mps
            and window['angular_speed'] <= self.rules.max_angular_speed_rps
        )

        def region_mass(target):
            return math.fsum(
                prob for xy, prob in zip(positions, probabilities)
                if math.dist(xy, target) <= self.rules.radius_m
            )

        # Keep the first region fixed during a streak. If the MAP jumps to
        # a different region, the new evidence starts a new streak.
        same_region = (
            self._center is not None
            and math.dist(center, self._center) <= self.rules.radius_m
        )
        if same_region:
            center = self._center
        else:
            self.count = 0
        posterior = region_mass(center)
        distance = math.dist(window['pose'], center)
        # A distant viewpoint can supply direction evidence. Only the
        # confirming robot pose must also have enough nearby probability.
        robot_posterior = (
            region_mass(window['pose']) if self.rules.require_robot_posterior else None
        )
        supporting = (
            eligible and posterior >= self.rules.posterior_threshold
        )
        directional = self.rules.minimum_bearing_change_rad > 0
        if directional:
            viewpoint_count, change = self._bearing_pair(center, window, supporting)
        else:
            viewpoint_count = self._viewpoint_count(center, window['pose'], supporting)
        viewpoint_ready = viewpoint_count >= self.rules.minimum_viewpoints
        if (
            eligible and distance <= self.rules.radius_m
            and posterior >= self.rules.posterior_threshold
            and (robot_posterior is None or robot_posterior >= self.rules.posterior_threshold)
            and viewpoint_ready
        ):
            self.count += 1
            self._center = center
        else:
            self.count = 0
            self._center = None
        self._last_id, self._last_time = index, timestamp
        result = {
            'posterior': posterior,
            'estimated_distance_m': distance,
            'evidence': evidence,
            'streak': self.count,
            'confirmed': self.count >= self.rules.consecutive_windows,
        }
        if self.rules.minimum_viewpoints > 1:
            result.update({
                'viewpoint_count': viewpoint_count,
                'viewpoint_ready': viewpoint_ready,
            })
        if directional:
            result['bearing_change_rad'] = change
        if robot_posterior is not None:
            result['robot_posterior'] = robot_posterior
        return result


def replay_trial(events, truth_events):
    """Recompute trial metrics from controller and truth event streams."""
    settings = events[0]
    strict = settings.get('evaluation_version', 1) >= 2
    timeline = ActionTimeline.from_events(events)
    started = next(
        (event for event in events if event['event'] == 'start'), None
    )
    terminal = next(event for event in events if event['event'] == 'terminal')
    rules = ConfirmationRules(**settings['confirmation'])
    confirmation = Confirmation(rules)
    windows = [event for event in events if event['event'] == 'window']
    # A fixed-observer pilot listens before departure and at intermediate
    # stops too. Only the last prescribed observation point can confirm.
    eligible_from = -math.inf
    if 'observer' in settings:
        arrivals = sorted({
            e['decision_id']: e['stamp_ns'] for e in events
            if e['event'] == 'execution' and e['action'] == 'NAVIGATE' and e['status'] == 2
        }.values())
        index = len(settings.get('intermediate_observers', []))
        eligible_from = arrivals[index] if index < len(arrivals) else math.inf
    aligned = [
        dict(w, eligible=w['stamp_ns'] >= eligible_from and timeline.listening(w['stamp_ns']))
        for w in windows
    ]
    misaligned = sum(a['eligible'] != b['eligible'] for a, b in zip(windows, aligned))
    stamps = []
    matching = not (strict and misaligned)
    for event in windows:
        gate = confirmation.observe(event)
        matching &= gate == event['gate']
        if gate['confirmed']:
            stamps.append(event['stamp_ns'])

    end_ns = terminal['stamp_ns']
    elapsed = (end_ns - started['stamp_ns']) / 1e9 if started else None
    source = _nearest_truth(truth_events, 'source', end_ns)
    robot = _nearest_truth(truth_events, 'robot', end_ns)
    distance = _distance_between_records(source, robot)
    evidence_stamp = terminal.get('confirmation_stamp_ns', end_ns)
    at_confirmation = evidence_stamp <= end_ns and evidence_stamp in stamps
    success = terminal['status'] == 'SUCCEEDED'
    verified = distance is not None and elapsed is not None
    near_success = bool(
        success and at_confirmation and verified
        and 0 <= elapsed <= settings['deadline_s']
        and distance <= rules.radius_m
    )
    stop = next(
        (event for event in events if event['event'] == 'stopped'), None
    )
    terminal_index = events.index(terminal)
    if strict:
        # A late callback can delay a window, but a terminal record closes
        # the scoring stream. Only shutdown receipts may follow it.
        matching &= (
            [e['event'] for e in events if e['event'] in (
                'settings', 'epoch', 'start', 'terminal'
            )] == ['settings', 'epoch', 'start', 'terminal']
            and not any(e['event'] == 'window' for e in events[terminal_index + 1:])
            and elapsed is not None and elapsed >= 0
            and (terminal['status'] != 'TIMEOUT' or elapsed >= settings['deadline_s'])
            and (not success or elapsed <= settings['deadline_s'])
        )
    after = [
        event for event in events[terminal_index + 1:]
        if event['event'] == 'decision'
    ]
    action_counts = {
        kind: sum(
            e['event'] == 'decision' and e['action'] == kind
            for e in events
        )
        for kind in ('LISTEN', 'WAIT', 'ROTATE', 'NAVIGATE')
    }
    task_source = [
        item for item in truth_events if item['event'] == 'source' and started
        and started['stamp_ns'] <= item['stamp_ns'] <= end_ns
    ]
    resumptions = [
        new['stamp_ns']
        for old, new in zip(task_source, task_source[1:])
        if not old['active'] and new['active']
    ]
    source_times = [item['stamp_ns'] for item in task_source]
    silent_windows = []
    for event in windows:
        index = bisect_right(source_times, event['stamp_ns']) - 1
        source_is_fresh = (
            index >= 0
            and event['stamp_ns'] - source_times[index] <= 500_000_000
        )
        if source_is_fresh:
            if not task_source[index]['active']:
                silent_windows.append(event)
    entropy = [event['entropy'] for event in windows if 'entropy' in event]
    estimated_error = None
    if windows and source:
        probabilities = windows[-1]['probabilities']
        positions = windows[-1]['positions']
        estimated = positions[
            max(range(len(positions)), key=probabilities.__getitem__)
        ]
        estimated_error = math.dist(estimated, source['xy'])
    trajectory = _trajectory_metrics(truth_events, started, end_ns)
    safety = _safety_metrics(truth_events, started, end_ns, settings)
    # Preserve recorded gates for legacy outcome checks. Only the new recovery
    # score uses stamped listening intervals on legacy trials.
    recovery_windows = aligned if not strict and timeline.starts else windows
    recovery = recapture_metrics(
        recovery_windows, task_source, truth_events, events, settings, end_ns, rules
    )
    stop_valid = bool(
        stop and stop['acknowledged'] and not after and timeline.complete
        and events.index(stop) > terminal_index
    )
    if strict:
        # Require two fresh stationary odometry samples after all actions ended.
        settled = max([end_ns, *timeline.ends.values()])
        final = [
            e for e in truth_events if e['event'] == 'robot' and stop
            and settled < e['stamp_ns'] <= stop['stamp_ns']
        ]
        stop_valid = bool(
            stop_valid and sum(e['event'] == 'stopped' for e in events) == 1
            and stop.get('service_ack') is True and len(final) >= 2
            and final[-2]['stamp_ns'] < final[-1]['stamp_ns']
            and stop['stamp_ns'] - final[-1]['stamp_ns'] <= 500_000_000
            and all(
                e.get('linear_speed', math.inf) <= rules.max_linear_speed_mps
                and e.get('angular_speed', math.inf) <= rules.max_angular_speed_rps
                for e in final[-2:]
            )
        )
    report = {
        'scoring_version': 2,
        'eligibility_mismatches': misaligned,
        'scenario': settings['scenario'],
        'seed': settings['seed'],
        'terminal_status': terminal['status'],
        'terminal_reason': terminal['reason'],
        'duration_sim_s': elapsed,
        'duration_wall_s': terminal['duration_wall_s'],
        'true_final_distance_m': distance,
        'near_confirm_success': near_success if verified else None,
        'false_stop': (
            not near_success if success and verified
            else (None if success else False)
        ),
        'replay_matches': matching and (
            (at_confirmation and stamps[0] == evidence_stamp) if success else not stamps
        ),
        'stopped_cleanly': stop_valid,
        'action_counts': action_counts,
        'observed_windows': len(windows),
        'source_resumptions': len(resumptions),
        'seconds_since_latest_resumption': (
            (end_ns - resumptions[-1]) / 1e9 if resumptions else None
        ),
        'stationary_silent_windows': sum(
            item['eligible'] for item in silent_windows
        ),
        'detections_during_silence': sum(
            item['detected'] for item in silent_windows
        ),
        'confirmations_during_silence': sum(
            item['gate']['confirmed'] for item in silent_windows
        ),
        'median_posterior': statistics.median(
            [event['gate']['posterior'] for event in windows] or [0]
        ),
        'travel_distance_m': trajectory['travel_distance_m'],
        **safety,
        'listen_time_s': math.fsum(
            float(event.get('elapsed_s', 0.0))
            for event in events
            if event['event'] == 'execution'
            and event.get('action') in ('LISTEN', 'WAIT')
            and event.get('status') in (2, 4)
        ),
        **recovery,
        'estimated_final_error_m': estimated_error,
        'undetected_window_fraction': (
            sum(not event['detected'] for event in windows) / len(windows)
            if windows else None
        ),
        'initial_entropy': entropy[0] if entropy else None,
        'final_entropy': entropy[-1] if entropy else None,
        'minimum_entropy': min(entropy) if entropy else None,
        **_confirmation_diagnostics(windows, rules, terminal, distance),
    }
    epoch = next(
        (event['stamp_ns'] for event in events if event['event'] == 'epoch'),
        None,
    )
    if epoch is not None:
        indices = [item['observation_id'] for item in windows]
        slots_match = all(
            event['stamp_ns'] == epoch + event['observation_id'] * 500_000_000
            for event in windows
        )
        truth_aligned = bool(
            task_source and task_source[0]['stamp_ns'] == epoch
        )
        report['synchronized_timeline'] = bool(
            started and started['stamp_ns'] == epoch
            and indices and indices[0] == 0 and slots_match and truth_aligned
        )
        report['first_missing_window_id'] = next(
            (
                expected for expected, actual in enumerate(indices)
                if expected != actual
            ),
            None,
        )
    coverage = bool(
        started and verified and all(
            _covers(truth_events, kind, started['stamp_ns'], end_ns,
                    settings.get('safety', {}).get('max_sample_gap_s', 0.75))
            for kind in ('source', 'robot', 'safety')
        )
    )
    if strict:
        coverage = bool(
            coverage and safety['collision_excursions'] is not None
            and safety['emergency_excursions'] is not None
            and safety['minimum_clearance_m'] is not None
            and windows and 0 <= end_ns - windows[-1]['stamp_ns'] <= 750_000_000
            and task_source and 0 <= end_ns - task_source[-1]['stamp_ns'] < 100_000_000
            and all(b['stamp_ns'] - a['stamp_ns'] == 100_000_000
                    for a, b in zip(task_source, task_source[1:]))
        )
    if settings.get('active_window_metrics') and coverage:
        try:
            report.update(active_metrics(windows, task_source))
        except ValueError as exc:
            report['active_metric_error'] = str(exc)
            coverage = False
    report['data_complete'] = coverage
    if strict and not (
        coverage and stop_valid and report['replay_matches']
        and report.get('synchronized_timeline') and report['first_missing_window_id'] is None
    ):
        report.update(near_confirm_success=None, false_stop=None, truth_near_but_unconfirmed=None)
    return report


def _covers(events, kind, start, end, max_gap):
    stamps = [
        e['stamp_ns'] for e in events if e['event'] == kind and start <= e['stamp_ns'] <= end
    ]
    limit = max_gap * 1e9
    return bool(
        stamps and stamps[0] - start <= limit and end - stamps[-1] <= limit
        and all(0 < b - a <= limit for a, b in zip(stamps, stamps[1:]))
    )


def _trajectory_metrics(events, started, end_ns):
    """Return path length from bounded-rate truth odometry samples."""
    if started is None:
        return {'travel_distance_m': None}
    points = [
        event['xy'] for event in events
        if event['event'] == 'robot'
        and started['stamp_ns'] <= event['stamp_ns'] <= end_ns
    ]
    return {
        'travel_distance_m': math.fsum(
            math.dist(first, second)
            for first, second in zip(points, points[1:])
        ) if points else None,
    }


def _safety_metrics(events, started, end_ns, settings):
    """Count physical contact episodes and Nav2 STOP transitions separately."""
    start = started['stamp_ns'] if started else end_ns
    scans = [
        e for e in events if e['event'] == 'safety' and start <= e['stamp_ns'] <= end_ns
    ]
    contacts = sorted(
        e['stamp_ns'] for e in events if e['event'] == 'contact'
        and start <= e['stamp_ns'] <= end_ns
    )
    gap = settings.get('safety', {}).get('contact_merge_s', 0.1) * 1e9
    collisions = int(bool(contacts)) + sum(
        b - a > gap for a, b in zip(contacts, contacts[1:])
    )
    stops = 0
    braking = False
    for event in events:
        if event['event'] == 'brake' and event['stamp_ns'] <= end_ns:
            stops += int(event['stamp_ns'] >= start and event['stop'] and not braking)
            braking = event['stop']
    connected = scans and all(s.get('contacts_connected') for s in scans)
    monitored = scans and all(s.get('monitor_connected') for s in scans)
    return {
        'minimum_obstacle_distance_m': min((s['min_range_m'] for s in scans), default=None),
        'minimum_clearance_m': min((s['clearance_m'] for s in scans if 'clearance_m' in s),
                                   default=None),
        'collision_excursions': collisions if connected else None,
        'emergency_excursions': stops if monitored else None,
    }


def recapture_metrics(windows, sources, truth, events, settings, end_ns, rules):
    """Score at most one localized, correctly guided recovery per active segment."""
    config = settings.get('recapture', {})
    limit_ns = round(config.get('limit_s', 6.0) * 1e9)
    progress = config.get('progress_m', 0.10)
    if limit_ns <= 0 or not 0 < progress <= rules.radius_m:
        raise ValueError('invalid recapture time or progress')
    edges = [
        b['stamp_ns'] for a, b in zip(sources, sources[1:]) if not a['active'] and b['active']
    ]
    silences = [s['stamp_ns'] for s in sources if not s['active']]
    timeline = ActionTimeline.from_events(events)
    nav = [e for e in events if e['event'] == 'decision' and e['action'] == 'NAVIGATE'
           and 'target' in e and e['decision_id'] in timeline.starts]
    times = []
    detected = censored = 0
    for start in edges:
        index = bisect_right(silences, start)
        cutoff = min(start + limit_ns, silences[index] if index < len(silences) else math.inf)
        segment = [w for w in windows if start <= w['stamp_ns'] < cutoff
                   and w['stamp_ns'] <= end_ns and w['eligible'] and w['detected']]
        detected += int(bool(segment))
        for w in segment:
            stamp = w['stamp_ns']
            source = _nearest_truth(sources, 'source', stamp, 0.1)
            robot = _nearest_truth(truth, 'robot', stamp, 0.25)
            if not source or not source['active'] or not robot:
                continue
            estimate = w['positions'][w['probabilities'].index(max(w['probabilities']))]
            if math.dist(estimate, source['xy']) > rules.radius_m:
                continue
            if w['gate']['evidence'] < rules.evidence_threshold:
                continue
            if math.dist(robot['xy'], source['xy']) <= rules.radius_m:
                # Already nearby: staying to listen is a valid navigation outcome.
                times.append((stamp - start) / 1e9)
                break
            move = next((d for d in nav if stamp <= d['stamp_ns'] < cutoff), None)
            if not move:
                continue
            _, running = timeline.starts[move['decision_id']]
            if not stamp <= running < cutoff or running > end_ns:
                continue
            target = _nearest_truth(sources, 'source', running, 0.1)
            origin = _nearest_truth(truth, 'robot', running, 0.25)
            if target and origin and target['active'] and (
                math.dist(move['target'], target['xy']) + progress
                <= math.dist(origin['xy'], target['xy'])
            ):
                times.append((running - start) / 1e9)
                break
        else:
            censored += int(end_ns < cutoff)
    denominator = len(edges) - censored
    return {
        'redetected_segments': detected,
        'recapture_count': len(times),
        'recapture_censored': censored,
        'recapture_opportunities': denominator,
        'recapture_rate': len(times) / denominator if denominator else None,
        'median_recapture_time_s': statistics.median(times) if times else None,
    }


def _confirmation_diagnostics(windows, rules, terminal, true_distance):
    """Explain which independent confirmation gates rejected a trial."""
    eligible = [window for window in windows if window['eligible']]
    rejections = {
        'not_detected': 0,
        'low_evidence': 0,
        'moving': 0,
        'robot_far_from_estimate': 0,
        'low_region_posterior': 0,
    }
    if rules.minimum_viewpoints > 1:
        rejections['insufficient_viewpoints'] = 0
    if rules.require_robot_posterior:
        rejections['low_robot_posterior'] = 0
    ready = 0
    for window in eligible:
        gate = window['gate']
        moving = (
            window['linear_speed'] > rules.max_linear_speed_mps
            or window['angular_speed'] > rules.max_angular_speed_rps
        )
        failures = {
            'not_detected': not window['detected'],
            'low_evidence': gate['evidence'] < rules.evidence_threshold,
            'moving': moving,
            'robot_far_from_estimate': (
                gate['estimated_distance_m'] > rules.radius_m
            ),
            'low_region_posterior': (
                gate['posterior'] < rules.posterior_threshold
            ),
        }
        if rules.minimum_viewpoints > 1:
            failures['insufficient_viewpoints'] = not gate.get('viewpoint_ready', False)
        if rules.require_robot_posterior:
            failures['low_robot_posterior'] = gate['robot_posterior'] < rules.posterior_threshold
        for name, rejected in failures.items():
            rejections[name] += int(rejected)
        ready += int(not any(failures.values()))
    last = windows[-1]['gate'] if windows else {}
    near_truth = true_distance is not None and true_distance <= rules.radius_m
    return {
        'eligible_windows': len(eligible),
        'confirmation_ready_windows': ready,
        'max_confirmation_streak': max(
            [window['gate']['streak'] for window in windows] or [0]
        ),
        'terminal_estimated_region_distance_m': last.get(
            'estimated_distance_m'
        ),
        'terminal_region_posterior': last.get('posterior'),
        'confirmation_gate_rejections': rejections,
        'truth_near_but_unconfirmed': bool(
            terminal['status'] != 'SUCCEEDED' and near_truth
        ),
    }


def truth_distance_at(events, stamp_ns):
    """Measure offline separation using the same sample tolerance as scoring."""
    return _distance_between_records(
        _nearest_truth(events, 'source', stamp_ns),
        _nearest_truth(events, 'robot', stamp_ns),
    )


def _distance_between_records(source, robot):
    return math.dist(source['xy'], robot['xy']) if source and robot else None


def _nearest_truth(events, kind, stamp_ns, max_skew_s=0.5):
    candidates = [event for event in events if event['event'] == kind]
    if candidates:
        event = min(
            candidates, key=lambda item: abs(item['stamp_ns'] - stamp_ns)
        )
        if abs(event['stamp_ns'] - stamp_ns) / 1e9 <= max_skew_s:
            return event
    return None
