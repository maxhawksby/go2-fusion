"""
Fit the auto mapper's learned direction scorer as a Bayesian model, by Gibbs sampling.

    ros2 run go2_scoreboard scorer_gibbs GOALS.jsonl [GOALS.jsonl ...]

Reads the goals the auto mapper logged (nav/goals.jsonl, with the direction
facts that direction_log.py writes) and prints, for each of the seven weights
of direction_scorer_weights, its posterior mean, a 95 % credible range and how
often the sampler kept that input on. The last line is the mean weights, ready
to paste into direction_scorer_weights.

Each goal i gives six inputs x_i (unknown cells in the goal's direction, lidar
free metres, goal distance, unknown cells at the goal spot, and the logs of the
last two) and a label y_i, new cells per second including the look-around
before it. Inputs and label are standardised, then

    y_i ~ N(c + x_i b, s2)
    b_j ~ N(0, s2 * slab)       if input j is on  (g_j = 1)
    b_j ~ N(0, s2 * SPIKE_VAR)  if input j is off (g_j = 0)
    g_j ~ Bernoulli(pi),  pi ~ Beta(1, 1)
    slab ~ InvGamma(1, 1),  s2 ~ InvGamma(1, 1),  c ~ N(0, INTERCEPT_VAR * s2)

Every conditional is closed form, so each sweep draws (c, b), s2, g, pi and
slab in turn. The prior strength is learned instead of tuned like a ridge
constant, and g says which inputs the data supports. Offline only: nothing
here needs ROS, and nothing here touches Oak.
"""

import argparse
import json
import math

import numpy as np

CELLS_PER_M = 100.0     # map_score = -(goal-spot unknown) + CELLS_PER_M * distance
BLOCKED_TOL = 0.2       # a map_score this close to the distance marks a blocked goal
SCAN_S = 12.0           # rough time of a four-step look-around before each goal
SWEEPS, BURN = 3000, 1000
SPIKE_VAR = 1e-4        # an "off" input: about 0.01 sd of effect
INTERCEPT_VAR = 1e4
SEED = 28
NAMES = ('unknown cells', 'free meters', 'distance', 'goal-spot cells',
         'log1p distance', 'log1p goal-spot cells', 'constant')


def example(goal):
    """Return (six inputs, cells per second) for one logged goal, or None if unusable."""
    d = goal.get('directions')
    if d is None or any(goal.get(k) is None for k in
                        ('result', 'revealed_cells', 'map_score', 'seconds')):
        return None
    fact = d['facts'][d['goal_direction']]
    if fact.get('free_m') is None:
        return None
    distance = math.hypot(goal['target'][0] - goal['robot'][0],
                          goal['target'][1] - goal['robot'][1])
    if abs(-goal['map_score'] - distance) < BLOCKED_TOL:
        return None
    spot = -goal['map_score'] + CELLS_PER_M * distance
    dist = d['goal_distance_m']
    x = [fact['unknown_cells'], fact['free_m'], dist, spot,
         math.log1p(dist), math.log1p(max(spot, 0.0))]
    return x, max(goal['revealed_cells'], 0) / (goal['seconds'] + SCAN_S)


def load(paths):
    """Return the inputs matrix and labels from goals.jsonl files, skipping bad lines."""
    xs, ys = [], []
    for path in paths:
        with open(path) as f:
            for line in f:
                try:
                    row = example(json.loads(line))
                except (ValueError, KeyError, IndexError, TypeError):
                    row = None
                if row is not None:
                    xs.append(row[0])
                    ys.append(row[1])
    return np.array(xs, dtype=float).reshape(-1, 6), np.array(ys, dtype=float)


def draw_inclusion(b, s2, slab, pi, rng):
    """Draw which inputs are on, given their weights (spike-and-slab)."""
    log_on = -0.5 * math.log(slab) - b * b / (2.0 * s2 * slab)
    log_off = -0.5 * math.log(SPIKE_VAR) - b * b / (2.0 * s2 * SPIKE_VAR)
    logit = math.log(pi) - math.log1p(-pi) + log_on - log_off
    return rng.random(b.size) < 1.0 / (1.0 + np.exp(-np.clip(logit, -50, 50)))


def gibbs(x, y, sweeps=SWEEPS, burn=BURN, seed=SEED):
    """
    Return posterior draws of the explorer weights and how often each input was on.

    The draws have one row per kept sweep, with the constant last.
    """
    mu, sd = x.mean(axis=0), x.std(axis=0)
    sd[sd == 0] = 1.0
    ym, ys = y.mean(), (y.std() or 1.0)
    xs = np.column_stack([np.ones(len(y)), (x - mu) / sd])
    yt = (y - ym) / ys
    n, k = xs.shape
    xtx, xty = xs.T @ xs, xs.T @ yt
    rng = np.random.default_rng(seed)
    gamma, s2, slab, pi = np.ones(k - 1, dtype=bool), 1.0, 1.0, 0.5
    kept_b, kept_g = [], []
    for sweep in range(sweeps):
        v = np.where(gamma, slab, SPIKE_VAR)
        prec = xtx + np.diag(np.concatenate([[1.0 / INTERCEPT_VAR], 1.0 / v]))
        chol = np.linalg.cholesky(prec)
        # beta ~ N(prec^-1 X'y, s2 prec^-1): solve L' z = e for e ~ N(0, I).
        beta = np.linalg.solve(prec, xty) + \
            math.sqrt(s2) * np.linalg.solve(chol.T, rng.standard_normal(k))
        b = beta[1:]
        resid = yt - xs @ beta
        s2 = (1.0 + 0.5 * (resid @ resid + np.sum(b * b / v))) / \
            rng.gamma(1.0 + 0.5 * (n + k - 1))
        gamma = draw_inclusion(b, s2, slab, pi, rng)
        pi = min(max(rng.beta(1.0 + gamma.sum(), 1.0 + (~gamma).sum()), 1e-6), 1 - 1e-6)
        on = b[gamma]
        slab = (1.0 + on @ on / (2.0 * s2)) / rng.gamma(1.0 + on.size / 2.0)
        if sweep >= burn:
            kept_b.append(beta)
            kept_g.append(gamma)
    draws = np.array(kept_b)
    slopes = ys * draws[:, 1:] / sd
    weights = np.column_stack([slopes, ym + ys * draws[:, 0] - slopes @ mu])
    return weights, np.mean(kept_g, axis=0)


def report(weights, inclusion):
    """Return the posterior table as text, ending with the mean weights."""
    mean = weights.mean(axis=0)
    lo, hi = np.percentile(weights, [2.5, 97.5], axis=0)
    lines = [f'{"input":22s} {"mean":>10s}  95 % range                 kept on']
    for j, name in enumerate(NAMES):
        kept = f'{inclusion[j]:.2f}' if j < len(inclusion) else '  -'
        lines.append(f'{name:22s} {mean[j]:+10.4g}  ({lo[j]:+.4g} to {hi[j]:+.4g})  {kept}')
    lines.append('direction_scorer_weights: ' + ','.join(f'{w:.4g}' for w in mean))
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('goals', nargs='+', help='nav/goals.jsonl files')
    parser.add_argument('--sweeps', type=int, default=SWEEPS)
    parser.add_argument('--burn', type=int, default=BURN)
    parser.add_argument('--seed', type=int, default=SEED)
    args = parser.parse_args(argv)
    if args.burn >= args.sweeps:
        parser.error('--burn must be smaller than --sweeps')
    x, y = load(args.goals)
    if len(y) < 20:
        parser.error(f'only {len(y)} usable goals; need at least 20')
    print(f'{len(y)} goals, {args.sweeps} sweeps ({args.burn} burn-in)')
    print(report(*gibbs(x, y, args.sweeps, args.burn, args.seed)))


if __name__ == '__main__':
    main()
