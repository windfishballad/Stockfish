#!/usr/bin/env python3
"""Tunes the evaluations given to the reset mobility scores, which are only used without a komi.

    rmob_tune.py fit GAMES.txt [GAMES.txt...]        values which agree with the results of games made by datagen
    rmob_tune.py spsa --tables DIR --pairs N         improves them by playing games
    rmob_tune.py match --tables DIR --pairs N        plays the values --a against --b

There are 4 values, in percent of the evaluations of the win rate model (see Rmob::ValueParams in src/rmob/rmob.h):
STALEMATE G1 DECAY MATERIAL. The current ones are 100 100 100 0. Games are worth 0.5 + 0.5 * 2^(-2G) points.

spsa saves its state from time to time. Run the same command again to continue.
"""

import argparse
import json
import math
import multiprocessing
import os
import random
import selectors
import signal
import subprocess
import sys
import time

NAMES = ("stalemate", "g1", "decay", "material")
DEFAULT = (100.0, 100.0, 100.0, 0.0)
LIMITS = ((0, 400), (0, 400), (40, 160), (-100, 400))
STEPS = (15.0, 15.0, 8.0, 25.0)  # distance between the two sides and the middle at the end of spsa

MIN_MATERIAL, MAX_MATERIAL = 17, 78
TRACKED = 11  # accruals up to G5.5 are known by the search, in half points
MAX_EVAL = 1500  # for fit
BIN = 10


def show(params):
    return " ".join(f"{p:.4g}" for p in params)


# ---------------------------------------------------------------------------------------------------------------- fit


def win_rate_params(material):
    """As in src/uci.cpp"""
    m = min(max(material, MIN_MATERIAL), MAX_MATERIAL) / 58
    return (((-142.72052667 * m + 372.35176398) * m - 340.71073572) * m + 415.23490212,
            ((5.93832785 * m + 15.61267078) * m - 30.57816876) * m + 69.63866711)


def sigmoid(x):
    return 1 / (1 + math.exp(-x)) if x > -700 else 0.0


def excess(value, a, b):
    """Wins minus losses, which is also 2 * points - 1"""
    return sigmoid((value - a) / b) - sigmoid((-value - a) / b)


def value_for(target, a, b):
    low, high = 0.0, 20000.0
    for _ in range(60):
        middle = (low + high) / 2
        if excess(middle, a, b) < target:
            low = middle
        else:
            high = middle
    return low


def table(params, material):
    """As make_value_table in src/rmob/rmob.cpp. The value of G is at index 2G"""
    phase = 1 + params[3] / 100 * (material - MIN_MATERIAL) / (MAX_MATERIAL - MIN_MATERIAL)
    values, previous = [None], math.inf
    for g2 in range(1, 20):
        percent = params[0] if g2 == 1 else params[1] * (params[2] / 100) ** (g2 - 2)
        previous = min(max(value_for(2.0 ** -g2, *win_rate_params(material)) * percent / 100 * phase, 0), previous)
        values.append(int(math.floor(previous + 0.5)))
    return values


PIECES = {"p": 1, "n": 3, "b": 3, "r": 5, "q": 9, "k": 0}


def positions(fen, record):
    """Follows the moves of a game of datagen. For each position: evaluation for the side to move, what it concedes, True
    if White is to move, material count, True if it is the first one or comes right after a reset"""
    board = {}
    fen = fen.split()
    for y, row in enumerate(fen[0].split("/")):
        x = 0
        for c in row:
            if c.isdigit():
                x += int(c)
            else:
                board["abcdefgh"[x] + str(8 - y)] = c
                x += 1
    white = fen[1] == "w"
    material = sum(PIECES[p.lower()] for p in board.values())
    reset = True

    for token in record.split():
        move, score, conceded = token.split(":")
        yield int(score), int(conceded), white, material, reset

        reset = False
        start, end = move[:2], move[2:4]
        piece, target = board.pop(start), board.get(end)
        if piece in "Kk" and (target == ("R" if white else "r") or abs(ord(start[0]) - ord(end[0])) == 2):
            king_side = end[0] > start[0]
            rook = end if target else ("h" if king_side else "a") + start[1]
            board.pop(rook)
            board[("g" if king_side else "c") + start[1]] = piece
            board[("f" if king_side else "d") + start[1]] = "R" if white else "r"
        else:
            if piece in "Pp" and start[0] != end[0] and not target:  # en passant
                target = board.pop(end[0] + start[1])
            if target:
                material -= PIECES[target.lower()]
            if len(move) > 4:
                material += PIECES[move[4]] - 1
                piece = move[4].upper() if white else move[4]
            board[end] = piece
            reset = bool(target) or piece in "Pp" or len(move) > 4
        white = not white


def read_lines(name):
    """The games of a file: FEN, result, end and moves"""
    with open(name) as file:
        for line in file:
            fields = line.rstrip("\n").split("|")
            if len(fields) == 5 and fields[4] and line.endswith("\n"):  # otherwise the program was stopped
                yield fields[0], int(fields[1]), fields[2], fields[3]


def to_points(result):
    return 0.5 + (0 if not result else math.copysign(2.0 ** (abs(result) - 128), result))


def read_games(job):
    """For each group of games, {(material, bin): [positions, sum of points, sum of evaluations]}"""
    name, groups, params = job
    exact = set(table(params, MIN_MATERIAL)[1:])
    bins = [{} for _ in range(groups)]
    games = 0
    for fen, result, _, record in read_lines(name):
        points = to_points(result)  # for White
        group = bins[games % groups]
        games += 1
        known = False
        for score, conceded, white, material, reset in positions(fen, record):
            # The search knows the accrual, but the evaluation which has to be compared with G doesn't.
            # And it returns the values of G themselves when it reaches the tablebases: this would only tell that
            # they are the current ones.
            known = (known and not reset) or conceded <= TRACKED
            if not known and abs(score) < MAX_EVAL and abs(score) not in exact:
                mine = points if white else 1 - points
                if score < 0:
                    score, mine = -score, 1 - mine
                entry = group.setdefault((min(max(material, MIN_MATERIAL), MAX_MATERIAL), score // BIN), [0, 0.0, 0])
                entry[0] += 1
                entry[1] += mine
                entry[2] += score
    return games, bins


def minimise(function, start, steps):
    """Nelder-Mead"""
    n = len(start)
    simplex = [list(start)] + [[s + (steps[j] if i == j else 0) for j, s in enumerate(start)] for i in range(n)]
    simplex = [(function(p), p) for p in simplex]
    for _ in range(400):
        simplex.sort(key=lambda s: s[0])
        if max(abs(simplex[-1][1][j] - simplex[0][1][j]) for j in range(n)) < 1e-5:
            break
        centre = [sum(p[j] for _, p in simplex[:-1]) / n for j in range(n)]

        def at(factor):
            p = [c + factor * (w - c) for c, w in zip(centre, simplex[-1][1])]
            return function(p), p

        new = at(-1)
        if new[0] < simplex[0][0]:
            new = min(new, at(-2), key=lambda s: s[0])
        elif new[0] >= simplex[-2][0]:
            new = min(new, at(0.5), at(-0.5), key=lambda s: s[0])
        if new[0] < simplex[-1][0]:
            simplex[-1] = new
        else:
            best = simplex[0][1]
            simplex = [simplex[0]] + [(function(q), q) for q in
                                      ([(b + x) / 2 for b, x in zip(best, p)] for _, p in simplex[1:])]
    return min(simplex, key=lambda s: s[0])[1]


def fit_bins(bins, start=(1.0, 0.0, 1.0, 0.0)):
    """Fits a and b of the win rate model on the points, as factors of the usual ones which depend on the material"""
    data = [(m, *win_rate_params(m), n, y, v / n) for (m, _), (n, y, v) in bins.items()]
    total = sum(d[3] for d in data)

    def model(p, m):
        phase = (m - MIN_MATERIAL) / (MAX_MATERIAL - MIN_MATERIAL)
        return p[0] + p[1] * phase, p[2] + p[3] * phase

    def loss(p):
        result = 0
        for m, a, b, n, y, v in data:
            fa, fb = model(p, m)
            if fb < 0.05:
                return math.inf
            e = min(max(0.5 + 0.5 * excess(v, a * fa, b * fb), 1e-9), 1 - 1e-9)
            result -= y * math.log(e) + (n - y) * math.log(1 - e)
        return result / total

    return minimise(loss, start, (0.1, 0.1, 0.1, 0.1)), model


def to_params(fitted, model):
    """The 4 values which are the closest to the fitted model. The scores up to G3 are the ones which matter"""

    def ratios(m):
        a, b = win_rate_params(m)
        fa, fb = model(fitted, m)
        return [value_for(2.0 ** -g2, a * fa, b * fb) / value_for(2.0 ** -g2, a, b) for g2 in range(1, 7)]

    end = ratios(MIN_MATERIAL)
    logs = [math.log(max(r, 1e-6)) for r in end[1:]]
    middle = (len(logs) - 1) / 2
    slope = (sum((i - middle) * y for i, y in enumerate(logs)) / sum((i - middle) ** 2 for i in range(len(logs))))
    g1 = math.exp(sum(logs) / len(logs) - slope * middle)

    # The change with the material is the average for all the material counts and scores
    top = bottom = 0
    for m in range(MIN_MATERIAL + 5, MAX_MATERIAL + 1, 5):
        phase = (m - MIN_MATERIAL) / (MAX_MATERIAL - MIN_MATERIAL)
        change = sum(r / e - 1 for r, e in zip(ratios(m), end)) / len(end)
        top += phase * change
        bottom += phase * phase
    return 100 * end[0], 100 * g1, 100 * math.exp(slope), 100 * top / bottom


def merge(parts):
    bins = {}
    for part in parts:
        for key, entry in part.items():
            total = bins.setdefault(key, [0, 0, 0])
            for i in range(3):
                total[i] += entry[i]
    return bins


def fit_part(args):
    bins, start = args
    return to_params(*fit_bins(bins, start))


def fit(args):
    groups = 10
    with multiprocessing.Pool(min(args.jobs, max(len(args.games), groups))) as pool:
        games, parts = 0, [{} for _ in range(groups)]
        for count, bins in pool.imap_unordered(read_games, [(f, groups, args.values) for f in args.games]):
            games += count
            parts = [merge(p) for p in zip(parts, bins)]
        bins = merge(parts)
        if not bins:
            sys.exit("No position found")
        fitted, model = fit_bins(bins)
        params = to_params(fitted, model)
        # Error: the same without each tenth of the games
        others = pool.map(fit_part, [(merge(parts[:i] + parts[i + 1:]), fitted) for i in range(groups) if parts[i]])
    print(f"{games} games, {sum(b[0] for b in bins.values())} positions")
    print("\nPoints for each evaluation (internal units), all material counts together:\n")
    print("evaluation   positions   points   model   current model")
    for low in range(0, MAX_EVAL, 100):
        row = [(k, b) for k, b in bins.items() if low <= k[1] * BIN < low + 100]
        n = sum(b[0] for _, b in row)
        if n:
            fits = []
            for f in (fitted, (1, 0, 1, 0)):
                total = 0
                for (m, _), b in row:
                    fa, fb = model(f, m)
                    wa, wb = win_rate_params(m)
                    total += b[0] * (0.5 + 0.5 * excess(b[2] / b[0], wa * fa, wb * fb))
                fits.append(total / n)
            print(f"{low:4}-{low + 99:<4} {n:12} {sum(b[1] for _, b in row) / n:8.3f} {fits[0]:7.3f} {fits[1]:9.3f}")
    print()
    n = len(others)
    for i, name in enumerate(NAMES):
        mean = sum(o[i] for o in others) / n
        error = math.sqrt((n - 1) / n * sum((o[i] - mean) ** 2 for o in others))
        print(f"{name:10} {params[i]:7.1f} +- {error:.1f}")
    print(f"\nTo start spsa from there: --start {' '.join(f'{p:.1f}' for p in params)}")


# -------------------------------------------------------------------------------------------------------------- games


class Engines:
    """Processes of one thread, which play the jobs they are given"""

    def __init__(self, args):
        self.selector = selectors.DefaultSelector()
        self.common = f"nodes {args.nodes} frc {args.frc} dfrc {args.dfrc} random {args.random} maxstart {args.maxstart}"
        if args.book:
            self.common += f" book {os.path.abspath(args.book)}"
        options = {"NumaPolicy": "none", "Hash": args.hash, "RmobPath": args.tables}
        if args.net:
            options["EvalFile"] = os.path.abspath(args.net)
        start = "".join(f"setoption name {n} value {v}\n" for n, v in options.items())
        self.processes = []
        for _ in range(args.jobs):
            # In their own session: they are stopped by this program, not by Ctrl-C
            p = subprocess.Popen([os.path.abspath(args.engine)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                 start_new_session=True)
            p.stdin.write(start.encode())
            p.buffer = b""
            self.processes.append(p)
            self.selector.register(p.stdout, selectors.EVENT_READ, p)

    def send(self, process, a, b, pairs, seed):
        values = [" ".join(f"{x:.4f}" for x in p) for p in (a, b)]
        process.stdin.write(f"rmobmatch {self.common} pairs {pairs} seed {seed} a {values[0]} b {values[1]}\n".encode())
        process.stdin.flush()

    def results(self):
        """Waits for some, and returns (process, result)"""
        found = []
        for key, _ in self.selector.select():
            process = key.data
            data = os.read(process.stdout.fileno(), 65536)
            if not data:
                sys.exit(f"The engine stopped: exit status {process.wait()}")
            *lines, process.buffer = (process.buffer + data).split(b"\n")
            for line in map(bytes.decode, lines):
                if line.startswith("rmobmatch "):
                    words = line.split()[1:]
                    found.append((process, dict(zip(words[::2], map(float, words[1::2])))))
                elif line.startswith("info string rmobmatch") or "ERROR" in line:
                    sys.exit(line)
        return found

    def close(self):
        for p in self.processes:
            p.kill()
        for p in self.processes:
            p.wait()


def play(args, total, next_job, on_result):
    """Plays total pairs, and stops early with Ctrl-C or SIGTERM. next_job returns (a, b, seed, data)"""
    stopped = []
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stopped.append(1))
    engines = Engines(args)
    jobs, left = {}, total

    def give(process):
        nonlocal left
        if left > 0:
            pairs = min(args.batch, left)
            left -= pairs
            a, b, seed, data = next_job(pairs)
            jobs[process] = data
            engines.send(process, a, b, pairs, seed)

    try:
        for process in engines.processes:
            give(process)
        while jobs and not stopped:
            for process, result in engines.results():
                on_result(result, jobs.pop(process))
                give(process)
    finally:
        engines.close()
    return not stopped


def summary(n, total, squares):
    mean = total / n
    error = math.sqrt(max(squares / n - mean * mean, 0) / n)

    def elo(d):  # d is between -2 and 2 for a pair
        return -400 * math.log10(1 / min(max(0.5 + d / 4, 1e-6), 1 - 1e-6) - 1)

    return (f"{50 + 25 * mean:.3f} +- {25 * 1.96 * error:.3f}% of the points, "
            f"Elo {elo(mean):+.2f} +- {(elo(mean + 1.96 * error) - elo(mean - 1.96 * error)) / 2:.2f}")


def match(args):
    n = total = squares = different = 0
    seed, printed, start = args.seed, time.time(), time.time()

    def next_job(_):
        nonlocal seed
        seed += 1
        return args.a, args.b, seed, None

    def on_result(r, _):
        nonlocal n, total, squares, different, printed
        n += r["pairs"]
        total += r["sum"]
        squares += r["squares"]
        different += r["different"]
        if time.time() - printed > 30:
            printed = time.time()
            print(f"{n:.0f} pairs: {summary(n, total, squares)}", flush=True)

    play(args, args.pairs, next_job, on_result)
    if n:
        print(f"\na = {show(args.a)}\nb = {show(args.b)}\n\n{n:.0f} pairs in {time.time() - start:.0f} s, "
              f"{100 * different / n:.1f}% with different games\na: {summary(n, total, squares)} (95%)")


def spsa(args):
    alpha, gamma, r_end = 0.602, 0.101, 0.002
    steps = args.steps
    settings = {k: getattr(args, k) for k in ("start", "steps", "pairs", "batch", "nodes", "frc", "dfrc", "random",
                                              "maxstart", "book", "net", "seed")}
    settings = json.loads(json.dumps(settings))
    state = {"settings": settings, "params": list(args.start), "given": 0, "done": 0, "seed": args.seed,
             "sum": [0.0] * 4, "count": 0, "random": args.seed}
    if os.path.exists(args.state):
        with open(args.state) as file:
            state = json.load(file)
        if state["settings"] != settings:
            sys.exit(f"{args.state} was made with other settings: {state['settings']}\nUse another file with --state")
        print(f"Continuing after {state['done']} pairs")
        # The jobs which were not finished are lost: play others instead
        state["given"] = state["done"]

    rng = random.Random(f"{args.seed} {state['seed']}")
    n = args.pairs
    big_a = 0.1 * n
    c0 = [c * n ** gamma for c in steps]
    a0 = [r_end * c * c * (big_a + n) ** alpha for c in steps]
    params = state["params"]
    saved = shown = time.time()

    def next_job(pairs):
        state["seed"] += 1
        state["given"] += pairs
        k = state["given"]
        c = [x / k ** gamma for x in c0]
        signs = [rng.choice((-1, 1)) for _ in c]
        sides = [[min(max(p + side * s * x, low), high) for p, s, x, (low, high) in zip(params, signs, c, LIMITS)]
                 for side in (1, -1)]
        gains = [x / (big_a + k) ** alpha / y for x, y in zip(a0, c)]
        return *sides, state["seed"], (signs, gains)

    def save():
        with open(args.state + ".new", "w") as file:
            json.dump(state, file)
        os.replace(args.state + ".new", args.state)

    def on_result(r, job):
        nonlocal saved, shown
        for i, (sign, gain) in enumerate(zip(*job)):
            low, high = LIMITS[i]
            params[i] = min(max(params[i] + gain * sign * r["sum"], low), high)
        state["done"] += int(r["pairs"])
        if state["done"] > 0.75 * n:
            state["count"] += 1
            for i in range(4):
                state["sum"][i] += params[i]
        if time.time() - saved > 10:
            saved = time.time()
            save()
        if time.time() - shown > 30:
            shown = time.time()
            print(f"{state['done']:9} pairs, {100 * state['done'] / n:5.1f}%: {show(params)}", flush=True)

    finished = state["done"] >= n or play(args, n - state["done"], next_job, on_result)
    save()
    if not finished:
        print(f"\nStopped after {state['done']} pairs. Run the same command again to continue.")
        return
    average = [s / state["count"] for s in state["sum"]]
    print(f"\n{'':10} {'start':>8} {'end':>8} {'average of the last quarter':>30}")
    for i, name in enumerate(NAMES):
        print(f"{name:10} {args.start[i]:8.1f} {params[i]:8.1f} {average[i]:30.1f}")
    print(f"\nTo check them, on other games: match --a {' '.join(f'{p:.1f}' for p in average)} --b {show(DEFAULT)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    engine = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src", "stockfish")
    cpus = os.cpu_count() or 1

    p = commands.add_parser("fit")
    p.add_argument("games", nargs="+")
    p.add_argument("--values", nargs=4, type=float, default=DEFAULT, help="the ones the games were made with")
    p.add_argument("-j", "--jobs", type=int, default=min(cpus, 32))
    p.set_defaults(run=fit)

    for name, run in (("spsa", spsa), ("match", match)):
        p = commands.add_parser(name, formatter_class=argparse.ArgumentDefaultsHelpFormatter)
        p.add_argument("--engine", default=engine, help=" ")
        p.add_argument("--tables", required=True, help="folder of the .rmob files")
        p.add_argument("--net", help="network, if it isn't the one of the engine")
        p.add_argument("--pairs", type=int, required=True, help="pairs of games to play")
        p.add_argument("--batch", type=int, default=8, help="pairs for each job")
        p.add_argument("-j", "--jobs", type=int, default=max(cpus - 32, 1), help="processes")
        p.add_argument("--nodes", type=int, default=5000, help="for each move")
        p.add_argument("--hash", type=int, default=4, help="for each engine of each process, in MB")
        p.add_argument("--book", help="openings, FEN or EPD")
        p.add_argument("--random", type=int, default=8, help="random moves after the opening")
        p.add_argument("--maxstart", type=int, default=300, help="largest evaluation at the start, in internal units")
        p.add_argument("--frc", type=int, default=0, help="%% of the games")
        p.add_argument("--dfrc", type=int, default=0, help="%% of the games")
        if name == "spsa":
            p.add_argument("--start", nargs=4, type=float, default=DEFAULT, help=" ")
            p.add_argument("--steps", nargs=4, type=float, default=STEPS, help="differences to try, at the end")
            p.add_argument("--state", default="rmob_spsa.json", help="file to continue from")
            p.add_argument("--seed", type=int, default=0, help=" ")
        else:
            p.add_argument("--a", nargs=4, type=float, required=True, help=" ")
            p.add_argument("--b", nargs=4, type=float, default=DEFAULT, help=" ")
            p.add_argument("--seed", type=int, default=10 ** 12, help="different games from the ones of spsa")
        p.set_defaults(run=run)

    args = parser.parse_args()
    if args.command != "fit" and (args.pairs < 1 or args.batch < 1 or args.jobs < 1):
        parser.error("--pairs, --batch and --jobs must be positive")
    args.run(args)


if __name__ == "__main__":
    main()
