#!/usr/bin/env python3
"""Tells which reset mobility score to expect for an advantage: what the win rate model is for wins, draws and losses.

    rmob_model.py openings BOOK [BOOK...] --count N -o OPENINGS.epd    chooses openings and evaluates them
    rmob_model.py play OPENINGS.epd --tables DIR -o DIR                plays each of them once
    rmob_model.py fit OPENINGS.epd DIR                                 fits the model on these games

openings and play continue where they were if the same command is run again.

From the best to the worst, the results are a mate, a stalemate (G0.5), G1, G1.5..., then the same for the other side.
For each score G, the model gives the probability to get at least G:

    P(result >= G) = 1 / (1 + exp((a - advantage) / b))

so a is the advantage for which it happens half of the time. Advantages are in pawns as printed by the engine: 1.00 is the
one which wins half of the games in normal chess.
"""

import argparse
import concurrent.futures
import json
import math
import multiprocessing
import os
import random
import re
import subprocess
import sys
import threading

import rmob_tune as rt

LEVELS = 21  # mate, G0.5, G1... G10, by their number of half points
GROUPS = 10  # of games, to get the errors
ENOUGH = 50  # results of each kind to fit a curve
LIMIT = 4000  # evaluations above are not used, in internal units
SCORE = re.compile(r" score cp (-?\d+) (?!lowerbound|upperbound)")


def level_name(g2):
    return "mate" if not g2 else f"G{g2 / 2:g}"


def key(fen):
    """En passant squares which can't be used are removed by the engine"""
    return " ".join(fen.split()[:3])


def material_of(fen):
    return sum(rt.PIECES.get(c.lower(), 0) for c in fen.split()[0] if c.isalpha())


# ------------------------------------------------------------------------------------------------------------ engines


def run_jobs(args, options, jobs, work):
    """work(send, lines, job) is called for each job, with one process of the engine for each thread"""
    stop = threading.Event()
    engines, lock, jobs = [], threading.Lock(), iter(jobs)

    def worker():
        with lock:
            if stop.is_set():
                return
            p = subprocess.Popen([os.path.abspath(args.engine)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                 bufsize=1, start_new_session=True)
            engines.append(p)
        try:
            def send(text):
                p.stdin.write(text + "\n")
                p.stdin.flush()

            def lines():
                for line in p.stdout:
                    if "ERROR" in line:
                        raise RuntimeError(line.strip())
                    yield line
                raise RuntimeError("the engine stopped")

            for name, value in options.items():
                send(f"setoption name {name} value {value}")
            while not stop.is_set():
                with lock:
                    job = next(jobs, None)
                if job is None:
                    break
                work(send, lines(), job)
        except (RuntimeError, OSError):
            if not stop.is_set():
                stop.set()
                raise
        finally:
            p.kill()
            p.wait()

    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        futures = [pool.submit(worker) for _ in range(args.jobs)]
        try:
            for f in concurrent.futures.as_completed(futures):
                f.result()
        except BaseException as e:
            stop.set()
            with lock:
                for p in engines:
                    p.kill()
            sys.exit("Stopped. The same command continues" if isinstance(e, KeyboardInterrupt) else f"Error: {e}")


def openings(args):
    rng, chosen, seen = random.Random(args.seed), [], set()
    for i, name in enumerate(args.books):
        with open(name) as file:
            lines = [" ".join(line.split()[:4]) for line in file if len(line.split()) >= 4]
        rng.shuffle(lines)
        wanted = args.count * (i + 1) // len(args.books)
        for fen in lines:
            if len(chosen) >= wanted:
                break
            if key(fen) not in seen:
                seen.add(key(fen))
                chosen.append(fen)
        if len(chosen) < wanted:
            sys.exit(f"Not enough openings in {name}")
    rng.shuffle(chosen)

    # The last line can be incomplete if the program was stopped
    done = {}
    if os.path.exists(args.output):
        with open(args.output) as file:
            text = file.read()
        if text and not text.endswith("\n"):
            text = text[:text.rfind("\n") + 1]
            with open(args.output, "w") as file:
                file.write(text)
        done = {key(line): line for line in text.splitlines()}
        if not set(done) <= seen:
            sys.exit(f"{args.output} was made with other settings")
    todo = [fen for fen in chosen if key(fen) not in done]
    print(f"{len(done)} openings already evaluated, {len(todo)} to do", flush=True)
    lock, count = threading.Lock(), 0

    with open(args.output, "a") as out:
        def work(send, lines, fen):
            nonlocal count
            send(f"ucinewgame\nposition fen {fen} 0 1\ngo nodes {args.nodes}")
            score = None
            for line in lines:
                if line.startswith("info depth"):
                    found = SCORE.search(line)
                    score = int(found[1]) if found else score
                elif line.startswith("bestmove"):
                    break
            with lock:
                if score is not None:
                    if fen.split()[1] == "b":
                        score = -score
                    out.write(f'{fen} c0 "{score}";\n')  # in hundredths of pawn, from White's point of view
                    out.flush()
                count += 1
                if count % 10000 == 0:
                    print(count, flush=True)

        options = {"NumaPolicy": "none", "Hash": args.hash}
        if args.net:
            options["EvalFile"] = os.path.abspath(args.net)
        run_jobs(args, options, todo, work)
    print(f"{args.output} is complete")


def read_openings(name):
    result = {}
    with open(name) as file:
        for line in file:
            found = re.search(r' c0 "(-?\d+)";', line)
            if not found:
                sys.exit(f"{name}: not made by the openings command: {line.strip()}")
            result[key(line)] = int(found[1])
    return result


def play(args):
    book, total = os.path.abspath(args.openings), len(read_openings(args.openings))
    os.makedirs(args.output, exist_ok=True)
    settings = {"openings": total, "nodes": args.nodes, "batch": args.batch}
    settings_file = os.path.join(args.output, "settings.json")
    if os.path.exists(settings_file):
        with open(settings_file) as file:
            if json.load(file) != settings:
                sys.exit(f"{args.output} has games made with other settings")
    else:
        with open(settings_file, "w") as file:
            json.dump(settings, file)

    def name(first):
        return os.path.abspath(os.path.join(args.output, f"games{first}.txt"))

    batches = range(1, total + 1, args.batch)
    todo = [first for first in batches if not os.path.exists(name(first))]
    print(f"{len(batches) - len(todo)} files of games already made, {len(todo)} to do", flush=True)
    lock, count = threading.Lock(), 0

    def work(send, lines, first):
        nonlocal count
        part = name(first) + ".part"
        open(part, "w").close()  # the engine adds its games at the end
        send(f"datagen book {book} first {first} games {args.batch} nodes {args.nodes} maxstart {LIMIT} file {part}")
        for line in lines:
            if line.startswith("info string datagen:"):
                if not re.search(r"datagen: \d+ games", line):
                    raise RuntimeError(line.strip())
                break
        os.rename(part, name(first))
        with lock:
            count += 1
            if count % 500 == 0:
                print(f"{count} of {len(todo)}", flush=True)

    options = {"NumaPolicy": "none", "Hash": args.hash, "RmobPath": args.tables}
    if args.net:
        options["EvalFile"] = os.path.abspath(args.net)
    run_jobs(args, options, todo, work)
    print("All the games are played")


# ---------------------------------------------------------------------------------------------------------------- fit


def fit_logistic(points):
    """points: [(x, number, successes)]. Returns (a, b), or None if there is not enough data"""
    n, y = sum(p[1] for p in points), sum(p[2] for p in points)
    if y < ENOUGH or n - y < ENOUGH:
        return None
    mean = sum(x * k for x, k, _ in points) / n
    scale = math.sqrt(sum(k * (x - mean) ** 2 for x, k, _ in points) / n)
    if not scale:
        return None
    data = [((x - mean) / scale, k, s) for x, k, s in points]

    def loss(c, d):
        total = 0
        for x, k, s in data:
            z = c + d * x
            total += k * (max(z, 0) + math.log1p(math.exp(-abs(z)))) - s * z
        return total

    c, d = math.log(y / (n - y)), 0.0
    current = loss(c, d)
    for _ in range(50):  # Newton
        gc = gd = cc = cd = dd = 0.0
        for x, k, s in data:
            p = rt.sigmoid(c + d * x)
            w = k * p * (1 - p)
            gc += s - k * p
            gd += (s - k * p) * x
            cc += w
            cd += w * x
            dd += w * x * x
        det = cc * dd - cd * cd
        if det <= 1e-12 * cc * dd:
            return None
        step_c, step_d = (dd * gc - cd * gd) / det, (cc * gd - cd * gc) / det
        while (new := loss(c + step_c, d + step_d)) > current + 1e-9 * abs(current):
            step_c, step_d = step_c / 2, step_d / 2
        c, d, current = c + step_c, d + step_d, new
        if abs(step_c) + abs(step_d) < 1e-7:
            break
    if d <= 1e-6:
        return None
    return mean - scale * c / d, scale / d


def level_of(result):
    """Half points of G for the side which got it, or None"""
    return 127 - result if result > 0 else None


def read_model_games(job):
    """Openings: [{(evaluation, result): games}] for each group, from White's point of view.
    Positions: [{(material, bin, level): [positions, successes, sum of evaluations]}], for the side to move"""
    name, book, values = job
    exact = set(rt.table(values, rt.MIN_MATERIAL)[1:])
    starts = [{} for _ in range(GROUPS)]
    others = [{} for _ in range(GROUPS)]
    ends, missing = {}, 0
    for fen, result, end, record in rt.read_lines(name):
        if key(fen) not in book:
            missing += 1
            continue
        group = hash_group(fen)
        ends[end] = ends.get(end, 0) + 1
        entry = (book[key(fen)], result)
        starts[group][entry] = starts[group].get(entry, 0) + 1

        counts = others[group]
        accrual = 1000
        for score, conceded, white, material, reset in rt.positions(fen, record):
            # The evaluation of a position doesn't know what was already conceded, so the games where this is enough to
            # get G by itself are not used for G. Neither are the values of G, given by the tablebases.
            accrual = min(conceded, 1000 if reset else accrual)
            if abs(score) >= LIMIT or abs(score) in exact:
                continue
            mine = result if white else -result
            material = min(max(material, rt.MIN_MATERIAL), rt.MAX_MATERIAL)
            for s, r in ((score, mine), (-score, -mine)):
                got = level_of(r)
                for g2 in range(min(LEVELS, accrual)):
                    e = counts.setdefault((material, s // rt.BIN, g2), [0, 0, 0])
                    e[0] += 1
                    e[1] += got is not None and got <= g2
                    e[2] += s
    return starts, others, ends, missing


def hash_group(fen):
    return sum(map(ord, fen)) % GROUPS


def add(total, part):
    for k, v in part.items():
        if isinstance(v, list):
            e = total.setdefault(k, [0] * len(v))
            for i, x in enumerate(v):
                e[i] += x
        else:
            total[k] = total.get(k, 0) + v
    return total


def fit_openings(games):
    """[(a, b) or None] for each level, in pawns. Each game counts for both sides"""
    counts = {}
    for (x, result), n in games.items():
        for s, r in ((x, result), (-x, -result)):
            row = counts.setdefault(s, [0] * (LEVELS + 1))
            got = level_of(r)
            row[LEVELS] += n
            if got is not None and got < LEVELS:
                row[got] += n
    result = []
    for g2 in range(LEVELS):
        result.append(fit_logistic([(s / 100, row[LEVELS], sum(row[:g2 + 1])) for s, row in counts.items()]))
    return result


def probabilities(model, x):
    """Of at least each level. The curves are fitted separately, so they could cross far from the data"""
    result = []
    for curve in model:
        p = rt.sigmoid((x - curve[0]) / curve[1]) if curve else 0.0
        result.append(max(p, result[-1] if result else 0.0))
    return result


def expected(model, x):
    total = 0.5
    for sign in (1, -1):
        previous = 0.0
        for g2, p in enumerate(probabilities(model, sign * x)):
            total += sign * 0.5 * (p - previous) * 2.0 ** -g2
            previous = p
    return total


def worth(model, g2):
    """Advantage which gives the same points as this score"""
    target = 0.5 + 0.5 * 2.0 ** -g2
    low, high = 0.0, 30.0
    if expected(model, high) < target:
        return math.nan
    for _ in range(40):
        middle = (low + high) / 2
        if expected(model, middle) < target:
            low = middle
        else:
            high = middle
    return low


def correlation(pairs):
    """pairs: [(x, y, number)]"""
    n = sum(p[2] for p in pairs)
    mx, my = sum(x * k for x, _, k in pairs) / n, sum(y * k for _, y, k in pairs) / n
    xx = sum(k * (x - mx) ** 2 for x, _, k in pairs)
    yy = sum(k * (y - my) ** 2 for _, y, k in pairs)
    return sum(k * (x - mx) * (y - my) for x, y, k in pairs) / math.sqrt(xx * yy) if xx and yy else math.nan


def ranks(counts):
    result, before = {}, 0
    for value in sorted(counts):
        result[value] = before + (counts[value] + 1) / 2
        before += counts[value]
    return result


def rank_correlation(games):
    xs, ys = {}, {}
    for (x, y), n in games.items():
        xs[x] = xs.get(x, 0) + n
        ys[y] = ys.get(y, 0) + n
    xs, ys = ranks(xs), ranks(ys)
    return correlation([(xs[x], ys[y], n) for (x, y), n in games.items()])


def jackknife(function, parts):
    """Errors of a list of numbers, computed again without each group"""
    parts = [p for p in parts if p]
    results = [function(merged(parts[:i] + parts[i + 1:])) for i in range(len(parts))]
    errors = []
    for values in zip(*results):
        n = len(values)
        mean = sum(values) / n
        errors.append(math.sqrt((n - 1) / n * sum((v - mean) ** 2 for v in values)))
    return errors


def merged(parts):
    total = {}
    for p in parts:
        add(total, p)
    return total


def fit_cubic(points):
    """Least squares. points: [(x, y, weight)]"""
    n = 4
    rows = [[sum(w * x ** (i + j) for x, _, w in points) for j in range(n)] + [sum(w * y * x ** i for x, y, w in points)]
            for i in range(n)]
    for i in range(n):
        pivot = max(range(i, n), key=lambda r: abs(rows[r][i]))
        rows[i], rows[pivot] = rows[pivot], rows[i]
        for r in range(n):
            if r != i:
                f = rows[r][i] / rows[i][i]
                rows[r] = [u - f * v for u, v in zip(rows[r], rows[i])]
    return [rows[i][n] / rows[i][i] for i in range(n)]


def show_number(x, error=None, width=6):
    if x is None or math.isnan(x):
        return "-".rjust(width + (8 if error is not None else 0))
    return f"{x:{width}.2f}" + (f" +- {error:.2f}" if error is not None else "")


def fit(args):
    book = read_openings(args.openings)
    files = [os.path.join(args.games, f) for f in sorted(os.listdir(args.games)) if re.fullmatch(r"games\d+\.txt", f)]
    if not files:
        sys.exit(f"No games in {args.games}")
    starts, others, ends, missing = [{} for _ in range(GROUPS)], [{} for _ in range(GROUPS)], {}, 0
    with multiprocessing.Pool(min(args.jobs, len(files)), set_book, (book, args.values)) as pool:
        for s, o, e, m in pool.imap_unordered(read_with_book, files):
            for total, part in zip(starts + others, s + o):
                add(total, part)
            add(ends, e)
            missing += m
    games = merged(starts)
    count = sum(games.values())
    if missing:
        print(f"{missing} games whose opening is not in {args.openings} are not used")
    if not count:
        sys.exit("No games of these openings")
    print(f"{count} games. Ends: " + ", ".join(f"{k} {v}" for k, v in sorted(ends.items())))

    # Openings
    print("\nCorrelation between the advantage of the opening and the result, from White's point of view:\n")
    def both(g):
        return [rank_correlation(g), correlation([(x, rt.to_points(r), n) for (x, r), n in g.items()])]
    for name, value, error in zip(("ranks of the results", "points"), both(games), jackknife(both, starts)):
        print(f"  {name:21} {value:.3f} +- {error:.3f}")

    model = fit_openings(games)
    print("\nResults for the side which has the advantage, in % of the games:\n")
    print("advantage     games   mate  G0.5   G1-3   G3.5-10  other +   =   other -  G3.5-10  G1-3  G0.5  mate   points  model")
    limits = (1, 2, 7, LEVELS)
    for low in list(range(0, 300, 25)) + [300]:
        high = low + 25 if low < 300 else 10 ** 9
        row, n, points, guess = [0] * 11, 0, 0.0, 0.0
        for (x, result), k in games.items():
            if not low <= abs(x) < high:
                continue
            r = result if x >= 0 else -result
            place = 5
            if r:
                place = sum(127 - abs(r) >= limit for limit in limits)
                place = place if r > 0 else 10 - place
            row[place] += k
            n += k
            points += k * rt.to_points(r)
            guess += k * expected(model, abs(x) / 100)
        if n:
            cells = "".join(f"{100 * c / n:7.1f}" for c in row)
            print(f"{low / 100:5.2f}{'+' if low == 300 else ' '}   {n:8}{cells}   {points / n:.3f}  {guess / n:.3f}")

    def flat(g):
        m = fit_openings(g)
        return [v for curve in m for v in (curve or (math.nan, math.nan))] + [worth(m, g2) for g2 in range(1, 7)]
    errors = jackknife(flat, starts)
    current = rt.table(args.values, rt.MAX_MATERIAL)
    a78 = rt.win_rate_params(rt.MAX_MATERIAL)[0]
    print("\nModel for the openings, in pawns. At least this score happens half of the time with the advantage a. 'worth' is the")
    print("advantage which gives as many points as the score, and 'now' is the value it has in the engine:\n")
    print("score            a                b            worth          now")
    for g2, curve in enumerate(model):
        a, b = curve or (None, None)
        line = f"{level_name(g2):6} {show_number(a, errors[2 * g2]):>16} {show_number(b, errors[2 * g2 + 1]):>16}"
        if 1 <= g2 <= 6:
            line += f" {show_number(worth(model, g2), errors[2 * LEVELS + g2 - 1]):>16} {current[g2] / a78:8.2f}"
        print(line)

    # All positions
    counts = merged(others)
    print("\nModel for all the positions: a (b) for each material count, in internal units like in uci.cpp\n")
    shown = [0, 1, 2, 3, 4, 5, 6, 8, 10, 14, 20]
    print("material " + "".join(level_name(g2).rjust(13) for g2 in shown))
    width = 6
    cells = {}
    for (m, bin_, g2), (n, y, v) in counts.items():
        cells.setdefault((m // width, g2), {}).setdefault((m, bin_), [v / n, n, y])
    curves = {}
    for (bucket, g2), points in cells.items():
        curve = fit_logistic([tuple(p) for p in points.values()])
        if curve:
            n = sum(p[1] for p in points.values())
            curves[bucket, g2] = (sum(m * p[1] for (m, _), p in points.items()) / n, *curve,
                                  min(sum(p[2] for p in points.values()), sum(p[1] - p[2] for p in points.values())))
    for bucket in sorted({b for b, _ in cells}, reverse=True):
        line = f"{max(bucket * width, rt.MIN_MATERIAL):3}-{min(bucket * width + width - 1, rt.MAX_MATERIAL):<4} "
        for g2 in shown:
            c = curves.get((bucket, g2))
            line += (f"{c[1]:.0f} ({c[2]:.0f})" if c else "-").rjust(13)
        print(line)

    polynomials = {}
    for g2 in range(LEVELS):
        points = [c for (_, g), c in curves.items() if g == g2]
        if len(points) >= 6:
            polynomials[level_name(g2)] = {n: fit_cubic([(c[0] / 58, c[i], c[3]) for c in points])
                                           for n, i in (("a", 1), ("b", 2))}
    if args.json:
        with open(args.json, "w") as file:
            json.dump({"games": count,
                       "openings": {level_name(g2): c and {"a": c[0], "b": c[1]} for g2, c in enumerate(model)},
                       "positions": {"note": "a = c0 + c1 m + c2 m^2 + c3 m^3 with m = material / 58, internal units",
                                     **polynomials}}, file, indent=1)
        print(f"\nThe model is in {args.json}")


def set_book(book, values):
    global shared
    shared = book, values


def read_with_book(name):
    return read_model_games((name, *shared))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    engine = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src", "stockfish")
    cpus = os.cpu_count() or 1
    parsers = {}
    for name, run in (("openings", openings), ("play", play), ("fit", fit)):
        p = parsers[name] = commands.add_parser(name, formatter_class=argparse.ArgumentDefaultsHelpFormatter)
        p.set_defaults(run=run)
        if name == "openings":
            p.add_argument("books", nargs="+", help="EPD or FEN. The same number of openings is taken in each of them")
            p.add_argument("--count", type=int, required=True, help="openings, for all the books")
            p.add_argument("--seed", type=int, default=1, help=" ")
        else:
            p.add_argument("openings", help="file made by the openings command")
        if name == "fit":
            p.add_argument("games", help="folder made by the play command")
            p.add_argument("--values", nargs=4, type=float, default=rt.DEFAULT, help="the ones of the engine")
            p.add_argument("--json", help="also writes the model to this file")
            p.add_argument("-j", "--jobs", type=int, default=min(cpus, 32), help=" ")
            continue
        p.add_argument("-o", "--output", required=True, help="file" if name == "openings" else "folder")
        p.add_argument("--engine", default=engine, help=" ")
        p.add_argument("--net", help="network, if it isn't the one of the engine")
        p.add_argument("-j", "--jobs", type=int, default=max(cpus - 32, 1), help="processes")
        p.add_argument("--nodes", type=int, default=1000000 if name == "openings" else 50000, help="for each move")
        p.add_argument("--hash", type=int, default=16, help="for each process, in MB")
        if name == "play":
            p.add_argument("--tables", required=True, help="folder of the .rmob files")
            p.add_argument("--batch", type=int, default=16, help="games in each file")
    args = parser.parse_args()
    args.run(args)


if __name__ == "__main__":
    main()
