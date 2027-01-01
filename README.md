<div align="center">

  [![Stockfish][stockfish128-logo]][website-link]

  <h3>Stockfish</h3>

  A free and strong UCI chess engine.
  <br>
  <strong>[Explore Stockfish docs »][wiki-link]</strong>
  <br>
  <br>
  [Report bug][issue-link]
  ·
  [Open a discussion][discussions-link]
  ·
  [Discord][discord-link]
  ·
  [Blog][website-blog-link]

  [![Build][build-badge]][build-link]
  [![License][license-badge]][license-link]
  <br>
  [![Release][release-badge]][release-link]
  [![Commits][commits-badge]][commits-link]
  <br>
  [![Website][website-badge]][website-link]
  [![Fishtest][fishtest-badge]][fishtest-link]
  [![Discord][discord-badge]][discord-link]

</div>

## Overview

[Stockfish][website-link] is a **free and strong UCI chess engine** derived from
Glaurung 2.1 that analyzes chess positions and computes the optimal moves.

Stockfish **does not include a graphical user interface** (GUI) that is required
to display a chessboard and to make it easy to input moves. These GUIs are
developed independently from Stockfish and are available online. **Read the
documentation for your GUI** of choice for information about how to use
Stockfish with it.

See also the Stockfish [documentation][wiki-usage-link] for further usage help.

## Reset mobility

This is mobFish, Stockfish which can also play for reset mobility. The program is
called `mobFish`. [mobLa](https://github.com/windfishballad/mobLa) is the
same for Leela.

This fork can play for reset mobility, invented by Aloril of the TCEC: if there
is no mate, leave the opponent with as few legal moves as possible. See
[R-Mobility][rmob-link] on the TCEC wiki. The generated tablebases can be browsed
and downloaded at [rmob.ai][rmobai-link].

### How to ask for it

**Say it twice: in `ucinewgame` for the game, and in each `go` command.** Without
`rmob` or `komi`, the engine plays normal chess like Stockfish, and all the draws
are worth 0:

| New game | Each move | The engine plays for |
|---|---|---|
| `ucinewgame` | `go wtime 60000 btime 60000` | normal chess |
| `ucinewgame rmob` | `go wtime 60000 btime 60000 rmob` | the best reset mobility, whatever it is |
| `ucinewgame komi 3.75` | `go wtime 60000 btime 60000 komi 3.75` | the [komi](#komi), `rmob` is not needed |

- **`ucinewgame` prepares the engine for this game:** it clears what was learnt in
  the one before. Send `isready` after it and wait for `readyok`, so that this
  doesn't take time from the clock.
- **`go` has the last word.** If it is for another game than `ucinewgame`, the
  engine changes to it, but the preparation is then done on the clock. So GUIs which
  only send a plain `ucinewgame` still work.

For instance, to analyse an endgame for reset mobility:

    setoption name RmobPath value /tb/rmob:/tb/dto:/tb/xtra
    ucinewgame rmob
    position fen 8/2p5/3p4/KP5r/1R3p1k/8/4P1P1/8 w - - 0 1
    go infinite rmob

- **Setting `RmobPath` is not enough:** it only loads the tablebases. With a plain
  `go` they are not used.
- In `go`, `rmob` and `komi` work with all the other parameters, in any order, but
  before `searchmoves`. They count for this `go` only: send them each time.
- Send the game with `position ... moves ...`, as usual: the engine finds from the
  moves which reset mobility was already obtained.
- **From a GUI:** [this version of Cute Chess][cutechess-link] adds them by itself in
  its reset mobility games. Other GUIs send a plain `ucinewgame` and `go`, so they
  get normal chess.

### Options

The tablebases made by [rmobTB][rmobtb-link] are not required, but the engine plays
reset mobility much better with them.

| UCI option | Default | Meaning |
|---|---|---|
| `RmobPath` | | Folders of the `.rmob`, `.dto` and `.xtra` files, separated by `:` |
| `RmobProbeDepth` | 1 | Minimum depth to probe the largest tablebases in the search |
| `RmobProbeLimit` | 6 | Largest number of pieces to probe, 0 to play without the tablebases |

- If the tablebases cover the position, the best move is played at once.
  Otherwise they are probed during the search. The `info` lines count these
  probes in `rmobtbhits`.
- Syzygy tablebases can be used at the same time. Their draws are searched
  further, as they are not all equal.
- There is no 50-move rule in the positions covered by the tablebases.

### Komi

With a komi, White has to get a better reset mobility than the komi, otherwise
Black wins. It is given with `ucinewgame` and with each `go` command:

    ucinewgame komi 3.75
    go wtime 60000 btime 60000 winc 1000 binc 1000 komi 3.75

- With `komi 3.75`, White wins with G3.5 or lower, and there is no draw. With
  `komi 3.5`, White wins with G3 or lower, and draws with exactly G3.5.
- With a negative komi the sides are swapped: with `komi -3.75`, Black wins with
  G3.5 or lower, otherwise White wins.
- With `komi 0.25` only a mate wins for White, and all the draws are won by
  Black. With `komi -0.25` it is the opposite. Syzygy draws are then wins and
  losses.
- It has to be a multiple of 0.25, between -64 and 64. `komi 0` is the same as
  `rmob`: there is none.
- Games won or lost by the komi are scored like mates: the distance is only
  exact if the tablebases cover the position.

### Training data for reset mobility

The `datagen` command plays games against itself with one thread, and adds them to a text file:

```
setoption name RmobPath value /tables/rMob
datagen games 1000 nodes 5000 seed 1 file games1.txt
```

| Argument | Default | |
|---|---|---|
| `games`, `nodes` | 100, 5000 | Number of games, and nodes for each move |
| `seed` | 1 | Has to be different for each process |
| `book` | | File of openings, FEN or EPD. The starting position without it |
| `random` | 8 | Random moves after the opening, or one more |
| `frc`, `dfrc` | 0 | Percentages of the games from a random Chess960 position, the same or a different one for each side |
| `first` | | Plays the openings of the book once each and in order, from this one (1 is the first), without random moves |
| `maxstart` | 300 | Largest evaluation at the start, in internal units |
| `winscore` | 3000 | Evaluation of a won game, if it lasts for 6 plies |

The games end as soon as they reach the tablebases. The format is described in `src/rmob/datagen.cpp`. To use all the
processors, start one process for each of them, with `NumaPolicy` set to `none` and a small `Hash`.

`tools/rmob_binpack.cpp` turns these games into a binpack for [nnue-pytorch][nnue-pytorch-link].

### Tuning the values of the reset mobility scores

Without a komi, a reset mobility score is worth the evaluation for which the win rate model expects the same result.
`tools/rmob_tune.py` finds better values, given as four percentages of these (see `ValueParams` in `src/rmob/rmob.h`):

```
tools/rmob_tune.py fit games*.txt
tools/rmob_tune.py spsa --tables /tables/rMob --pairs 500000 --start 100 100 100 0
tools/rmob_tune.py match --tables /tables/rMob --pairs 200000 --a 110 90 95 10 --b 100 100 100 0
```

* `fit` compares the evaluations of the games of `datagen` with their results, which gives a good start for `spsa`.
* `spsa` plays pairs of games between values which are slightly different. It can be stopped and continued.
* `match` checks the values found, with other games.

To use new values, change the defaults of `ValueParams`, and give them to `rmob_binpack` with `-v`.

### Which score to expect for an advantage

`tools/rmob_model.py` is the equivalent of the win rate model for reset mobility. For each score, it gives the probability
to get at least this score, according to the evaluation of the opening, and also of any position and its material:

```
tools/rmob_model.py openings balanced.epd unbalanced.epd --count 200000 -o openings.epd
tools/rmob_model.py play openings.epd --tables /tables/rMob -o games
tools/rmob_model.py fit openings.epd games --json model.json
```

The openings need a wide range of evaluations, so a balanced book is not enough. The model depends on the strength of the
games (`--nodes`).

## Files

This distribution of Stockfish consists of the following files:

  * [README.md][readme-link], the file you are currently reading.

  * [Copying.txt][license-link], a text file containing the GNU General Public
    License version 3.

  * [AUTHORS][authors-link], a text file with the list of authors for the project.

  * [src][src-link], a subdirectory containing the full source code, including a
    Makefile that can be used to compile Stockfish on Unix-like systems.

  * a file with the .nnue extension, storing the neural network for the NNUE
    evaluation. Binary distributions will have this file embedded.

## Contributing

__See [Contributing Guide](CONTRIBUTING.md).__

### Donating hardware

Improving Stockfish requires a massive amount of testing. You can donate your
hardware resources by installing the [Fishtest Worker][worker-link] and viewing
the current tests on [Fishtest][fishtest-link].

### Improving the code

In the [chessprogramming wiki][programming-link], many techniques used in
Stockfish are explained with a lot of background information.
The [section on Stockfish][programmingsf-link] describes many features
and techniques used by Stockfish. However, it is generic rather than
focused on Stockfish's precise implementation.

The engine testing is done on [Fishtest][fishtest-link].
If you want to help improve Stockfish, please read this [guideline][guideline-link]
first, where the basics of Stockfish development are explained.

Discussions about Stockfish take place these days mainly in the Stockfish
[Discord server][discord-link]. This is also the best place to ask questions
about the codebase and how to improve it.

## Compiling Stockfish

Stockfish has support for 32 or 64-bit CPUs, certain hardware instructions,
big-endian machines such as Power PC, and other platforms.

On Unix-like systems, it should be easy to compile Stockfish directly from the
source code with the included Makefile in the folder `src`. In general, it is
recommended to run `make help` to see a list of make targets with corresponding
descriptions. An example suitable for most Intel and AMD chips:

```
cd src
make -j profile-build
```

Detailed compilation instructions for all platforms can be found in our
[documentation][wiki-compile-link]. Our wiki also has information about
the [UCI commands][wiki-uci-link] supported by Stockfish.

## Terms of use

Stockfish is free and distributed under the
[**GNU General Public License version 3**][license-link] (GPL v3). Essentially,
this means you are free to do almost exactly what you want with the program,
including distributing it among your friends, making it available for download
from your website, selling it (either by itself or as part of some bigger
software package), or using it as the starting point for a software project of
your own.

The only real limitation is that whenever you distribute Stockfish in some way,
you MUST always include the license and the full source code (or a pointer to
where the source code can be found) to generate the exact binary you are
distributing. If you make any changes to the source code, these changes must
also be made available under GPL v3.

## Acknowledgements

Stockfish uses neural networks trained on [data provided by the Leela Chess Zero
project][lc0-data-link], which is made available under the [Open Database License][odbl-link] (ODbL).


[authors-link]:       https://github.com/official-stockfish/Stockfish/blob/master/AUTHORS
[build-link]:         https://github.com/official-stockfish/Stockfish/actions/workflows/stockfish.yml
[commits-link]:       https://github.com/official-stockfish/Stockfish/commits/master
[discord-link]:       https://discord.gg/GWDRS3kU6R
[issue-link]:         https://github.com/official-stockfish/Stockfish/issues/new?assignees=&labels=&template=BUG-REPORT.yml
[discussions-link]:   https://github.com/official-stockfish/Stockfish/discussions/new
[fishtest-link]:      https://tests.stockfishchess.org/tests
[guideline-link]:     https://github.com/official-stockfish/fishtest/wiki/Creating-my-first-test
[license-link]:       https://github.com/official-stockfish/Stockfish/blob/master/Copying.txt
[programming-link]:   https://www.chessprogramming.org/Main_Page
[programmingsf-link]: https://www.chessprogramming.org/Stockfish
[readme-link]:        https://github.com/official-stockfish/Stockfish/blob/master/README.md
[release-link]:       https://github.com/official-stockfish/Stockfish/releases/latest
[src-link]:           https://github.com/official-stockfish/Stockfish/tree/master/src
[stockfish128-logo]:  https://stockfishchess.org/images/logo/icon_128x128.png
[uci-link]:           https://backscattering.de/chess/uci/
[website-link]:       https://stockfishchess.org
[website-blog-link]:  https://stockfishchess.org/blog/
[wiki-link]:          https://github.com/official-stockfish/Stockfish/wiki
[wiki-compile-link]:  https://github.com/official-stockfish/Stockfish/wiki/Compiling-from-source
[wiki-uci-link]:      https://github.com/official-stockfish/Stockfish/wiki/UCI-&-Commands
[wiki-usage-link]:    https://github.com/official-stockfish/Stockfish/wiki/Download-and-usage
[worker-link]:        https://github.com/official-stockfish/fishtest/wiki/Running-the-worker
[lc0-data-link]:      https://storage.lczero.org/files/training_data
[odbl-link]:          https://opendatacommons.org/licenses/odbl/odbl-10.txt

[build-badge]:        https://img.shields.io/github/actions/workflow/status/official-stockfish/Stockfish/stockfish.yml?branch=master&style=for-the-badge&label=stockfish&logo=github
[commits-badge]:      https://img.shields.io/github/commits-since/official-stockfish/Stockfish/latest?style=for-the-badge
[discord-badge]:      https://img.shields.io/discord/435943710472011776?style=for-the-badge&label=discord&logo=Discord
[fishtest-badge]:     https://img.shields.io/website?style=for-the-badge&down_color=red&down_message=Offline&label=Fishtest&up_color=success&up_message=Online&url=https%3A%2F%2Ftests.stockfishchess.org%2Ftests%2Ffinished
[license-badge]:      https://img.shields.io/github/license/official-stockfish/Stockfish?style=for-the-badge&label=license&color=success
[release-badge]:      https://img.shields.io/github/v/release/official-stockfish/Stockfish?style=for-the-badge&label=official%20release
[website-badge]:      https://img.shields.io/website?style=for-the-badge&down_color=red&down_message=Offline&label=website&up_color=success&up_message=Online&url=https%3A%2F%2Fstockfishchess.org
[nnue-pytorch-link]: https://github.com/official-stockfish/nnue-pytorch
[rmob-link]:         https://wiki.chessdom.org/R-Mobility
[cutechess-link]:    https://github.com/windfishballad/tceccutechess
[rmobtb-link]:       https://github.com/windfishballad/rmobTB
[rmobai-link]:       https://rmob.ai
