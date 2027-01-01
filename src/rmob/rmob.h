/*
  Stockfish, a UCI chess playing engine derived from Glaurung 2.1
  Copyright (C) 2004-2026 The Stockfish developers (see AUTHORS file)

  Stockfish is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  Stockfish is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/

#ifndef RMOB_H_INCLUDED
#define RMOB_H_INCLUDED

#include <array>
#include <string>
#include <vector>

#include "../types.h"

namespace Stockfish {
class Position;
class OptionsMap;
class Move;

namespace Search {
struct RootMove;
using RootMoves = std::vector<RootMove>;
}
}

// Reset mobility scores and tablebases.
//
// A reset mobility score s is from the point of view of the side to move: +-127 is a mate, +-126 a stalemate,
// and more generally G = (127 - |s|) / 2, secured by the side to move if s > 0. A result of G is worth
// 0.5 + 0.5 * 2^(-2G) for the side which has secured it: 1 for a mate, 0.75 for a stalemate, 0.625 for G1...
namespace Stockfish::Rmob {

constexpr int SCORE_MATE      = 127;
constexpr int SCORE_STALEMATE = 126;

// What a game is played for, as announced by ucinewgame and asked by each go command
struct Game {
    bool active = false;  // reset mobility, otherwise all the draws are equal
    int  komi   = 0;      // in quarters of G, 0 if there is none

    bool operator!=(const Game& g) const { return active != g.active || komi != g.komi; }
};

struct Config {
    int   cardinality = 0;  // 0 if there are no reset mobility tablebases to use
    Depth probeDepth  = 0;

    // The root moves have been ranked with the tablebases: the first one is the best and there is nothing to search
    bool        rootSolved = false;
    std::string rootInfo;
};

// Largest number of pieces of the tablebases found
extern int MaxCardinality;

// The current search plays for reset mobility, with or without tablebases: it was asked by "rmob" or "komi" in the go
// command. Otherwise the tablebases are not used, and the search is the one of normal chess.
extern bool Active;

// Largest number of pieces of the tablebases used by the current search, 0 without them. The 50-move rule does not apply
// to positions with this number of pieces or less.
extern int ActiveCardinality;

// With a komi, White wins if it has secured a better reset mobility than the komi, draws if it is equal, and loses
// otherwise. In quarters of G: G3.75 is 15, and never gives a draw. 0 if there is no komi. If it is negative Black has to
// secure better, and White wins otherwise.
extern int Komi;

// With this komi, or its opposite, only a mate is good enough: draws are all lost for the side which gives the komi
constexpr int KOMI_MATE_ONLY = 1;

// Separates the entries of the hash table made for normal chess, for reset mobility, and with different komis
extern Key KomiKey;

// Positions keep track of the accrual during the search, but only up to this number of legal moves. Without a komi these
// are G1 to G5.5, as the others are worth nearly nothing. With one, only those which don't lose for the side which gives
// it: none if the komi is less than G1.
constexpr int DEFAULT_TRACKED_MOBILITY = 5;
extern int    TrackedMobility;

void   init(const std::string& paths);

// Reads a komi, for instance 3.75, G3.75 or -3.75, in quarters of G. Returns false if it isn't valid.
bool parse_komi(const std::string& text, int& komi);


// For a new search, with what the go command asks. Also sets Active, ActiveCardinality, Komi, KomiKey and TrackedMobility.
Config config(const OptionsMap& options, bool active, int komi);

// Score of a position just after a capture or a pawn move. Returns false if there is no table for it.
bool probe(const Position& pos, int& score);

// The accrual is the best reset mobility secured since the last capture or pawn move, on the same scale as
// scores and from the point of view of the side to move: negative if it has conceded it, 0 if there is none.

// Accrual including what the side to move concedes in this position
int accrual_with_own_mobility(const Position& pos, int accrual);

// Same as accrual_with_own_mobility, given the number of legal moves
constexpr int add_mobility(int accrual, int count, bool inCheck) {
    const int conceded = SCORE_MATE - 2 * count - !inCheck;
    return conceded > (accrual < 0 ? -accrual : accrual) ? -conceded : accrual;
}

// Same, but 0 if it is not tracked. For the root position, which is set before the komi is known.
int tracked_accrual(const Position& pos, int accrual);

// Plays a move and returns the accrual for the other side
int do_move(Position& pos, Move move, int accrual);

// Ranks the root moves by score, then distance, and sets their scores. Returns false, without changing them, if any
// move can't be probed.
bool rank_root_moves(Position& pos, Search::RootMoves& rootMoves, int accrual, std::string& info);

// The evaluation for which the win rate model expects the same result as a reset mobility score, given
// the material on the board. It is only meant for scores which are not mates.
Value to_value(int score, const Position& pos);

// What these evaluations are, in percent of the ones of the win rate model. Found by tuning, see tools/rmob_tune.py
struct ValueParams {
    double stalemate = 100;  // for G0.5
    double g1        = 100;  // for G1 and the following ones
    double decay     = 100;  // the ones after G1 are multiplied by this for each half point of G
    double material  = 0;    // added with the largest material count, in proportion for the others. None in endgames
};

// The win rate model is constant below and above these material counts, so this covers all the possible ones
constexpr int MIN_MATERIAL = 17;
constexpr int MAX_MATERIAL = 78;

using ValueTable = std::array<std::array<i16, SCORE_MATE>, MAX_MATERIAL - MIN_MATERIAL + 1>;

ValueTable make_value_table(const ValueParams& params);

// Changes the evaluations used by to_value, or restores the default ones with nullptr. Not during a search.
void set_values(const ValueTable* table);

// With a komi, result of a reset mobility score for the side to move: 1 for a win, 0 for a draw, -1 for a loss
int komi_result(int score, const Position& pos);

// Value of a repetition or of a draw by the 50-move rule: the best reset mobility secured so far, if it is tracked.
// With a komi it is won or lost like a mate, unless the accrual is equal to the komi. The distance to the end of the game
// is not known, so these are tablebase wins and losses. If the accrual is not tracked, the side which gives
// the komi loses.
inline Value draw_value(int trackedAccrual, const Position& pos, int ply) {
    if (!Active)
        return VALUE_DRAW;
    if (Komi)
        return komi_result(trackedAccrual, pos) * (VALUE_TB - ply);
    return trackedAccrual ? to_value(trackedAccrual, pos) : VALUE_DRAW;
}

// Value of a stalemate with the material for which it is worth the most
Value max_stalemate_value();

// A drawn position can't be worth more than a stalemate, which can come after captures or promotions, so whatever the
// material. With a komi it can be won or lost.
inline Value max_draw_value() { return Komi ? VALUE_MATE : max_stalemate_value(); }

// Value of a stalemate for the side which has no legal move. With a komi it is worth a mate.
inline Value stalemated_value(const Position& pos, int ply) {
    if (!Active)
        return VALUE_DRAW;
    if (Komi)
        return komi_result(-SCORE_STALEMATE, pos) * mate_in(ply);
    return to_value(-SCORE_STALEMATE, pos);
}

// For instance G1.5, or -G0.5 if it is conceded by the side to move
std::string to_string(int score);

}  // namespace Stockfish::Rmob

#endif  // #ifndef RMOB_H_INCLUDED
