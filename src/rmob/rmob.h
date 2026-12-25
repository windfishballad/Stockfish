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

struct Config {
    int   cardinality = 0;  // 0 if there are no reset mobility tablebases
    Depth probeDepth  = 0;

    // The root moves have been ranked with the tablebases: the first one is the best and there is nothing to search
    bool        rootSolved = false;
    std::string rootInfo;
};

// Largest number of pieces of the tablebases found
extern int MaxCardinality;

// Largest number of pieces of the tablebases used by the current search, 0 without them. Reset mobility only changes
// the search if it is not 0. The 50-move rule does not apply to positions with this number of pieces or less.
extern int ActiveCardinality;

void   init(const std::string& paths);
Config config(const OptionsMap& options);  // also sets ActiveCardinality

// Score of a position just after a capture or a pawn move. Returns false if there is no table for it.
bool probe(const Position& pos, int& score);

// The accrual is the best reset mobility secured since the last capture or pawn move, on the same scale as
// scores and from the point of view of the side to move: negative if it has conceded it, 0 if there is none.

// Accrual including what the side to move concedes in this position
int accrual_with_own_mobility(const Position& pos, int accrual);

// Positions keep track of the accrual during the search, but only up to this number of legal moves: G1, G1.5, G2 and G2.5.
// It is 0 if neither side has conceded that much, even if there is a lesser one.
constexpr int TRACKED_MOBILITY = 2;

// Same as accrual_with_own_mobility, given the number of legal moves
constexpr int add_mobility(int accrual, int count, bool inCheck) {
    const int conceded = SCORE_MATE - 2 * count - !inCheck;
    return conceded > (accrual < 0 ? -accrual : accrual) ? -conceded : accrual;
}

// Plays a move and returns the accrual for the other side
int do_move(Position& pos, Move move, int accrual);

// Ranks the root moves by score, then distance, and sets their scores. Returns false, without changing them, if any
// move can't be probed.
bool rank_root_moves(Position& pos, Search::RootMoves& rootMoves, int accrual, std::string& info);

// The evaluation for which the win rate model expects the same result as a reset mobility score, given
// the material on the board. It is only meant for scores which are not mates.
Value to_value(int score, const Position& pos);

// Value of a repetition or of a draw by the 50-move rule: the best reset mobility secured so far, if it is tracked
inline Value draw_value(int trackedAccrual, const Position& pos) {
    return trackedAccrual && ActiveCardinality ? to_value(trackedAccrual, pos) : VALUE_DRAW;
}

// A drawn position can't be worth more than a stalemate
inline Value max_draw_value(const Position& pos) { return to_value(SCORE_STALEMATE, pos); }

// Value of a stalemate for the side which has no legal move
inline Value stalemated_value(const Position& pos) {
    return ActiveCardinality ? -max_draw_value(pos) : VALUE_DRAW;
}

// For instance G1.5, or -G0.5 if it is conceded by the side to move
std::string to_string(int score);

}  // namespace Stockfish::Rmob

#endif  // #ifndef RMOB_H_INCLUDED
