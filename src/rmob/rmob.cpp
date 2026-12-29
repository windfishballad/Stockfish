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

#include "rmob.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>

#include "../movegen.h"
#include "../position.h"
#include "../search.h"
#include "../uci.h"
#include "../ucioption.h"
#include "rmobprobe.h"

namespace Stockfish::Rmob {

int  MaxCardinality;
bool Active;
int  ActiveCardinality;
int  Komi;
Key KomiKey;
int TrackedMobility = DEFAULT_TRACKED_MOBILITY;

// With W and L the win and loss rates of the model, the expected result is 0.5 + 0.5 * (W - L).
// So we need the evaluation for which W - L = 2^(-2G) = 2^(|score| - 127).
ValueTable make_value_table(const ValueParams& params) {

    ValueTable table{};

    for (int material = MIN_MATERIAL; material <= MAX_MATERIAL; ++material)
    {
        const auto [a, b] = win_rate_params(material);
        const double phase =
          1 + params.material / 100 * (material - MIN_MATERIAL) / (MAX_MATERIAL - MIN_MATERIAL);

        double previous = VALUE_TB_WIN_IN_MAX_PLY - 1;

        for (int score = SCORE_STALEMATE; score > 0; --score)
        {
            const double target = std::exp2(score - SCORE_MATE);
            double       low = 0, high = VALUE_TB_WIN_IN_MAX_PLY - 1;

            for (int i = 0; i < 60; ++i)
            {
                const double v    = (low + high) / 2;
                const double win  = 1 / (1 + std::exp((a - v) / b));
                const double loss = 1 / (1 + std::exp((a + v) / b));
                (win - loss < target ? low : high) = v;
            }

            const double percent = score == SCORE_STALEMATE
                                   ? params.stalemate
                                   : params.g1 * std::pow(params.decay / 100, SCORE_STALEMATE - 1 - score);

            // A better score is never worth less
            previous = std::clamp(low * percent / 100 * phase, 0.0, previous);

            table[material - MIN_MATERIAL][score] = i16(std::lround(previous));
        }
    }

    return table;
}

namespace {

Value max_stalemate(const ValueTable& table) {

    int best = 0;
    for (const auto& values : table)
        best = std::max(best, int(values[SCORE_STALEMATE]));
    return best;
}

const ValueTable  DefaultValues     = make_value_table({});
const ValueTable* Values            = &DefaultValues;
Value             MaxStalemateValue = max_stalemate(DefaultValues);

RmobPosition to_rmob(const Position& pos) {

    RmobPosition p;

    p.white         = pos.pieces(WHITE);
    p.black         = pos.pieces(BLACK);
    p.kings         = pos.pieces(KING);
    p.queens        = pos.pieces(QUEEN);
    p.rooks         = pos.pieces(ROOK);
    p.bishops       = pos.pieces(BISHOP);
    p.knights       = pos.pieces(KNIGHT);
    p.pawns         = pos.pieces(PAWN);
    p.black_to_play = pos.side_to_move() == BLACK;
    p.ep_square     = pos.ep_square() == SQ_NONE ? 0 : int(pos.ep_square());
    p.castling      = pos.can_castle(ANY_CASTLING);

    return p;
}

struct Outcome {
    int score;
    int dto;  // distance to the outcome, in moves of the side which benefits from it
};

// Everything is from the point of view of the side which has to choose. If nobody makes progress the accrual stands, so
// with equal scores the side which gets more than the accrual wants the shortest distance, and the other the longest.
bool is_better(const Outcome& a, const Outcome& b, int accrual) {
    if (a.score != b.score)
        return a.score > b.score;
    if (a.score == accrual)
        return false;
    return a.score > accrual ? a.dto < b.dto : a.dto > b.dto;
}

Value to_root_value(const Outcome& o, const Position& pos) {

    const bool isMate = std::abs(o.score) == SCORE_MATE;

    if (!isMate && !Komi)
        return to_value(o.score, pos);

    // With a komi, the distance is the one to the objective, which can already be reached
    const int result = isMate ? (o.score > 0 ? 1 : -1) : komi_result(o.score, pos);
    if (!result)
        return VALUE_DRAW;

    // The distance to a mate is exact, but it can be too long to be a mate score
    const int   plies = result > 0 ? std::max(2 * o.dto - 1, 1) : std::max(2 * o.dto, 2);
    const Value value = plies < MAX_PLY ? VALUE_MATE - plies : VALUE_TB_WIN_IN_MAX_PLY;
    return result * value;
}

}  // namespace


void init(const std::string& paths) {
    rmob_free();
    MaxCardinality = paths.empty() || paths == "<empty>" ? 0 : rmob_init(paths.c_str());
}

bool parse_komi(const std::string& text, int& komi) {

    const bool   negative = !text.empty() && text[0] == '-';
    const char*  begin    = text.c_str() + negative;
    char*        end;

    begin += *begin == 'G' || *begin == 'g';
    const double g = std::strtod(begin, &end);

    // The negated condition also rejects NaN
    if (*begin == '-' || end == begin || *end || !(g >= 0 && g < 64) || 4 * g != std::floor(4 * g))
        return false;

    komi = negative ? -int(4 * g) : int(4 * g);
    return true;
}

Config config(const OptionsMap& options, bool active, int komi) {
    Config config;
    config.cardinality = active ? std::min(int(options["RmobProbeLimit"]), MaxCardinality) : 0;
    config.probeDepth  = Depth(int(options["RmobProbeDepth"]));
    Active             = active;
    ActiveCardinality  = config.cardinality;

    Komi            = active ? komi : 0;
    KomiKey         = active ? make_key(2000 + Komi) : 0;
    TrackedMobility = Komi ? std::abs(Komi) / 4 : DEFAULT_TRACKED_MOBILITY;

    return config;
}

bool probe(const Position& pos, int& score) {
    const RmobPosition p = to_rmob(pos);
    return rmob_probe(&p, &score);
}

int accrual_with_own_mobility(const Position& pos, int accrual) {

    // As in the tablebases, en passant captures are not counted
    int count = 0;
    for (const auto& m : MoveList<ALL>(pos))
        count += m.type_of() != EN_PASSANT;

    if (!count || count >= 64)
        return accrual;

    return add_mobility(accrual, count, pos.checkers());
}

int tracked_accrual(const Position& pos, int accrual) {
    accrual = accrual_with_own_mobility(pos, accrual);
    return (SCORE_MATE - std::abs(accrual)) / 2 <= TrackedMobility ? accrual : 0;
}

int do_move(Position& pos, Move move, int accrual) {
    accrual = accrual_with_own_mobility(pos, accrual);
    pos.do_move(move);
    return pos.rule50_count() ? -accrual : 0;
}

bool rank_root_moves(Position& pos, Search::RootMoves& rootMoves, int accrual, std::string& info) {

    if (rootMoves.empty())
        return false;

    accrual = accrual_with_own_mobility(pos, accrual);

    std::vector<std::pair<Outcome, Search::RootMove>> ranked;

    for (const auto& rm : rootMoves)
    {
        Outcome o;

        pos.do_move(rm.pv[0]);
        const RmobPosition p = to_rmob(pos);
        const bool found = rmob_probe_seasoned(&p, pos.rule50_count() ? -accrual : 0, &o.score, &o.dto);
        pos.undo_move(rm.pv[0]);

        if (!found)
            return false;

        o.score = -o.score;
        o.dto   = o.score == accrual ? 0 : o.dto + (o.score > 0);
        ranked.emplace_back(o, rm);
    }

    std::stable_sort(ranked.begin(), ranked.end(), [accrual](const auto& a, const auto& b) {
        return is_better(a.first, b.first, accrual);
    });

    rootMoves.clear();
    for (auto& [o, rm] : ranked)
    {
        rm.score = rm.previousScore = rm.averageScore = rm.uciScore = to_root_value(o, pos);
        rm.selDepth                                                 = 1;
        rootMoves.push_back(rm);
    }

    info = "rmob " + to_string(ranked[0].first.score) + " in " + std::to_string(ranked[0].first.dto)
         + " accrual " + (accrual ? to_string(accrual) : "none");
    if (Komi)
    {
        const int result = komi_result(ranked[0].first.score, pos);
        info += std::string(" komi ") + (result > 0 ? "win" : result < 0 ? "loss" : "draw");
    }
    return true;
}

int komi_result(int score, const Position& pos) {

    // The side which gives the komi has to secure better. It is White if the komi is positive.
    const int  komi    = std::abs(Komi);
    const bool gives   = pos.side_to_move() == (Komi > 0 ? WHITE : BLACK);
    const int  secured = gives ? score : -score;

    // In quarters of G. If this side has not secured anything, it loses.
    const int g      = secured > 0 ? 2 * (SCORE_MATE - secured) : komi + 1;
    const int result = (g < komi) - (g > komi);
    return gives ? result : -result;
}

void set_values(const ValueTable* table) {
    Values            = table ? table : &DefaultValues;
    MaxStalemateValue = max_stalemate(*Values);
}

Value max_stalemate_value() { return MaxStalemateValue; }

Value to_value(int score, const Position& pos) {

    const int material = std::clamp(material_count(pos), MIN_MATERIAL, MAX_MATERIAL);
    const int value    = (*Values)[material - MIN_MATERIAL][std::min(std::abs(score), SCORE_STALEMATE)];

    return score > 0 ? value : -value;
}

std::string to_string(int score) {

    if (!score)
        return "draw";

    const int twiceG = SCORE_MATE - std::abs(score);
    return std::string(score < 0 ? "-G" : "G") + std::to_string(twiceG / 2) + (twiceG % 2 ? ".5" : "");
}

}  // namespace Stockfish::Rmob
