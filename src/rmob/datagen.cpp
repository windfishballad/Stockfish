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

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <istream>
#include <sstream>
#include <string>
#include <vector>

#include "../engine.h"
#include "../movegen.h"
#include "../position.h"
#include "../uci.h"
#include "rmob.h"

// Self-play games to train the evaluation for reset mobility. They are written as text, one game for each line:
//
//     FEN|result|end|move:score:mobility move:score:mobility ...|mobility
//
// - castling is written as the king taking its rook if the game started from a Chess960 position
// - result is a reset mobility score (see rmob.h) from White's point of view
// - end tells how it was reached: M mate, S stalemate, T tablebase, W won according to the search,
//   R repetition, F 50-move rule, L too long
// - score is the one of the search, in internal units and for the side to move
// - mobility is what the side to move concedes: twice its number of legal moves without en passant, plus 1 if it isn't in
//   check. The last one is for the final position.
namespace Stockfish {

namespace {

struct Settings {
    u64         games       = 100;
    u64         nodes       = 5000;
    int         randomPlies = 8;     // random legal moves at the beginning, after the opening
    int         maxStart    = 300;   // games which start with a larger evaluation are not played, in internal units
    int         winScore    = 3000;  // evaluation of a won game, if it lasts for WIN_PLIES
    int         maxPlies    = 1000;
    u64         seed        = 1;
    std::string file        = "games.txt";
    int         frc         = 0;  // percentage of the games which start from a Chess960 position
    int         dfrc        = 0;  // same, with a different one for each side
    std::string book;  // openings, one FEN or EPD for each line. The starting position if empty
};

constexpr int  WIN_PLIES = 6;
constexpr auto START_FEN = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1";

int conceded(const Position& pos) {
    int count = 0;
    for (const auto& m : MoveList<ALL>(pos))
        count += m.type_of() != EN_PASSANT;
    return 2 * count + !pos.checkers();
}

// Pieces of the first rank of a random Chess960 position
std::string random_rank(PRNG& rng) {
    std::string rank(8, ' ');

    const auto place = [&](char piece, int n) {  // on the nth free square
        for (char& c : rank)
            if (c == ' ' && n-- == 0)
            {
                c = piece;
                break;
            }
    };

    rank[2 * (rng.rand<u64>() % 4)]     = 'B';
    rank[2 * (rng.rand<u64>() % 4) + 1] = 'B';
    place('Q', rng.rand<u64>() % 6);
    place('N', rng.rand<u64>() % 5);
    place('N', rng.rand<u64>() % 4);
    place('R', 0);
    place('K', 0);
    place('R', 0);
    return rank;
}

std::string random_frc(PRNG& rng, bool isDouble) {
    const std::string white = random_rank(rng);
    std::string       black = isDouble ? random_rank(rng) : white, castling;

    // Files of the rooks
    for (const std::string& rank : {white, black})
        for (int file : {int(rank.rfind('R')), int(rank.find('R'))})
            castling += char((castling.size() < 2 ? 'A' : 'a') + file);

    std::transform(black.begin(), black.end(), black.begin(), [](char c) { return char(c - 'A' + 'a'); });
    return black + "/pppppppp/8/8/8/8/PPPPPPPP/" + white + " w " + castling + " - 0 1";
}

// Openings to choose from. Only the position is read, so FEN and EPD files are both accepted.
std::vector<std::string> read_book(const std::string& name) {
    std::vector<std::string> openings;
    std::ifstream            in(name);
    std::string              line;

    while (std::getline(in, line))
    {
        std::istringstream fields(line);
        std::string        board, side, castling, ep;
        if (fields >> board >> side >> castling >> ep)
        {
            const std::string fen = board + " " + side + " " + castling + " " + ep + " 0 1";
            if (Position pos; !pos.set(fen, false).has_value())
                openings.push_back(fen);
        }
    }
    return openings;
}

}  // namespace

// datagen [book FILE] [frc %] [dfrc %] [games N] [nodes N] [random PLIES] [maxstart V] [winscore V] [maxplies N] [seed N] [file NAME]
void Engine::datagen(std::istream& is) {

    Settings    s;
    std::string token;

    while (is >> token)
    {
        if (token == "games")
            is >> s.games;
        else if (token == "nodes")
            is >> s.nodes;
        else if (token == "random")
            is >> s.randomPlies;
        else if (token == "maxstart")
            is >> s.maxStart;
        else if (token == "winscore")
            is >> s.winScore;
        else if (token == "maxplies")
            is >> s.maxPlies;
        else if (token == "seed")
            is >> s.seed;
        else if (token == "file")
            is >> s.file;
        else if (token == "frc")
            is >> s.frc;
        else if (token == "dfrc")
            is >> s.dfrc;
        else if (token == "book")
            is >> s.book;
        else
            is.setstate(std::ios::failbit);

        if (!is)
        {
            sync_cout << "info string datagen: invalid argument " << token << sync_endl;
            return;
        }
    }

    wait_for_search_finished();
    verify_network();

    const int cardinality = Rmob::config(options, true, 0).cardinality;
    if (!cardinality)
    {
        sync_cout << "info string datagen: set RmobPath first" << sync_endl;
        return;
    }

    std::vector<std::string> openings;
    if (s.book.empty())
        openings.push_back(START_FEN);
    else if ((openings = read_book(s.book)).empty())
    {
        sync_cout << "info string datagen: no opening found in " << s.book << sync_endl;
        return;
    }

    std::ofstream out(s.file, std::ios::app);
    if (!out)
    {
        sync_cout << "info string datagen: can't write to " << s.file << sync_endl;
        return;
    }

    // The search is silent
    updateContext.onUpdateNoMoves = [](const auto&) {};
    updateContext.onUpdateFull    = [](const auto&) {};
    updateContext.onIter          = [](const auto&) {};
    updateContext.onBestmove      = [](const auto&, const auto&) {};

    // Seeds which follow each other must give unrelated games
    PRNG rng(make_key(s.seed) | 1);
    for (int i = 0; i < 16; ++i)
        rng.rand<u64>();

    Search::LimitsType limits;
    limits.nodes = s.nodes;
    limits.rmob  = true;  // otherwise it would play normal chess

    u64 played = 0, positions = 0;

    while (played < s.games)
    {
        const int  percent = int(rng.rand<u64>() % 100);
        const bool isFrc   = percent < s.frc + s.dfrc;

        pos.set(isFrc ? random_frc(rng, percent >= s.frc) : openings[rng.rand<u64>() % openings.size()],
                isFrc);
        rmobAccrual = 0;

        // One more random move in half of the games, so that both sides start as often
        const int randomPlies = s.randomPlies + int(rng.rand<u64>() >> 63);
        bool      valid       = true;

        for (int i = 0; valid && i < randomPlies; ++i)
        {
            const MoveList<ALL> moves(pos);
            if ((valid = moves.size() > 0))
                rmobAccrual =
                  Rmob::do_move(pos, *(moves.begin() + rng.rand<u64>() % moves.size()), rmobAccrual);
        }

        if (!valid || !MoveList<ALL>(pos).size())
            continue;

        // The accrual of the random moves is forgotten
        pos.set(pos.fen(), isFrc);
        rmobAccrual = 0;

        tt.clear(threads);
        threads.clear();
        dirty = true;

        const std::string startFen = pos.fen();
        std::string       record;
        int               result = 0, winning = 0, plies = 0;
        char              end = 0;

        while (!end)
        {
            const int  us    = pos.side_to_move() == WHITE ? 1 : -1;
            const bool empty = !MoveList<ALL>(pos).size();

            if (empty)
            {
                end    = pos.checkers() ? 'M' : 'S';
                result = -us * (pos.checkers() ? Rmob::SCORE_MATE : Rmob::SCORE_STALEMATE);
                break;
            }

            // Threefold repetitions only, as nothing was searched before this position
            if (pos.is_draw(0) || plies >= s.maxPlies)
            {
                end    = plies >= s.maxPlies ? 'L' : pos.rule50_count() > 99 ? 'F' : 'R';
                result = us * Rmob::accrual_with_own_mobility(pos, rmobAccrual);
                break;
            }

            threads.start_thinking(options, pos, limits, rmobAccrual);
            wait_for_search_finished();

            const Search::RootMove& best  = threads.main_root_move();
            const Move              move  = best.pv[0];
            const Value             score = best.score;

            if (!plies && std::abs(score) > s.maxStart)
                break;

            record += (plies ? " " : "") + UCIEngine::move(move, isFrc) + ":" + std::to_string(score)
                    + ":" + std::to_string(conceded(pos));

            // Mates and tablebase wins are proven. Otherwise both sides have to agree for some time.
            const int sign = us * (score > 0 ? 1 : -1);
            winning        = std::abs(score) < s.winScore ? 0 : winning * sign > 0 ? winning + sign : sign;

            rmobAccrual = Rmob::do_move(pos, move, rmobAccrual);
            ++plies;

            if (is_decisive(score) || std::abs(winning) >= WIN_PLIES)
            {
                end    = 'W';
                result = sign * Rmob::SCORE_MATE;
            }
            else if (int tb; !pos.rule50_count() && pos.count<ALL_PIECES>() <= cardinality
                             && !pos.can_castle(ANY_CASTLING) && Rmob::probe(pos, tb))
            {
                end    = 'T';
                result = -us * tb;
            }
        }

        if (!end)
            continue;

        out << startFen << '|' << result << '|' << end << '|' << record << '|' << conceded(pos)
            << std::endl;
        ++played;
        positions += plies;
    }

    sync_cout << "info string datagen: " << played << " games, " << positions << " positions"
              << sync_endl;
}

}  // namespace Stockfish
