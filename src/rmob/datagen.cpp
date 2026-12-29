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
#include <functional>
#include <iostream>
#include <istream>
#include <memory>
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
    u64         first       = 0;  // if not 0, plays the openings of the book once each, from this one (1 for the first)
    std::string file        = "games.txt";
    int         frc         = 0;  // percentage of the games which start from a Chess960 position
    int         dfrc        = 0;  // same, with a different one for each side
    std::string book;  // openings, one FEN or EPD for each line. The starting position if empty

    // Only for rmobmatch
    u64               pairs = 10;
    Rmob::ValueParams a, b;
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

// Returns false and tells why if they are not valid
bool read_settings(std::istream& is, const std::string& command, bool isMatch, Settings& s) {

    const auto readParams = [&](Rmob::ValueParams& p) {
        is >> p.stalemate >> p.g1 >> p.decay >> p.material;
        if (!(p.stalemate >= 0 && p.g1 >= 0 && p.decay >= 0 && p.material >= -100))
            is.setstate(std::ios::failbit);
    };

    for (std::string token; is >> token;)
    {
        if (token == "nodes")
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
        else if (token == "frc")
            is >> s.frc;
        else if (token == "dfrc")
            is >> s.dfrc;
        else if (token == "book")
            is >> s.book;
        else if (!isMatch && token == "games")
            is >> s.games;
        else if (!isMatch && token == "file")
            is >> s.file;
        else if (!isMatch && token == "first")
            is >> s.first;
        else if (isMatch && token == "pairs")
            is >> s.pairs;
        else if (isMatch && token == "a")
            readParams(s.a);
        else if (isMatch && token == "b")
            readParams(s.b);
        else
            is.setstate(std::ios::failbit);

        if (!is)
        {
            sync_cout << "info string " << command << ": invalid argument " << token << sync_endl;
            return false;
        }
    }
    return true;
}

// Seeds which follow each other must give unrelated games
PRNG make_rng(u64 seed) {
    PRNG rng(make_key(seed) | 1);
    for (int i = 0; i < 16; ++i)
        rng.rand<u64>();
    return rng;
}

// Sets a random opening. Returns false if the game ended before its end.
bool random_opening(Position& pos, PRNG& rng, const Settings& s, const std::vector<std::string>& openings) {

    const int  percent = int(rng.rand<u64>() % 100);
    const bool isFrc   = percent < s.frc + s.dfrc;

    pos.set(isFrc ? random_frc(rng, percent >= s.frc) : openings[rng.rand<u64>() % openings.size()], isFrc);

    // One more random move in half of the games, so that both sides start as often
    const int randomPlies = s.randomPlies + int(rng.rand<u64>() >> 63);

    for (int i = 0; i < randomPlies; ++i)
    {
        const MoveList<ALL> moves(pos);
        if (!moves.size())
            return false;
        pos.do_move(*(moves.begin() + rng.rand<u64>() % moves.size()));
    }

    return MoveList<ALL>(pos).size() > 0;
}

struct Game {
    std::string record;
    int         result = 0, plies = 0;
    char        end = 0;  // 0 if the game was not played, because one side is already too far ahead
};

// Plays a game from this position. The accrual of what was played before is forgotten.
Game play_game(Position&                                                pos,
               const Settings&                                          s,
               int                                                      cardinality,
               const std::function<Search::RootMove(Position&, int)>& search) {

    const bool isFrc = pos.is_chess960();
    pos.set(pos.fen(), isFrc);

    Game game;
    int  accrual = 0, winning = 0;

    while (!game.end)
    {
        const int  us    = pos.side_to_move() == WHITE ? 1 : -1;
        const bool empty = !MoveList<ALL>(pos).size();

        if (empty)
        {
            game.end    = pos.checkers() ? 'M' : 'S';
            game.result = -us * (pos.checkers() ? Rmob::SCORE_MATE : Rmob::SCORE_STALEMATE);
            break;
        }

        // Threefold repetitions only, as nothing was searched before this position
        if (pos.is_draw(0) || game.plies >= s.maxPlies)
        {
            game.end    = game.plies >= s.maxPlies ? 'L' : pos.rule50_count() > 99 ? 'F' : 'R';
            game.result = us * Rmob::accrual_with_own_mobility(pos, accrual);
            break;
        }

        const Search::RootMove best  = search(pos, accrual);
        const Move             move  = best.pv[0];
        const Value            score = best.score;

        if (!game.plies && std::abs(score) > s.maxStart)
            break;

        game.record += (game.plies ? " " : "") + UCIEngine::move(move, isFrc) + ":" + std::to_string(score)
                     + ":" + std::to_string(conceded(pos));

        // Mates and tablebase wins are proven. Otherwise both sides have to agree for some time.
        const int sign = us * (score > 0 ? 1 : -1);
        winning        = std::abs(score) < s.winScore ? 0 : winning * sign > 0 ? winning + sign : sign;

        accrual = Rmob::do_move(pos, move, accrual);
        ++game.plies;

        if (is_decisive(score) || std::abs(winning) >= WIN_PLIES)
        {
            game.end    = 'W';
            game.result = sign * Rmob::SCORE_MATE;
        }
        else if (int tb; !pos.rule50_count() && pos.count<ALL_PIECES>() <= cardinality
                         && !pos.can_castle(ANY_CASTLING) && Rmob::probe(pos, tb))
        {
            game.end    = 'T';
            game.result = -us * tb;
        }
    }

    return game;
}

}  // namespace

void Engine::silence() {
    updateContext.onUpdateNoMoves = [](const auto&) {};
    updateContext.onUpdateFull    = [](const auto&) {};
    updateContext.onIter          = [](const auto&) {};
    updateContext.onBestmove      = [](const auto&, const auto&) {};
    updateContext.onStart         = []() {};
}

void Engine::clear_for_new_game() {
    tt.clear(threads);
    threads.clear();
    dirty = true;
}

Search::RootMove Engine::search_rmob_game(Position& position, int accrual, u64 nodes) {
    Search::LimitsType limits;
    limits.startTime = now();
    limits.nodes     = nodes;
    limits.rmob      = true;  // otherwise it would play normal chess
    threads.start_thinking(options, position, limits, accrual);
    wait_for_search_finished();
    return threads.main_root_move();
}

// datagen [book FILE] [frc %] [dfrc %] [games N] [nodes N] [random PLIES] [maxstart V] [winscore V] [maxplies N] [seed N] [file NAME]
//
// With first N, plays the openings N, N + 1... of the book instead of random ones, without random moves. The same opening
// always gives the same game, so this is the way to use a book without playing some of the games several times.
void Engine::datagen(std::istream& is) {

    Settings s;
    if (!read_settings(is, "datagen", false, s))
        return;

    wait_for_search_finished();
    verify_network();

    const int cardinality = Rmob::config(options, true, 0).cardinality;
    if (!cardinality)
    {
        sync_cout << "info string datagen: set RmobPath first" << sync_endl;
        return;
    }

    const auto openings = s.book.empty() ? std::vector<std::string>{START_FEN} : read_book(s.book);
    if (openings.empty())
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

    silence();

    PRNG rng    = make_rng(s.seed);
    u64  played = 0, positions = 0;

    for (u64 i = 0; played < s.games; ++i)
    {
        if (s.first)
        {
            if (i >= s.games || s.first - 1 + i >= openings.size())
                break;
            pos.set(openings[s.first - 1 + i], false);
            if (!MoveList<ALL>(pos).size())
                continue;
        }
        else if (!random_opening(pos, rng, s, openings))
            continue;

        clear_for_new_game();

        const std::string startFen = pos.fen();
        const Game        game     = play_game(pos, s, cardinality, [&](Position& p, int accrual) {
            return search_rmob_game(p, accrual, s.nodes);
        });

        if (!game.end)
            continue;

        out << startFen << '|' << game.result << '|' << game.end << '|' << game.record << '|' << conceded(pos)
            << std::endl;
        ++played;
        positions += game.plies;
    }

    rmobAccrual = 0;

    sync_cout << "info string datagen: " << played << " games, " << positions << " positions" << sync_endl;
}

// rmobmatch a STALEMATE G1 DECAY MATERIAL b STALEMATE G1 DECAY MATERIAL [pairs N] and the options of datagen, except games
// and file
//
// Plays pairs of games from the same position between two sets of values (see Rmob::ValueParams), which play each side
// once. Everything else is the same for both. The points are the ones of reset mobility: 0.5 + 0.5 * 2^(-2G).
//
// With d the points of a minus the ones of b in a pair, between -2 and 2, prints
//
//     rmobmatch pairs N sum SUM_OF_D squares SUM_OF_D^2 different PAIRS_WITH_DIFFERENT_GAMES plies PLIES
void Engine::rmobmatch(std::istream& is) {

    Settings s;
    if (!read_settings(is, "rmobmatch", true, s))
        return;

    wait_for_search_finished();
    verify_network();

    const int cardinality = Rmob::config(options, true, 0).cardinality;
    if (!cardinality)
    {
        sync_cout << "info string rmobmatch: set RmobPath first" << sync_endl;
        return;
    }

    const auto openings = s.book.empty() ? std::vector<std::string>{START_FEN} : read_book(s.book);
    if (openings.empty())
    {
        sync_cout << "info string rmobmatch: no opening found in " << s.book << sync_endl;
        return;
    }

    // Each side has its own hash table and histories. The tablebases are shared, so their paths are not set again.
    if (!opponent)
        opponent = std::make_unique<Engine>(binaryDirectory / "opponent");
    opponent->onVerifyNetwork = [](std::string_view) {};
    for (const auto& [name, option] : options.options_map)
        if (option.type != "button" && name != "RmobPath" && name != "SyzygyPath" && name != "Debug Log File"
            && opponent->options[name].currentValue != option.currentValue)
        {
            std::istringstream command("name " + name + " value " + option.currentValue);
            opponent->options.setoption(command);
        }
    opponent->verify_network();

    silence();
    opponent->silence();

    const Rmob::ValueTable tables[2]  = {Rmob::make_value_table(s.a), Rmob::make_value_table(s.b)};
    Engine* const          engines[2] = {this, opponent.get()};

    PRNG   rng    = make_rng(s.seed);
    u64    played = 0, different = 0, plies = 0;
    double sum = 0, squares = 0;

    while (played < s.pairs)
    {
        if (!random_opening(pos, rng, s, openings))
            continue;

        const std::string startFen = pos.fen();
        const bool        isFrc    = pos.is_chess960();
        Game              games[2];
        double            d     = 0;
        bool              valid = true;

        for (int white = 0; valid && white < 2; ++white)  // side which has White: 0 for a
        {
            pos.set(startFen, isFrc);
            for (Engine* engine : engines)
                engine->clear_for_new_game();

            Game& game = games[white];
            game       = play_game(pos, s, cardinality, [&](Position& p, int accrual) {
                const int side = p.side_to_move() == WHITE ? white : 1 - white;
                Rmob::set_values(&tables[side]);
                return engines[side]->search_rmob_game(p, accrual, s.nodes);
            });

            // Points of White minus the ones of Black
            const double excess = !game.result ? 0 : std::exp2(std::abs(game.result) - Rmob::SCORE_MATE);
            d += (game.result > 0) == (white == 0) ? excess : -excess;
            valid = game.end;
        }

        if (!valid)
            continue;

        ++played;
        sum += d;
        squares += d * d;
        different += games[0].record != games[1].record;
        plies += games[0].plies + games[1].plies;
    }

    Rmob::set_values(nullptr);
    rmobAccrual = 0;

    std::ostringstream line;
    line.precision(12);
    line << "rmobmatch pairs " << played << " sum " << sum << " squares " << squares << " different " << different
         << " plies " << plies;
    sync_cout << line.str() << sync_endl;
}

}  // namespace Stockfish
