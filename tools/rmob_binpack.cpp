// Turns the games of the datagen command into a binpack for nnue-pytorch.
//
//     clang++ -O3 -std=c++20 -march=native -I NNUE_PYTORCH/data_loader/cpp/lib tools/rmob_binpack.cpp -o rmob_binpack
//     ./rmob_binpack [-l LAMBDA] [-v STALEMATE G1 DECAY MATERIAL] OUTPUT.binpack GAMES.txt [GAMES.txt...]
//
// The values have to be the ones of the engine, see Rmob::ValueParams in src/rmob/rmob.h.
//
// Each position gets one score, which mixes the score of the search (LAMBDA, 0.7 by default) and the result of the game.
// They are mixed as expected results, with the model of the loss function of nnue-pytorch, and turned back into a score.
// The ply is set to 9999, which tells nnue-pytorch to train on the score alone: use --tree-sample-accept 1.
//
// The evaluation doesn't know the accrual. So the positions which come after the one which gave the result, without
// obtaining as much again, are left out.
//
// The network doesn't know castling rights. They are removed, as the binpack format doesn't have the ones of Chess960.
//
// Positions in check, and those where the best move is a capture, a promotion or castling, are left out.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "binpack.h"

namespace {

constexpr int TREE_SAMPLE_PLY = 9999;
constexpr int SCORE_MATE      = 127;
constexpr int MAX_SCORE       = 4000;  // nothing useful to learn beyond, and the trainer handles larger ones as tablebase wins

double sigmoid(double x) { return 1 / (1 + std::exp(-x)); }

// Expected result of a score, as in calculate_sf_loss of nnue-pytorch (out_offset and out_scaling)
double expected(double score) {
    constexpr double offset = 289.1258344152218, scaling = 379.98724077106635;
    return 0.5 * (1 + sigmoid((score - offset) / scaling) - sigmoid((-score - offset) / scaling));
}

int score_of(double result) {
    double low = -MAX_SCORE, high = MAX_SCORE;
    for (int i = 0; i < 40; ++i)
    {
        const double middle                       = (low + high) / 2;
        (expected(middle) < result ? low : high) = middle;
    }
    return int(std::lround(low));
}

struct {
    double stalemate = 100, g1 = 100, decay = 100, material = 0;
} values;

// Same as Rmob::to_value: the evaluation for which the win rate model of the engine expects the same result as G
double value_of(int rmob, int material) {

    static std::map<std::pair<int, int>, double> cache;

    const int g = std::abs(rmob);
    material    = std::clamp(material, 17, 78);

    auto [it, isNew] = cache.try_emplace({g, material});
    if (isNew)
    {
        const double m = material / 58.0;
        const double a = ((-142.72052667 * m + 372.35176398) * m - 340.71073572) * m + 415.23490212;
        const double b = ((5.93832785 * m + 15.61267078) * m - 30.57816876) * m + 69.63866711;
        const double target = std::exp2(g - SCORE_MATE);
        const double phase  = 1 + values.material / 100 * (material - 17) / (78 - 17);
        const double percent =
          g == SCORE_MATE - 1 ? values.stalemate : values.g1 * std::pow(values.decay / 100, SCORE_MATE - 2 - g);
        double low = 0, high = MAX_SCORE;
        for (int i = 0; i < 60; ++i)
        {
            const double v = (low + high) / 2;
            (sigmoid((v - a) / b) - sigmoid((-v - a) / b) < target ? low : high) = v;
        }
        // A better score is never worth less
        const double value = std::max(low * percent / 100 * phase, 0.0);
        it->second         = g == SCORE_MATE - 1 ? value : std::min(value, value_of(g + 1, material));
    }
    return rmob < 0 ? -it->second : it->second;
}

int material_of(const chess::Position& pos) {
    constexpr int values[] = {1, 3, 3, 5, 9, 0};
    int           sum      = 0;
    for (int s = 0; s < 64; ++s)
    {
        const auto piece = pos.pieceAt(chess::Square(s));
        if (piece != chess::Piece::none())
            sum += values[int(piece.type())];
    }
    return sum;
}

[[noreturn]] void fail(const std::string& what, const std::string& line) {
    std::cerr << what << ": " << line.substr(0, 200) << "\n";
    std::exit(1);
}

chess::Position parse(const std::string& fen) {
    const auto pos = chess::Position::tryFromFen(fen);
    if (!pos)
        fail("Position refused by the library", fen);
    return *pos;
}

// Board and side to play only: castling is played here, as the library doesn't have the one of Chess960
std::string without_castling(const std::string& fen) {
    std::stringstream fields(fen);
    std::string       board, side, castling, ep;
    fields >> board >> side >> castling >> ep;
    return board + " " + side + " - " + ep + " 0 1";
}

// Returns false if the move isn't castling. It is written either as the king taking its rook or as in standard chess
bool castle(const chess::Position& pos, const std::string& text, chess::Position& after) {

    const int  from = text[0] - 'a' + 8 * (text[1] - '1'), to = text[2] - 'a' + 8 * (text[3] - '1');
    const auto king = pos.pieceAt(chess::Square(from)), target = pos.pieceAt(chess::Square(to));
    const auto us   = pos.sideToMove();

    if (king != chess::Piece(chess::PieceType::King, us))
        return false;

    const chess::Piece rook(chess::PieceType::Rook, us);
    if (target != rook && !(target == chess::Piece::none() && std::abs(from - to) == 2))
        return false;

    const bool kingSide = to > from;
    const int  rank     = from / 8 * 8;
    int        rookFrom = to;
    if (target != rook)
        rookFrom = rank + (kingSide ? 7 : 0);

    std::string board;
    for (int y = 7; y >= 0; --y)
    {
        int empty = 0;
        for (int x = 0; x < 8; ++x)
        {
            const int s     = 8 * y + x;
            auto      piece = s == from || s == rookFrom ? chess::Piece::none() : pos.pieceAt(chess::Square(s));
            if (s == rank + (kingSide ? 6 : 2))
                piece = king;
            if (s == rank + (kingSide ? 5 : 3))
                piece = rook;
            if (piece == chess::Piece::none())
                ++empty;
            else
            {
                if (empty)
                    board += std::to_string(empty);
                empty = 0;
                const char c = "pnbrqk"[int(piece.type())];
                board += piece.color() == chess::Color::White ? char(c - 'a' + 'A') : c;
            }
        }
        if (empty)
            board += std::to_string(empty);
        if (y)
            board += '/';
    }
    after = parse(board + (us == chess::Color::White ? " b" : " w") + " - - 0 1");
    return true;
}

struct Ply {
    std::string move;
    int         score, conceded;
};

}  // namespace

int main(int argc, char** argv) {

    double lambda = 0.7;
    int    arg    = 1;

    for (; arg < argc && argv[arg][0] == '-'; ++arg)
    {
        if (!std::strcmp(argv[arg], "-l") && arg + 1 < argc)
            lambda = std::atof(argv[++arg]);
        else if (!std::strcmp(argv[arg], "-v") && arg + 4 < argc)
            for (double* v : {&values.stalemate, &values.g1, &values.decay, &values.material})
                *v = std::atof(argv[++arg]);
        else
            arg = argc;  // shows the usage
    }
    if (argc < arg + 2 || !(lambda >= 0 && lambda <= 1))
    {
        std::cerr << "Usage: " << argv[0] << " [-l LAMBDA] [-v STALEMATE G1 DECAY MATERIAL] OUTPUT.binpack GAMES.txt [GAMES.txt...]\n";
        return 1;
    }

    binpack::CompressedTrainingDataEntryWriter writer(argv[arg], std::ios::trunc);

    std::uint64_t games = 0, positions = 0, kept = 0, late = 0, unfinished = 0;

    for (int file = arg + 1; file < argc; ++file)
    {
        std::ifstream in(argv[file]);
        if (!in)
            fail("Can't read", argv[file]);

        std::string line;
        while (std::getline(in, line))
        {
            // The last game is incomplete if the program was stopped
            if (std::count(line.begin(), line.end(), '|') != 4 || line.back() == '|' || in.eof())
            {
                ++unfinished;
                continue;
            }

            std::stringstream fields(line);
            std::string       fen, result, end, record, last;
            std::getline(fields, fen, '|');
            std::getline(fields, result, '|');
            std::getline(fields, end, '|');
            std::getline(fields, record, '|');
            std::getline(fields, last, '|');

            std::vector<Ply>  plies;
            std::stringstream moves(record);
            for (std::string token; moves >> token;)
            {
                const auto a = token.find(':'), b = token.rfind(':');
                if (a == std::string::npos || a == b)
                    fail("Invalid move", line);
                plies.push_back({token.substr(0, a), std::atoi(token.c_str() + a + 1), std::atoi(token.c_str() + b + 1)});
            }

            // Positions and place of the last capture or pawn move
            std::vector<chess::Position> game{parse(without_castling(fen))};
            std::vector<chess::Move>     played;
            std::size_t                  reset = 0;
            for (const auto& ply : plies)
            {
                const auto pos = game.back();
                if (chess::Position after; castle(pos, ply.move, after))
                {
                    played.push_back(chess::Move::null());
                    game.push_back(after);
                    continue;
                }
                const auto  move = chess::uci::uciToMove(pos, ply.move);
                if (!pos.isMoveLegal(move))
                    fail("Illegal move " + ply.move, line);
                if (pos.pieceAt(move.from).type() == chess::PieceType::Pawn
                    || pos.pieceAt(move.to) != chess::Piece::none())
                    reset = played.size() + 1;
                played.push_back(move);
                game.push_back(pos.afterMove(move));
            }

            // Best mobility obtained from each position on, for White, if the game ends with a draw by rule. The result
            // of the game otherwise
            const bool       byRule = end == "R" || end == "F" || end == "L";
            std::vector<int> results(plies.size() + 1, std::atoi(result.c_str()));
            if (byRule)
            {
                int best = 0;
                for (std::size_t i = plies.size() + 1; i-- > reset;)
                {
                    const int  conceded = SCORE_MATE - (i < plies.size() ? plies[i].conceded : std::atoi(last.c_str()));
                    const bool white    = game[i].sideToMove() == chess::Color::White;
                    // With equal mobilities the first one counts
                    if (conceded > 0 && conceded >= std::abs(best))
                        best = white ? -conceded : conceded;
                    results[i] = best;
                }
                if (results[reset] != std::atoi(result.c_str()))
                    fail("The result should be " + std::to_string(results[reset]), line);
            }

            for (std::size_t i = 0; i < plies.size(); ++i)
            {
                ++positions;
                const auto& pos   = game[i];
                const bool  quiet = played[i] != chess::Move::null() && pos.pieceAt(played[i].to) == chess::Piece::none()
                                && played[i].type != chess::MoveType::Promotion && played[i].type != chess::MoveType::EnPassant;
                if (!quiet || pos.isCheck())
                    continue;
                if (results[i] != results[0])
                {
                    ++late;
                    continue;
                }

                const int    rmob = pos.sideToMove() == chess::Color::White ? results[i] : -results[i];
                const double game_ = std::abs(rmob) == SCORE_MATE ? (rmob > 0 ? 1.0 : 0.0)
                                     : rmob ? expected(value_of(rmob, material_of(pos))) : 0.5;
                const double search = expected(std::clamp(plies[i].score, -MAX_SCORE, MAX_SCORE));

                binpack::TrainingDataEntry e;
                e.pos    = pos;
                e.move   = played[i];
                e.score  = std::int16_t(score_of(lambda * search + (1 - lambda) * game_));
                e.ply    = TREE_SAMPLE_PLY;
                e.result = 0;
                writer.addTrainingDataEntry(e);
                ++kept;
            }
            ++games;
        }
    }

    std::cout << games << " games, " << positions << " positions, " << kept << " kept, " << late
              << " left out after the result was obtained";
    if (unfinished)
        std::cout << ", " << unfinished << " unfinished games left out";
    std::cout << "\n";
}
